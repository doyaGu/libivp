/* ivp_rewind.c -- keyframe ring and input log over memory-region
 * checkpoints (libivp extension).
 *
 * The input for the PSI that follows p PSIs is inputs[p - log_base]; the
 * log reaches log_base + input_count.  Keyframes are ascending by PSI and
 * the oldest one never lies before log_base, so every keyframe can replay
 * to any recorded PSI after it.
 *
 * Soft-body meshes and terrain tiles are reference counted and live outside
 * the region; the world holds references to them through pointers inside it.
 * A restore puts the pointers back but not the counts, so every keyframe owns
 * a reference of its own to each asset its world holds, and a seek exchanges
 * the world's references along with its memory. */
#include <ivp/dynamics/ivp_rewind.h>

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_assert.h>

#include "dynamics/ivp_env_internal.h"
#include "dynamics/ivp_env_pipeline.h"
#if IVP_ENABLE_TERRAIN
#include <ivp/dynamics/ivp_object.h>
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif

#include <stdint.h>
#include <string.h>

typedef struct rewind_input {
    void *data;
    size_t size;
} rewind_input_t;

/* one entry for each reference the world holds */
typedef struct rewind_assets {
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_t **meshes;
    size_t mesh_count;
#endif
#if IVP_ENABLE_TERRAIN
    ivp_terrain_tile_asset_t **tiles;
    size_t tile_count;
#endif
    char unused;    /* a build without either feature */
} rewind_assets_t;

typedef struct rewind_keyframe {
    uint64_t psi;
    ivp_memory_checkpoint_t *checkpoint;
    rewind_assets_t assets;
} rewind_keyframe_t;

struct ivp_rewind {
    ivp_rewind_config_t config;
    ivp_environment_t *env;
    ivp_memory_region_t *region;
    ivp_allocator_t storage;        /* config.storage points here */
    uint64_t psi;
    uint64_t log_base;
    rewind_input_t *inputs;
    size_t input_count;
    size_t input_capacity;
    rewind_keyframe_t *keyframes;   /* keyframe_capacity entries */
    int keyframe_count;
};

static void rewind_free_input(const ivp_rewind_t *rewind, rewind_input_t *input)
{
    if (input->data) ivp_free(&rewind->storage, input->data, input->size);
    input->data = NULL;
    input->size = 0;
}

#if IVP_ENABLE_TERRAIN
/* The tiles of every terrain whose tile table the region holds; a table
 * elsewhere keeps its tiles, and its references, through a restore. */
static size_t rewind_collect_tiles(const ivp_environment_t *env,
                                   ivp_terrain_tile_asset_t **out)
{
    size_t count = 0;
    const int objects = ivp_environment_get_object_count(env);
    for (int i = 0; i < objects; i++) {
        const ivp_object_t *object = ivp_environment_get_object(env, i);
        if (!object || !ivp_surman_is_mutable_tiles(object->surman)) continue;
        const ivp_surman_mutable_tiles_t *terrain =
            (const ivp_surman_mutable_tiles_t *)object->surman;
        if (terrain->external_tile_pinning ||
            terrain->allocator != ivp_env_get_allocator(env)) continue;
        bool seen = false;    /* objects may share a surface manager */
        for (int j = 0; j < i && !seen; j++) {
            const ivp_object_t *earlier = ivp_environment_get_object(env, j);
            seen = earlier && earlier->surman == object->surman;
        }
        if (seen) continue;
        for (uint32_t t = 0; t < terrain->tile_count; t++) {
            if (!terrain->tiles[t]) continue;
            if (out) out[count] = terrain->tiles[t];
            count++;
        }
    }
    return count;
}
#endif

static void rewind_assets_retain(const rewind_assets_t *assets)
{
    (void)assets;
#if IVP_ENABLE_SOFTBODY
    for (size_t i = 0; i < assets->mesh_count; i++) {
        (void)ivp_soft_mesh_retain(assets->meshes[i]);
    }
#endif
#if IVP_ENABLE_TERRAIN
    for (size_t i = 0; i < assets->tile_count; i++) {
        (void)ivp_terrain_tile_retain(assets->tiles[i]);
    }
#endif
}

static void rewind_assets_release(const rewind_assets_t *assets)
{
    (void)assets;
#if IVP_ENABLE_SOFTBODY
    for (size_t i = 0; i < assets->mesh_count; i++) {
        ivp_soft_mesh_release(assets->meshes[i]);
    }
#endif
#if IVP_ENABLE_TERRAIN
    for (size_t i = 0; i < assets->tile_count; i++) {
        ivp_terrain_tile_release(assets->tiles[i]);
    }
#endif
}

static void rewind_assets_free(const ivp_allocator_t *allocator, rewind_assets_t *assets)
{
    (void)allocator;
#if IVP_ENABLE_SOFTBODY
    if (assets->meshes) {
        ivp_free(allocator, assets->meshes, assets->mesh_count * sizeof(*assets->meshes));
    }
#endif
#if IVP_ENABLE_TERRAIN
    if (assets->tiles) {
        ivp_free(allocator, assets->tiles, assets->tile_count * sizeof(*assets->tiles));
    }
#endif
    memset(assets, 0, sizeof(*assets));
}

/* List what the world refers to now, without taking references. */
static bool rewind_assets_collect(const ivp_environment_t *env,
                                  const ivp_allocator_t *allocator,
                                  rewind_assets_t *assets)
{
    memset(assets, 0, sizeof(*assets));
    (void)env;
    (void)allocator;
#if IVP_ENABLE_SOFTBODY
    const size_t meshes = ivp_soft_system_collect_live_meshes(env, NULL, 0u);
    if (meshes) {
        assets->meshes = (ivp_soft_mesh_t **)ivp_alloc(
            allocator, meshes * sizeof(*assets->meshes));
        if (!assets->meshes) return false;
        assets->mesh_count = ivp_soft_system_collect_live_meshes(
            env, assets->meshes, meshes);
    }
#endif
#if IVP_ENABLE_TERRAIN
    const size_t tiles = rewind_collect_tiles(env, NULL);
    if (tiles) {
        assets->tiles = (ivp_terrain_tile_asset_t **)ivp_alloc(
            allocator, tiles * sizeof(*assets->tiles));
        if (!assets->tiles) {
            rewind_assets_free(allocator, assets);
            return false;
        }
        assets->tile_count = rewind_collect_tiles(env, assets->tiles);
    }
#endif
    return true;
}

static void rewind_drop_keyframe(const ivp_allocator_t *allocator,
                                 rewind_keyframe_t *keyframe)
{
    ivp_memory_checkpoint_destroy(keyframe->checkpoint);
    rewind_assets_release(&keyframe->assets);
    rewind_assets_free(allocator, &keyframe->assets);
}

/* checkpoint the world as it is and take the references it needs */
static ivp_result_t rewind_capture_keyframe(const ivp_environment_t *env,
                                            ivp_memory_region_t *region,
                                            const ivp_allocator_t *allocator,
                                            uint64_t psi, rewind_keyframe_t *out)
{
    ivp_result_t captured = IVP_ERR_OUT_OF_MEMORY;
    out->psi = psi;
    if (!rewind_assets_collect(env, allocator, &out->assets)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
    out->checkpoint = ivp_memory_region_checkpoint(region, allocator, &captured);
    if (!out->checkpoint) {
        rewind_assets_free(allocator, &out->assets);
        return captured;
    }
    rewind_assets_retain(&out->assets);
    return IVP_OK;
}

ivp_rewind_t *ivp_rewind_create(ivp_environment_t *env,
                                ivp_memory_region_t *region,
                                const ivp_rewind_config_t *config,
                                ivp_result_t *result)
{
    const ivp_allocator_t *reg_alloc = ivp_memory_region_allocator(region);
    if (!env || !region || !config || config->keyframe_interval < 1 ||
        config->keyframe_capacity < 1 ||
        (size_t)config->keyframe_capacity > SIZE_MAX / sizeof(rewind_keyframe_t) ||
        ivp_env_get_allocator(env) != reg_alloc ||
        config->storage == reg_alloc ||
        (config->storage && config->storage->alloc == reg_alloc->alloc &&
         config->storage->ctx == reg_alloc->ctx)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (env->pl && (env->pl->in_psi ||
                    atomic_load_explicit(&env->pl->simulation_running, memory_order_acquire))) {
        ivp_result_set(result, IVP_ERR_INVALID_STATE);
        return NULL;
    }
    const ivp_allocator_t *allocator =
        config->storage ? config->storage : ivp_default_allocator();
    ivp_rewind_t *rewind = (ivp_rewind_t *)ivp_alloc(allocator, sizeof(*rewind));
    rewind_keyframe_t *keyframes = (rewind_keyframe_t *)ivp_alloc(
        allocator, sizeof(*keyframes) * (size_t)config->keyframe_capacity);
    ivp_result_t captured = IVP_ERR_OUT_OF_MEMORY;
    if (rewind && keyframes) {
        /* capturing keyframe 0 also rejects an allocator wrapper backed by region */
        captured = rewind_capture_keyframe(env, region, allocator, 0, &keyframes[0]);
    }
    if (captured != IVP_OK) {
        if (keyframes) {
            ivp_free(allocator, keyframes,
                     sizeof(*keyframes) * (size_t)config->keyframe_capacity);
        }
        if (rewind) ivp_free(allocator, rewind, sizeof(*rewind));
        ivp_result_set(result, captured);
        return NULL;
    }
    memset(rewind, 0, sizeof(*rewind));
    rewind->config = *config;
    rewind->env = env;
    rewind->region = region;
    rewind->storage = *allocator;
    rewind->config.storage = &rewind->storage;
    rewind->keyframes = keyframes;
    rewind->keyframe_count = 1;
    ivp_result_set(result, IVP_OK);
    return rewind;
}

void ivp_rewind_destroy(ivp_rewind_t *rewind)
{
    if (!rewind) return;
    /* a copy: the last free releases the rewinder that holds it */
    const ivp_allocator_t storage = rewind->storage;
    const ivp_allocator_t *allocator = &storage;
    for (size_t i = 0; i < rewind->input_count; i++) {
        rewind_free_input(rewind, &rewind->inputs[i]);
    }
    if (rewind->inputs) {
        ivp_free(allocator, rewind->inputs,
                 sizeof(*rewind->inputs) * rewind->input_capacity);
    }
    for (int i = 0; i < rewind->keyframe_count; i++) {
        rewind_drop_keyframe(allocator, &rewind->keyframes[i]);
    }
    ivp_free(allocator, rewind->keyframes,
             sizeof(*rewind->keyframes) * (size_t)rewind->config.keyframe_capacity);
    ivp_free(allocator, rewind, sizeof(*rewind));
}

uint64_t ivp_rewind_recorded_psi(const ivp_rewind_t *rewind)
{
    return rewind ? rewind->log_base + (uint64_t)rewind->input_count : 0u;
}

uint64_t ivp_rewind_oldest_psi(const ivp_rewind_t *rewind)
{
    return rewind ? rewind->keyframes[0].psi : 0u;
}

uint64_t ivp_rewind_current_psi(const ivp_rewind_t *rewind)
{
    return rewind ? rewind->psi : 0u;
}

ivp_environment_t *ivp_rewind_environment(const ivp_rewind_t *rewind)
{
    return rewind ? rewind->env : NULL;
}

/* false when the region refused an allocation during the PSI: the engine
 * then went on with less than it asked for */
static bool rewind_simulate(ivp_rewind_t *rewind, const rewind_input_t *input)
{
    size_t refused = ivp_memory_region_failures(rewind->region);
    const uint64_t psi_before = rewind->env->pl ? rewind->env->pl->psi_index : 0u;
    if (rewind->config.apply) {
        rewind->config.apply(rewind->config.apply_ctx, rewind->env, rewind->psi,
                             input->size ? input->data : NULL, input->size);
    }
    ivp_environment_simulate_one_psi(rewind->env);
    const uint64_t psi_after = rewind->env->pl ? rewind->env->pl->psi_index : 0u;
    if (psi_after != psi_before + 1u) return false;
    rewind->psi++;
    return ivp_memory_region_failures(rewind->region) == refused;
}

/* drop the recorded future after the current PSI (branching) */
static void rewind_truncate(ivp_rewind_t *rewind)
{
    size_t keep = (size_t)(rewind->psi - rewind->log_base);
    for (size_t i = keep; i < rewind->input_count; i++) {
        rewind_free_input(rewind, &rewind->inputs[i]);
    }
    if (keep < rewind->input_count) rewind->input_count = keep;
    while (rewind->keyframe_count > 1 &&
           rewind->keyframes[rewind->keyframe_count - 1].psi > rewind->psi) {
        rewind_drop_keyframe(&rewind->storage,
                             &rewind->keyframes[--rewind->keyframe_count]);
    }
}

/* append a keyframe, dropping the oldest one and its inputs when full */
static void rewind_add_keyframe(ivp_rewind_t *rewind,
                                const rewind_keyframe_t *keyframe)
{
    if (rewind->keyframe_count == rewind->config.keyframe_capacity) {
        rewind_drop_keyframe(&rewind->storage, &rewind->keyframes[0]);
        memmove(rewind->keyframes, rewind->keyframes + 1,
                sizeof(*rewind->keyframes) * (size_t)(rewind->keyframe_count - 1));
        rewind->keyframe_count--;
    }
    rewind->keyframes[rewind->keyframe_count++] = *keyframe;

    size_t dropped = (size_t)(rewind->keyframes[0].psi - rewind->log_base);
    if (dropped > 0) {
        for (size_t i = 0; i < dropped; i++) {
            rewind_free_input(rewind, &rewind->inputs[i]);
        }
        memmove(rewind->inputs, rewind->inputs + dropped,
                sizeof(*rewind->inputs) * (rewind->input_count - dropped));
        rewind->input_count -= dropped;
        rewind->log_base += (uint64_t)dropped;
    }
}

ivp_result_t ivp_rewind_step(ivp_rewind_t *rewind, const void *input,
                             size_t size)
{
    if (!rewind || (size && !input)) return IVP_ERR_INVALID_ARG;
    if (rewind->env && rewind->env->pl &&
        (rewind->env->pl->in_psi ||
         atomic_load_explicit(&rewind->env->pl->simulation_running, memory_order_acquire))) {
        return IVP_ERR_INVALID_STATE;
    }
    const ivp_allocator_t *allocator = &rewind->storage;

    /* everything that can fail comes before the recording changes; after a
     * seek back the keyframe of this PSI may already exist, followed by
     * the recorded future that is about to be discarded */
    bool keyframe_due =
        rewind->psi % (uint64_t)rewind->config.keyframe_interval == 0u;
    for (int i = 0; keyframe_due && i < rewind->keyframe_count; i++) {
        if (rewind->keyframes[i].psi == rewind->psi) keyframe_due = false;
    }
    rewind_keyframe_t keyframe;
    if (keyframe_due) {
        ivp_result_t captured = rewind_capture_keyframe(
            rewind->env, rewind->region, allocator, rewind->psi, &keyframe);
        if (captured != IVP_OK) return captured;
    }
    rewind_input_t copy = { NULL, size };
    if (size) {
        copy.data = ivp_alloc(allocator, size);
        if (!copy.data) {
            if (keyframe_due) rewind_drop_keyframe(allocator, &keyframe);
            return IVP_ERR_OUT_OF_MEMORY;
        }
        memcpy(copy.data, input, size);
    }
    size_t needed = (size_t)(rewind->psi - rewind->log_base) + 1u;
    if (needed > rewind->input_capacity) {
        size_t capacity = rewind->input_capacity ? rewind->input_capacity * 2u : 64u;
        if (capacity < needed) capacity = needed;
        rewind_input_t *inputs =
            capacity > SIZE_MAX / sizeof(*inputs) ? NULL
            : rewind->inputs
                ? (rewind_input_t *)ivp_realloc(
                      allocator, rewind->inputs,
                      sizeof(*inputs) * rewind->input_capacity,
                      sizeof(*inputs) * capacity)
                : (rewind_input_t *)ivp_alloc(allocator, sizeof(*inputs) * capacity);
        if (!inputs) {
            rewind_free_input(rewind, &copy);
            if (keyframe_due) rewind_drop_keyframe(allocator, &keyframe);
            return IVP_ERR_OUT_OF_MEMORY;
        }
        rewind->inputs = inputs;
        rewind->input_capacity = capacity;
    }

    rewind_truncate(rewind);
    if (keyframe_due) rewind_add_keyframe(rewind, &keyframe);
    rewind->inputs[rewind->input_count++] = copy;
    return rewind_simulate(rewind, &rewind->inputs[rewind->input_count - 1])
               ? IVP_OK : IVP_ERR_OUT_OF_MEMORY;
}

/* false when the region refused an allocation on the way */
static bool rewind_replay(ivp_rewind_t *rewind, uint64_t psi)
{
    bool complete = true;
    while (rewind->psi < psi) {
        IVP_ASSERT(rewind->psi >= rewind->log_base &&
                   rewind->psi - rewind->log_base < (uint64_t)rewind->input_count);
        complete = rewind_simulate(
                       rewind, &rewind->inputs[rewind->psi - rewind->log_base]) &&
                   complete;
    }
    return complete;
}

ivp_result_t ivp_rewind_seek(ivp_rewind_t *rewind, uint64_t psi)
{
    if (!rewind || psi < ivp_rewind_oldest_psi(rewind) ||
        psi > ivp_rewind_recorded_psi(rewind)) {
        return IVP_ERR_INVALID_ARG;
    }
    if (psi >= rewind->psi) {
        return rewind_replay(rewind, psi) ? IVP_OK : IVP_ERR_OUT_OF_MEMORY;
    }
    const rewind_keyframe_t *keyframe = &rewind->keyframes[0];
    for (int i = 1; i < rewind->keyframe_count; i++) {
        if (rewind->keyframes[i].psi <= psi) keyframe = &rewind->keyframes[i];
    }

    /* The restored world needs references of its own to the keyframe's assets;
     * those of the world it replaces go. */
    rewind_assets_t replaced;
    if (!rewind_assets_collect(rewind->env, &rewind->storage, &replaced)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
    rewind_assets_retain(&keyframe->assets);
    const ivp_result_t restored =
        ivp_memory_region_restore(rewind->region, keyframe->checkpoint);
    rewind_assets_release(restored == IVP_OK ? &replaced : &keyframe->assets);
    rewind_assets_free(&rewind->storage, &replaced);
    if (restored != IVP_OK) return restored;
    rewind->psi = keyframe->psi;
    return rewind_replay(rewind, psi) ? IVP_OK : IVP_ERR_OUT_OF_MEMORY;
}

/* ivp_soft_system.c -- Environment-level native soft-body manager, lazy
 * zero-touch lifecycle, CoW no_reloc slab allocation, read-only ov_tree
 * broadphase, connected-component bus scheduling, AT sub-PSI pose & raycast,
 * and deterministic task-pool execution.
 */
#include "softbody/ivp_soft_internal.h"
#include "base/ivp_task_pool.h"
#include "collision/ivp_ov_query.h"
#if IVP_ENABLE_TERRAIN
#include "collision/ivp_mindist_region_internal.h"
#endif
#if IVP_ENABLE_CHARACTER
#include "controllers/ivp_character_internal.h"
#endif
#include "dynamics/ivp_env_pipeline.h"
#include "math/ivp_finite.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ── Lazy system creation / destruction ─────────────────────────────────── */

static ivp_soft_system_t *soft_system_ensure(ivp_environment_t *env)
{
    if (!env || !env->pl) return NULL;
    if (env->pl->soft_system) return env->pl->soft_system;

    ivp_soft_system_t *sys = (ivp_soft_system_t *)ivp_alloc(
        env->allocator, sizeof(ivp_soft_system_t));
    if (!sys) return NULL;
    memset(sys, 0, sizeof(*sys));
    sys->env = env;
    sys->first_live = sys->last_live = UINT32_MAX;
    sys->allocator = env->allocator;
    if (ivp_arena_init(&sys->soft_arena, env->allocator) != IVP_OK) {
        ivp_free(env->allocator, sys, sizeof(*sys));
        return NULL;
    }
    ivp_arena_set_clear_on_allocate(&sys->soft_arena, true);
    env->pl->soft_system = sys;
    return sys;
}

static void softbody_release_resources(ivp_soft_system_t *sys, ivp_softbody_inst_t *sb)
{
    if (!sb) return;
    if (sb->slab_raw) {
        ivp_free(sys->allocator, sb->slab_raw, sb->slab_bytes);
        sb->slab_raw = NULL;
        sb->slab_bytes = 0u;
    }
    if (sb->mesh) {
        if (!sys->external_mesh_pinning) {
            ivp_soft_mesh_release(sb->mesh);
        }
        sb->mesh = NULL;
    }
    sb->alive = false;
}

void ivp_soft_system_set_external_mesh_pinning(ivp_environment_t *env, bool external)
{
    if (!env || !env->pl) return;
    ivp_soft_system_t *sys = soft_system_ensure(env);
    if (sys) sys->external_mesh_pinning = external;
}

size_t ivp_soft_system_collect_live_meshes(const ivp_environment_t *env,
                                           ivp_soft_mesh_t **out_meshes,
                                           size_t max_meshes)
{
    if (!env || !env->pl || !env->pl->soft_system) return 0u;
    const ivp_soft_system_t *sys = env->pl->soft_system;
    if (sys->external_mesh_pinning) return 0u;
    size_t count = 0u;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        if (sys->bodies[i].alive && sys->bodies[i].mesh) {
            if (out_meshes && count < max_meshes) {
                out_meshes[count] = sys->bodies[i].mesh;
            }
            count++;
        }
    }
    return count;
}

void ivp_soft_system_destroy(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->soft_system) return;
    ivp_soft_system_t *sys = env->pl->soft_system;
    const ivp_allocator_t *alloc = sys->allocator;

    if (sys->bus_ctrls) {
        for (uint32_t i = 0u; i < sys->bus_ctrl_count; ++i) {
            ivp_mp_bus_ctrl_destroy(sys->bus_ctrls[i]);
        }
        ivp_free(alloc, sys->bus_ctrls, (size_t)sys->bus_ctrl_cap * sizeof(ivp_mp_bus_ctrl_t *));
    }
    if (sys->bodies) {
        for (uint32_t i = 0u; i < sys->body_cap; ++i) {
            if (sys->bodies[i].alive) {
                softbody_release_resources(sys, &sys->bodies[i]);
            }
        }
        ivp_free(alloc, sys->bodies, (size_t)sys->body_cap * sizeof(ivp_softbody_inst_t));
    }
    if (sys->anchors) {
        ivp_free(alloc, sys->anchors, (size_t)sys->anchor_cap * sizeof(ivp_soft_anchor_t));
    }
    ivp_arena_destroy(&sys->soft_arena);
    ivp_free(alloc, sys, sizeof(*sys));
    env->pl->soft_system = NULL;
}

void ivp_soft_system_clear_idle_arenas(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->soft_system) return;
    ivp_arena_t *arena = &env->pl->soft_system->soft_arena;
    if (arena->clear_on_allocate &&
        arena->transaction_depth == 0 &&
        arena->position == 0u &&
        arena->current_block == arena->first_block &&
        arena->block_data != NULL &&
        arena->limit > 0u) {
        memset(arena->block_data, 0, arena->limit);
    }
}

static void soft_push_no_reloc_span(const void *ptr,
                                    size_t bytes,
                                    uintptr_t arena_base,
                                    size_t arena_used,
                                    ivp_no_reloc_span_t *out_spans,
                                    size_t max_spans,
                                    size_t *inout_count)
{
    if (!ptr || bytes == 0u) return;
    const uintptr_t ptr_u = (uintptr_t)ptr;
    if (ptr_u < arena_base || ptr_u - arena_base >= arena_used) return;
    const size_t start = (size_t)(ptr_u - arena_base);
    const size_t end = bytes <= arena_used - start ? start + bytes : arena_used;
    const size_t idx = *inout_count;
    if (out_spans && idx < max_spans) {
        out_spans[idx].start = start;
        out_spans[idx].end = end;
    }
    *inout_count = idx + 1u;
}

size_t ivp_soft_system_collect_no_reloc_spans(const ivp_environment_t *env,
                                              uintptr_t arena_base,
                                              size_t arena_used,
                                              ivp_no_reloc_span_t *out_spans,
                                              size_t max_spans)
{
    if (!env || !env->pl || !env->pl->soft_system) return 0u;
    const ivp_soft_system_t *sys = env->pl->soft_system;
    size_t count = 0u;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        const ivp_softbody_inst_t *sb = &sys->bodies[i];
        if (!sb->alive) continue;
        soft_push_no_reloc_span(sb->slab_raw, sb->slab_bytes,
                                arena_base, arena_used, out_spans, max_spans, &count);
        soft_push_no_reloc_span(&sb->sleep_support_key, sizeof(sb->sleep_support_key),
                                arena_base, arena_used, out_spans, max_spans, &count);
    }
    return count;
}

void ivp_soft_system_set_event_sink(ivp_environment_t *env, ivp_soft_event_sink_fn sink)
{
    if (!env || !env->pl) return;
    if (!sink && !env->pl->soft_system) return;
    ivp_soft_system_t *sys = soft_system_ensure(env);
    if (sys) sys->event_sink = sink;
}

void ivp_soft_system_reset_time(ivp_environment_t *env, double offset)
{
    if (!env || !env->pl || !env->pl->soft_system) return;
    ivp_soft_system_t *sys = env->pl->soft_system;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        if (sys->bodies[i].alive) {
            sys->bodies[i].cached_interp_time -= offset;
            sys->bodies[i].cached_interp_valid = false;
        }
    }
}

static ivp_softbody_inst_t *soft_lookup(const ivp_environment_t *env, ivp_softbody_handle_t h)
{
    if (!env || !env->pl || !env->pl->soft_system || !ivp_softbody_handle_is_valid(h)) {
        return NULL;
    }
    ivp_soft_system_t *sys = env->pl->soft_system;
    if (h.slot >= sys->body_cap) return NULL;
    ivp_softbody_inst_t *sb = &sys->bodies[h.slot];
    if (!sb->alive || sb->generation != h.generation) return NULL;
    return sb;
}

/* ── Single contiguous pure-numeric SoA slab layout ─────────────────────── */

static bool soft_alloc_numeric_slab(ivp_soft_system_t *sys, ivp_softbody_inst_t *sb)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    const uint32_t ncap = mesh->max_node_capacity;
    const uint32_t tets = mesh->tet_count;
    const uint32_t tri_cap = mesh->kind == IVP_SOFTBODY_TET_VOLUME
                                 ? (tets * 4u)
                                 : mesh->tri_count;
    const uint32_t bends = mesh->bend_count;
    const uint32_t edges = mesh->edge_count;
    const uint32_t rbends = mesh->rod_bend_count;
    const uint32_t evc = mesh->embedded_vertex_count;
    const uint32_t etc = mesh->embedded_tri_count;
    const uint32_t prim_cap = mesh->kind == IVP_SOFTBODY_COSSERAT_ROD ? edges : tri_cap;
    const uint32_t qbvh_nodes = ivp_dqbvh_calc_max_nodes(prim_cap);

    size_t off = IVP_SOFT_SLAB_ALIGN; /* room to align base to 32 bytes */
#define SLAB_RESERVE(count, elem_type) \
    do { \
        off = ivp_soft_align_up(off, IVP_SOFT_SLAB_ALIGN); \
        off += (size_t)(count) * sizeof(elem_type); \
    } while (0)

    SLAB_RESERVE(ncap, ivp_real_t); /* last_psi_x */
    SLAB_RESERVE(ncap, ivp_real_t); /* last_psi_y */
    SLAB_RESERVE(ncap, ivp_real_t); /* last_psi_z */
    SLAB_RESERVE(ncap, ivp_real_t); /* pos_x */
    SLAB_RESERVE(ncap, ivp_real_t); /* pos_y */
    SLAB_RESERVE(ncap, ivp_real_t); /* pos_z */
    SLAB_RESERVE(ncap, ivp_real_t); /* sub_prev_x */
    SLAB_RESERVE(ncap, ivp_real_t); /* sub_prev_y */
    SLAB_RESERVE(ncap, ivp_real_t); /* sub_prev_z */
    SLAB_RESERVE(ncap, ivp_real_t); /* interp_x */
    SLAB_RESERVE(ncap, ivp_real_t); /* interp_y */
    SLAB_RESERVE(ncap, ivp_real_t); /* interp_z */
    SLAB_RESERVE(ncap, float);      /* vel_x */
    SLAB_RESERVE(ncap, float);      /* vel_y */
    SLAB_RESERVE(ncap, float);      /* vel_z */
    SLAB_RESERVE(ncap, float);      /* inv_mass */
    SLAB_RESERVE(ncap, float);      /* rest_inv_mass */
    SLAB_RESERVE(ncap, uint8_t);    /* pinned_mask */
    SLAB_RESERVE(ncap, uint32_t);   /* orig_node_id */

    if (tets > 0u) {
        SLAB_RESERVE(tets * 4u, uint32_t); /* tet_nodes */
        SLAB_RESERVE(tets, uint8_t);       /* tet_alive */
        SLAB_RESERVE(tets, float);         /* tet_lambda_dev */
        SLAB_RESERVE(tets, float);         /* tet_lambda_vol */
        SLAB_RESERVE(tets, uint32_t);      /* dyn_tet_order */
        SLAB_RESERVE(tets + 1u, uint32_t); /* dyn_tet_offsets */
    }
    if (tri_cap > 0u) {
        SLAB_RESERVE(tri_cap * 3u, uint32_t); /* tri_nodes */
        SLAB_RESERVE(tri_cap, uint32_t);      /* tri_owner_tet */
        SLAB_RESERVE(tri_cap, uint8_t);       /* tri_alive */
        SLAB_RESERVE(tri_cap, uint8_t);       /* tri_features */
    }
    if (prim_cap > 0u) SLAB_RESERVE(ncap, uint8_t); /* node_has_tri */
    if (mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && mesh->tri_count > 0u) {
        SLAB_RESERVE(mesh->tri_count * 3u, float); /* tri_lambda_s */
        SLAB_RESERVE((size_t)tri_cap * IVP_SOFT_NEAR_PER_TRI, ivp_soft_tri_pair_t); /* near.pairs */
        SLAB_RESERVE((size_t)ncap * 3u, ivp_real_t); /* near.at */
    }
    if (bends > 0u) {
        SLAB_RESERVE(bends * 4u, uint32_t); /* bend_nodes */
        SLAB_RESERVE(bends, uint8_t);       /* bend_alive */
        SLAB_RESERVE(bends, float);         /* bend_lambda */
    }
    if (edges > 0u) {
        SLAB_RESERVE(edges * 4u, float);   /* rod_last_q */
        SLAB_RESERVE(edges * 4u, float);   /* rod_q */
        SLAB_RESERVE(edges * 4u, float);   /* rod_interp_q */
        SLAB_RESERVE(edges * 4u, float);   /* rod_sub_q */
        SLAB_RESERVE(edges * 3u, float);   /* rod_omega */
        SLAB_RESERVE(edges * 3u, float);   /* rod_lambda_ss */
        SLAB_RESERVE(edges, uint8_t);      /* rod_edge_alive */
        SLAB_RESERVE(edges, ivp_soft_rod_joint_t);     /* rod_joints */
        SLAB_RESERVE((size_t)edges * 36u, double);     /* rod_factor */
        SLAB_RESERVE((size_t)edges * 36u, double);     /* rod_coupling */
        SLAB_RESERVE((size_t)edges * 6u, double);      /* rod_rhs */
        SLAB_RESERVE(ncap, uint32_t);                  /* rod_node_chain */
        SLAB_RESERVE((size_t)edges * IVP_SOFT_NEAR_PER_SEGMENT, ivp_soft_tri_pair_t); /* near.pairs */
        SLAB_RESERVE((size_t)ncap * 3u, ivp_real_t); /* near.at */
    }
    if (rbends > 0u) {
        SLAB_RESERVE(rbends * 3u, float);  /* rod_lambda_bt */
    }
    if (evc > 0u) {
        SLAB_RESERVE(evc * 3u, float);     /* embedded_deformed */
    }
    if (etc > 0u) {
        SLAB_RESERVE(etc * 3u, uint32_t);  /* active_embedded_tris */
    }
    SLAB_RESERVE(qbvh_nodes, ivp_dqbvh_node_t);
    SLAB_RESERVE(prim_cap > 0u ? prim_cap : 1u, uint32_t);
    SLAB_RESERVE((size_t)prim_cap * IVP_SOFT_BOX_STRIDE, float); /* qbvh.prim_boxes */
    SLAB_RESERVE((size_t)ncap * IVP_SOFT_BOX_STRIDE, float);     /* qbvh.node_boxes */
#undef SLAB_RESERVE

    off = ivp_soft_align_up(off, IVP_SOFT_SLAB_ALIGN);
    unsigned char *raw = (unsigned char *)ivp_alloc(sys->allocator, off);
    if (!raw) return false;
    memset(raw, 0, off);

    sb->slab_raw = raw;
    sb->slab_bytes = off;

    uintptr_t base_aligned = ivp_soft_align_up((uintptr_t)raw, IVP_SOFT_SLAB_ALIGN);
    size_t cur = (size_t)(base_aligned - (uintptr_t)raw);

#define SLAB_TAKE(ptr_field, count, elem_type) \
    do { \
        cur = ivp_soft_align_up(cur, IVP_SOFT_SLAB_ALIGN); \
        (ptr_field) = (elem_type *)(void *)(raw + cur); \
        cur += (size_t)(count) * sizeof(elem_type); \
    } while (0)

    sb->nodes.count = mesh->node_count;
    sb->nodes.capacity = ncap;
    SLAB_TAKE(sb->nodes.last_psi_x, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.last_psi_y, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.last_psi_z, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.pos_x, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.pos_y, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.pos_z, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.sub_prev_x, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.sub_prev_y, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.sub_prev_z, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.interp_x, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.interp_y, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.interp_z, ncap, ivp_real_t);
    SLAB_TAKE(sb->nodes.vel_x, ncap, float);
    SLAB_TAKE(sb->nodes.vel_y, ncap, float);
    SLAB_TAKE(sb->nodes.vel_z, ncap, float);
    SLAB_TAKE(sb->nodes.inv_mass, ncap, float);
    SLAB_TAKE(sb->nodes.rest_inv_mass, ncap, float);
    SLAB_TAKE(sb->nodes.pinned_mask, ncap, uint8_t);
    SLAB_TAKE(sb->nodes.orig_node_id, ncap, uint32_t);

    if (tets > 0u) {
        SLAB_TAKE(sb->tet_nodes, tets * 4u, uint32_t);
        SLAB_TAKE(sb->tet_alive, tets, uint8_t);
        SLAB_TAKE(sb->tet_lambda_dev, tets, float);
        SLAB_TAKE(sb->tet_lambda_vol, tets, float);
        SLAB_TAKE(sb->dyn_tet_order, tets, uint32_t);
        SLAB_TAKE(sb->dyn_tet_offsets, tets + 1u, uint32_t);
    }
    sb->tri_cap = tri_cap;
    if (tri_cap > 0u) {
        SLAB_TAKE(sb->tri_nodes, tri_cap * 3u, uint32_t);
        SLAB_TAKE(sb->tri_owner_tet, tri_cap, uint32_t);
        SLAB_TAKE(sb->tri_alive, tri_cap, uint8_t);
        SLAB_TAKE(sb->tri_features, tri_cap, uint8_t);
    }
    if (prim_cap > 0u) SLAB_TAKE(sb->node_has_tri, ncap, uint8_t);
    if (mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && mesh->tri_count > 0u) {
        SLAB_TAKE(sb->tri_lambda_s, mesh->tri_count * 3u, float);
        SLAB_TAKE(sb->near.pairs, (size_t)tri_cap * IVP_SOFT_NEAR_PER_TRI, ivp_soft_tri_pair_t);
        SLAB_TAKE(sb->near.at, (size_t)ncap * 3u, ivp_real_t);
        sb->near.cap = tri_cap * IVP_SOFT_NEAR_PER_TRI;
    }
    if (bends > 0u) {
        SLAB_TAKE(sb->bend_nodes, bends * 4u, uint32_t);
        SLAB_TAKE(sb->bend_alive, bends, uint8_t);
        SLAB_TAKE(sb->bend_lambda, bends, float);
    }
    if (edges > 0u) {
        SLAB_TAKE(sb->rod_last_q, edges * 4u, float);
        SLAB_TAKE(sb->rod_q, edges * 4u, float);
        SLAB_TAKE(sb->rod_interp_q, edges * 4u, float);
        SLAB_TAKE(sb->rod_sub_q, edges * 4u, float);
        SLAB_TAKE(sb->rod_omega, edges * 3u, float);
        SLAB_TAKE(sb->rod_lambda_ss, edges * 3u, float);
        SLAB_TAKE(sb->rod_edge_alive, edges, uint8_t);
        SLAB_TAKE(sb->rod_joints, edges, ivp_soft_rod_joint_t);
        SLAB_TAKE(sb->rod_factor, (size_t)edges * 36u, double);
        SLAB_TAKE(sb->rod_coupling, (size_t)edges * 36u, double);
        SLAB_TAKE(sb->rod_rhs, (size_t)edges * 6u, double);
        SLAB_TAKE(sb->rod_node_chain, ncap, uint32_t);
        SLAB_TAKE(sb->near.pairs, (size_t)edges * IVP_SOFT_NEAR_PER_SEGMENT, ivp_soft_tri_pair_t);
        SLAB_TAKE(sb->near.at, (size_t)ncap * 3u, ivp_real_t);
        sb->near.cap = edges * IVP_SOFT_NEAR_PER_SEGMENT;
    }
    if (rbends > 0u) {
        SLAB_TAKE(sb->rod_lambda_bt, rbends * 3u, float);
    }
    if (evc > 0u) {
        SLAB_TAKE(sb->embedded_deformed, evc * 3u, float);
    }
    if (etc > 0u) {
        SLAB_TAKE(sb->active_embedded_tris, etc * 3u, uint32_t);
    }
    SLAB_TAKE(sb->qbvh.nodes, qbvh_nodes, ivp_dqbvh_node_t);
    SLAB_TAKE(sb->qbvh.prim_indices, prim_cap > 0u ? prim_cap : 1u, uint32_t);
    SLAB_TAKE(sb->qbvh.prim_boxes, (size_t)prim_cap * IVP_SOFT_BOX_STRIDE, float);
    SLAB_TAKE(sb->qbvh.node_boxes, (size_t)ncap * IVP_SOFT_BOX_STRIDE, float);
    sb->qbvh.node_cap = qbvh_nodes;
    sb->qbvh.prim_cap = prim_cap > 0u ? prim_cap : 1u;
    sb->qbvh.root_index = -1;
#undef SLAB_TAKE

    IVP_ASSERT(cur <= off);
    return true;
}

static void soft_compute_aabb(ivp_softbody_inst_t *sb, double pad)
{
    double mn[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
    double mx[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double x = (double)sb->nodes.pos_x[i];
        const double y = (double)sb->nodes.pos_y[i];
        const double z = (double)sb->nodes.pos_z[i];
        if (x < mn[0]) mn[0] = x;
        if (y < mn[1]) mn[1] = y;
        if (z < mn[2]) mn[2] = z;
        if (x > mx[0]) mx[0] = x;
        if (y > mx[1]) mx[1] = y;
        if (z > mx[2]) mx[2] = z;
    }
    if (sb->nodes.count == 0u) {
        mn[0] = mn[1] = mn[2] = 0.0;
        mx[0] = mx[1] = mx[2] = 0.0;
    }
    sb->aabb_min = ivp_vec3r((ivp_real_t)mn[0], (ivp_real_t)mn[1], (ivp_real_t)mn[2]);
    sb->aabb_max = ivp_vec3r((ivp_real_t)mx[0], (ivp_real_t)mx[1], (ivp_real_t)mx[2]);
    sb->fat_aabb_min = ivp_vec3r((ivp_real_t)(mn[0] - pad), (ivp_real_t)(mn[1] - pad), (ivp_real_t)(mn[2] - pad));
    sb->fat_aabb_max = ivp_vec3r((ivp_real_t)(mx[0] + pad), (ivp_real_t)(mx[1] + pad), (ivp_real_t)(mx[2] + pad));
}

static void soft_compute_raycast_aabb(ivp_softbody_inst_t *sb)
{
    double mn[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
    double mx[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double x0 = (double)sb->nodes.last_psi_x[i];
        const double y0 = (double)sb->nodes.last_psi_y[i];
        const double z0 = (double)sb->nodes.last_psi_z[i];
        const double x1 = (double)sb->nodes.pos_x[i];
        const double y1 = (double)sb->nodes.pos_y[i];
        const double z1 = (double)sb->nodes.pos_z[i];
        if (x0 < mn[0]) mn[0] = x0;
        if (x1 < mn[0]) mn[0] = x1;
        if (y0 < mn[1]) mn[1] = y0;
        if (y1 < mn[1]) mn[1] = y1;
        if (z0 < mn[2]) mn[2] = z0;
        if (z1 < mn[2]) mn[2] = z1;
        if (x0 > mx[0]) mx[0] = x0;
        if (x1 > mx[0]) mx[0] = x1;
        if (y0 > mx[1]) mx[1] = y0;
        if (y1 > mx[1]) mx[1] = y1;
        if (z0 > mx[2]) mx[2] = z0;
        if (z1 > mx[2]) mx[2] = z1;
    }
    if (sb->nodes.count == 0u) {
        mn[0] = mn[1] = mn[2] = 0.0;
        mx[0] = mx[1] = mx[2] = 0.0;
    }
    const double pad = (double)sb->material.thickness + 0.02;
    sb->raycast_aabb_min = ivp_vec3r((ivp_real_t)(mn[0] - pad), (ivp_real_t)(mn[1] - pad), (ivp_real_t)(mn[2] - pad));
    sb->raycast_aabb_max = ivp_vec3r((ivp_real_t)(mx[0] + pad), (ivp_real_t)(mx[1] + pad), (ivp_real_t)(mx[2] + pad));
}

/* ── Public create / destroy / queries ──────────────────────────────────── */

ivp_result_t ivp_softbody_create(ivp_environment_t *env,
                                 const ivp_softbody_desc_t *desc,
                                 ivp_softbody_handle_t *out_handle)
{
    if (out_handle) *out_handle = ivp_softbody_handle_invalid();
    if (!env || !desc || !desc->mesh || !out_handle) return IVP_ERR_INVALID_ARG;

    ivp_soft_system_t *sys = soft_system_ensure(env);
    if (!sys) return IVP_ERR_OUT_OF_MEMORY;

    /* Find or grow body slot */
    uint32_t slot = UINT32_MAX;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        if (!sys->bodies[i].alive) {
            slot = i;
            break;
        }
    }
    if (slot == UINT32_MAX) {
        uint32_t new_cap = sys->body_cap ? sys->body_cap * 2u : 8u;
        ivp_softbody_inst_t *arr = (ivp_softbody_inst_t *)ivp_realloc(
            sys->allocator, sys->bodies,
            (size_t)sys->body_cap * sizeof(ivp_softbody_inst_t),
            (size_t)new_cap * sizeof(ivp_softbody_inst_t));
        if (!arr) return IVP_ERR_OUT_OF_MEMORY;
        memset(arr + sys->body_cap, 0,
               (size_t)(new_cap - sys->body_cap) * sizeof(ivp_softbody_inst_t));
        slot = sys->body_cap;
        sys->bodies = arr;
        sys->body_cap = new_cap;
    }

    ivp_softbody_inst_t *sb = &sys->bodies[slot];
    const uint32_t next_gen = sb->generation + 1u;
    memset(sb, 0, sizeof(*sb));
    sb->slot = slot;
    sb->generation = next_gen == 0u ? 1u : next_gen;
    sb->create_seq = ++sys->next_body_seq;
    sb->mesh = sys->external_mesh_pinning ? desc->mesh : ivp_soft_mesh_retain(desc->mesh);
    sb->material = desc->material;
    if (!(sb->material.density > IVP_REAL(0.0))) sb->material.density = IVP_REAL(1000.0);
    if (!(sb->material.youngs_modulus > IVP_REAL(0.0))) sb->material.youngs_modulus = IVP_REAL(2.0e5);
    if (sb->material.poissons_ratio < IVP_REAL(0.05)) sb->material.poissons_ratio = IVP_REAL(0.05);
    if (sb->material.poissons_ratio > IVP_REAL(0.50)) sb->material.poissons_ratio = IVP_REAL(0.50);
    if (!(sb->material.thickness > IVP_REAL(0.0))) sb->material.thickness = IVP_REAL(0.02);
    if (!(sb->material.cloth_warp_scale > IVP_REAL(0.0))) sb->material.cloth_warp_scale = IVP_REAL(1.0);
    if (!(sb->material.cloth_weft_scale > IVP_REAL(0.0))) sb->material.cloth_weft_scale = IVP_REAL(1.0);
    if (!(sb->material.cloth_shear_scale > IVP_REAL(0.0))) sb->material.cloth_shear_scale = IVP_REAL(1.0);

    sb->name = desc->name;
    sb->client_data = desc->client_data;
    sb->collision_group = desc->collision_group;
    sb->layer_mask = desc->layer_mask ? desc->layer_mask : 0xFFFFFFFFu;
    sb->substeps_per_psi = desc->substeps_per_psi;
    if (sb->substeps_per_psi < 1) sb->substeps_per_psi = IVP_SOFT_DEFAULT_SUBSTEPS;
    if (sb->substeps_per_psi > IVP_SOFT_MAX_SUBSTEPS) sb->substeps_per_psi = IVP_SOFT_MAX_SUBSTEPS;
    sb->self_collision = desc->self_collision;
    sb->two_way_rigid = desc->two_way_rigid;

    if (!soft_alloc_numeric_slab(sys, sb)) {
        softbody_release_resources(sys, sb);
        return IVP_ERR_OUT_OF_MEMORY;
    }

    const ivp_soft_mesh_t *mesh = sb->mesh;
    const ivp_transform_r_t *xf = &desc->world_from_mesh;

    /* Mass scale per continuum type */
    double mass_scale = (double)sb->material.density;
    if (mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        double thick = (double)sb->material.thickness * 2.0;
        if (thick < 0.002) thick = 0.002;
        mass_scale *= thick;
    } else if (mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        double r = (double)sb->material.thickness;
        if (r < 0.002) r = 0.002;
        mass_scale *= 3.14159265358979323846 * r * r;
    }

    for (uint32_t i = 0u; i < mesh->node_count; ++i) {
        const ivp_vec3r_t local = ivp_vec3r(mesh->rest_pos_x[i], mesh->rest_pos_y[i], mesh->rest_pos_z[i]);
        ivp_vec3r_t ws;
        ivp_transform_point(&ws, xf, &local);
        const ivp_real_t wx = ivp_soft_canon_real(ws.k[0]);
        const ivp_real_t wy = ivp_soft_canon_real(ws.k[1]);
        const ivp_real_t wz = ivp_soft_canon_real(ws.k[2]);
        sb->nodes.last_psi_x[i] = wx;
        sb->nodes.last_psi_y[i] = wy;
        sb->nodes.last_psi_z[i] = wz;
        sb->nodes.pos_x[i] = wx;
        sb->nodes.pos_y[i] = wy;
        sb->nodes.pos_z[i] = wz;
        sb->nodes.sub_prev_x[i] = wx;
        sb->nodes.sub_prev_y[i] = wy;
        sb->nodes.sub_prev_z[i] = wz;
        sb->nodes.interp_x[i] = wx;
        sb->nodes.interp_y[i] = wy;
        sb->nodes.interp_z[i] = wz;
        sb->nodes.orig_node_id[i] = i;

        const double m = (double)mesh->unit_mass[i] * mass_scale;
        const float rest_w = m > 1.0e-7 ? (float)(1.0 / m) : 1.0f;
        sb->nodes.rest_inv_mass[i] = rest_w;
        sb->nodes.pinned_mask[i] = mesh->rest_pinned[i];
        sb->nodes.inv_mass[i] = mesh->rest_pinned[i] ? 0.0f : rest_w;
    }

    if (mesh->tet_count > 0u) {
        memcpy(sb->tet_nodes, mesh->tet_indices, (size_t)mesh->tet_count * 4u * sizeof(uint32_t));
        memset(sb->tet_alive, 1, (size_t)mesh->tet_count);
    }
    sb->active_tri_count = mesh->tri_count;
    if (mesh->tri_count > 0u) {
        memcpy(sb->tri_nodes, mesh->tri_indices, (size_t)mesh->tri_count * 3u * sizeof(uint32_t));
        if (mesh->tri_owner_tet) {
            memcpy(sb->tri_owner_tet, mesh->tri_owner_tet, (size_t)mesh->tri_count * sizeof(uint32_t));
        }
        memset(sb->tri_alive, 1, (size_t)mesh->tri_count);
    }
    if (mesh->bend_count > 0u) {
        for (uint32_t b = 0u; b < mesh->bend_count; ++b) {
            sb->bend_nodes[(size_t)b * 4u + 0u] = mesh->bends[b].v0;
            sb->bend_nodes[(size_t)b * 4u + 1u] = mesh->bends[b].v1;
            sb->bend_nodes[(size_t)b * 4u + 2u] = mesh->bends[b].v2;
            sb->bend_nodes[(size_t)b * 4u + 3u] = mesh->bends[b].v3;
        }
        memset(sb->bend_alive, 1, (size_t)mesh->bend_count);
    }
    if (mesh->edge_count > 0u) {
        ivp_quatr_t q_xf;
        ivp_quat_from_mat3(&q_xf, &xf->rot);
        const float qxf[4] = { (float)q_xf.x, (float)q_xf.y, (float)q_xf.z, (float)q_xf.w };
        for (uint32_t e = 0u; e < mesh->edge_count; ++e) {
            const float *rq = mesh->edge_rest_q + (size_t)e * 4u;
            float *dst = sb->rod_q + (size_t)e * 4u;
            dst[0] = qxf[3] * rq[0] + qxf[0] * rq[3] + qxf[1] * rq[2] - qxf[2] * rq[1];
            dst[1] = qxf[3] * rq[1] - qxf[0] * rq[2] + qxf[1] * rq[3] + qxf[2] * rq[0];
            dst[2] = qxf[3] * rq[2] + qxf[0] * rq[1] - qxf[1] * rq[0] + qxf[2] * rq[3];
            dst[3] = qxf[3] * rq[3] - qxf[0] * rq[0] - qxf[1] * rq[1] - qxf[2] * rq[2];
            const float len = sqrtf(dst[0] * dst[0] + dst[1] * dst[1] + dst[2] * dst[2] + dst[3] * dst[3]);
            if (len > 1.0e-9f) {
                dst[0] /= len; dst[1] /= len; dst[2] /= len; dst[3] /= len;
            }
            memcpy(sb->rod_last_q + (size_t)e * 4u, dst, 4u * sizeof(float));
            memcpy(sb->rod_interp_q + (size_t)e * 4u, dst, 4u * sizeof(float));
            memcpy(sb->rod_sub_q + (size_t)e * 4u, dst, 4u * sizeof(float));
        }
        memset(sb->rod_edge_alive, 1, (size_t)mesh->edge_count);
    }

    sb->alive = true;
    sb->qbvh_topology_dirty = true;
    soft_compute_aabb(sb, (double)sb->material.thickness + 0.05);
    soft_compute_raycast_aabb(sb);
    ivp_dqbvh_build(sb);
    ivp_soft_update_embedded_mesh(sb, false);

    /* Publish only fully constructed bodies. Bounded queries must visit
     * them in creation order before deciding which contacts fit. */
    sb->next_live = UINT32_MAX;
    sb->prev_live = sys->last_live;
    if (sb->prev_live != UINT32_MAX) sys->bodies[sb->prev_live].next_live = slot;
    else sys->first_live = slot;
    sys->last_live = slot;
    sys->body_count++;
    out_handle->slot = sb->slot;
    out_handle->generation = sb->generation;
    return IVP_OK;
}

static bool soft_fat_aabbs_overlap(const ivp_softbody_inst_t *a,
                                   const ivp_softbody_inst_t *b)
{
    if (a->collision_group != 0 && a->collision_group == b->collision_group) return false;
    if ((a->layer_mask & b->layer_mask) == 0u) return false;
    return (double)a->fat_aabb_min.k[0] <= (double)b->fat_aabb_max.k[0] &&
           (double)a->fat_aabb_max.k[0] >= (double)b->fat_aabb_min.k[0] &&
           (double)a->fat_aabb_min.k[1] <= (double)b->fat_aabb_max.k[1] &&
           (double)a->fat_aabb_max.k[1] >= (double)b->fat_aabb_min.k[1] &&
           (double)a->fat_aabb_min.k[2] <= (double)b->fat_aabb_max.k[2] &&
           (double)a->fat_aabb_max.k[2] >= (double)b->fat_aabb_min.k[2];
}

ivp_result_t ivp_softbody_destroy(ivp_environment_t *env, ivp_softbody_handle_t handle)
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb) return IVP_ERR_INVALID_ARG;
    ivp_soft_system_t *sys = env->pl->soft_system;

    /* Detach any anchors owned by this softbody */
    for (uint32_t i = 0u; i < sys->anchor_cap; ++i) {
        if (sys->anchors[i].alive &&
            sys->anchors[i].soft_slot == sb->slot &&
            sys->anchors[i].soft_gen == sb->generation) {
            sys->anchors[i].alive = false;
            if (sys->anchor_count > 0u) sys->anchor_count--;
        }
    }
    /* Detach from any bus controller holding this slot */
    for (uint32_t i = 0u; i < sys->bus_ctrl_count; ++i) {
        ivp_mp_bus_ctrl_t *bc = sys->bus_ctrls[i];
        if (!bc || !bc->in_use) continue;
        for (uint32_t k = 0u; k < bc->soft_count; ++k) {
            if (bc->soft_slots[k] == sb->slot) {
                ivp_mp_bus_ctrl_detach(bc, true);
                break;
            }
        }
    }

    /* Others may rest on it. */
    for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->bodies[i].next_live) {
        ivp_softbody_inst_t *const other = &sys->bodies[i];
        if (other == sb || !other->is_sleeping || !soft_fat_aabbs_overlap(sb, other)) continue;
        other->is_sleeping = false;
        other->calm_time = 0.0f;
    }

#if IVP_ENABLE_CHARACTER
    ivp_char_system_on_softbody_deleted(env, handle);
#endif
    if (sb->prev_live != UINT32_MAX) sys->bodies[sb->prev_live].next_live = sb->next_live;
    else sys->first_live = sb->next_live;
    if (sb->next_live != UINT32_MAX) sys->bodies[sb->next_live].prev_live = sb->prev_live;
    else sys->last_live = sb->prev_live;
    softbody_release_resources(sys, sb);
    if (sys->body_count > 0u) sys->body_count--;
    return IVP_OK;
}

bool ivp_softbody_is_alive(const ivp_environment_t *env, ivp_softbody_handle_t handle)
{
    return soft_lookup(env, handle) != NULL;
}

/* ── Anchors, wind, explosion, impulses ─────────────────────────────────── */

ivp_result_t ivp_softbody_attach_node_to_object(
    ivp_environment_t        *env,
    ivp_softbody_handle_t     soft_handle,
    uint32_t                  node_index,
    ivp_object_t             *rigid_object,
    const ivp_vec3r_t        *anchor_point_ws,
    ivp_real_t                compliance,
    ivp_real_t                break_force,
    ivp_soft_anchor_handle_t *out_anchor)
{
    if (out_anchor) *out_anchor = ivp_soft_anchor_handle_invalid();
    ivp_softbody_inst_t *sb = soft_lookup(env, soft_handle);
    if (!sb || node_index >= sb->nodes.count) return IVP_ERR_INVALID_ARG;
    if (rigid_object && rigid_object->owner != env) return IVP_ERR_INVALID_ARG;

    ivp_soft_system_t *sys = env->pl->soft_system;
    uint32_t slot = UINT32_MAX;
    for (uint32_t i = 0u; i < sys->anchor_cap; ++i) {
        if (!sys->anchors[i].alive) {
            slot = i;
            break;
        }
    }
    if (slot == UINT32_MAX) {
        uint32_t new_cap = sys->anchor_cap ? sys->anchor_cap * 2u : 16u;
        ivp_soft_anchor_t *arr = (ivp_soft_anchor_t *)ivp_realloc(
            sys->allocator, sys->anchors,
            (size_t)sys->anchor_cap * sizeof(ivp_soft_anchor_t),
            (size_t)new_cap * sizeof(ivp_soft_anchor_t));
        if (!arr) return IVP_ERR_OUT_OF_MEMORY;
        memset(arr + sys->anchor_cap, 0,
               (size_t)(new_cap - sys->anchor_cap) * sizeof(ivp_soft_anchor_t));
        slot = sys->anchor_cap;
        sys->anchors = arr;
        sys->anchor_cap = new_cap;
    }

    ivp_vec3r_t pt_ws;
    if (anchor_point_ws) {
        pt_ws = *anchor_point_ws;
    } else {
        pt_ws = ivp_vec3r(sb->nodes.pos_x[node_index],
                          sb->nodes.pos_y[node_index],
                          sb->nodes.pos_z[node_index]);
    }

    ivp_soft_anchor_t *anc = &sys->anchors[slot];
    const uint32_t next_gen = anc->generation + 1u;
    memset(anc, 0, sizeof(*anc));
    anc->alive = true;
    anc->broken_pending = false;
    anc->slot = slot;
    anc->generation = next_gen == 0u ? 1u : next_gen;
    anc->create_seq = ++sys->next_anchor_seq;
    anc->soft_slot = sb->slot;
    anc->soft_gen = sb->generation;
    anc->node_index = node_index;
    anc->rigid_obj = rigid_object;
    if (rigid_object) {
        ivp_soft_world_point_to_object_space(rigid_object, &pt_ws, &anc->anchor_pos_os);
    } else {
        anc->anchor_pos_os = pt_ws;
    }
    anc->compliance = compliance > IVP_REAL(0.0) ? compliance : IVP_REAL(0.0);
    anc->break_force = break_force > IVP_REAL(0.0) ? break_force : IVP_REAL(0.0);
    anc->lambda = 0.0f;

    /* For rigid static world anchor with zero compliance and unbreakable, pin node */
    if (!rigid_object && anc->compliance == IVP_REAL(0.0) && anc->break_force == IVP_REAL(0.0)) {
        sb->nodes.pos_x[node_index] = pt_ws.k[0];
        sb->nodes.pos_y[node_index] = pt_ws.k[1];
        sb->nodes.pos_z[node_index] = pt_ws.k[2];
        sb->nodes.last_psi_x[node_index] = pt_ws.k[0];
        sb->nodes.last_psi_y[node_index] = pt_ws.k[1];
        sb->nodes.last_psi_z[node_index] = pt_ws.k[2];
        sb->nodes.inv_mass[node_index] = 0.0f;
    }
    sb->is_sleeping = false;
    sb->calm_time = 0.0f;

    sys->anchor_count++;
    if (out_anchor) {
        out_anchor->slot = anc->slot;
        out_anchor->generation = anc->generation;
    }
    return IVP_OK;
}

ivp_result_t ivp_softbody_detach_anchor(ivp_environment_t *env,
                                        ivp_soft_anchor_handle_t anchor)
{
    if (!env || !env->pl || !env->pl->soft_system || !ivp_soft_anchor_handle_is_valid(anchor)) {
        return IVP_ERR_INVALID_ARG;
    }
    ivp_soft_system_t *sys = env->pl->soft_system;
    if (anchor.slot >= sys->anchor_cap) return IVP_ERR_INVALID_ARG;
    ivp_soft_anchor_t *anc = &sys->anchors[anchor.slot];
    if (!anc->alive || anc->generation != anchor.generation) return IVP_ERR_INVALID_ARG;

    const uint32_t s_slot = anc->soft_slot;
    const uint32_t s_gen = anc->soft_gen;
    const uint32_t ni = anc->node_index;
    anc->alive = false;
    if (sys->anchor_count > 0u) sys->anchor_count--;

    if (s_slot < sys->body_cap && sys->bodies[s_slot].alive &&
        sys->bodies[s_slot].generation == s_gen) {
        ivp_softbody_inst_t *sb = &sys->bodies[s_slot];
        if (ni < sb->nodes.count && !sb->nodes.pinned_mask[ni]) {
            sb->nodes.inv_mass[ni] = sb->nodes.rest_inv_mass[ni];
        }
        sb->is_sleeping = false;
        sb->calm_time = 0.0f;
    }
    return IVP_OK;
}

bool ivp_softbody_anchor_is_alive(const ivp_environment_t *env,
                                  ivp_soft_anchor_handle_t anchor)
{
    if (!env || !env->pl || !env->pl->soft_system || !ivp_soft_anchor_handle_is_valid(anchor)) {
        return false;
    }
    const ivp_soft_system_t *sys = env->pl->soft_system;
    if (anchor.slot >= sys->anchor_cap) return false;
    const ivp_soft_anchor_t *anc = &sys->anchors[anchor.slot];
    return anc->alive && anc->generation == anchor.generation;
}

/* Bodies that may rest on `obj`, which is about to be deleted */
static void soft_wake_sleepers_near(ivp_soft_system_t *sys, const ivp_object_t *obj)
{
    const ivp_core_t *core = obj->physical_core;
    if (!core) return;
    const double radius = (double)core->upper_limit_radius + (double)obj->extra_radius;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        ivp_softbody_inst_t *sb = &sys->bodies[i];
        if (!sb->alive || !sb->is_sleeping) continue;
        const double reach = radius + (double)sb->material.thickness + 0.1;
        bool near = true;
        for (int k = 0; k < 3 && near; ++k) {
            const double c = (double)core->m_world_f_core_last_psi.pos.k[k];
            if (c < (double)sb->aabb_min.k[k] - reach || c > (double)sb->aabb_max.k[k] + reach) near = false;
        }
        if (!near) continue;
        sb->is_sleeping = false;
        sb->calm_time = 0.0f;
    }
}

void ivp_soft_system_on_object_deleted(ivp_environment_t *env, ivp_object_t *obj)
{
    if (!env || !env->pl || !env->pl->soft_system || !obj) return;
    ivp_soft_system_t *sys = env->pl->soft_system;

    /* Immediately detach every softbody anchor attached to the deleted rigid object!
     * (e.g., when a flagpole breaks or is destroyed, the attached flag releases!) */
    for (uint32_t i = 0u; i < sys->anchor_cap; ++i) {
        ivp_soft_anchor_t *anc = &sys->anchors[i];
        if (!anc->alive || anc->rigid_obj != obj) continue;
        const uint32_t s_slot = anc->soft_slot;
        const uint32_t s_gen = anc->soft_gen;
        const uint32_t ni = anc->node_index;
        const uint32_t anc_slot = anc->slot;
        const uint32_t anc_gen = anc->generation;
        anc->alive = false;
        anc->broken_pending = false;
        anc->rigid_obj = NULL;
        if (sys->anchor_count > 0u) sys->anchor_count--;

        if (s_slot < sys->body_cap && sys->bodies[s_slot].alive &&
            sys->bodies[s_slot].generation == s_gen) {
            ivp_softbody_inst_t *sb = &sys->bodies[s_slot];
            if (ni < sb->nodes.count && !sb->nodes.pinned_mask[ni]) {
                sb->nodes.inv_mass[ni] = sb->nodes.rest_inv_mass[ni];
            }
            sb->is_sleeping = false;
            sb->calm_time = 0.0f;
            sb->broken_anchor_count++;

            if (sys->event_sink) {
                ivp_soft_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.kind = IVP_SOFT_EV_ANCHOR_BROKEN;
                ev.soft_handle.slot = sb->slot;
                ev.soft_handle.generation = sb->generation;
                ev.anchor_handle.slot = anc_slot;
                ev.anchor_handle.generation = anc_gen;
                ev.rigid_obj = obj;
                ev.element_index = ni;
                if (ni < sb->nodes.count) {
                    ev.point_ws = ivp_vec3r(sb->nodes.pos_x[ni], sb->nodes.pos_y[ni], sb->nodes.pos_z[ni]);
                }
                sys->event_sink(env, &ev);
            }
        }
    }

    soft_wake_sleepers_near(sys, obj);

    /* Scrub deleted object from cached overlap lists */
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        ivp_softbody_inst_t *sb = &sys->bodies[i];
        if (!sb->alive || !sb->overlap_objs) continue;
        for (uint32_t k = 0u; k < sb->overlap_count; ) {
            if (sb->overlap_objs[k] == obj) {
                sb->overlap_objs[k] = sb->overlap_objs[--sb->overlap_count];
            } else {
                k++;
            }
        }
    }

    /* Detach bus controllers referencing the deleted core */
    if (obj->physical_core) {
        for (uint32_t i = 0u; i < sys->bus_ctrl_count; ++i) {
            ivp_mp_bus_ctrl_t *bc = sys->bus_ctrls[i];
            if (!bc || !bc->attached) continue;
            if (ivp_pvec_index_of(&bc->controlled_cores, obj->physical_core) >= 0) {
                ivp_mp_bus_ctrl_detach(bc, true);
            }
        }
    }
}

ivp_result_t ivp_softbody_set_wind(ivp_environment_t *env,
                                   ivp_softbody_handle_t handle,
                                   const ivp_vec3r_t *wind_velocity_ws,
                                   ivp_real_t drag_coeff,
                                   ivp_real_t lift_coeff)
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !wind_velocity_ws) return IVP_ERR_INVALID_ARG;
    sb->wind_vel_ws = *wind_velocity_ws;
    sb->wind_drag = drag_coeff > IVP_REAL(0.0) ? drag_coeff : IVP_REAL(0.0);
    sb->wind_lift = lift_coeff > IVP_REAL(0.0) ? lift_coeff : IVP_REAL(0.0);
    if (sb->wind_drag > IVP_REAL(0.0) || sb->wind_lift > IVP_REAL(0.0)) {
        sb->is_sleeping = false;
        sb->calm_time = 0.0f;
    }
    return IVP_OK;
}

void ivp_softbody_apply_explosion(ivp_environment_t *env,
                                  const ivp_vec3r_t *center_ws,
                                  ivp_real_t radius,
                                  ivp_real_t peak_pressure_pa)
{
    if (!env || !env->pl || !env->pl->soft_system || !center_ws ||
        !(radius > IVP_REAL(0.0))) {
        return;
    }
    ivp_soft_system_t *sys = env->pl->soft_system;
    const double cx = (double)center_ws->k[0];
    const double cy = (double)center_ws->k[1];
    const double cz = (double)center_ws->k[2];
    const double r = (double)radius;
    const double dt = ivp_env_get_delta_psi_time(env);

    for (uint32_t bi = 0u; bi < sys->body_cap; ++bi) {
        ivp_softbody_inst_t *sb = &sys->bodies[bi];
        if (!sb->alive) continue;
        bool woke = false;
        const double max_dv = 45.0;

        if (sb->mesh->kind != IVP_SOFTBODY_COSSERAT_ROD && sb->active_tri_count > 0u) {
            const bool is_cloth = (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL);
            for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
                if (is_cloth && !sb->tri_alive[t]) continue;
                const uint32_t v0 = sb->tri_nodes[(size_t)t * 3u + 0u];
                const uint32_t v1 = sb->tri_nodes[(size_t)t * 3u + 1u];
                const uint32_t v2 = sb->tri_nodes[(size_t)t * 3u + 2u];
                if (v0 == v1 || v1 == v2 || v2 == v0) continue;

                const double x0 = (double)sb->nodes.pos_x[v0];
                const double y0 = (double)sb->nodes.pos_y[v0];
                const double z0 = (double)sb->nodes.pos_z[v0];
                const double e1x = (double)sb->nodes.pos_x[v1] - x0;
                const double e1y = (double)sb->nodes.pos_y[v1] - y0;
                const double e1z = (double)sb->nodes.pos_z[v1] - z0;
                const double e2x = (double)sb->nodes.pos_x[v2] - x0;
                const double e2y = (double)sb->nodes.pos_y[v2] - y0;
                const double e2z = (double)sb->nodes.pos_z[v2] - z0;

                const double nx = e1y * e2z - e1z * e2y;
                const double ny = e1z * e2x - e1x * e2z;
                const double nz = e1x * e2y - e1y * e2x;
                const double area2 = sqrt(nx * nx + ny * ny + nz * nz);
                if (area2 < 1.0e-10) continue;
                const double area = 0.5 * area2;

                const double mx = (x0 + (double)sb->nodes.pos_x[v1] + (double)sb->nodes.pos_x[v2]) * (1.0 / 3.0);
                const double my = (y0 + (double)sb->nodes.pos_y[v1] + (double)sb->nodes.pos_y[v2]) * (1.0 / 3.0);
                const double mz = (z0 + (double)sb->nodes.pos_z[v1] + (double)sb->nodes.pos_z[v2]) * (1.0 / 3.0);
                const double dx = mx - cx;
                const double dy = my - cy;
                const double dz = mz - cz;
                const double dist = sqrt(dx * dx + dy * dy + dz * dz);
                if (dist >= r) continue;

                double dir_x, dir_y, dir_z;
                if (dist > 1.0e-6) {
                    const double inv_d = 1.0 / dist;
                    dir_x = dx * inv_d; dir_y = dy * inv_d; dir_z = dz * inv_d;
                } else {
                    const double inv_a2 = 1.0 / area2;
                    dir_x = nx * inv_a2; dir_y = ny * inv_a2; dir_z = nz * inv_a2;
                }
                const double falloff = 1.0 - dist / r;
                const double cos_inc = fabs((nx * dir_x + ny * dir_y + nz * dir_z) / area2);
                const double eff_area = is_cloth ? area : (area * (0.30 + 0.70 * cos_inc));
                const double j_vert = (double)peak_pressure_pa * eff_area * dt * falloff * falloff * (1.0 / 3.0);

                const uint32_t vs[3] = { v0, v1, v2 };
                for (int k = 0; k < 3; ++k) {
                    const uint32_t vk = vs[k];
                    const float w = sb->nodes.inv_mass[vk];
                    if (w <= 0.0f) continue;
                    double dv = j_vert * (double)w;
                    if (dv > max_dv) dv = max_dv;
                    sb->nodes.vel_x[vk] = ivp_soft_canon_f32(sb->nodes.vel_x[vk] + (float)(dv * dir_x));
                    sb->nodes.vel_y[vk] = ivp_soft_canon_f32(sb->nodes.vel_y[vk] + (float)(dv * dir_y));
                    sb->nodes.vel_z[vk] = ivp_soft_canon_f32(sb->nodes.vel_z[vk] + (float)(dv * dir_z));
                    woke = true;
                }
            }
        } else {
            const double area_est = (double)sb->material.thickness * (double)sb->material.thickness * 4.0;
            for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
                if (sb->nodes.inv_mass[i] <= 0.0f) continue;
                const double dx = (double)sb->nodes.pos_x[i] - cx;
                const double dy = (double)sb->nodes.pos_y[i] - cy;
                const double dz = (double)sb->nodes.pos_z[i] - cz;
                const double dist = sqrt(dx * dx + dy * dy + dz * dz);
                if (dist >= r) continue;
                const double falloff = 1.0 - dist / r;
                const double j_mag = (double)peak_pressure_pa * area_est * dt * falloff * falloff;
                const double inv_d = dist > 1.0e-6 ? (1.0 / dist) : 0.0;
                double dv = j_mag * (double)sb->nodes.inv_mass[i];
                if (dv > max_dv) dv = max_dv;
                if (inv_d > 0.0) {
                    sb->nodes.vel_x[i] = ivp_soft_canon_f32(sb->nodes.vel_x[i] + (float)(dv * dx * inv_d));
                    sb->nodes.vel_y[i] = ivp_soft_canon_f32(sb->nodes.vel_y[i] + (float)(dv * dy * inv_d));
                    sb->nodes.vel_z[i] = ivp_soft_canon_f32(sb->nodes.vel_z[i] + (float)(dv * dz * inv_d));
                    woke = true;
                }
            }
        }
        if (woke) {
            sb->is_sleeping = false;
            sb->calm_time = 0.0f;
        }
    }
}

ivp_result_t ivp_softbody_add_node_impulse(ivp_environment_t *env,
                                           ivp_softbody_handle_t handle,
                                           uint32_t node_index,
                                           const ivp_vec3r_t *impulse_ws)
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !impulse_ws || node_index >= sb->nodes.count) return IVP_ERR_INVALID_ARG;
    const float w = sb->nodes.inv_mass[node_index];
    if (w > 0.0f) {
        sb->nodes.vel_x[node_index] = ivp_soft_canon_f32(sb->nodes.vel_x[node_index] + (float)impulse_ws->k[0] * w);
        sb->nodes.vel_y[node_index] = ivp_soft_canon_f32(sb->nodes.vel_y[node_index] + (float)impulse_ws->k[1] * w);
        sb->nodes.vel_z[node_index] = ivp_soft_canon_f32(sb->nodes.vel_z[node_index] + (float)impulse_ws->k[2] * w);
        sb->is_sleeping = false;
        sb->calm_time = 0.0f;
    }
    return IVP_OK;
}

ivp_result_t ivp_softbody_set_node_position(ivp_environment_t *env,
                                            ivp_softbody_handle_t handle,
                                            uint32_t node_index,
                                            const ivp_vec3r_t *pos_ws,
                                            bool pin_node)
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !pos_ws || node_index >= sb->nodes.count) return IVP_ERR_INVALID_ARG;
    sb->nodes.pos_x[node_index] = ivp_soft_canon_real(pos_ws->k[0]);
    sb->nodes.pos_y[node_index] = ivp_soft_canon_real(pos_ws->k[1]);
    sb->nodes.pos_z[node_index] = ivp_soft_canon_real(pos_ws->k[2]);
    sb->nodes.last_psi_x[node_index] = sb->nodes.pos_x[node_index];
    sb->nodes.last_psi_y[node_index] = sb->nodes.pos_y[node_index];
    sb->nodes.last_psi_z[node_index] = sb->nodes.pos_z[node_index];
    sb->nodes.vel_x[node_index] = 0.0f;
    sb->nodes.vel_y[node_index] = 0.0f;
    sb->nodes.vel_z[node_index] = 0.0f;
    sb->nodes.pinned_mask[node_index] = pin_node ? 1u : 0u;
    sb->nodes.inv_mass[node_index] = pin_node ? 0.0f : sb->nodes.rest_inv_mass[node_index];
    sb->is_sleeping = false;
    sb->calm_time = 0.0f;
    sb->cached_interp_valid = false;
    soft_compute_aabb(sb, (double)sb->material.thickness + 0.05);
    soft_compute_raycast_aabb(sb);
    ivp_dqbvh_refit_swept(sb, (float)sb->material.thickness);
    return IVP_OK;
}

ivp_result_t ivp_softbody_wake(ivp_environment_t *env, ivp_softbody_handle_t handle)
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb) return IVP_ERR_INVALID_ARG;
    sb->is_sleeping = false;
    sb->calm_time = 0.0f;
    return IVP_OK;
}

/* ── Read-only ov_tree broadphase + pre_psi connected-component coupling ── */

typedef struct soft_ov_query_ctx {
    const ivp_ov_tree_t   *tree;
    const ivp_allocator_t *alloc;
    ivp_softbody_inst_t   *sb;
    double                 bmin[3];
    double                 bmax[3];
    double                 look_ahead; /* seconds that a body may move on */
    ivp_object_t          *inline_objs[64];
    ivp_object_t         **objs;
    uint32_t               count;
    uint32_t               cap;
} soft_ov_query_ctx_t;

static bool soft_ov_node_filter(void *opaque, const ivp_ov_node_t *node)
{
    const soft_ov_query_ctx_t *ctx = (const soft_ov_query_ctx_t *)opaque;
    float luf[3], cubesize = 0.0f;
    ivp_ov_tree_get_luf_coordinates_ws(ctx->tree, node, luf, &cubesize);
    const double nmin_x = (double)luf[0];
    const double nmin_y = (double)luf[1];
    const double nmin_z = (double)luf[2];
    const double nsize = (double)cubesize;
    if (nmin_x + nsize < ctx->bmin[0] || nmin_x > ctx->bmax[0]) return false;
    if (nmin_y + nsize < ctx->bmin[1] || nmin_y > ctx->bmax[1]) return false;
    if (nmin_z + nsize < ctx->bmin[2] || nmin_z > ctx->bmax[2]) return false;
    return true;
}

/* current_speed is the one of the last PSI: a push may have come since. */
static double soft_core_speed(const ivp_core_t *core)
{
    const ivp_vec3f_t v = ivp_core_speed_f(core);
    const double v2 = (double)v.k[0] * (double)v.k[0] + (double)v.k[1] * (double)v.k[1] +
                      (double)v.k[2] * (double)v.k[2];
    return fmax((double)core->current_speed, sqrt(v2));
}

static bool soft_ov_obj_filter(void *opaque, ivp_object_t *obj)
{
    const soft_ov_query_ctx_t *ctx = (const soft_ov_query_ctx_t *)opaque;
    const ivp_softbody_inst_t *sb = ctx->sb;
    if (!obj || !obj->physical_core || !obj->collision_detection_enabled) return false;
    if (obj->controller_phantom != NULL) return false;
    if (sb->collision_group != 0 && sb->collision_group == obj->collision_group) return false;
    if ((sb->layer_mask & obj->layer_mask) == 0u) return false;

    const ivp_core_t *core = obj->physical_core;
    const double speed = soft_core_speed(core);
    const double r = (double)core->upper_limit_radius + (double)obj->extra_radius +
                     speed * ctx->look_ahead + 0.05;
    const double cx = (double)core->m_world_f_core_last_psi.pos.k[0];
    const double cy = (double)core->m_world_f_core_last_psi.pos.k[1];
    const double cz = (double)core->m_world_f_core_last_psi.pos.k[2];
    if (cx + r < ctx->bmin[0] || cx - r > ctx->bmax[0]) return false;
    if (cy + r < ctx->bmin[1] || cy - r > ctx->bmax[1]) return false;
    if (cz + r < ctx->bmin[2] || cz - r > ctx->bmax[2]) return false;
    return true;
}

static void soft_ov_obj_visit(void *opaque, ivp_object_t *obj)
{
    soft_ov_query_ctx_t *ctx = (soft_ov_query_ctx_t *)opaque;
    for (uint32_t i = 0u; i < ctx->count; ++i) {
        if (ctx->objs[i] == obj) return;
    }
    if (ctx->count == ctx->cap) {
        const uint32_t new_cap = ctx->cap * 2u;
        ivp_object_t **arr = (ivp_object_t **)ivp_alloc(
            ctx->alloc, (size_t)new_cap * sizeof(ivp_object_t *));
        if (!arr) return;
        memcpy(arr, ctx->objs, (size_t)ctx->count * sizeof(ivp_object_t *));
        if (ctx->objs != ctx->inline_objs) {
            ivp_free(ctx->alloc, ctx->objs, (size_t)ctx->cap * sizeof(ivp_object_t *));
        }
        ctx->objs = arr;
        ctx->cap = new_cap;
    }
    ctx->objs[ctx->count++] = obj;
}

/* The OV tree holds a body where it was entered last. One that comes from farther
 * away within a PSI is not near the soft body in it. Returns the cores that may;
 * NULL with a count of 0 if there are none. */
static ivp_core_t **soft_collect_fast_cores(ivp_soft_system_t *sys, double look_ahead, uint32_t *count)
{
    const double slow = 0.25; /* metres */
    ivp_core_t **cores = NULL;
    uint32_t n = 0u;
    for (int pass = 0; pass < 2; ++pass) {
        uint32_t at = 0u;
        for (const ivp_sim_unit_t *su = sys->env->pl->sim_units_manager.sim_units_slot0; su; su = su->next_sim_unit) {
            for (int i = 0; i < ivp_pvec_len(&su->sim_unit_cores); ++i) {
                ivp_core_t *core = (ivp_core_t *)ivp_pvec_at(&su->sim_unit_cores, i);
                if (core->physical_unmoveable || soft_core_speed(core) * look_ahead <= slow) continue;
                if (cores) cores[at] = core;
                at++;
            }
        }
        n = at;
        if (pass > 0 || n == 0u) break;
        cores = (ivp_core_t **)ivp_arena_alloc(&sys->soft_arena, (size_t)n * sizeof(ivp_core_t *));
        if (!cores) {
            n = 0u;
            break;
        }
    }
    *count = n;
    return cores;
}

static void soft_sort_slots_by_seq(const ivp_soft_system_t *sys, uint32_t *slots, uint32_t count)
{
    for (uint32_t i = 1u; i < count; ++i) {
        const uint32_t key = slots[i];
        const uint64_t key_seq = sys->bodies[key].create_seq;
        uint32_t j = i;
        while (j > 0u && sys->bodies[slots[j - 1u]].create_seq > key_seq) {
            slots[j] = slots[j - 1u];
            j--;
        }
        slots[j] = key;
    }
}

static void soft_sort_anchors_by_seq(const ivp_soft_system_t *sys, uint32_t *ancs, uint32_t count)
{
    for (uint32_t i = 1u; i < count; ++i) {
        const uint32_t key = ancs[i];
        const uint64_t key_seq = sys->anchors[key].create_seq;
        uint32_t j = i;
        while (j > 0u && sys->anchors[ancs[j - 1u]].create_seq > key_seq) {
            ancs[j] = ancs[j - 1u];
            j--;
        }
        ancs[j] = key;
    }
}

static void soft_sort_objects_by_core_id(ivp_object_t **objs, uint32_t count)
{
    for (uint32_t i = 1u; i < count; ++i) {
        ivp_object_t *key = objs[i];
        const uint64_t k_id = key->creation_sequence;
        uint32_t j = i;
        while (j > 0u && objs[j - 1u]->creation_sequence > k_id) {
            objs[j] = objs[j - 1u];
            j--;
        }
        objs[j] = key;
    }
}

static ivp_mp_bus_ctrl_t *soft_acquire_bus_ctrl(ivp_soft_system_t *sys, uint32_t idx)
{
    while (sys->bus_ctrl_count <= idx) {
        if (sys->bus_ctrl_count == sys->bus_ctrl_cap) {
            uint32_t new_cap = sys->bus_ctrl_cap ? sys->bus_ctrl_cap * 2u : 4u;
            ivp_mp_bus_ctrl_t **arr = (ivp_mp_bus_ctrl_t **)ivp_realloc(
                sys->allocator, sys->bus_ctrls,
                (size_t)sys->bus_ctrl_cap * sizeof(ivp_mp_bus_ctrl_t *),
                (size_t)new_cap * sizeof(ivp_mp_bus_ctrl_t *));
            if (!arr) return NULL;
            sys->bus_ctrls = arr;
            sys->bus_ctrl_cap = new_cap;
        }
        ivp_mp_bus_ctrl_t *bc = ivp_mp_bus_ctrl_create(sys);
        if (!bc) return NULL;
        sys->bus_ctrls[sys->bus_ctrl_count++] = bc;
    }
    return sys->bus_ctrls[idx];
}

static bool soft_cores_share_island(const ivp_core_t *ca, const ivp_core_t *cb)
{
    if (!ca || !cb) return false;
    if (ca == cb) return true;
    return ca->sim_unit != NULL && ca->sim_unit == cb->sim_unit;
}

static uint64_t soft_double_bits(double v)
{
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

static uint64_t soft_mix_key(uint64_t key, uint64_t value)
{
    key ^= value;
    key *= UINT64_C(0x9E3779B97F4A7C15);
    return key ^ (key >> 29);
}

static uint64_t soft_mix_object(uint64_t key, const ivp_object_t *obj)
{
    key = soft_mix_key(key, obj->creation_sequence);
    const ivp_core_t *core = obj->physical_core;
    /* Bodies that can move wake their neighbours when they do. */
    if (!core || !core->physical_unmoveable) return key;
    const ivp_transform_r_t *pose = &core->m_world_f_core_last_psi;
    for (int i = 0; i < 3; ++i) {
        key = soft_mix_key(key, soft_double_bits((double)pose->pos.k[i]));
        for (int j = 0; j < 3; ++j) key = soft_mix_key(key, soft_double_bits((double)pose->rot.rows[i].k[j]));
    }
    return key;
}

/* A sleeper rests on what was around it when it fell asleep. If one of
 * these objects is gone, or an unmovable one was placed elsewhere, wake up. */
static void soft_check_sleep_support(const ivp_soft_system_t *sys, ivp_softbody_inst_t *sb)
{
    if (!sb->is_sleeping) {
        sb->sleep_support_valid = false;
        return;
    }
    uint64_t key = 0u;
    for (uint32_t k = 0u; k < sb->overlap_count; ++k) key = soft_mix_object(key, sb->overlap_objs[k]);
    for (uint32_t k = 0u; k < sb->active_anchor_count; ++k) {
        const ivp_object_t *obj = sys->anchors[sb->active_anchors[k]].rigid_obj;
        if (obj) key = soft_mix_object(key, obj);
    }
    if (sb->sleep_support_valid && key != sb->sleep_support_key) {
        sb->is_sleeping = false;
        sb->calm_time = 0.0f;
        sb->sleep_support_valid = false;
        ivp_dqbvh_refit(sb, (float)sb->material.thickness);
        return;
    }
    sb->sleep_support_key = key;
    sb->sleep_support_valid = true;
}

static bool soft_is_calm(const ivp_environment_t *env, const ivp_softbody_inst_t *sb)
{
    return sb->calm_time >= (float)env->freeze_params.freeze_check_dtime;
}

static void soft_fall_asleep(ivp_softbody_inst_t *sb)
{
    sb->is_sleeping = true;
    memset(sb->nodes.vel_x, 0, (size_t)sb->nodes.count * sizeof(float));
    memset(sb->nodes.vel_y, 0, (size_t)sb->nodes.count * sizeof(float));
    memset(sb->nodes.vel_z, 0, (size_t)sb->nodes.count * sizeof(float));
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD && sb->mesh->edge_count > 0u) {
        memset(sb->rod_omega, 0, (size_t)sb->mesh->edge_count * 3u * sizeof(float));
    }
}

/* A calm soft body follows the rigid bodies around it to sleep at once: a step
 * against frozen ones differs from one against live ones and might wake them. */
static void soft_follow_to_sleep(const ivp_soft_system_t *sys, ivp_softbody_inst_t *sb)
{
    if (sb->is_sleeping || !soft_is_calm(sys->env, sb)) return;
    bool any = false;
    for (uint32_t k = 0u; k < sb->overlap_count + sb->active_anchor_count; ++k) {
        const ivp_object_t *obj = k < sb->overlap_count
            ? sb->overlap_objs[k]
            : sys->anchors[sb->active_anchors[k - sb->overlap_count]].rigid_obj;
        const ivp_core_t *c = obj ? obj->physical_core : NULL;
        if (!c || c->physical_unmoveable) continue;
        if (c->movement_state < IVP_MT_NOT_SIM) return;
        any = true;
    }
    if (any) soft_fall_asleep(sb);
}

void ivp_soft_system_pre_psi(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->soft_system) return;
    ivp_soft_system_t *sys = env->pl->soft_system;
    if (sys->body_count == 0u) return;

    const double dt_psi = ivp_env_get_delta_psi_time(env);

    /* Begin per-PSI scratch transaction on soft_arena (ended in post_sim_units) */
    ivp_arena_begin_transaction(&sys->soft_arena);

    const double look_ahead = fmax(0.03, 2.0 * dt_psi);
    uint32_t fast_count = 0u;
    ivp_core_t **const fast_cores = soft_collect_fast_cores(sys, look_ahead, &fast_count);

    /* 1. Collect all alive softbodies sorted by monotonic create_seq (slot-independent!) */
    uint32_t *active_slots = (uint32_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)sys->body_count * sizeof(uint32_t));
    if (!active_slots) {
        ivp_arena_end_transaction(&sys->soft_arena);
        return;
    }
    uint32_t active_count = 0u;
    for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->bodies[i].next_live)
        active_slots[active_count++] = i;

    /* 2. Backup last_psi, refit QBVH, gather arena-backed overlap_objs & active_anchors */
    uint32_t total_rigid_refs = 0u;
    for (uint32_t a = 0u; a < active_count; ++a) {
        const uint32_t i = active_slots[a];
        ivp_softbody_inst_t *sb = &sys->bodies[i];
        sb->stepped_in_bus = false;
        sb->local_event_count = 0u;
        sb->overlap_objs = NULL;
        sb->overlap_count = 0u;
        sb->active_anchors = NULL;
        sb->active_anchor_count = 0u;

        /* Backup last_psi state for AT sub-PSI interpolation */
        const size_t nbytes = (size_t)sb->nodes.count * sizeof(ivp_real_t);
        memcpy(sb->nodes.last_psi_x, sb->nodes.pos_x, nbytes);
        memcpy(sb->nodes.last_psi_y, sb->nodes.pos_y, nbytes);
        memcpy(sb->nodes.last_psi_z, sb->nodes.pos_z, nbytes);
        if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD && sb->mesh->edge_count > 0u) {
            memcpy(sb->rod_last_q, sb->rod_q, (size_t)sb->mesh->edge_count * 4u * sizeof(float));
        }

        /* Compute speed-expanded Fat-AABB for broadphase & CCD */
        float max_v = 0.0f;
        for (uint32_t k = 0u; k < sb->nodes.count; ++k) {
            float v2 = sb->nodes.vel_x[k] * sb->nodes.vel_x[k] +
                       sb->nodes.vel_y[k] * sb->nodes.vel_y[k] +
                       sb->nodes.vel_z[k] * sb->nodes.vel_z[k];
            if (v2 > max_v) max_v = v2;
        }
        const double pad = (double)sb->material.thickness + sqrt((double)max_v) * dt_psi + 0.08;
        soft_compute_aabb(sb, pad);

        if (!sb->is_sleeping) {
            ivp_dqbvh_refit(sb, (float)sb->material.thickness);
        }

        /* Read-only OV-tree query (never writes to env->pl->ov_tree!) */
        if (env->pl->ov_tree.root) {
            soft_ov_query_ctx_t qctx;
            qctx.tree = &env->pl->ov_tree;
            qctx.alloc = sys->allocator;
            qctx.sb = sb;
            qctx.look_ahead = look_ahead;
            qctx.bmin[0] = (double)sb->fat_aabb_min.k[0];
            qctx.bmin[1] = (double)sb->fat_aabb_min.k[1];
            qctx.bmin[2] = (double)sb->fat_aabb_min.k[2];
            qctx.bmax[0] = (double)sb->fat_aabb_max.k[0];
            qctx.bmax[1] = (double)sb->fat_aabb_max.k[1];
            qctx.bmax[2] = (double)sb->fat_aabb_max.k[2];
            qctx.objs = qctx.inline_objs;
            qctx.count = 0u;
            qctx.cap = 64u;
            ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                       IVP_OV_QUERY_FORWARD,
                                       soft_ov_node_filter, soft_ov_obj_filter,
                                       soft_ov_obj_visit, &qctx);
            for (uint32_t k = 0u; k < fast_count; ++k) {
                for (int o = 0; o < ivp_pvec_len(&fast_cores[k]->objects); ++o) {
                    ivp_object_t *obj = (ivp_object_t *)ivp_pvec_at(&fast_cores[k]->objects, o);
                    if (soft_ov_obj_filter(&qctx, obj)) soft_ov_obj_visit(&qctx, obj);
                }
            }
            if (qctx.count > 0u) {
                soft_sort_objects_by_core_id(qctx.objs, qctx.count);
                sb->overlap_objs = (ivp_object_t **)ivp_arena_alloc(
                    &sys->soft_arena, (size_t)qctx.count * sizeof(ivp_object_t *));
                if (sb->overlap_objs) {
                    memcpy(sb->overlap_objs, qctx.objs, (size_t)qctx.count * sizeof(ivp_object_t *));
                    sb->overlap_count = qctx.count;
                    total_rigid_refs += qctx.count;
                }
            }
            if (qctx.objs != qctx.inline_objs) {
                ivp_free(sys->allocator, qctx.objs, (size_t)qctx.cap * sizeof(ivp_object_t *));
            }
        }

        /* Collect owned anchors sorted by monotonic create_seq (eliminates cross-worker scans!) */
        uint32_t anc_cnt = 0u;
        for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
            const ivp_soft_anchor_t *anc = &sys->anchors[ai];
            if (anc->alive && anc->soft_slot == sb->slot && anc->soft_gen == sb->generation) {
                anc_cnt++;
            }
        }
        if (anc_cnt > 0u) {
            sb->active_anchors = (uint32_t *)ivp_arena_alloc(
                &sys->soft_arena, (size_t)anc_cnt * sizeof(uint32_t));
            if (sb->active_anchors) {
                uint32_t out_a = 0u;
                for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
                    ivp_soft_anchor_t *anc = &sys->anchors[ai];
                    if (anc->alive && anc->soft_slot == sb->slot && anc->soft_gen == sb->generation) {
                        anc->broken_pending = false;
                        sb->active_anchors[out_a++] = ai;
                    }
                }
                sb->active_anchor_count = out_a;
                soft_sort_anchors_by_seq(sys, sb->active_anchors, out_a);
                total_rigid_refs += out_a;
            }
        }

        /* Wake sleeping softbody if any overlapping movable rigid body is moving */
        if (sb->is_sleeping) {
            for (uint32_t k = 0u; k < sb->overlap_count; ++k) {
                const ivp_core_t *c = sb->overlap_objs[k]->physical_core;
                if (c && !c->physical_unmoveable && c->movement_state < IVP_MT_NOT_SIM) {
                    sb->is_sleeping = false;
                    sb->calm_time = 0.0f;
                    ivp_dqbvh_refit(sb, (float)sb->material.thickness);
                    break;
                }
            }
        }

        /* Check anchors for waking from moving rigid anchors */
        for (uint32_t k = 0u; k < sb->active_anchor_count; ++k) {
            const ivp_soft_anchor_t *anc = &sys->anchors[sb->active_anchors[k]];
            if (anc->rigid_obj && anc->rigid_obj->physical_core) {
                const ivp_core_t *c = anc->rigid_obj->physical_core;
                if (!c->physical_unmoveable && c->movement_state < IVP_MT_NOT_SIM && sb->is_sleeping) {
                    sb->is_sleeping = false;
                    sb->calm_time = 0.0f;
                    ivp_dqbvh_refit(sb, (float)sb->material.thickness);
                }
            }
        }
    }

    for (uint32_t a = 0u; a < active_count; ++a) {
        soft_follow_to_sleep(sys, &sys->bodies[active_slots[a]]);
        soft_check_sleep_support(sys, &sys->bodies[active_slots[a]]);
    }

    /* 3. Build connected components of softbodies sharing movable rigid cores,
     *    sharing the same rigid sim_unit, OR overlapping Fat-AABBs so EVERY
     *    coupled simulation island gets EXACTLY ONE priority-460 bus controller. */
    uint8_t *visited = (uint8_t *)ivp_arena_alloc(&sys->soft_arena, (size_t)active_count);
    uint32_t *queue = (uint32_t *)ivp_arena_alloc(&sys->soft_arena, (size_t)active_count * sizeof(uint32_t));
    uint32_t *comp_softs = (uint32_t *)ivp_arena_alloc(&sys->soft_arena, (size_t)active_count * sizeof(uint32_t));
#if IVP_ENABLE_CHARACTER
    ivp_char_system_t *csys = env->pl->char_system;
    const uint32_t total_char_refs = (csys && csys->count > 0u)
                                         ? (csys->count * IVP_CHAR_MAX_OVERLAP_CORES)
                                         : 0u;
    const uint32_t core_cap = (total_rigid_refs + total_char_refs) > 0u
                                  ? (total_rigid_refs + total_char_refs)
                                  : 1u;
    const uint32_t char_cap = (csys && csys->count > 0u) ? csys->count : 1u;
    uint32_t *comp_chars = (uint32_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)char_cap * sizeof(uint32_t));
#else
    const uint32_t core_cap = total_rigid_refs > 0u ? total_rigid_refs : 1u;
#endif
    ivp_core_t **comp_cores = (ivp_core_t **)ivp_arena_alloc(
        &sys->soft_arena, (size_t)core_cap * sizeof(ivp_core_t *));
    if (!visited || !queue || !comp_softs || !comp_cores
#if IVP_ENABLE_CHARACTER
        || !comp_chars
#endif
        ) return;
    memset(visited, 0, (size_t)active_count);

    uint32_t used_buses = 0u;
    for (uint32_t a = 0u; a < active_count; ++a) {
        if (visited[a]) continue;

        uint32_t comp_core_count = 0u;
        uint32_t comp_soft_count = 0u;
        bool any_soft_awake = false;

        uint32_t qhead = 0u, qtail = 0u;
        queue[qtail++] = a;
        visited[a] = 1u;

        while (qhead < qtail) {
            const uint32_t idx = queue[qhead++];
            const uint32_t s_slot = active_slots[idx];
            ivp_softbody_inst_t *sb = &sys->bodies[s_slot];
            comp_softs[comp_soft_count++] = s_slot;
            if (!sb->is_sleeping && !soft_is_calm(env, sb)) any_soft_awake = true;

            /* Collect movable rigid cores from overlap list + active_anchors */
            const uint32_t prev_cores = comp_core_count;
            for (uint32_t oi = 0u; oi < sb->overlap_count; ++oi) {
                ivp_core_t *c = sb->overlap_objs[oi]->physical_core;
                if (!c || c->physical_unmoveable || !c->sim_unit) continue;
                bool dup = false;
                for (uint32_t k = 0u; k < comp_core_count; ++k) {
                    if (comp_cores[k] == c) { dup = true; break; }
                }
                if (!dup && comp_core_count < core_cap) comp_cores[comp_core_count++] = c;
            }
            for (uint32_t ak = 0u; ak < sb->active_anchor_count; ++ak) {
                const ivp_soft_anchor_t *anc = &sys->anchors[sb->active_anchors[ak]];
                if (!anc->rigid_obj || !anc->rigid_obj->physical_core) continue;
                ivp_core_t *c = anc->rigid_obj->physical_core;
                if (c->physical_unmoveable || !c->sim_unit) continue;
                bool dup = false;
                for (uint32_t k = 0u; k < comp_core_count; ++k) {
                    if (comp_cores[k] == c) { dup = true; break; }
                }
                if (!dup && comp_core_count < core_cap) comp_cores[comp_core_count++] = c;
            }

            /* Expand BFS to any other softbody overlapping Fat-AABB, sharing a movable core,
             * OR touching a movable core in the SAME rigid simulation unit (core->sim_unit)! */
            for (uint32_t b = 0u; b < active_count; ++b) {
                if (visited[b]) continue;
                const uint32_t bs_slot = active_slots[b];
                const ivp_softbody_inst_t *bsb = &sys->bodies[bs_slot];
                bool shares = soft_fat_aabbs_overlap(sb, bsb);
                if (!shares && comp_core_count > prev_cores) {
                    for (uint32_t oi = 0u; oi < bsb->overlap_count && !shares; ++oi) {
                        ivp_core_t *c = bsb->overlap_objs[oi]->physical_core;
                        if (!c || c->physical_unmoveable || !c->sim_unit) continue;
                        for (uint32_t k = prev_cores; k < comp_core_count; ++k) {
                            if (soft_cores_share_island(comp_cores[k], c)) { shares = true; break; }
                        }
                    }
                    for (uint32_t ak = 0u; ak < bsb->active_anchor_count && !shares; ++ak) {
                        const ivp_soft_anchor_t *anc = &sys->anchors[bsb->active_anchors[ak]];
                        if (!anc->rigid_obj || !anc->rigid_obj->physical_core) continue;
                        ivp_core_t *c = anc->rigid_obj->physical_core;
                        if (c->physical_unmoveable || !c->sim_unit) continue;
                        for (uint32_t k = prev_cores; k < comp_core_count; ++k) {
                            if (soft_cores_share_island(comp_cores[k], c)) { shares = true; break; }
                        }
                    }
                }
                if (shares) {
                    visited[b] = 1u;
                    queue[qtail++] = b;
                }
            }
        }

#if IVP_ENABLE_CHARACTER
        uint32_t comp_char_count = 0u;
        if (csys && csys->count > 0u) {
            for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
                ivp_char_inst_t *ch = &csys->chars[ci];
                if (!ch->num.alive || !ch->num.active || ch->num.assigned_to_bus) continue;
                bool coupled = false;
                for (uint32_t os = 0u; os < ch->num.overlap_soft_count && !coupled; ++os) {
                    const uint32_t sslot = ch->num.overlap_soft_slots[os];
                    for (uint32_t cs = 0u; cs < comp_soft_count; ++cs) {
                        if (comp_softs[cs] == sslot) { coupled = true; break; }
                    }
                }
                if (!coupled && comp_core_count > 0u) {
                    for (uint32_t oc = 0u; oc < ch->overlap_core_count && !coupled; ++oc) {
                        ivp_core_t *cc = ch->overlap_cores[oc];
                        if (!cc || cc->physical_unmoveable || !cc->sim_unit) continue;
                        for (uint32_t k = 0u; k < comp_core_count; ++k) {
                            if (soft_cores_share_island(comp_cores[k], cc)) { coupled = true; break; }
                        }
                    }
                }
                if (!coupled) continue;
                if (comp_char_count < char_cap) {
                    comp_chars[comp_char_count++] = ci;
                }
                any_soft_awake = true;
                for (uint32_t oc = 0u; oc < ch->overlap_core_count; ++oc) {
                    ivp_core_t *cc = ch->overlap_cores[oc];
                    if (!cc || cc->physical_unmoveable || !cc->sim_unit) continue;
                    bool dup = false;
                    for (uint32_t k = 0u; k < comp_core_count; ++k) {
                        if (comp_cores[k] == cc) { dup = true; break; }
                    }
                    if (!dup && comp_core_count < core_cap) comp_cores[comp_core_count++] = cc;
                }
            }
            /* Deterministic create_seq order for characters inside this island */
            for (uint32_t i = 1u; i < comp_char_count; ++i) {
                const uint32_t slot = comp_chars[i];
                const uint64_t seq = csys->chars[slot].num.create_seq;
                uint32_t j = i;
                while (j > 0u && csys->chars[comp_chars[j - 1u]].num.create_seq > seq) {
                    comp_chars[j] = comp_chars[j - 1u];
                    j--;
                }
                comp_chars[j] = slot;
            }
        }
#endif

        if (comp_core_count > 0u) {
            /* Sort softbodies by monotonic create_seq and rigid cores by stable order_key */
            soft_sort_slots_by_seq(sys, comp_softs, comp_soft_count);
            ivp_core_sort_by_identity(comp_cores, comp_core_count);
            const uint64_t group_seq = sys->bodies[comp_softs[0]].create_seq;
            ivp_mp_bus_ctrl_t *bc = soft_acquire_bus_ctrl(sys, used_buses);
            if (bc) {
                if (ivp_mp_bus_ctrl_assign(bc, comp_cores, comp_core_count,
                                           comp_softs, comp_soft_count,
#if IVP_ENABLE_CHARACTER
                                           comp_chars, comp_char_count,
#else
                                           NULL, 0u,
#endif
                                           group_seq, any_soft_awake)) {
                    used_buses++;
#if IVP_ENABLE_CHARACTER
                    for (uint32_t ci = 0u; ci < comp_char_count; ++ci) {
                        csys->chars[comp_chars[ci]].num.assigned_to_bus = 1u;
                    }
#endif
                }
            }
        }
    }

    /* Detach any leftover bus controllers from prior PSIs that are no longer needed */
    for (uint32_t i = used_buses; i < sys->bus_ctrl_count; ++i) {
        if (sys->bus_ctrls[i] && sys->bus_ctrls[i]->attached) {
            ivp_mp_bus_ctrl_detach(sys->bus_ctrls[i], true);
        }
    }
}

/* ── post_sim_units: Free soft islands parallel dispatch + sleep + events ─ */

typedef struct soft_free_group {
    uint32_t start;
    uint32_t count;
    uint32_t char_start;
    uint32_t char_count;
} soft_free_group_t;

typedef struct soft_free_island_ctx {
    ivp_soft_system_t       *sys;
    ivp_softbody_inst_t    **list;
    const uint32_t          *char_list;
    const soft_free_group_t *groups;
    double                   dt_psi;
} soft_free_island_ctx_t;

static void soft_free_island_task(void *opaque, size_t idx)
{
    const soft_free_island_ctx_t *ctx = (const soft_free_island_ctx_t *)opaque;
    const soft_free_group_t g = ctx->groups[idx];
    ivp_mp_bus_solve_free_soft_group(ctx->sys, ctx->list + g.start, g.count,
                                     (g.char_count > 0u && ctx->char_list)
                                         ? (ctx->char_list + g.char_start)
                                         : NULL,
                                     g.char_count, ctx->dt_psi, false);
}

static float soft_compute_max_strain_rate(const ivp_softbody_inst_t *sb, float inv_dt)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    float max_sr = 0.0f;
    if (mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        for (uint32_t t = 0u; t < mesh->tet_count; ++t) {
            if (!sb->tet_alive[t]) continue;
            const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
            const uint32_t pairs[3][2] = { { tv[0], tv[1] }, { tv[0], tv[2] }, { tv[0], tv[3] } };
            for (int e = 0; e < 3; ++e) {
                const uint32_t a = pairs[e][0], b = pairs[e][1];
                const float dx0 = (float)(sb->nodes.last_psi_x[b] - sb->nodes.last_psi_x[a]);
                const float dy0 = (float)(sb->nodes.last_psi_y[b] - sb->nodes.last_psi_y[a]);
                const float dz0 = (float)(sb->nodes.last_psi_z[b] - sb->nodes.last_psi_z[a]);
                const float dx1 = (float)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]);
                const float dy1 = (float)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]);
                const float dz1 = (float)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]);
                const float l0 = sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                const float l1 = sqrtf(dx1 * dx1 + dy1 * dy1 + dz1 * dz1);
                if (l0 > 1.0e-5f) {
                    const float sr = fabsf(l1 - l0) * inv_dt / l0;
                    if (sr > max_sr) max_sr = sr;
                }
            }
        }
    } else if (mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        for (uint32_t t = 0u; t < mesh->tri_count; ++t) {
            if (!sb->tri_alive[t]) continue;
            const uint32_t *tv = sb->tri_nodes + (size_t)t * 3u;
            const float *rl = mesh->tri_rest_edge_len + (size_t)t * 3u;
            const uint32_t ea[3] = { tv[0], tv[1], tv[2] };
            const uint32_t eb[3] = { tv[1], tv[2], tv[0] };
            for (int e = 0; e < 3; ++e) {
                if (rl[e] <= 1.0e-5f) continue;
                const uint32_t a = ea[e], b = eb[e];
                const float dx0 = (float)(sb->nodes.last_psi_x[b] - sb->nodes.last_psi_x[a]);
                const float dy0 = (float)(sb->nodes.last_psi_y[b] - sb->nodes.last_psi_y[a]);
                const float dz0 = (float)(sb->nodes.last_psi_z[b] - sb->nodes.last_psi_z[a]);
                const float dx1 = (float)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]);
                const float dy1 = (float)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]);
                const float dz1 = (float)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]);
                const float sr = fabsf(sqrtf(dx1 * dx1 + dy1 * dy1 + dz1 * dz1) -
                                       sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0)) * inv_dt / rl[e];
                if (sr > max_sr) max_sr = sr;
            }
        }
    } else {
        for (uint32_t e = 0u; e < mesh->edge_count; ++e) {
            if (!sb->rod_edge_alive[e] || mesh->edge_rest_len[e] <= 1.0e-5f) continue;
            const uint32_t a = mesh->edge_indices[(size_t)e * 2u + 0u];
            const uint32_t b = mesh->edge_indices[(size_t)e * 2u + 1u];
            const float dx0 = (float)(sb->nodes.last_psi_x[b] - sb->nodes.last_psi_x[a]);
            const float dy0 = (float)(sb->nodes.last_psi_y[b] - sb->nodes.last_psi_y[a]);
            const float dz0 = (float)(sb->nodes.last_psi_z[b] - sb->nodes.last_psi_z[a]);
            const float dx1 = (float)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]);
            const float dy1 = (float)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]);
            const float dz1 = (float)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]);
            const float sr = fabsf(sqrtf(dx1 * dx1 + dy1 * dy1 + dz1 * dz1) -
                                   sqrtf(dx0 * dx0 + dy0 * dy0 + dz0 * dz0)) * inv_dt / mesh->edge_rest_len[e];
            if (sr > max_sr) max_sr = sr;
        }
    }
    return max_sr;
}

static void soft_update_calm_time(ivp_environment_t *env, ivp_softbody_inst_t *sb, float dt_psi)
{
    if (!sb->alive || sb->is_sleeping) return;
    if (sb->wind_drag > IVP_REAL(0.0) || sb->wind_lift > IVP_REAL(0.0)) {
        sb->calm_time = 0.0f;
        return;
    }

    /* Mean speed over the PSI: under a load the speed of the last substep may
     * swing about a node that stays where it is. */
    const float inv_dt = dt_psi > 1.0e-6f ? (1.0f / dt_psi) : 60.0f;
    float max_v2 = 0.0f;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        if (sb->nodes.inv_mass[i] <= 0.0f) continue;
        const float dx = (float)(sb->nodes.pos_x[i] - sb->nodes.last_psi_x[i]) * inv_dt;
        const float dy = (float)(sb->nodes.pos_y[i] - sb->nodes.last_psi_y[i]) * inv_dt;
        const float dz = (float)(sb->nodes.pos_z[i] - sb->nodes.last_psi_z[i]) * inv_dt;
        const float v2 = dx * dx + dy * dy + dz * dz;
        if (v2 > max_v2) max_v2 = v2;
    }
    const float v_thresh = (float)env->freeze_params.trans_threshold_short;
    const float max_sr = (max_v2 < v_thresh * v_thresh) ? soft_compute_max_strain_rate(sb, inv_dt) : 1.0f;
    /* Require both low nodal speed AND low element strain rate (<= 0.05 /s) before sleeping */
    if (max_v2 < v_thresh * v_thresh && max_sr < 0.05f) {
        sb->calm_time += dt_psi;
    } else {
        sb->calm_time = 0.0f;
    }
}

/* Soft bodies that touch fall asleep together: one that is awake wakes the others up,
 * and bodies that come to rest at different times would do so in turns for ever.
 * With rigid bodies awake around it a soft body only stops keeping them awake, and falls
 * asleep after them (soft_follow_to_sleep). */
static void soft_group_fall_asleep(const ivp_environment_t *env, ivp_softbody_inst_t *const *group,
                                   uint32_t count)
{
    for (uint32_t i = 0u; i < count; ++i) {
        if (!group[i]->alive || !soft_is_calm(env, group[i])) return;
    }
    for (uint32_t i = 0u; i < count; ++i) soft_fall_asleep(group[i]);
}

void ivp_soft_system_post_sim_units(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->soft_system) return;
    ivp_soft_system_t *sys = env->pl->soft_system;
    if (sys->body_count == 0u) {
        if (sys->soft_arena.transaction_depth > 0) {
            ivp_arena_end_transaction(&sys->soft_arena);
        }
        return;
    }

    const double dt_psi = ivp_env_get_delta_psi_time(env);
    const bool has_txn = (sys->soft_arena.transaction_depth > 0);
    if (!has_txn) {
        ivp_arena_begin_transaction(&sys->soft_arena);
    }

    /* Collect all alive softbodies sorted by monotonic create_seq */
    uint32_t *all_slots = (uint32_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)sys->body_count * sizeof(uint32_t));
    uint32_t all_count = 0u;
    if (all_slots) {
        for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->bodies[i].next_live)
            all_slots[all_count++] = i;
    }

    /* Collect free / static-only live softbodies not stepped inside a bus (in create_seq order) */
    ivp_softbody_inst_t **cand = (ivp_softbody_inst_t **)ivp_arena_alloc(
        &sys->soft_arena, (size_t)(all_count > 0u ? all_count : 1u) * sizeof(ivp_softbody_inst_t *));
    ivp_softbody_inst_t **grouped = (ivp_softbody_inst_t **)ivp_arena_alloc(
        &sys->soft_arena, (size_t)(all_count > 0u ? all_count : 1u) * sizeof(ivp_softbody_inst_t *));
    soft_free_group_t *groups = (soft_free_group_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)(all_count > 0u ? all_count : 1u) * sizeof(soft_free_group_t));
    uint8_t *vis = (uint8_t *)ivp_arena_alloc(&sys->soft_arena, (size_t)(all_count > 0u ? all_count : 1u));
    uint32_t *q = (uint32_t *)ivp_arena_alloc(&sys->soft_arena, (size_t)(all_count > 0u ? all_count : 1u) * sizeof(uint32_t));
#if IVP_ENABLE_CHARACTER
    ivp_char_system_t *csys = env->pl->char_system;
    const uint32_t free_char_cap = (csys && csys->count > 0u) ? csys->count : 1u;
    uint32_t *grouped_chars = (uint32_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)free_char_cap * sizeof(uint32_t));
    uint32_t grouped_char_total = 0u;
    bool any_group_has_chars = false;
#else
    uint32_t *grouped_chars = NULL;
    const bool any_group_has_chars = false;
#endif

    uint32_t group_count = 0u;
    if (all_slots && cand && grouped && groups && vis && q
#if IVP_ENABLE_CHARACTER
        && grouped_chars
#endif
        ) {
        uint32_t cand_count = 0u;
        for (uint32_t k = 0u; k < all_count; ++k) {
            ivp_softbody_inst_t *sb = &sys->bodies[all_slots[k]];
            if (!sb->stepped_in_bus) cand[cand_count++] = sb;
        }

        uint32_t grouped_total = 0u;
        memset(vis, 0, (size_t)cand_count);

        for (uint32_t i = 0u; i < cand_count; ++i) {
            if (vis[i]) continue;
            uint32_t qh = 0u, qt = 0u;
            q[qt++] = i;
            vis[i] = 1u;
            bool any_awake = !cand[i]->is_sleeping;
            while (qh < qt) {
                const uint32_t u = q[qh++];
                for (uint32_t v = 0u; v < cand_count; ++v) {
                    if (vis[v]) continue;
                    if (soft_fat_aabbs_overlap(cand[u], cand[v])) {
                        vis[v] = 1u;
                        q[qt++] = v;
                        if (!cand[v]->is_sleeping) any_awake = true;
                    }
                }
            }

            /* Attach any unassigned active characters overlapping this free softbody island */
            uint32_t g_char_start = 0u;
            uint32_t g_char_count = 0u;
#if IVP_ENABLE_CHARACTER
            g_char_start = grouped_char_total;
            if (csys && csys->count > 0u) {
                for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
                    ivp_char_inst_t *ch = &csys->chars[ci];
                    if (!ch->num.alive || !ch->num.active ||
                        ch->num.assigned_to_bus || ch->num.stepped_in_bus) {
                        continue;
                    }
                    bool hits = false;
                    for (uint32_t os = 0u; os < ch->num.overlap_soft_count && !hits; ++os) {
                        const uint32_t sslot = ch->num.overlap_soft_slots[os];
                        for (uint32_t a = 0u; a < qt; ++a) {
                            if (cand[q[a]]->slot == sslot) { hits = true; break; }
                        }
                    }
                    if (!hits) continue;
                    if (grouped_char_total < free_char_cap) {
                        grouped_chars[grouped_char_total++] = ci;
                        g_char_count++;
                        ch->num.assigned_to_bus = 1u;
                        any_awake = true;
                        any_group_has_chars = true;
                    }
                }
                /* Deterministic create_seq order within group */
                for (uint32_t a = 1u; a < g_char_count; ++a) {
                    const uint32_t slot = grouped_chars[g_char_start + a];
                    const uint64_t seq = csys->chars[slot].num.create_seq;
                    uint32_t b = a;
                    while (b > 0u &&
                           csys->chars[grouped_chars[g_char_start + b - 1u]].num.create_seq > seq) {
                        grouped_chars[g_char_start + b] = grouped_chars[g_char_start + b - 1u];
                        b--;
                    }
                    grouped_chars[g_char_start + b] = slot;
                }
            }
#endif
            if (!any_awake) continue;

            /* cand[] is already sorted by create_seq; sort indices ascending to keep create_seq order */
            for (uint32_t a = 1u; a < qt; ++a) {
                uint32_t key = q[a];
                uint32_t b = a;
                while (b > 0u && q[b - 1u] > key) {
                    q[b] = q[b - 1u];
                    b--;
                }
                q[b] = key;
            }
            groups[group_count].start = grouped_total;
            groups[group_count].count = qt;
            groups[group_count].char_start = g_char_start;
            groups[group_count].char_count = g_char_count;
            for (uint32_t a = 0u; a < qt; ++a) {
                ivp_softbody_inst_t *sb = cand[q[a]];
                if (sb->is_sleeping) {
                    sb->is_sleeping = false;
                    sb->calm_time = 0.0f;
                }
                grouped[grouped_total++] = sb;
            }
            group_count++;
        }

        /* Never invoke user material_manager or character spatial queries on worker threads! */
        const bool can_parallel = (group_count > 1u && env->pl->task_pool != NULL &&
                                   env->material_manager == NULL && !any_group_has_chars);
        if (can_parallel) {
            soft_free_island_ctx_t ctx;
            ctx.sys = sys;
            ctx.list = grouped;
            ctx.char_list = grouped_chars;
            ctx.groups = groups;
            ctx.dt_psi = dt_psi;
            if (!ivp_task_pool_parallel_for(env->pl->task_pool, group_count,
                                            soft_free_island_task, &ctx)) {
                for (uint32_t g = 0u; g < group_count; ++g) {
                    ivp_mp_bus_solve_free_soft_group(
                        sys, grouped + groups[g].start, groups[g].count,
                        groups[g].char_count > 0u ? (grouped_chars + groups[g].char_start) : NULL,
                        groups[g].char_count, dt_psi, true);
                }
            }
        } else {
            for (uint32_t g = 0u; g < group_count; ++g) {
                ivp_mp_bus_solve_free_soft_group(
                    sys, grouped + groups[g].start, groups[g].count,
                    groups[g].char_count > 0u ? (grouped_chars + groups[g].char_start) : NULL,
                    groups[g].char_count, dt_psi,
                    env->material_manager == NULL && groups[g].char_count == 0u);
            }
        }
    }

    /* Serial main-thread retirement of anchors broken during parallel substeps */
    for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
        ivp_soft_anchor_t *anc = &sys->anchors[ai];
        if (!anc->alive || !anc->broken_pending) continue;
        const uint32_t s_slot = anc->soft_slot;
        const uint32_t s_gen = anc->soft_gen;
        const uint32_t ni = anc->node_index;
        anc->alive = false;
        anc->broken_pending = false;
        if (sys->anchor_count > 0u) sys->anchor_count--;
        if (s_slot < sys->body_cap && sys->bodies[s_slot].alive &&
            sys->bodies[s_slot].generation == s_gen) {
            ivp_softbody_inst_t *sb = &sys->bodies[s_slot];
            if (ni < sb->nodes.count && !sb->nodes.pinned_mask[ni]) {
                sb->nodes.inv_mass[ni] = sb->nodes.rest_inv_mass[ni];
            }
        }
    }

    /* Deterministic post-pass on main thread (in create_seq order):
     * update AABB, swept raycast AABB + swept QBVH refit, sleep state, drain events */
    for (uint32_t k = 0u; k < all_count; ++k) {
        ivp_softbody_inst_t *sb = &sys->bodies[all_slots[k]];
        if (!sb->alive) continue;
        if (!sb->is_sleeping) {
            soft_compute_aabb(sb, (double)sb->material.thickness + 0.05);
            soft_compute_raycast_aabb(sb);
            ivp_dqbvh_refit_swept(sb, (float)sb->material.thickness);
            soft_update_calm_time(env, sb, (float)dt_psi);
        }
        if (sys->event_sink && sb->local_event_count > 0u) {
            for (uint32_t e = 0u; e < sb->local_event_count; ++e) {
                sys->event_sink(env, &sb->local_events[e]);
            }
        }
        if (sb->local_event_count > 0u) {
            memset(sb->local_events, 0,
                   (size_t)sb->local_event_count * sizeof(ivp_soft_event_t));
            sb->local_event_count = 0u;
        }
        sb->overlap_objs = NULL;
        sb->overlap_count = 0u;
        sb->active_anchors = NULL;
        sb->active_anchor_count = 0u;
    }
    for (uint32_t g = 0u; g < group_count; ++g) {
        soft_group_fall_asleep(env, grouped + groups[g].start, groups[g].count);
    }

    for (uint32_t i = 0u; i < sys->bus_ctrl_count; ++i) {
        if (sys->bus_ctrls[i]) ivp_mp_bus_ctrl_drop_scratch(sys->bus_ctrls[i]);
    }
    ivp_arena_end_transaction(&sys->soft_arena);
}

/* ── AT sub-PSI pose interpolation, render view, raycast & stats ────────── */

static void soft_compute_interp_at(ivp_environment_t *env,
                                   ivp_softbody_inst_t *sb,
                                   ivp_time_t at_time)
{
    if (sb->cached_interp_valid && sb->cached_interp_time == at_time) return;

    const ivp_time_t t0 = env->pl->time_of_last_psi;
    const double dt = ivp_env_get_delta_psi_time(env);
    double alpha = dt > 1.0e-12 ? (ivp_time_diff(at_time, t0) / dt) : 1.0;
    if (alpha < 0.0) alpha = 0.0;
    if (alpha > 1.0) alpha = 1.0;
    const double one_m_a = 1.0 - alpha;

    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        sb->nodes.interp_x[i] = ivp_soft_canon_real(
            (ivp_real_t)(one_m_a * (double)sb->nodes.last_psi_x[i] + alpha * (double)sb->nodes.pos_x[i]));
        sb->nodes.interp_y[i] = ivp_soft_canon_real(
            (ivp_real_t)(one_m_a * (double)sb->nodes.last_psi_y[i] + alpha * (double)sb->nodes.pos_y[i]));
        sb->nodes.interp_z[i] = ivp_soft_canon_real(
            (ivp_real_t)(one_m_a * (double)sb->nodes.last_psi_z[i] + alpha * (double)sb->nodes.pos_z[i]));
    }

    /* Shortest-arc quaternion interpolation for Cosserat rod frames */
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD && sb->mesh->edge_count > 0u &&
        sb->rod_last_q && sb->rod_q && sb->rod_interp_q) {
        const float af = (float)alpha;
        const float oma = 1.0f - af;
        for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
            const float *q0 = sb->rod_last_q + (size_t)e * 4u;
            const float *q1 = sb->rod_q + (size_t)e * 4u;
            float *qo = sb->rod_interp_q + (size_t)e * 4u;
            float dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
            const float sign = dot < 0.0f ? -1.0f : 1.0f;
            float rx = oma * q0[0] + af * sign * q1[0];
            float ry = oma * q0[1] + af * sign * q1[1];
            float rz = oma * q0[2] + af * sign * q1[2];
            float rw = oma * q0[3] + af * sign * q1[3];
            const float len = sqrtf(rx * rx + ry * ry + rz * rz + rw * rw);
            if (len > 1.0e-9f) {
                const float inv = 1.0f / len;
                qo[0] = ivp_soft_canon_f32(rx * inv);
                qo[1] = ivp_soft_canon_f32(ry * inv);
                qo[2] = ivp_soft_canon_f32(rz * inv);
                qo[3] = ivp_soft_canon_f32(rw * inv);
            } else {
                qo[0] = 0.0f; qo[1] = 0.0f; qo[2] = 0.0f; qo[3] = 1.0f;
            }
        }
    }

    /* Snap rigid-anchored nodes to the rigid object's exact AT pose so anchors
     * remain 100% visually joined during sub-PSI rendering! */
    const ivp_soft_system_t *sys = env->pl->soft_system;
    for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
        const ivp_soft_anchor_t *anc = &sys->anchors[ai];
        if (!anc->alive || anc->soft_slot != sb->slot || anc->soft_gen != sb->generation) {
            continue;
        }
        if (anc->compliance > IVP_REAL(1.0e-6) || anc->node_index >= sb->nodes.count) continue;
        if (anc->rigid_obj && anc->rigid_obj->physical_core) {
            /* Pure read-only AT pose evaluation (never mutates env->pl->cache_mgr!) */
            ivp_transform_r_t m_core_at;
            ivp_core_calc_at_matrix_ref(anc->rigid_obj->physical_core, at_time, &m_core_at);
            ivp_vec3r_t p_cs;
            ivp_soft_object_point_to_core_space(anc->rigid_obj, &anc->anchor_pos_os, &p_cs);
            ivp_vec3r_t p_at;
            ivp_transform_point(&p_at, &m_core_at, &p_cs);
            sb->nodes.interp_x[anc->node_index] = ivp_soft_canon_real(p_at.k[0]);
            sb->nodes.interp_y[anc->node_index] = ivp_soft_canon_real(p_at.k[1]);
            sb->nodes.interp_z[anc->node_index] = ivp_soft_canon_real(p_at.k[2]);
        }
    }

    ivp_soft_update_embedded_mesh(sb, true);
    sb->cached_interp_time = at_time;
    sb->cached_interp_valid = true;
}

ivp_result_t ivp_softbody_get_render_view_at(ivp_environment_t *env,
                                             ivp_softbody_handle_t handle,
                                             ivp_time_t at_time,
                                             ivp_softbody_render_view_t *out_view)
{
    if (!out_view) return IVP_ERR_INVALID_ARG;
    memset(out_view, 0, sizeof(*out_view));
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb) return IVP_ERR_INVALID_ARG;

    soft_compute_interp_at(env, sb, at_time);
    out_view->node_count = sb->nodes.count;
    out_view->interp_pos_x = sb->nodes.interp_x;
    out_view->interp_pos_y = sb->nodes.interp_y;
    out_view->interp_pos_z = sb->nodes.interp_z;
    out_view->active_tri_count = sb->active_tri_count;
    out_view->active_tri_indices = sb->tri_nodes;
    out_view->embedded_vertex_count = sb->mesh->embedded_vertex_count;
    out_view->embedded_deformed_ws = sb->embedded_deformed;
    out_view->active_embedded_tri_count = sb->active_embedded_tri_count;
    out_view->active_embedded_tris = sb->active_embedded_tris;
    out_view->aabb_min = sb->aabb_min;
    out_view->aabb_max = sb->aabb_max;
    out_view->is_sleeping = sb->is_sleeping;
    return IVP_OK;
}

bool ivp_softbody_raycast_at(ivp_environment_t *env,
                             ivp_time_t at_time,
                             const ivp_vec3r_t *start_ws,
                             const ivp_vec3r_t *dir_unit_ws,
                             ivp_real_t max_length,
                             uint32_t layer_mask,
                             ivp_soft_ray_hit_t *out_hit)
{
    if (!env || !env->pl || !env->pl->soft_system || !start_ws || !dir_unit_ws ||
        !(max_length > IVP_REAL(0.0))) {
        return false;
    }
    ivp_soft_system_t *sys = env->pl->soft_system;
    bool any_hit = false;
    ivp_real_t best_dist = max_length;
    uint64_t best_seq = UINT64_MAX;
    ivp_soft_ray_hit_t best_hit;
    memset(&best_hit, 0, sizeof(best_hit));

    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        ivp_softbody_inst_t *sb = &sys->bodies[i];
        if (!sb->alive) continue;
        if ((sb->layer_mask & layer_mask) == 0u) continue;
        soft_compute_interp_at(env, sb, at_time);
        if (sb->qbvh_topology_dirty) {
            ivp_dqbvh_build(sb);
            ivp_dqbvh_refit_swept(sb, (float)sb->material.thickness);
        }
        ivp_soft_ray_hit_t candidate;
        if (ivp_dqbvh_raycast_interp(sb, start_ws, dir_unit_ws, best_dist, &candidate)) {
            const bool closer = (!any_hit || candidate.hit_distance < best_dist - IVP_REAL(1.0e-7));
            const bool tie_win = (any_hit &&
                                  fabs((double)(candidate.hit_distance - best_dist)) <= 1.0e-7 &&
                                  sb->create_seq < best_seq);
            if (closer || tie_win) {
                any_hit = true;
                best_dist = candidate.hit_distance;
                best_seq = sb->create_seq;
                best_hit = candidate;
            }
        }
    }
    if (any_hit && out_hit) *out_hit = best_hit;
    return any_hit;
}

ivp_result_t ivp_softbody_get_stats(const ivp_environment_t *env,
                                    ivp_softbody_handle_t handle,
                                    ivp_softbody_stats_t *out_stats)
{
    if (!out_stats) return IVP_ERR_INVALID_ARG;
    memset(out_stats, 0, sizeof(*out_stats));
    const ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb) return IVP_ERR_INVALID_ARG;

    out_stats->active_nodes = sb->nodes.count;
    out_stats->active_surface_tris = sb->active_tri_count;
    out_stats->tear_count = sb->tear_count;
    out_stats->broken_anchor_count = sb->broken_anchor_count;
    out_stats->is_sleeping = sb->is_sleeping;

    if (sb->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        double vol_sum = 0.0;
        uint32_t alive_t = 0u;
        for (uint32_t t = 0u; t < sb->mesh->tet_count; ++t) {
            if (!sb->tet_alive[t]) continue;
            alive_t++;
            const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
            const double x0 = (double)sb->nodes.pos_x[tv[0]], y0 = (double)sb->nodes.pos_y[tv[0]], z0 = (double)sb->nodes.pos_z[tv[0]];
            const double d1[3] = { (double)sb->nodes.pos_x[tv[1]] - x0, (double)sb->nodes.pos_y[tv[1]] - y0, (double)sb->nodes.pos_z[tv[1]] - z0 };
            const double d2[3] = { (double)sb->nodes.pos_x[tv[2]] - x0, (double)sb->nodes.pos_y[tv[2]] - y0, (double)sb->nodes.pos_z[tv[2]] - z0 };
            const double d3[3] = { (double)sb->nodes.pos_x[tv[3]] - x0, (double)sb->nodes.pos_y[tv[3]] - y0, (double)sb->nodes.pos_z[tv[3]] - z0 };
            const double det = d1[0] * (d2[1] * d3[2] - d2[2] * d3[1]) -
                               d1[1] * (d2[0] * d3[2] - d2[2] * d3[0]) +
                               d1[2] * (d2[0] * d3[1] - d2[1] * d3[0]);
            vol_sum += det / 6.0;
        }
        out_stats->active_elements = alive_t;
        out_stats->total_volume = (ivp_real_t)vol_sum;
    } else if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        uint32_t alive_t = 0u;
        for (uint32_t t = 0u; t < sb->mesh->tri_count; ++t) {
            if (sb->tri_alive[t]) alive_t++;
        }
        out_stats->active_elements = alive_t;
    } else {
        uint32_t alive_e = 0u;
        for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
            if (sb->rod_edge_alive[e]) alive_e++;
        }
        out_stats->active_elements = alive_e;
    }

    double ke = 0.0, total_m = 0.0;
    double com[3] = { 0.0, 0.0, 0.0 };
    double mom[3] = { 0.0, 0.0, 0.0 };
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double w = (double)sb->nodes.rest_inv_mass[i];
        const double m = w > 1.0e-12 ? (1.0 / w) : 0.0;
        total_m += m;
        com[0] += m * (double)sb->nodes.pos_x[i];
        com[1] += m * (double)sb->nodes.pos_y[i];
        com[2] += m * (double)sb->nodes.pos_z[i];
        if (sb->nodes.inv_mass[i] > 0.0f) {
            const double vx = (double)sb->nodes.vel_x[i];
            const double vy = (double)sb->nodes.vel_y[i];
            const double vz = (double)sb->nodes.vel_z[i];
            ke += 0.5 * m * (vx * vx + vy * vy + vz * vz);
            mom[0] += m * vx;
            mom[1] += m * vy;
            mom[2] += m * vz;
        }
    }
    if (total_m > 1.0e-12) {
        com[0] /= total_m; com[1] /= total_m; com[2] /= total_m;
    }
    out_stats->kinetic_energy = (ivp_real_t)ke;
    out_stats->center_of_mass_ws = ivp_vec3r((ivp_real_t)com[0], (ivp_real_t)com[1], (ivp_real_t)com[2]);
    out_stats->linear_momentum_ws = ivp_vec3r((ivp_real_t)mom[0], (ivp_real_t)mom[1], (ivp_real_t)mom[2]);
    return IVP_OK;
}

/* Deterministic FNV-1a folding of one softbody (used by ivp_world_state_hash) */
static uint64_t soft_fnv_bytes(uint64_t h, const void *data, size_t n)
{
    const unsigned char *p = (const unsigned char *)data;
    for (size_t i = 0u; i < n; ++i) {
        h ^= (uint64_t)p[i];
        h *= UINT64_C(0x100000001b3);
    }
    return h;
}

static uint64_t soft_fnv_double(uint64_t h, double v)
{
    if (v == 0.0) v = 0.0;
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return soft_fnv_bytes(h, &bits, sizeof(bits));
}

static uint64_t soft_fnv_float(uint64_t h, float v)
{
    if (v == 0.0f) v = 0.0f;
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return soft_fnv_bytes(h, &bits, sizeof(bits));
}

#if IVP_ENABLE_TERRAIN
void ivp_soft_system_wake_region(ivp_environment_t *env,
                                 const ivp_dirty_region_t *region)
{
    if (!env || !env->pl || !env->pl->soft_system || !region) return;
    ivp_soft_system_t *sys = env->pl->soft_system;
    for (uint32_t i = 0u; i < sys->body_cap; ++i) {
        ivp_softbody_inst_t *sb = &sys->bodies[i];
        if (!sb->alive || !sb->is_sleeping || sb->nodes.count == 0u) continue;
        /* Apply the existing 0.1 terrain margin on the world axes of
         * the softbody box, in addition to its own collision padding. */
        const double pad = (double)sb->material.thickness + 0.05 + 0.1;
        double bmin[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
        double bmax[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
        for (uint32_t n = 0u; n < sb->nodes.count; ++n) {
            const double x = (double)sb->nodes.pos_x[n];
            const double y = (double)sb->nodes.pos_y[n];
            const double z = (double)sb->nodes.pos_z[n];
            if (x < bmin[0]) bmin[0] = x;
            if (x > bmax[0]) bmax[0] = x;
            if (y < bmin[1]) bmin[1] = y;
            if (y > bmax[1]) bmax[1] = y;
            if (z < bmin[2]) bmin[2] = z;
            if (z > bmax[2]) bmax[2] = z;
        }
        for (int k = 0; k < 3; ++k) {
            bmin[k] -= pad;
            bmax[k] += pad;
        }
        for (size_t j = 0; j < region->count; ++j) {
            if (!ivp_region_tile_overlaps_aabb(region->pose, &region->boxes[j], bmin, bmax)) continue;
            sb->is_sleeping = false;
            sb->calm_time = 0.0f;
            break;
        }
    }
}
#endif

bool ivp_soft_system_query_element_support(const ivp_environment_t *env,
                                           ivp_softbody_handle_t handle,
                                           uint32_t element_index,
                                           const double query_pt_ws[3],
                                           double out_bary[3],
                                           double out_pos_ws[3],
                                           double out_vel_ws[3])
{
    const ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !sb->mesh || !query_pt_ws) return false;

    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        if (element_index >= sb->mesh->edge_count || !sb->rod_edge_alive[element_index]) {
            return false;
        }
        const uint32_t ia = sb->mesh->edge_indices[(size_t)element_index * 2u + 0u];
        const uint32_t ib = sb->mesh->edge_indices[(size_t)element_index * 2u + 1u];
        const double pa[3] = { (double)sb->nodes.pos_x[ia], (double)sb->nodes.pos_y[ia], (double)sb->nodes.pos_z[ia] };
        const double pb[3] = { (double)sb->nodes.pos_x[ib], (double)sb->nodes.pos_y[ib], (double)sb->nodes.pos_z[ib] };
        const double ab[3] = { pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2] };
        const double ap[3] = { query_pt_ws[0] - pa[0], query_pt_ws[1] - pa[1], query_pt_ws[2] - pa[2] };
        const double len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
        double t = len2 > 1.0e-12 ? ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2) : 0.0;
        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
        const double w0 = 1.0 - t;
        const double w1 = t;
        if (out_bary) { out_bary[0] = w0; out_bary[1] = w1; out_bary[2] = 0.0; }
        if (out_pos_ws) {
            out_pos_ws[0] = w0 * pa[0] + w1 * pb[0];
            out_pos_ws[1] = w0 * pa[1] + w1 * pb[1];
            out_pos_ws[2] = w0 * pa[2] + w1 * pb[2];
        }
        if (out_vel_ws) {
            out_vel_ws[0] = w0 * (double)sb->nodes.vel_x[ia] + w1 * (double)sb->nodes.vel_x[ib];
            out_vel_ws[1] = w0 * (double)sb->nodes.vel_y[ia] + w1 * (double)sb->nodes.vel_y[ib];
            out_vel_ws[2] = w0 * (double)sb->nodes.vel_z[ia] + w1 * (double)sb->nodes.vel_z[ib];
        }
        return true;
    }

    if (element_index >= sb->active_tri_count) return false;
    if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && !sb->tri_alive[element_index]) return false;
    const uint32_t v0 = sb->tri_nodes[(size_t)element_index * 3u + 0u];
    const uint32_t v1 = sb->tri_nodes[(size_t)element_index * 3u + 1u];
    const uint32_t v2 = sb->tri_nodes[(size_t)element_index * 3u + 2u];
    if (v0 >= sb->nodes.count || v1 >= sb->nodes.count || v2 >= sb->nodes.count) return false;

    const double p0[3] = { (double)sb->nodes.pos_x[v0], (double)sb->nodes.pos_y[v0], (double)sb->nodes.pos_z[v0] };
    const double p1[3] = { (double)sb->nodes.pos_x[v1], (double)sb->nodes.pos_y[v1], (double)sb->nodes.pos_z[v1] };
    const double p2[3] = { (double)sb->nodes.pos_x[v2], (double)sb->nodes.pos_y[v2], (double)sb->nodes.pos_z[v2] };
    double bary[3], pt[3];
    ivp_soft_closest_pt_tri_d(query_pt_ws, p0, p1, p2, bary, pt);
    if (out_bary) { out_bary[0] = bary[0]; out_bary[1] = bary[1]; out_bary[2] = bary[2]; }
    if (out_pos_ws) { out_pos_ws[0] = pt[0]; out_pos_ws[1] = pt[1]; out_pos_ws[2] = pt[2]; }
    if (out_vel_ws) {
        out_vel_ws[0] = bary[0] * (double)sb->nodes.vel_x[v0] +
                        bary[1] * (double)sb->nodes.vel_x[v1] +
                        bary[2] * (double)sb->nodes.vel_x[v2];
        out_vel_ws[1] = bary[0] * (double)sb->nodes.vel_y[v0] +
                        bary[1] * (double)sb->nodes.vel_y[v1] +
                        bary[2] * (double)sb->nodes.vel_y[v2];
        out_vel_ws[2] = bary[0] * (double)sb->nodes.vel_z[v0] +
                        bary[1] * (double)sb->nodes.vel_z[v1] +
                        bary[2] * (double)sb->nodes.vel_z[v2];
    }
    return true;
}

bool ivp_soft_system_eval_element_bary(const ivp_environment_t *env,
                                       ivp_softbody_handle_t handle,
                                       uint32_t element_index,
                                       const double bary[3],
                                       double out_pos_ws[3],
                                       double out_vel_ws[3])
{
    const ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !sb->mesh || !bary) return false;

    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        if (element_index >= sb->mesh->edge_count || !sb->rod_edge_alive[element_index]) {
            return false;
        }
        const uint32_t ia = sb->mesh->edge_indices[(size_t)element_index * 2u + 0u];
        const uint32_t ib = sb->mesh->edge_indices[(size_t)element_index * 2u + 1u];
        const double w0 = bary[0], w1 = bary[1];
        if (out_pos_ws) {
            out_pos_ws[0] = w0 * (double)sb->nodes.pos_x[ia] + w1 * (double)sb->nodes.pos_x[ib];
            out_pos_ws[1] = w0 * (double)sb->nodes.pos_y[ia] + w1 * (double)sb->nodes.pos_y[ib];
            out_pos_ws[2] = w0 * (double)sb->nodes.pos_z[ia] + w1 * (double)sb->nodes.pos_z[ib];
        }
        if (out_vel_ws) {
            out_vel_ws[0] = w0 * (double)sb->nodes.vel_x[ia] + w1 * (double)sb->nodes.vel_x[ib];
            out_vel_ws[1] = w0 * (double)sb->nodes.vel_y[ia] + w1 * (double)sb->nodes.vel_y[ib];
            out_vel_ws[2] = w0 * (double)sb->nodes.vel_z[ia] + w1 * (double)sb->nodes.vel_z[ib];
        }
        return true;
    }

    if (element_index >= sb->active_tri_count) return false;
    if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && !sb->tri_alive[element_index]) return false;
    const uint32_t v0 = sb->tri_nodes[(size_t)element_index * 3u + 0u];
    const uint32_t v1 = sb->tri_nodes[(size_t)element_index * 3u + 1u];
    const uint32_t v2 = sb->tri_nodes[(size_t)element_index * 3u + 2u];
    if (v0 >= sb->nodes.count || v1 >= sb->nodes.count || v2 >= sb->nodes.count) return false;

    if (out_pos_ws) {
        out_pos_ws[0] = bary[0] * (double)sb->nodes.pos_x[v0] +
                        bary[1] * (double)sb->nodes.pos_x[v1] +
                        bary[2] * (double)sb->nodes.pos_x[v2];
        out_pos_ws[1] = bary[0] * (double)sb->nodes.pos_y[v0] +
                        bary[1] * (double)sb->nodes.pos_y[v1] +
                        bary[2] * (double)sb->nodes.pos_y[v2];
        out_pos_ws[2] = bary[0] * (double)sb->nodes.pos_z[v0] +
                        bary[1] * (double)sb->nodes.pos_z[v1] +
                        bary[2] * (double)sb->nodes.pos_z[v2];
    }
    if (out_vel_ws) {
        out_vel_ws[0] = bary[0] * (double)sb->nodes.vel_x[v0] +
                        bary[1] * (double)sb->nodes.vel_x[v1] +
                        bary[2] * (double)sb->nodes.vel_x[v2];
        out_vel_ws[1] = bary[0] * (double)sb->nodes.vel_y[v0] +
                        bary[1] * (double)sb->nodes.vel_y[v1] +
                        bary[2] * (double)sb->nodes.vel_y[v2];
        out_vel_ws[2] = bary[0] * (double)sb->nodes.vel_z[v0] +
                        bary[1] * (double)sb->nodes.vel_z[v1] +
                        bary[2] * (double)sb->nodes.vel_z[v2];
    }
    return true;
}

void ivp_soft_system_apply_element_impulse(ivp_environment_t *env,
                                           ivp_softbody_handle_t handle,
                                           uint32_t element_index,
                                           const double bary[3],
                                           const double impulse_ws[3])
{
    ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb || !sb->mesh || !bary || !impulse_ws) return;

    uint32_t nodes[3] = { 0u, 0u, 0u };
    double weights[3] = { 0.0, 0.0, 0.0 };
    uint32_t count = 0u;

    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        if (element_index >= sb->mesh->edge_count || !sb->rod_edge_alive[element_index]) return;
        nodes[0] = sb->mesh->edge_indices[(size_t)element_index * 2u + 0u];
        nodes[1] = sb->mesh->edge_indices[(size_t)element_index * 2u + 1u];
        weights[0] = bary[0];
        weights[1] = bary[1];
        count = 2u;
    } else {
        if (element_index >= sb->active_tri_count) return;
        if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && !sb->tri_alive[element_index]) return;
        nodes[0] = sb->tri_nodes[(size_t)element_index * 3u + 0u];
        nodes[1] = sb->tri_nodes[(size_t)element_index * 3u + 1u];
        nodes[2] = sb->tri_nodes[(size_t)element_index * 3u + 2u];
        weights[0] = bary[0];
        weights[1] = bary[1];
        weights[2] = bary[2];
        count = 3u;
    }

    sb->is_sleeping = false;
    sb->calm_time = 0.0f;

    const double max_dv = 25.0;
    for (uint32_t k = 0u; k < count; ++k) {
        const uint32_t ni = nodes[k];
        if (ni >= sb->nodes.count) continue;
        const double inv_m = (double)sb->nodes.inv_mass[ni];
        if (!(inv_m > 0.0) || !(weights[k] > 0.0)) continue;
        double dv[3] = {
            impulse_ws[0] * weights[k] * inv_m,
            impulse_ws[1] * weights[k] * inv_m,
            impulse_ws[2] * weights[k] * inv_m
        };
        const double dv_mag = sqrt(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]);
        if (dv_mag > max_dv) {
            const double s = max_dv / dv_mag;
            dv[0] *= s; dv[1] *= s; dv[2] *= s;
        }
        sb->nodes.vel_x[ni] = ivp_soft_canon_f32(sb->nodes.vel_x[ni] + (float)dv[0]);
        sb->nodes.vel_y[ni] = ivp_soft_canon_f32(sb->nodes.vel_y[ni] + (float)dv[1]);
        sb->nodes.vel_z[ni] = ivp_soft_canon_f32(sb->nodes.vel_z[ni] + (float)dv[2]);
    }
}

uint64_t ivp_soft_system_hash_body(const ivp_environment_t *env,
                                   ivp_softbody_handle_t handle,
                                   uint64_t seed)
{
    const ivp_softbody_inst_t *sb = soft_lookup(env, handle);
    if (!sb) return seed;
    uint64_t h = seed;
    h = soft_fnv_bytes(h, &sb->nodes.count, sizeof(sb->nodes.count));
    h = soft_fnv_bytes(h, &sb->tear_count, sizeof(sb->tear_count));
    h = soft_fnv_bytes(h, &sb->broken_anchor_count, sizeof(sb->broken_anchor_count));
    const uint8_t sl = sb->is_sleeping ? 1u : 0u;
    h = soft_fnv_bytes(h, &sl, sizeof(sl));
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        h = soft_fnv_double(h, (double)sb->nodes.pos_x[i]);
        h = soft_fnv_double(h, (double)sb->nodes.pos_y[i]);
        h = soft_fnv_double(h, (double)sb->nodes.pos_z[i]);
        h = soft_fnv_float(h, sb->nodes.vel_x[i]);
        h = soft_fnv_float(h, sb->nodes.vel_y[i]);
        h = soft_fnv_float(h, sb->nodes.vel_z[i]);
    }
    return h;
}

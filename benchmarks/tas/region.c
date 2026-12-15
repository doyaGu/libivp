/* Single-worker physics control for the Ballance DFS experiment. */
#include "undo.h"
#include "ivp_test_scene.h"
#include <ivp/base/ivp_memory_region.h>
#include <stdio.h>
#include <time.h>

#define REQUIRE(x) do { if (!(x)) { fprintf(stderr, "failed: %s\n", #x); exit(1); } } while (0)
enum { LEVELS = 4, EDGES = 340, ROUNDS = 15 };

typedef struct {
    ivp_memory_region_t *region;
    ivp_environment_t *env;
    ivp_object_t *ball;
    tas_log_t *log;
    bool verify;
    size_t visited;
    ivp_vec3r_t positions[EDGES], speeds[EDGES];
} search_t;

static void visit(search_t *s, int depth, int steps)
{
    ivp_memory_region_t *r = s->region;
    const size_t size = ivp_memory_region_used(r);
    ivp_memory_image_info_t info;
    ivp_memory_checkpoint_t *checkpoint = NULL;
    if (s->log) {
        unsigned char *dst = tas_begin(s->log, size);
        REQUIRE(dst && ivp_memory_region_export(r, dst, size, &info) == IVP_OK);
        REQUIRE(tas_push(s->log, size));
    } else {
        checkpoint = ivp_memory_region_checkpoint(r, NULL, NULL);
        REQUIRE(checkpoint);
    }
    unsigned char *before = NULL, *after = NULL;
    if (s->verify) {
        before = malloc(size);
        after = malloc(size);
        ivp_memory_image_info_t saved;
        REQUIRE(before && after && ivp_memory_region_export(r, before, size, &saved) == IVP_OK);
    }
    for (int key = 0; key < 4; ++key) {
        ivp_vec3r_t push = ivp_vec3r((key & 1) ? IVP_REAL(0.3) : IVP_REAL(-0.3), 0,
                                     (key & 2) ? IVP_REAL(0.3) : IVP_REAL(-0.3));
        ivp_object_async_add_speed_ws(s->ball, &push);
        for (int i = 0; i < steps; ++i) ivp_environment_simulate_one_psi(s->env);
        REQUIRE(s->visited < EDGES);
        ivp_object_get_position(s->ball, &s->positions[s->visited]);
        ivp_object_get_speed(s->ball, &s->speeds[s->visited++]);
        if (depth > 1) visit(s, depth - 1, steps);
        if (s->log) {
            REQUIRE(ivp_memory_region_import(r, info, tas_top(s->log), size) == IVP_OK);
        } else {
            REQUIRE(ivp_memory_region_restore(r, checkpoint) == IVP_OK);
        }
        if (s->verify) {
            ivp_memory_image_info_t restored;
            REQUIRE(ivp_memory_region_export(r, after, size, &restored) == IVP_OK);
            REQUIRE(restored.size == size && !memcmp(before, after, size));
        }
    }
    free(before);
    free(after);
    if (s->log) tas_pop(s->log);
    else ivp_memory_checkpoint_destroy(checkpoint);
}

static int compare_time(const void *a, const void *b)
{
    clock_t x = *(const clock_t *)a, y = *(const clock_t *)b;
    return (x > y) - (x < y);
}

static void measure(search_t *s, int steps)
{
    tas_log_t sparse = {.sparse = true}, dense = {0};
    tas_log_t *logs[] = {NULL, &sparse, &dense};
    clock_t elapsed[3][ROUNDS];
    ivp_vec3r_t reference[EDGES], speeds[EDGES];
    for (int round = -1; round < ROUNDS; ++round) {
        s->verify = round < 0;
        for (int i = 0; i < 3; ++i) {
            int mode = (round + 1 + i) % 3;
            s->log = logs[mode];
            s->visited = 0;
            clock_t start = clock();
            visit(s, LEVELS, steps);
            clock_t duration = clock() - start;
            REQUIRE(s->visited == EDGES && !ivp_memory_region_failures(s->region));
            if (round >= 0) elapsed[mode][round] = duration;
            if (round == -1 && mode == 0) {
                memcpy(reference, s->positions, sizeof(reference));
                memcpy(speeds, s->speeds, sizeof(speeds));
            }
            for (int j = 0; j < EDGES; ++j) {
                REQUIRE(!memcmp(reference[j].k, s->positions[j].k, 3 * sizeof(ivp_real_t)));
                REQUIRE(!memcmp(speeds[j].k, s->speeds[j].k, 3 * sizeof(ivp_real_t)));
            }
        }
    }
    /* Compare leaves, since the last-PSI position lags an async push. */
    const int leaf = LEVELS - 1;
    REQUIRE(memcmp(reference[leaf].k, reference[leaf + EDGES / 4].k, 3 * sizeof(ivp_real_t)));
    printf("%d", steps);
    for (int i = 0; i < 3; ++i) {
        qsort(elapsed[i], ROUNDS, sizeof(clock_t), compare_time);
        printf(",%.3f", 1000.0 * (double)elapsed[i][ROUNDS / 2] / CLOCKS_PER_SEC);
    }
    printf(",%zu,%zu\n", tas_capacity(&sparse), tas_capacity(&dense));
    tas_destroy(&sparse);
    tas_destroy(&dense);
    s->log = NULL;
}

/* Exercise partial blocks and large -> small -> large transitions that a
 * growing arena will not normally produce on one path. */
static void check_log(bool sparse)
{
    tas_log_t log = {.sparse = sparse};
    const size_t sizes[] = {8193, 17, 513, 256};
    unsigned char expected[4][8193];
    for (size_t i = 0; i < TAS_DEPTH; ++i) {
        size_t j = i % 4u;
        memset(expected[j], (int)j, sizes[j]);
        unsigned char *dst = tas_begin(&log, sizes[j]);
        REQUIRE(dst);
        memcpy(dst, expected[j], sizes[j]);
        REQUIRE(tas_push(&log, sizes[j]));
    }
    REQUIRE(!tas_begin(&log, 1u));
    while (log.depth) {
        size_t j = (log.depth - 1u) % 4u;
        REQUIRE(!memcmp(tas_top(&log), expected[j], sizes[j]));
        tas_pop(&log);
    }
    REQUIRE(!tas_top(&log));
    tas_destroy(&log);
}

int main(void)
{
    check_log(true);
    check_log(false);
    search_t s = {0};
    s.region = ivp_memory_region_create(0, NULL);
    REQUIRE(s.region);
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.allocator = (ivp_allocator_t *)ivp_memory_region_allocator(s.region);
    cfg.disable_performance_counter = true;
    s.env = ivp_environment_create(&cfg);
    ivp_test_scene_assets_t assets;
    REQUIRE(s.env && ivp_test_scene_assets_init(&assets));
    REQUIRE(ivp_test_scene_ground(s.env, &assets));
    s.ball = ivp_test_scene_body(s.env, &assets, NULL, 0, 1.0, 0, true);
    REQUIRE(s.ball);
    for (int i = 0; i < 8; ++i)
        REQUIRE(ivp_test_scene_body(s.env, &assets, &assets.cube_surman.base,
                                    (i % 4) * 2.0 - 3.0, 1.0, i < 4 ? -2.0 : 2.0, false));
    for (int i = 0; i < 40; ++i) ivp_environment_simulate_one_psi(s.env);
    puts("steps,checkpoint_ms,undo_ms,dense_ms,undo_capacity,dense_capacity");
    measure(&s, 1);
    measure(&s, 8);
    measure(&s, 30);
    ivp_environment_destroy(s.env);
    ivp_memory_region_destroy(s.region);
    ivp_test_scene_assets_destroy(&assets);
    return 0;
}

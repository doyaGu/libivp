/* test_qbvh.c — Unit, exact-parity, and performance tests for 4-way QBVH. */
#if !defined(_WIN32) && !defined(__APPLE__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 199309L
#endif
#include "ivp_test.h"

#include <ivp/base/ivp_allocator.h>
#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_qbvh.h>
#include <ivp/geometry/ivp_surman.h>

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <time.h>
#endif

static int64_t qbvh_now_ns(void)
{
#ifdef _WIN32
    LARGE_INTEGER freq, cnt;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&cnt);
    return (int64_t)((double)cnt.QuadPart * 1000000000.0 / (double)freq.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * INT64_C(1000000000) + (int64_t)ts.tv_nsec;
#endif
}

typedef struct ledge_list {
    const ivp_compact_ledge_t **items;
    size_t count;
    size_t capacity;
} ledge_list_t;

static void list_push(void *ctx, const ivp_compact_ledge_t *ledge)
{
    ledge_list_t *list = (ledge_list_t *)ctx;
    if (list->count == list->capacity) {
        size_t next_cap = list->capacity ? list->capacity * 2u : 64u;
        const ivp_compact_ledge_t **next =
            (const ivp_compact_ledge_t **)realloc(
                list->items, next_cap * sizeof(*next));
        if (!next) abort();
        list->items = next;
        list->capacity = next_cap;
    }
    list->items[list->count++] = ledge;
}

static uint64_t rng_next(uint64_t *state)
{
    uint64_t x = *state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    return x * UINT64_C(2685821657736338717);
}

static double rng_uniform(uint64_t *state, double lo, double hi)
{
    double u = (double)(rng_next(state) >> 11) * (1.0 / 9007199254740992.0);
    return lo + (hi - lo) * u;
}

/* Build a realistic Ballance-style concave grid of 2-triangle quads + boxes. */
static ivp_compact_surface_t *build_grid_surface(int nx, int nz,
                                                 bool with_root_hull)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);

    int total = nx * nz * 2;
    ivp_compact_ledge_t **owned =
        (ivp_compact_ledge_t **)calloc((size_t)total, sizeof(*owned));
    if (!owned) return NULL;
    int count = 0;

    for (int ix = 0; ix < nx; ++ix) {
        for (int iz = 0; iz < nz; ++iz) {
            float x0 = (float)ix * 2.0f;
            float z0 = (float)iz * 2.0f;
            float y0 = 0.25f * sinf(x0 * 0.3f) * cosf(z0 * 0.3f);
            float y1 = 0.25f * sinf((x0 + 2.0f) * 0.3f) * cosf((z0 + 2.0f) * 0.3f);
            ivp_vec3f_t tri0[3] = {
                {{x0, y0, z0}},
                {{x0 + 2.0f, y0, z0}},
                {{x0 + 2.0f, y1, z0 + 2.0f}}
            };
            ivp_vec3f_t tri1[3] = {
                {{x0, y0, z0}},
                {{x0 + 2.0f, y1, z0 + 2.0f}},
                {{x0, y1, z0 + 2.0f}}
            };
            owned[count] = ivp_build_convex_ledge(alloc, tri0, 3);
            if (owned[count]) ivp_ledge_soup_add(&soup, owned[count++]);
            owned[count] = ivp_build_convex_ledge(alloc, tri1, 3);
            if (owned[count]) ivp_ledge_soup_add(&soup, owned[count++]);
        }
    }

    ivp_ledge_soup_template_t templ;
    ivp_ledge_soup_template_init(&templ);
    templ.build_root_convex_hull = with_root_hull;
    ivp_compact_surface_t *surface = ivp_ledge_soup_compile_ex(&soup, &templ);
    ivp_ledge_soup_destroy(&soup);

    for (int i = 0; i < count; ++i) {
        ivp_compact_ledge_free(alloc, owned[i]);
    }
    free(owned);
    return surface;
}

IVP_TEST(qbvh_single_convex_exact)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_surface_t *box = ivp_build_box_surface(alloc, 1.0f, 1.0f, 1.0f);
    IVP_ASSERT_TRUE(box != NULL);

    ivp_qbvh_t *qbvh = ivp_qbvh_build(box, alloc);
    IVP_ASSERT_TRUE(qbvh != NULL);
    IVP_ASSERT_EQ(ivp_qbvh_node_count(qbvh), 0u);

    ledge_list_t ref = {0}, fast = {0};
    double pos_hit[3] = {0.2, 0.3, -0.4};
    double pos_miss[3] = {10.0, 0.0, 0.0};

    ivp_surman_polygon_surface_ledges_within_radius(box, pos_hit, 0.5, NULL, list_push, &ref);
    ivp_qbvh_query_ledges_within_radius(qbvh, pos_hit, 0.5, NULL, list_push, &fast);
    IVP_ASSERT_EQ(ref.count, fast.count);
    IVP_ASSERT_EQ(ref.count, 1u);
    IVP_ASSERT_EQ(ref.items[0], fast.items[0]);

    ref.count = 0;
    fast.count = 0;
    ivp_surman_polygon_surface_ledges_within_radius(box, pos_miss, 0.5, NULL, list_push, &ref);
    ivp_qbvh_query_ledges_within_radius(qbvh, pos_miss, 0.5, NULL, list_push, &fast);
    IVP_ASSERT_EQ(ref.count, 0u);
    IVP_ASSERT_EQ(fast.count, 0u);

    free(ref.items);
    free(fast.items);
    ivp_qbvh_destroy(qbvh, alloc);
    ivp_compact_surface_free(alloc, box);
}

IVP_TEST(qbvh_concave_mesh_exact_order_and_boundary)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_surface_t *surface = build_grid_surface(16, 16, false);
    IVP_ASSERT_TRUE(surface != NULL);

    ivp_qbvh_t *qbvh = ivp_qbvh_build(surface, alloc);
    IVP_ASSERT_TRUE(qbvh != NULL);
    IVP_ASSERT_TRUE(ivp_qbvh_node_count(qbvh) > 0u);
    IVP_ASSERT_TRUE(ivp_qbvh_memory_bytes(qbvh) > 0u);

    ledge_list_t ref = {0}, fast = {0};
    uint64_t seed = UINT64_C(0x9e3779b97f4a7c15);

    /* 2,000 randomized sphere queries (tight, boundary, grazing, misses, zero radius). */
    for (int q = 0; q < 2000; ++q) {
        double pos[3] = {
            rng_uniform(&seed, -5.0, 37.0),
            rng_uniform(&seed, -3.0, 3.0),
            rng_uniform(&seed, -5.0, 37.0)
        };
        double radius = (q % 20 == 0) ? 0.0 : rng_uniform(&seed, 0.01, 4.5);

        ref.count = 0;
        fast.count = 0;
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, pos, radius, NULL, list_push, &ref);
        ivp_qbvh_query_ledges_within_radius(
            qbvh, pos, radius, NULL, list_push, &fast);

        IVP_ASSERT_EQ(fast.count, ref.count);
        for (size_t i = 0; i < ref.count; ++i) {
            IVP_ASSERT_EQ(fast.items[i], ref.items[i]);
        }
    }

    /* Non-finite and negative radii must safely fall back and match exactly. */
    double special_pos[3] = {10.0, 0.0, 10.0};
    double nan_pos[3] = {NAN, 0.0, 10.0};
    ref.count = 0;
    fast.count = 0;
    ivp_surman_polygon_surface_ledges_within_radius(
        surface, special_pos, -1.0, NULL, list_push, &ref);
    ivp_qbvh_query_ledges_within_radius(
        qbvh, special_pos, -1.0, NULL, list_push, &fast);
    IVP_ASSERT_EQ(fast.count, ref.count);

    ref.count = 0;
    fast.count = 0;
    ivp_surman_polygon_surface_ledges_within_radius(
        surface, nan_pos, 1.0, NULL, list_push, &ref);
    ivp_qbvh_query_ledges_within_radius(
        qbvh, nan_pos, 1.0, NULL, list_push, &fast);
    IVP_ASSERT_EQ(fast.count, ref.count);

    free(ref.items);
    free(fast.items);
    ivp_qbvh_destroy(qbvh, alloc);
    ivp_compact_surface_free(alloc, surface);
}

IVP_TEST(qbvh_compound_root_hull_and_surman_simulation_parity)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_surface_t *surface = build_grid_surface(8, 8, true);
    IVP_ASSERT_TRUE(surface != NULL);

    ivp_qbvh_t *qbvh = ivp_qbvh_build(surface, alloc);
    IVP_ASSERT_TRUE(qbvh != NULL);

    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surface);
    const ivp_compact_ledge_t *root_hull = ivp_ledgetree_get_compact_hull(root);
    IVP_ASSERT_TRUE(root_hull != NULL);

    ledge_list_t ref = {0}, fast = {0};
    uint64_t seed = UINT64_C(0x123456789abcdef1);
    for (int q = 0; q < 500; ++q) {
        double pos[3] = {
            rng_uniform(&seed, -2.0, 18.0),
            rng_uniform(&seed, -2.0, 2.0),
            rng_uniform(&seed, -2.0, 18.0)
        };
        double radius = rng_uniform(&seed, 0.1, 3.0);

        /* Both root_ledge == NULL (returns root hull) and root_ledge == root_hull
         * (expands below root hull) must match 100% in count and order. */
        ref.count = 0;
        fast.count = 0;
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, pos, radius, NULL, list_push, &ref);
        ivp_qbvh_query_ledges_within_radius(
            qbvh, pos, radius, NULL, list_push, &fast);
        IVP_ASSERT_EQ(fast.count, ref.count);
        for (size_t i = 0; i < ref.count; ++i) {
            IVP_ASSERT_EQ(fast.items[i], ref.items[i]);
        }

        ref.count = 0;
        fast.count = 0;
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, pos, radius, root_hull, list_push, &ref);
        ivp_qbvh_query_ledges_within_radius(
            qbvh, pos, radius, root_hull, list_push, &fast);
        IVP_ASSERT_EQ(fast.count, ref.count);
        for (size_t i = 0; i < ref.count; ++i) {
            IVP_ASSERT_EQ(fast.items[i], ref.items[i]);
        }
    }

    /* Full physics simulation parity: ball rolling on concave surface with vs
     * without QBVH attached must produce bit-identical final poses and velocities. */
    ivp_compact_surface_t *track = build_grid_surface(10, 10, false);
    IVP_ASSERT_TRUE(track != NULL);
    ivp_qbvh_t *track_qbvh = ivp_qbvh_build(track, alloc);
    IVP_ASSERT_TRUE(track_qbvh != NULL);

    ivp_vec3r_t final_pos[2];
    ivp_vec3r_t final_vel[2];
    ivp_vec3f_t final_rot[2];

    for (int mode = 0; mode < 2; ++mode) {
        ivp_environment_config_t cfg;
        ivp_environment_config_init(&cfg);
        ivp_environment_t *env = ivp_environment_create(&cfg);
        IVP_ASSERT_TRUE(env != NULL);

        ivp_surman_polygon_t track_sm;
        ivp_surman_polygon_init(&track_sm, track);
        if (mode == 1) ivp_surman_polygon_set_qbvh(&track_sm, track_qbvh);

        ivp_object_template_t floor_tmpl;
        ivp_object_template_init(&floor_tmpl);
        floor_tmpl.type = IVP_OBJECT_POLYGON;
        floor_tmpl.physical_unmoveable = true;
        floor_tmpl.mass = 1.0;
        IVP_ASSERT_TRUE(ivp_environment_create_object(env, &floor_tmpl, &track_sm.base) != NULL);

        ivp_surman_ball_t ball_sm;
        ivp_surman_ball_init(&ball_sm, 0.5f);
        ivp_object_template_t ball_tmpl;
        ivp_object_template_init(&ball_tmpl);
        ball_tmpl.type = IVP_OBJECT_BALL;
        ball_tmpl.mass = 2.0;
        ball_tmpl.ball_radius = 0.5;
        ball_tmpl.position = ivp_vec3r(3.0, -2.0, 3.0);
        ivp_object_t *ball = ivp_environment_create_object(env, &ball_tmpl, &ball_sm.base);
        IVP_ASSERT_TRUE(ball != NULL);

        ivp_vec3f_t origin_cs = ivp_vec3f(0.0f, 0.0f, 0.0f);
        ivp_vec3f_t push_ws = ivp_vec3f(4.5f, 0.0f, 2.25f);
        ivp_core_async_push_core(ball->physical_core, &origin_cs, &push_ws, &push_ws);

        for (int step = 0; step < 180; ++step) {
            ivp_environment_simulate_dtime(env, 1.0 / 60.0);
        }
        ivp_object_get_position(ball, &final_pos[mode]);
        ivp_object_get_speed(ball, &final_vel[mode]);
        ivp_object_get_rot_speed(ball, &final_rot[mode]);
        ivp_environment_destroy(env);
    }

    IVP_ASSERT_EQ(memcmp(final_pos[0].k, final_pos[1].k, sizeof(final_pos[0].k)), 0);
    IVP_ASSERT_EQ(memcmp(final_vel[0].k, final_vel[1].k, sizeof(final_vel[0].k)), 0);
    IVP_ASSERT_EQ(memcmp(final_rot[0].k, final_rot[1].k, sizeof(final_rot[0].k)), 0);

    free(ref.items);
    free(fast.items);
    ivp_qbvh_destroy(track_qbvh, alloc);
    ivp_compact_surface_free(alloc, track);
    ivp_qbvh_destroy(qbvh, alloc);
    ivp_compact_surface_free(alloc, surface);
}

static void count_ledge_cb(void *ctx, const ivp_compact_ledge_t *ledge)
{
    (void)ledge;
    (*(size_t *)ctx)++;
}

IVP_TEST(qbvh_large_mesh_parity_and_throughput)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_surface_t *surface = build_grid_surface(32, 32, false);
    IVP_ASSERT_TRUE(surface != NULL);

    ivp_qbvh_t *qbvh = ivp_qbvh_build(surface, alloc);
    IVP_ASSERT_TRUE(qbvh != NULL);

    enum { NQ = 16384 };
    double (*queries)[4] = (double (*)[4])malloc((size_t)NQ * sizeof(*queries));
    IVP_ASSERT_TRUE(queries != NULL);
    uint64_t seed = UINT64_C(0x517cc1b727220a95);
    for (int i = 0; i < NQ; ++i) {
        queries[i][0] = rng_uniform(&seed, -2.0, 66.0);
        queries[i][1] = rng_uniform(&seed, -1.5, 1.5);
        queries[i][2] = rng_uniform(&seed, -2.0, 66.0);
        queries[i][3] = rng_uniform(&seed, 0.2, 1.5);
    }

    /* Warmup CPU frequency & caches before timing. */
    size_t warm = 0;
    for (int i = 0; i < 2048; ++i) {
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, queries[i], queries[i][3], NULL, count_ledge_cb, &warm);
        ivp_qbvh_query_ledges_within_radius(
            qbvh, queries[i], queries[i][3], NULL, count_ledge_cb, &warm);
    }

    size_t ref_hits = 0, qbvh_hits = 0;
    int64_t t0 = qbvh_now_ns();
    for (int i = 0; i < NQ; ++i) {
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, queries[i], queries[i][3], NULL, count_ledge_cb, &ref_hits);
    }
    int64_t t1 = qbvh_now_ns();
    for (int i = 0; i < NQ; ++i) {
        ivp_qbvh_query_ledges_within_radius(
            qbvh, queries[i], queries[i][3], NULL, count_ledge_cb, &qbvh_hits);
    }
    int64_t t2 = qbvh_now_ns();

    IVP_ASSERT_EQ(qbvh_hits, ref_hits);
    double ref_ns = (double)(t1 - t0) / (double)NQ;
    double qbvh_ns = (double)(t2 - t1) / (double)NQ;
    printf("  [2048 ledges, %u qnodes, %zu B, %d queries] binary=%.1f ns/q, qbvh=%.1f ns/q (%.2fx, hits=%zu)\n",
           ivp_qbvh_node_count(qbvh), ivp_qbvh_memory_bytes(qbvh),
           NQ, ref_ns, qbvh_ns, ref_ns / (qbvh_ns > 0.0 ? qbvh_ns : 1.0), qbvh_hits);

    /* Also test small-radius near-surface queries (typical ball/hull radius). */
    for (int i = 0; i < NQ; ++i) {
        queries[i][0] = rng_uniform(&seed, 0.0, 64.0);
        queries[i][1] = rng_uniform(&seed, 0.3, 1.2);
        queries[i][2] = rng_uniform(&seed, 0.0, 64.0);
        queries[i][3] = 0.25;
    }
    size_t ref_miss_hits = 0, qbvh_miss_hits = 0;
    int64_t t3 = qbvh_now_ns();
    for (int i = 0; i < NQ; ++i) {
        ivp_surman_polygon_surface_ledges_within_radius(
            surface, queries[i], queries[i][3], NULL, count_ledge_cb, &ref_miss_hits);
    }
    int64_t t4 = qbvh_now_ns();
    for (int i = 0; i < NQ; ++i) {
        ivp_qbvh_query_ledges_within_radius(
            qbvh, queries[i], queries[i][3], NULL, count_ledge_cb, &qbvh_miss_hits);
    }
    int64_t t5 = qbvh_now_ns();
    IVP_ASSERT_EQ(qbvh_miss_hits, ref_miss_hits);
    double ref_ns2 = (double)(t4 - t3) / (double)NQ;
    double qbvh_ns2 = (double)(t5 - t4) / (double)NQ;
    printf("  [2048 ledges, r=0.25 near-surf] binary=%.1f ns/q, qbvh=%.1f ns/q (%.2fx, hits=%zu)\n",
           ref_ns2, qbvh_ns2, ref_ns2 / (qbvh_ns2 > 0.0 ? qbvh_ns2 : 1.0), qbvh_miss_hits);

    free(queries);
    ivp_qbvh_destroy(qbvh, alloc);
    ivp_compact_surface_free(alloc, surface);
}

int main(void)
{
    IVP_REGISTER(qbvh_single_convex_exact);
    IVP_REGISTER(qbvh_concave_mesh_exact_order_and_boundary);
    IVP_REGISTER(qbvh_compound_root_hull_and_surman_simulation_parity);
    IVP_REGISTER(qbvh_large_mesh_parity_and_throughput);
    IVP_RUN_ALL();
}

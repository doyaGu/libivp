/* Measure the world snapshot API independently of the solver benchmarks. */
#if !defined(_WIN32) && !defined(__APPLE__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 199309L
#endif
#include <ivp/dynamics/ivp_world.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

static int64_t now_ns(void)
{
#ifdef _WIN32
    LARGE_INTEGER frequency, counter;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return (int64_t)((double)counter.QuadPart * 1.0e9 / (double)frequency.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * INT64_C(1000000000) + ts.tv_nsec;
#endif
}

static int compare_ns(const void *a, const void *b)
{
    const int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "world benchmark failed at line %d: %s\n", __LINE__, #expr); \
    exit(EXIT_FAILURE); \
} } while (0)

static void measure(int count)
{
    ivp_result_t res;
    ivp_world_t *world = ivp_world_create(NULL, &res);
    ivp_world_t *peer = ivp_world_create(NULL, &res);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.5), &res);
    ivp_shape_t *floor = ivp_shape_create_ball(IVP_REAL(60.0), &res);
    CHECK(world && peer && ball && floor);
    ivp_body_desc_t body;
    ivp_body_desc_init(&body);
    body.shape = floor;
    body.unmovable = true;
    body.position = ivp_vec3r(0, 60, 0);
    ivp_world_create_body(world, &body, &res);
    CHECK(res == IVP_OK);
    ivp_body_desc_init(&body);
    body.shape = ball;
    for (int i = 0; i < count; ++i) {
        body.client_id = (uint64_t)i + 1u;
        body.position = ivp_vec3r((i % 12 - 5) * IVP_REAL(1.2), -5, (i / 12 - 4) * IVP_REAL(1.2));
        ivp_world_create_body(world, &body, &res);
        CHECK(res == IVP_OK);
    }
    for (int i = 0; i < 10; ++i) CHECK(ivp_world_step_psi(world) == IVP_OK);
    ivp_world_snapshot_t *parent = ivp_world_capture(world, &res);
    CHECK(parent);
    const bool portable = ivp_world_snapshot_is_portable(parent);

    enum { STEP, CAPTURE, MATCH, REPEAT, RESTORE, XRESTORE, BRANCH, METRICS, N = 51 };
    int64_t times[METRICS][N];
    size_t shared = 0u, total = 0u;
    for (int i = -5; i < N; ++i) {
        int64_t sample[METRICS] = {0};
        int64_t start = now_ns();
        CHECK(ivp_world_step_psi(world) == IVP_OK);
        sample[STEP] = now_ns() - start;
        start = now_ns();
        ivp_world_snapshot_t *snap = ivp_world_capture(world, &res);
        sample[CAPTURE] = now_ns() - start;
        CHECK(snap);
        ivp_world_snapshot_release(parent);
        parent = snap;
        ivp_world_snapshot_stats_t stats;
        ivp_world_snapshot_get_stats(snap, &stats);
        start = now_ns();
        CHECK(ivp_world_matches_snapshot(world, snap));
        sample[MATCH] = now_ns() - start;
        start = now_ns();
        ivp_world_snapshot_t *same = ivp_world_capture(world, &res);
        sample[REPEAT] = now_ns() - start;
        CHECK(same);
        ivp_world_snapshot_release(same);

        if (portable) {
            start = now_ns();
            CHECK(ivp_world_restore(peer, snap) == IVP_OK);
            sample[XRESTORE] = now_ns() - start;
            CHECK(ivp_world_matches_snapshot(peer, snap));
            CHECK(ivp_world_step_psi(peer) == IVP_OK);
            start = now_ns();
            ivp_world_snapshot_t *child = ivp_world_capture(peer, &res);
            sample[BRANCH] = now_ns() - start;
            CHECK(child);
            ivp_world_snapshot_release(child);
        }
        start = now_ns();
        CHECK(ivp_world_restore(world, snap) == IVP_OK);
        sample[RESTORE] = now_ns() - start;
        if (i >= 0) {
            for (int k = 0; k < METRICS; ++k) times[k][i] = sample[k];
            shared += stats.shared_pages;
            total += stats.total_pages;
        }
    }
    printf("%d,%.1f,%.1f", count, (double)ivp_world_memory_used(world) / 1024.0,
           100.0 * (double)shared / (double)total);
    for (int k = 0; k < METRICS; ++k) {
        qsort(times[k], N, sizeof(int64_t), compare_ns);
        if (!portable && k >= XRESTORE) printf(",NA");
        else printf(",%.2f", (double)times[k][N / 2] / 1000.0);
    }
    puts("");
    ivp_world_snapshot_release(parent);
    ivp_world_destroy(peer);
    ivp_world_destroy(world);
    ivp_shape_release(floor);
    ivp_shape_release(ball);
}

int main(void)
{
    puts("balls,arena_KiB,shared_pct,step_us,capture_us,match_us,repeat_us,restore_us,xrestore_us,branch_us");
    measure(8);
    measure(30);
    measure(120);
    return 0;
}

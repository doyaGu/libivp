/* ivp_ledgetree_query_internal.h -- Shared binary compact-ledgetree traversal
 * and ray-AABB slab helpers used by mutable tiles, spatial queries, and bus.
 */
#ifndef IVP_LEDGETREE_QUERY_INTERNAL_H
#define IVP_LEDGETREE_QUERY_INTERNAL_H

#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/geometry/ivp_surman.h>

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

static inline bool ivp_ray_hits_aabb_os(const double ro[3],
                                        const double rd[3],
                                        double max_d,
                                        const double bmin[3],
                                        const double bmax[3])
{
    double tmin = 0.0;
    double tmax = max_d;
    for (int k = 0; k < 3; ++k) {
        if (fabs(rd[k]) < 1.0e-12) {
            if (ro[k] < bmin[k] - 1.0e-6 || ro[k] > bmax[k] + 1.0e-6) return false;
        } else {
            const double inv = 1.0 / rd[k];
            double t0 = (bmin[k] - ro[k]) * inv;
            double t1 = (bmax[k] - ro[k]) * inv;
            if (t0 > t1) {
                const double tmp = t0;
                t0 = t1;
                t1 = tmp;
            }
            if (t0 > tmin) tmin = t0;
            if (t1 < tmax) tmax = t1;
            if (tmin > tmax + 1.0e-9) return false;
        }
    }
    return tmax >= -1.0e-9 && tmin <= max_d + 1.0e-9;
}

static inline void ivp_ledgetree_walk_terminal(const ivp_compact_ledgetree_node_t *root,
                                               ivp_surman_ledge_fn fn,
                                               void *ctx)
{
    if (!root || !fn) return;
    const ivp_compact_ledgetree_node_t *stack[128];
    uint32_t sp = 0u;
    stack[sp++] = root;
    while (sp > 0u) {
        const ivp_compact_ledgetree_node_t *cur = stack[--sp];
        if (ivp_ledgetree_is_terminal(cur)) {
            fn(ctx, ivp_ledgetree_get_compact_ledge(cur));
            continue;
        }
        if (sp + 2u <= 128u) {
            stack[sp++] = ivp_ledgetree_right_son(cur);
            stack[sp++] = ivp_ledgetree_left_son(cur);
        }
    }
}

static inline void ivp_ledgetree_collect_aabb_os(const ivp_compact_ledgetree_node_t *root,
                                                 const double bmin_os[3],
                                                 const double bmax_os[3],
                                                 ivp_surman_ledge_fn add_fn,
                                                 void *ctx)
{
    if (!root || !add_fn) return;
    const double step = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const ivp_compact_ledgetree_node_t *stack[128];
    uint32_t sp = 0u;
    stack[sp++] = root;
    while (sp > 0u) {
        const ivp_compact_ledgetree_node_t *node = stack[--sp];
        const double work2 = step * (double)node->radius;
        const double ex = (double)node->box_sizes[0] * work2;
        const double ey = (double)node->box_sizes[1] * work2;
        const double ez = (double)node->box_sizes[2] * work2;
        if ((double)node->center[0] + ex < bmin_os[0] || (double)node->center[0] - ex > bmax_os[0] ||
            (double)node->center[1] + ey < bmin_os[1] || (double)node->center[1] - ey > bmax_os[1] ||
            (double)node->center[2] + ez < bmin_os[2] || (double)node->center[2] - ez > bmax_os[2]) {
            continue;
        }
        if (ivp_ledgetree_is_terminal(node)) {
            add_fn(ctx, ivp_ledgetree_get_compact_ledge(node));
            continue;
        }
        if (sp + 2u <= 128u) {
            stack[sp++] = ivp_ledgetree_right_son(node);
            stack[sp++] = ivp_ledgetree_left_son(node);
        }
    }
}

#endif /* IVP_LEDGETREE_QUERY_INTERNAL_H */

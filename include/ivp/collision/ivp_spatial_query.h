/* ivp_spatial_query.h -- Complete AT-synchronized spatial query suite
 *
 * Provides strictly read-only, deterministic, stack-allocated spatial queries
 * against both rigid bodies (Ball, Polygon, Trimesh, analytic Capsule,
 * analytic Cylinder) and AT-interpolated softbodies (Tet, Cloth, Cosserat Rod):
 *
 *   - ivp_environment_raycast_at       : exact raycast at arbitrary at_time
 *   - ivp_environment_shapecast_at     : exact linear convex sweep (GJK-TOI)
 *   - ivp_environment_collide_shape_at : exact GJK+EPA penetration depth query
 *   - ivp_environment_overlap_aabb_at  : deterministic AABB broadphase overlap
 *
 * Leaves legacy ivp_ray_solver.h and ivp_sphere_solver.h untouched to preserve
 * 0-ULP reference parity.
 */
#ifndef IVP_SPATIAL_QUERY_H
#define IVP_SPATIAL_QUERY_H

#ifndef IVP_ENABLE_SOFTBODY
#define IVP_ENABLE_SOFTBODY 1
#endif

#ifndef IVP_ENABLE_CHARACTER
#define IVP_ENABLE_CHARACTER 1
#endif

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_time.h>
#include <ivp/base/ivp_types.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/math/ivp_quat.h>
#include <ivp/math/ivp_transform.h>
#include <ivp/math/ivp_vec3.h>
#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

struct ivp_environment;
struct ivp_object;

#if IVP_ENABLE_CHARACTER
typedef struct ivp_character_handle {
    uint32_t slot;
    uint32_t generation;
} ivp_character_handle_t;

static inline ivp_character_handle_t ivp_character_handle_invalid(void)
{
    ivp_character_handle_t h;
    h.slot = UINT32_MAX;
    h.generation = 0u;
    return h;
}

static inline bool ivp_character_handle_is_valid(ivp_character_handle_t h)
{
    return h.slot != UINT32_MAX && h.generation != 0u;
}

static inline bool ivp_character_handle_eq(ivp_character_handle_t a,
                                           ivp_character_handle_t b)
{
    return a.slot == b.slot && a.generation == b.generation;
}
#endif

/* ── Convex query primitive ─────────────────────────────────────────────── */

typedef enum ivp_query_shape_kind {
    IVP_QUERY_SPHERE   = 0,
    IVP_QUERY_CAPSULE  = 1, /* local Y segment [-half_height, +half_height] + radius */
    IVP_QUERY_BOX      = 2, /* local half_extents[3] + optional convex_radius */
    IVP_QUERY_CYLINDER = 3, /* local Y cylinder outer (radius, half_height), edge rounding convex_radius */
    IVP_QUERY_LEDGE    = 4  /* borrowed ivp_compact_ledge_t* + optional convex_radius */
} ivp_query_shape_kind_t;

typedef struct ivp_query_shape {
    ivp_query_shape_kind_t     kind;
    ivp_real_t                 radius;          /* sphere / capsule / cylinder outer radius */
    ivp_real_t                 half_height;     /* capsule spine or cylinder outer half-height along local Y */
    ivp_vec3r_t                half_extents;    /* box half-extents */
    ivp_real_t                 convex_radius;   /* box/ledge expansion or cylinder edge rounding <= 0.49*min(R,H) */
    const ivp_compact_ledge_t *ledge;           /* borrowed convex ledge for IVP_QUERY_LEDGE */
} ivp_query_shape_t;

static inline ivp_query_shape_t ivp_query_shape_sphere(ivp_real_t radius)
{
    ivp_query_shape_t s;
    memset(&s, 0, sizeof(s));
    s.kind = IVP_QUERY_SPHERE;
    s.radius = radius;
    return s;
}

static inline ivp_query_shape_t ivp_query_shape_capsule(ivp_real_t radius,
                                                        ivp_real_t half_height)
{
    ivp_query_shape_t s;
    memset(&s, 0, sizeof(s));
    s.kind = IVP_QUERY_CAPSULE;
    s.radius = radius;
    s.half_height = half_height;
    return s;
}

static inline ivp_query_shape_t ivp_query_shape_box(ivp_real_t hx,
                                                    ivp_real_t hy,
                                                    ivp_real_t hz,
                                                    ivp_real_t convex_radius)
{
    ivp_query_shape_t s;
    memset(&s, 0, sizeof(s));
    s.kind = IVP_QUERY_BOX;
    s.half_extents = ivp_vec3r(hx, hy, hz);
    s.convex_radius = convex_radius;
    return s;
}

/* Rounded cylinder with outer radius `radius`, outer half-height `half_height`,
 * and edge chamfer radius `convex_radius` (clamped to <= 0.49*min(R,H)):
 * Minkowski sum of inner sharp cylinder (R - rc, H - rc) and sphere(rc). */
static inline ivp_query_shape_t ivp_query_shape_cylinder(ivp_real_t radius,
                                                         ivp_real_t half_height,
                                                         ivp_real_t convex_radius)
{
    ivp_query_shape_t s;
    memset(&s, 0, sizeof(s));
    s.kind = IVP_QUERY_CYLINDER;
    s.radius = radius;
    s.half_height = half_height;
    s.convex_radius = convex_radius;
    return s;
}

static inline ivp_query_shape_t ivp_query_shape_ledge(const ivp_compact_ledge_t *ledge,
                                                      ivp_real_t convex_radius)
{
    ivp_query_shape_t s;
    memset(&s, 0, sizeof(s));
    s.kind = IVP_QUERY_LEDGE;
    s.ledge = ledge;
    s.convex_radius = convex_radius;
    return s;
}

/* ── Query filter ───────────────────────────────────────────────────────── */

typedef enum ivp_spatial_query_flags {
    IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC = 1u << 0,
    IVP_SPATIAL_INCLUDE_RIGID_STATIC  = 1u << 1,
    IVP_SPATIAL_INCLUDE_PHANTOMS      = 1u << 2,
    IVP_SPATIAL_INCLUDE_SOFTBODIES    = 1u << 3,
    IVP_SPATIAL_INCLUDE_CHARACTERS    = 1u << 4,
    IVP_SPATIAL_DEFAULT_ALL           = (1u << 0) | (1u << 1) | (1u << 3) | (1u << 4)
} ivp_spatial_query_flags_t;

typedef struct ivp_spatial_filter {
    uint32_t                 flags;            /* ivp_spatial_query_flags_t bitmask */
    uint32_t                 layer_mask;       /* 0xFFFFFFFF = all layers */
    int                      collision_group;  /* non-zero skips same group */
    const struct ivp_object *ignore_object;    /* optional rigid object to skip */
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t    ignore_softbody;  /* optional softbody to skip */
#endif
#if IVP_ENABLE_CHARACTER
    ivp_character_handle_t   ignore_character; /* optional character to skip */
#endif
} ivp_spatial_filter_t;

static inline void ivp_spatial_filter_init(ivp_spatial_filter_t *f)
{
    if (!f) return;
    f->flags = IVP_SPATIAL_DEFAULT_ALL;
    f->layer_mask = 0xFFFFFFFFu;
    f->collision_group = 0;
    f->ignore_object = NULL;
#if IVP_ENABLE_SOFTBODY
    f->ignore_softbody = ivp_softbody_handle_invalid();
#endif
#if IVP_ENABLE_CHARACTER
    f->ignore_character = ivp_character_handle_invalid();
#endif
}

/* ── Query result structures ────────────────────────────────────────────── */

typedef enum ivp_spatial_hit_target {
    IVP_SPATIAL_HIT_NONE      = 0,
    IVP_SPATIAL_HIT_RIGID     = 1,
    IVP_SPATIAL_HIT_SOFTBODY  = 2,
    IVP_SPATIAL_HIT_CHARACTER = 3
} ivp_spatial_hit_target_t;

typedef struct ivp_convex_collide_result {
    ivp_real_t  depth;          /* > 0 when overlapping; <= 0 (-distance) when separated */
    ivp_vec3r_t normal_ws;      /* unit normal pushing shape A out of shape B */
    ivp_vec3r_t point_a_ws;     /* witness point on outer surface of shape A */
    ivp_vec3r_t point_b_ws;     /* witness point on outer surface of shape B */
} ivp_convex_collide_result_t;

typedef struct ivp_convex_shapecast_result {
    ivp_real_t  toi;                   /* fraction in [0, 1] along delta_ws */
    ivp_vec3r_t point_ws;              /* contact witness point on shape B */
    ivp_vec3r_t normal_ws;             /* unit normal pointing out of shape B */
    bool        initially_overlapping; /* true when already intersecting at toi=0 */
    ivp_real_t  penetration_depth;     /* > 0 when initially_overlapping */
} ivp_convex_shapecast_result_t;

typedef struct ivp_shapecast_hit {
    ivp_spatial_hit_target_t target;
    ivp_real_t               toi;                   /* fraction in [0, 1] along sweep */
    ivp_real_t               distance;              /* toi * max_distance (meters) */
    ivp_vec3r_t              hit_point_ws;          /* contact witness point on target */
    ivp_vec3r_t              hit_normal_ws;         /* unit normal pointing out of target */
    bool                     initially_overlapping; /* true when already intersecting at toi=0 */
    ivp_real_t               penetration_depth;     /* > 0 when initially_overlapping */
    struct ivp_object       *rigid_object;          /* non-NULL when target == RIGID */
    const ivp_compact_ledge_t *rigid_ledge;         /* hit convex ledge (NULL for analytic) */
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t    soft_handle;           /* valid when target == SOFTBODY */
#endif
#if IVP_ENABLE_CHARACTER
    ivp_character_handle_t   char_handle;           /* valid when target == CHARACTER */
#endif
    uint32_t                 element_index;         /* softbody tri/rod index or 0 */
} ivp_shapecast_hit_t;

typedef struct ivp_collide_shape_hit {
    ivp_spatial_hit_target_t target;
    ivp_real_t               penetration_depth; /* positive overlap depth (meters) */
    ivp_vec3r_t              point_on_query_ws; /* witness point on query shape */
    ivp_vec3r_t              point_on_target_ws;/* witness point on target shape */
    ivp_vec3r_t              normal_ws;         /* unit normal pushing query out of target */
    struct ivp_object       *rigid_object;      /* non-NULL when target == RIGID */
    const ivp_compact_ledge_t *rigid_ledge;     /* hit convex ledge (NULL for analytic) */
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t    soft_handle;       /* valid when target == SOFTBODY */
#endif
#if IVP_ENABLE_CHARACTER
    ivp_character_handle_t   char_handle;       /* valid when target == CHARACTER */
#endif
    uint32_t                 element_index;     /* softbody tri/rod index or 0 */
} ivp_collide_shape_hit_t;

typedef struct ivp_overlap_entry {
    ivp_spatial_hit_target_t target;
    struct ivp_object       *rigid_object;
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t    soft_handle;
#endif
#if IVP_ENABLE_CHARACTER
    ivp_character_handle_t   char_handle;
#endif
} ivp_overlap_entry_t;

/* ── Pairwise convex GJK / EPA / GJK-RayCast primitives ─────────────────── */

/* Exact pairwise GJK distance and EPA penetration between two convex query
 * shapes at arbitrary world poses.  Returns true if overlapping (out->depth > 0),
 * or false if separated (out->depth <= 0 with -distance). A pose that is not
 * finite touches nothing, here and in ivp_convex_shapecast. */
bool ivp_convex_collide(const ivp_query_shape_t *shape_a,
                        const ivp_transform_r_t *pose_a,
                        const ivp_query_shape_t *shape_b,
                        const ivp_transform_r_t *pose_b,
                        ivp_convex_collide_result_t *out);

/* Exact linear convex sweep (Gino van den Bergen GJK-RayCast) of shape_a
 * translating by delta_ws from pose_a against stationary shape_b at pose_b.
 * Returns true on hit with out->toi in [0, 1]. */
bool ivp_convex_shapecast(const ivp_query_shape_t *shape_a,
                          const ivp_transform_r_t *pose_a,
                          const ivp_vec3r_t *delta_ws,
                          const ivp_query_shape_t *shape_b,
                          const ivp_transform_r_t *pose_b,
                          ivp_convex_shapecast_result_t *out);

/* ── Environment-level strictly read-only AT-synchronized spatial queries ─ */

/* The maximum distance of the queries below may be infinite. */

/* Unified AT raycast against rigid bodies (including analytic Capsule/Cylinder
 * and Trimesh) and AT-interpolated softbodies (triangles and Cosserat rods). */
bool ivp_environment_raycast_at(const struct ivp_environment *env,
                                ivp_time_t at_time,
                                const ivp_vec3r_t *start_ws,
                                const ivp_vec3r_t *dir_unit_ws,
                                ivp_real_t max_distance,
                                const ivp_spatial_filter_t *filter,
                                ivp_shapecast_hit_t *out_hit);

/* Linear convex sweep against rigid bodies and AT-interpolated softbodies. */
bool ivp_environment_shapecast_at(const struct ivp_environment *env,
                                  ivp_time_t at_time,
                                  const ivp_query_shape_t *shape,
                                  const ivp_transform_r_t *start_pose_ws,
                                  const ivp_vec3r_t *dir_unit_ws,
                                  ivp_real_t max_distance,
                                  const ivp_spatial_filter_t *filter,
                                  ivp_shapecast_hit_t *out_hit);

/* Exact GJK+EPA overlap & penetration depth query at at_time against rigid
 * bodies and AT-interpolated softbodies (triangles and Cosserat rods). */
size_t ivp_environment_collide_shape_at(const struct ivp_environment *env,
                                        ivp_time_t at_time,
                                        const ivp_query_shape_t *shape,
                                        const ivp_transform_r_t *pose_ws,
                                        const ivp_spatial_filter_t *filter,
                                        ivp_collide_shape_hit_t *out_hits,
                                        size_t max_hits);

/* Deterministic AABB broadphase overlap at at_time against rigid bodies and
 * AT-interpolated softbodies. */
size_t ivp_environment_overlap_aabb_at(const struct ivp_environment *env,
                                       ivp_time_t at_time,
                                       const ivp_vec3r_t *aabb_min_ws,
                                       const ivp_vec3r_t *aabb_max_ws,
                                       const ivp_spatial_filter_t *filter,
                                       ivp_overlap_entry_t *out_entries,
                                       size_t max_entries);

#ifdef __cplusplus
}
#endif

#endif /* IVP_SPATIAL_QUERY_H */

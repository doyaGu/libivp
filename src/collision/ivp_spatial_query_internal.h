/* ivp_spatial_query_internal.h -- Private narrowphase bridge for analytic
 * Capsule/Cylinder rigid-rigid contacts and softbody multiphysics coupling.
 */
#ifndef IVP_SPATIAL_QUERY_INTERNAL_H
#define IVP_SPATIAL_QUERY_INTERNAL_H

#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_surman.h>

#include <stdbool.h>

/* Private filter flag used ONLY inside the Priority-460 interleaved substep
 * loop so KCC spatial queries evaluate live substep softbody/character
 * positions instead of PSI-start snapshots (eliminating 1-PSI phase lag). */
#define IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP (1u << 30)

/* Convert a rigid object (Ball, analytic Capsule/Cylinder, or Polygon ledge)
 * into a stack-allocated ivp_query_shape_t matching its exact outer geometry. */
bool ivp_sq_object_to_query_shape(const ivp_object_t *obj,
                                  const ivp_compact_ledge_t *ledge,
                                  ivp_query_shape_t *out_shape);

/* Exact double-precision signed distance and closest/separating witness points
 * between two rigid objects when at least one carries an analytic primitive.
 *   *out_signed_dist : > 0 separated, <= 0 penetrating (-penetration_depth)
 *   out_p0_ws        : witness point on outer surface of obj0 (world space)
 *   out_p1_ws        : witness point on outer surface of obj1 (world space)
 *   out_n_1to0_ws    : unit normal pointing from obj1 toward obj0 (world space)
 */
bool ivp_sq_analytic_pair_distance(const ivp_object_t *obj0,
                                   const ivp_compact_edge_t *edge0,
                                   const ivp_transform_r_t *pose0,
                                   const ivp_object_t *obj1,
                                   const ivp_compact_edge_t *edge1,
                                   const ivp_transform_r_t *pose1,
                                   double *out_signed_dist,
                                   double out_p0_ws[3],
                                   double out_p1_ws[3],
                                   double out_n_1to0_ws[3]);

/* Exact analytic point-vs-Capsule/rounded-Cylinder contact in object space
 * (shared by softbody multiphysics bus and contact refinement). */
bool ivp_sq_analytic_point_contact_os(ivp_analytic_primitive_t kind,
                                      double radius,
                                      double half_height,
                                      double convex_radius,
                                      const double p_os[3],
                                      double extra_margin,
                                      double out_surf_os[3],
                                      double out_normal_os[3],
                                      double *out_pen);

/* Find the compact edge on `ledge` whose start vertex is closest to `pt_os`. */
const ivp_compact_edge_t *ivp_sq_find_nearest_ledge_vertex_edge(
    const ivp_compact_ledge_t *ledge,
    const double pt_os[3]);

/* Find the compact edge of the triangle on `ledge` best matching contact point
 * `pt_os` and outward face normal `out_normal_os`. */
const ivp_compact_edge_t *ivp_sq_find_nearest_ledge_tri_edge(
    const ivp_compact_ledge_t *ledge,
    const double pt_os[3],
    const double out_normal_os[3]);

/* Sweep a shape against one object only, whatever its layers */
bool ivp_sq_shapecast_object_at(ivp_object_t *obj,
                                ivp_time_t at_time,
                                const ivp_query_shape_t *shape,
                                const ivp_transform_r_t *start_pose_ws,
                                const ivp_vec3r_t *dir_unit_ws,
                                ivp_real_t max_distance,
                                ivp_shapecast_hit_t *out_hit);

#endif /* IVP_SPATIAL_QUERY_INTERNAL_H */

/* ivp_world_shape.c -- Immutable atomically refcounted ivp_shape_t builders
 * and queries (Ball, Polygon, Rounded Polygon, analytic Capsule, analytic
 * Cylinder, and Trimesh with optional pre-baked QBVH and Voronoi edge weld).
 */
#include <ivp/dynamics/ivp_world.h>
#include <ivp/base/ivp_allocator.h>
#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_qbvh.h>

#include "dynamics/ivp_world_shape_internal.h"
#include "math/ivp_finite.h"

#include <math.h>
#include <string.h>

/* ── Portable 64-byte aligned host allocation ───────────────────────────── */

void *ivp_world_aligned64_alloc(size_t size)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    unsigned char *raw = (unsigned char *)ivp_alloc(host, total);
    if (!raw) return NULL;
    uintptr_t addr = (uintptr_t)(raw + sizeof(void *));
    uintptr_t aligned = (addr + (align - 1u)) & ~(align - 1u);
    void **back = (void **)(aligned - sizeof(void *));
    *back = raw;
    memset((void *)aligned, 0, size);
    return (void *)aligned;
}

void ivp_world_aligned64_free(void *ptr, size_t size)
{
    if (!ptr) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    void **back = (void **)((uintptr_t)ptr - sizeof(void *));
    ivp_free(host, *back, total);
}

/* ── Procedural single-convex regular N-gon prism builder ───────────────── */

static ivp_compact_surface_t *shape_build_regular_prism(const ivp_allocator_t *alloc,
                                                        int sides,
                                                        double r,
                                                        double h)
{
    if (sides < 3 || sides > 32 || !(r > 0.0) || !(h > 0.0)) return NULL;
    const double two_pi = 6.283185307179586476925286766559;
    double pts[64 * 3];
    for (int k = 0; k < sides; ++k) {
        const double ang = two_pi * (double)k / (double)sides;
        const double x = r * cos(ang);
        const double z = -r * sin(ang);
        pts[(size_t)k * 3u + 0u] = x;
        pts[(size_t)k * 3u + 1u] = -h;
        pts[(size_t)k * 3u + 2u] = z;
        pts[(size_t)(sides + k) * 3u + 0u] = x;
        pts[(size_t)(sides + k) * 3u + 1u] = h;
        pts[(size_t)(sides + k) * 3u + 2u] = z;
    }

    int face_indices[32 + 32 + 32 * 4];
    int face_sizes[34];
    int n_faces = 0;
    int idx_pos = 0;

    /* Top cap (CCW from +Y) */
    face_sizes[n_faces++] = sides;
    for (int k = 0; k < sides; ++k) face_indices[idx_pos++] = sides + k;

    /* Bottom cap (CCW from -Y) */
    face_sizes[n_faces++] = sides;
    for (int k = sides - 1; k >= 0; --k) face_indices[idx_pos++] = k;

    /* Side quads (CCW from outside) */
    for (int k = 0; k < sides; ++k) {
        const int k1 = (k + 1) % sides;
        face_sizes[n_faces++] = 4;
        face_indices[idx_pos++] = k;
        face_indices[idx_pos++] = k1;
        face_indices[idx_pos++] = sides + k1;
        face_indices[idx_pos++] = sides + k;
    }

    ivp_compact_ledge_t *ledge = ivp_build_ledge_from_polygons(
        alloc, pts, sides * 2, face_indices, face_sizes, n_faces);
    if (!ledge) return NULL;

    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);
    ivp_compact_surface_t *surf = NULL;
    if (ivp_ledge_soup_add(&soup, ledge) == 0) {
        surf = ivp_ledge_soup_compile(&soup);
    }
    ivp_ledge_soup_destroy(&soup);
    ivp_compact_ledge_free(alloc, ledge);
    return surf;
}

/* ── Public shape constructors ──────────────────────────────────────────── */

ivp_shape_t *ivp_shape_create_ball(ivp_real_t radius, ivp_result_t *result)
{
    if (!ivp_is_finite_double((double)radius) || !(radius > IVP_REAL(0.0))) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_shape_t *shape = (ivp_shape_t *)ivp_world_aligned64_alloc(sizeof(*shape));
    if (!shape) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&shape->refcount, 1u);
    shape->kind = IVP_SHAPE_BALL;
    shape->ball_radius = radius;
    ivp_surman_ball_init(&shape->ball_surman, (float)radius);
    ivp_result_set(result, IVP_OK);
    return shape;
}

ivp_shape_t *ivp_shape_create_polygon_rounded(ivp_compact_surface_t *surface,
                                              ivp_real_t convex_radius,
                                              bool take_ownership,
                                              bool build_qbvh,
                                              bool weld_internal_edges,
                                              ivp_result_t *result)
{
    if (!surface || !ivp_is_finite_double((double)convex_radius) ||
        convex_radius < IVP_REAL(0.0)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_shape_t *shape = (ivp_shape_t *)ivp_world_aligned64_alloc(sizeof(*shape));
    if (!shape) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&shape->refcount, 1u);
    shape->kind = IVP_SHAPE_POLYGON;
    shape->convex_radius = convex_radius;
    shape->surface = surface;
    shape->owns_surface = take_ownership;
    ivp_surman_polygon_init(&shape->poly_surman, surface);

    if (build_qbvh && !ivp_surface_get_single_convex(surface)) {
        shape->qbvh = ivp_qbvh_build(surface, ivp_default_allocator());
        if (shape->qbvh) {
            ivp_surman_polygon_set_qbvh(&shape->poly_surman, shape->qbvh);
        }
    }
    if (weld_internal_edges) {
        ivp_result_t wrc = IVP_OK;
        shape->edge_weld = ivp_edge_weld_build(surface, ivp_default_allocator(), &wrc);
        if (!shape->edge_weld) {
            if (shape->qbvh) {
                ivp_surman_polygon_set_qbvh(&shape->poly_surman, NULL);
                ivp_qbvh_destroy(shape->qbvh, ivp_default_allocator());
            }
            ivp_world_aligned64_free(shape, sizeof(*shape));
            ivp_result_set(result, wrc == IVP_OK ? IVP_ERR_OUT_OF_MEMORY : wrc);
            return NULL;
        }
        ivp_surman_polygon_set_edge_weld(&shape->poly_surman, shape->edge_weld);
    }

    ivp_result_set(result, IVP_OK);
    return shape;
}

ivp_shape_t *ivp_shape_create_polygon_ex(ivp_compact_surface_t *surface,
                                         bool take_ownership,
                                         bool build_qbvh,
                                         ivp_result_t *result)
{
    return ivp_shape_create_polygon_rounded(
        surface, IVP_REAL(0.0), take_ownership, build_qbvh, false, result);
}

ivp_shape_t *ivp_shape_create_polygon(ivp_compact_surface_t *surface,
                                      bool take_ownership,
                                      ivp_result_t *result)
{
    return ivp_shape_create_polygon_ex(surface, take_ownership, true, result);
}

ivp_shape_t *ivp_shape_create_capsule(ivp_real_t radius,
                                      ivp_real_t half_height,
                                      ivp_result_t *result)
{
    const double R = (double)radius;
    const double H = (double)half_height;
    if (!ivp_is_finite_double(R) || !ivp_is_finite_double(H) || !(R > 0.0) || H < 0.0) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    const double eps = (1.0e-4 * R > 1.0e-4) ? (1.0e-4 * R) : 1.0e-4;
    const double hh_core = (H > eps) ? H : eps;

    ivp_compact_surface_t *surf = shape_build_regular_prism(alloc, 3, eps, hh_core);
    if (!surf) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    /* Exact analytic capsule mass center & unit-mass inertia */
    const double pi = 3.1415926535897932384626433832795;
    const double v_cyl = 2.0 * pi * R * R * H;
    const double v_sph = (4.0 / 3.0) * pi * R * R * R;
    const double v_tot = v_cyl + v_sph;
    const double fc = v_cyl / v_tot;
    const double fs = v_sph / v_tot;
    const double iy = fc * (0.5 * R * R) + fs * (0.4 * R * R);
    const double ixz = fc * (0.25 * R * R + (1.0 / 3.0) * H * H) +
                       fs * (0.4 * R * R + H * H + 0.75 * H * R);

    surf->mass_center[0] = 0.0f;
    surf->mass_center[1] = 0.0f;
    surf->mass_center[2] = 0.0f;
    surf->rotation_inertia[0] = (float)ixz;
    surf->rotation_inertia[1] = (float)iy;
    surf->rotation_inertia[2] = (float)ixz;
    surf->upper_limit_radius = (float)sqrt(hh_core * hh_core + eps * eps);

    ivp_shape_raw_desc_t raw;
    memset(&raw, 0, sizeof(raw));
    raw.kind = IVP_SHAPE_CAPSULE;
    raw.analytic_radius = radius;
    raw.analytic_half_height = half_height;
    raw.convex_radius = radius;
    raw.surface_owned = surf;
    return ivp_shape_create_from_raw_internal(&raw, result);
}

ivp_shape_t *ivp_shape_create_cylinder(ivp_real_t radius,
                                       ivp_real_t half_height,
                                       ivp_real_t convex_radius,
                                       ivp_result_t *result)
{
    const double R = (double)radius;
    const double H = (double)half_height;
    double rc = (double)convex_radius;
    if (!ivp_is_finite_double(R) || !ivp_is_finite_double(H) || !ivp_is_finite_double(rc) ||
        !(R > 0.0) || !(H > 0.0) || rc < 0.0) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    const double min_dim = (R < H) ? R : H;
    const double max_rc = 0.49 * min_dim;
    if (rc > max_rc) rc = max_rc;

    const double core_r = R - rc;
    const double core_h = H - rc;
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_surface_t *surf = shape_build_regular_prism(alloc, 24, core_r, core_h);
    if (!surf) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    /* Exact analytic cylinder mass center & unit-mass inertia */
    const double iy = 0.5 * R * R;
    const double ixz = 0.25 * R * R + (1.0 / 3.0) * H * H;
    surf->mass_center[0] = 0.0f;
    surf->mass_center[1] = 0.0f;
    surf->mass_center[2] = 0.0f;
    surf->rotation_inertia[0] = (float)ixz;
    surf->rotation_inertia[1] = (float)iy;
    surf->rotation_inertia[2] = (float)ixz;
    surf->upper_limit_radius = (float)sqrt(core_r * core_r + core_h * core_h);

    ivp_shape_raw_desc_t raw;
    memset(&raw, 0, sizeof(raw));
    raw.kind = IVP_SHAPE_CYLINDER;
    raw.analytic_radius = radius;
    raw.analytic_half_height = half_height;
    raw.convex_radius = (ivp_real_t)rc;
    raw.surface_owned = surf;
    return ivp_shape_create_from_raw_internal(&raw, result);
}

ivp_shape_t *ivp_shape_create_trimesh(const ivp_real_t *vertices,
                                      uint32_t vertex_count,
                                      const uint32_t *tri_indices,
                                      uint32_t tri_count,
                                      bool weld_internal_edges,
                                      ivp_result_t *result)
{
    if (!vertices || !tri_indices || vertex_count < 3u ||
        tri_count == 0u || tri_count > (uint32_t)IVP_LEDGE_SOUP_MAX_LEDGES) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    for (uint32_t i = 0u; i < vertex_count * 3u; ++i) {
        if (!ivp_is_finite_double((double)vertices[i])) {
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_ledge_t **tmp_ledges = (ivp_compact_ledge_t **)ivp_alloc(
        alloc, (size_t)tri_count * sizeof(*tmp_ledges));
    if (!tmp_ledges) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    uint32_t n_built = 0u;
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);

    bool arg_err = false;
    bool oom_err = false;
    for (uint32_t t = 0u; t < tri_count; ++t) {
        const uint32_t i0 = tri_indices[(size_t)t * 3u + 0u];
        const uint32_t i1 = tri_indices[(size_t)t * 3u + 1u];
        const uint32_t i2 = tri_indices[(size_t)t * 3u + 2u];
        if (i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count) {
            arg_err = true;
            break;
        }
        const double p0[3] = { (double)vertices[(size_t)i0 * 3u + 0u],
                               (double)vertices[(size_t)i0 * 3u + 1u],
                               (double)vertices[(size_t)i0 * 3u + 2u] };
        const double p1[3] = { (double)vertices[(size_t)i1 * 3u + 0u],
                               (double)vertices[(size_t)i1 * 3u + 1u],
                               (double)vertices[(size_t)i1 * 3u + 2u] };
        const double p2[3] = { (double)vertices[(size_t)i2 * 3u + 0u],
                               (double)vertices[(size_t)i2 * 3u + 1u],
                               (double)vertices[(size_t)i2 * 3u + 2u] };
        ivp_compact_ledge_t *tl = ivp_build_triangle_ledge(alloc, p0, p1, p2);
        if (!tl) continue;
        if (ivp_ledge_soup_add(&soup, tl) != 0) {
            ivp_compact_ledge_free(alloc, tl);
            oom_err = true;
            break;
        }
        tmp_ledges[n_built++] = tl;
    }

    ivp_compact_surface_t *surf = NULL;
    if (!arg_err && !oom_err && n_built > 0u) {
        ivp_ledge_soup_template_t tmpl;
        ivp_ledge_soup_template_init(&tmpl);
        tmpl.merge_points = IVP_SLMP_NO_MERGE;
        tmpl.free_input_compact_ledges = false;
        surf = ivp_ledge_soup_compile_ex(&soup, &tmpl);
        if (!surf) oom_err = true;
    }

    ivp_ledge_soup_destroy(&soup);
    for (uint32_t i = 0u; i < n_built; ++i) {
        ivp_compact_ledge_free(alloc, tmp_ledges[i]);
    }
    ivp_free(alloc, tmp_ledges, (size_t)tri_count * sizeof(*tmp_ledges));

    if (arg_err || n_built == 0u) {
        if (surf) ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (!surf || oom_err) {
        if (surf) ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_shape_t *shape = ivp_shape_create_polygon_rounded(
        surf, IVP_REAL(0.0), true, true, weld_internal_edges, result);
    if (!shape) {
        ivp_compact_surface_free(alloc, surf);
        return NULL;
    }
    shape->kind = IVP_SHAPE_TRIMESH;
    return shape;
}

const ivp_qbvh_t *ivp_shape_get_qbvh_internal(const ivp_shape_t *shape)
{
    return shape ? shape->qbvh : NULL;
}

ivp_shape_t *ivp_shape_create_from_raw_internal(const ivp_shape_raw_desc_t *desc,
                                                ivp_result_t *result)
{
    if (!desc) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_shape_t *shape = (ivp_shape_t *)ivp_world_aligned64_alloc(sizeof(*shape));
    if (!shape) {
        if (desc->weld_owned) ivp_edge_weld_destroy(desc->weld_owned, alloc);
        if (desc->qbvh_owned) ivp_qbvh_destroy(desc->qbvh_owned, alloc);
        if (desc->surface_owned) ivp_compact_surface_free(alloc, desc->surface_owned);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&shape->refcount, 1u);
    shape->kind = desc->kind;
    shape->ball_radius = desc->ball_radius;
    shape->analytic_radius = desc->analytic_radius;
    shape->analytic_half_height = desc->analytic_half_height;
    shape->convex_radius = desc->convex_radius;
    shape->surface = desc->surface_owned;
    shape->owns_surface = (desc->surface_owned != NULL);
    shape->qbvh = desc->qbvh_owned;
    shape->edge_weld = desc->weld_owned;

    if (desc->kind == IVP_SHAPE_BALL) {
        ivp_surman_ball_init(&shape->ball_surman, (float)desc->ball_radius);
    } else {
        ivp_surman_polygon_init(&shape->poly_surman, desc->surface_owned);
        if (desc->qbvh_owned) ivp_surman_polygon_set_qbvh(&shape->poly_surman, desc->qbvh_owned);
        if (desc->weld_owned) ivp_surman_polygon_set_edge_weld(&shape->poly_surman, desc->weld_owned);
        if (desc->kind == IVP_SHAPE_CAPSULE) {
            ivp_surman_polygon_set_analytic(&shape->poly_surman, IVP_ANALYTIC_CAPSULE,
                                            (float)desc->analytic_radius,
                                            (float)desc->analytic_half_height,
                                            0.0f);
        } else if (desc->kind == IVP_SHAPE_CYLINDER) {
            ivp_surman_polygon_set_analytic(&shape->poly_surman, IVP_ANALYTIC_CYLINDER,
                                            (float)desc->analytic_radius,
                                            (float)desc->analytic_half_height,
                                            (float)desc->convex_radius);
        }
    }

    ivp_result_set(result, IVP_OK);
    return shape;
}

/* ── Lifetime & inspection ──────────────────────────────────────────────── */

ivp_shape_t *ivp_shape_retain(ivp_shape_t *shape)
{
    if (!shape) return NULL;
    atomic_fetch_add_explicit(&shape->refcount, 1u, memory_order_relaxed);
    return shape;
}

void ivp_shape_release(ivp_shape_t *shape)
{
    if (!shape) return;
    if (atomic_fetch_sub_explicit(&shape->refcount, 1u, memory_order_acq_rel) == 1u) {
        if (shape->edge_weld) {
            ivp_surman_polygon_set_edge_weld(&shape->poly_surman, NULL);
            ivp_edge_weld_destroy(shape->edge_weld, ivp_default_allocator());
        }
        if (shape->qbvh) {
            ivp_surman_polygon_set_qbvh(&shape->poly_surman, NULL);
            ivp_qbvh_destroy(shape->qbvh, ivp_default_allocator());
        }
        if (shape->owns_surface && shape->surface) {
            ivp_compact_surface_free(ivp_default_allocator(), shape->surface);
        }
        ivp_world_aligned64_free(shape, sizeof(*shape));
    }
}

ivp_shape_kind_t ivp_shape_kind(const ivp_shape_t *shape)
{
    return shape ? shape->kind : IVP_SHAPE_BALL;
}

ivp_real_t ivp_shape_ball_radius(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_BALL) ? shape->ball_radius : IVP_REAL(0.0);
}

ivp_real_t ivp_shape_capsule_radius(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_CAPSULE) ? shape->analytic_radius : IVP_REAL(0.0);
}

ivp_real_t ivp_shape_capsule_half_height(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_CAPSULE) ? shape->analytic_half_height : IVP_REAL(0.0);
}

ivp_real_t ivp_shape_cylinder_radius(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_CYLINDER) ? shape->analytic_radius : IVP_REAL(0.0);
}

ivp_real_t ivp_shape_cylinder_half_height(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_CYLINDER) ? shape->analytic_half_height : IVP_REAL(0.0);
}

ivp_real_t ivp_shape_convex_radius(const ivp_shape_t *shape)
{
    return shape ? shape->convex_radius : IVP_REAL(0.0);
}

bool ivp_shape_has_edge_welding(const ivp_shape_t *shape)
{
    return shape && shape->edge_weld != NULL;
}

const ivp_edge_weld_t *ivp_shape_edge_weld(const ivp_shape_t *shape)
{
    return shape ? shape->edge_weld : NULL;
}

const ivp_surman_t *ivp_shape_surman(const ivp_shape_t *shape)
{
    if (!shape) return NULL;
    return shape->kind == IVP_SHAPE_BALL
               ? &shape->ball_surman.base
               : &shape->poly_surman.base;
}

const ivp_compact_surface_t *ivp_shape_compact_surface(const ivp_shape_t *shape)
{
    if (!shape || shape->kind == IVP_SHAPE_BALL) return NULL;
    return shape->surface;
}

size_t ivp_shape_surface_bytes(const ivp_shape_t *shape)
{
    if (!shape || shape->kind == IVP_SHAPE_BALL || !shape->surface) return 0u;
    int sz = ivp_surface_get_byte_size(shape->surface);
    return sz > 0 ? (size_t)sz : 0u;
}

size_t ivp_shape_memory_bytes(const ivp_shape_t *shape)
{
    if (!shape) return 0u;
    size_t total = sizeof(*shape);
    if (shape->qbvh) total += ivp_qbvh_memory_bytes(shape->qbvh);
    if (shape->edge_weld) total += ivp_edge_weld_memory_bytes(shape->edge_weld);
    if (shape->owns_surface) total += ivp_shape_surface_bytes(shape);
    return total;
}

bool ivp_query_shape_from_shape(const ivp_shape_t *shape,
                                ivp_query_shape_t *out_query)
{
    if (!shape || !out_query) return false;
    switch (shape->kind) {
    case IVP_SHAPE_BALL:
        *out_query = ivp_query_shape_sphere(shape->ball_radius);
        return true;
    case IVP_SHAPE_CAPSULE:
        *out_query = ivp_query_shape_capsule(shape->analytic_radius, shape->analytic_half_height);
        return true;
    case IVP_SHAPE_CYLINDER:
        *out_query = ivp_query_shape_cylinder(shape->analytic_radius,
                                              shape->analytic_half_height,
                                              shape->convex_radius);
        return true;
    case IVP_SHAPE_POLYGON:
        if (shape->surface) {
            const ivp_compact_ledge_t *single = ivp_surface_get_single_convex(shape->surface);
            if (single) {
                *out_query = ivp_query_shape_ledge(single, shape->convex_radius);
                return true;
            }
        }
        return false;
    case IVP_SHAPE_TRIMESH:
    default:
        return false;
    }
}

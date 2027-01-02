/* ivp_build_terrain_tile.c -- Greedy 3D voxel & heightfield tile builders
 * for ivp_surman_mutable_tiles_t.
 */
#include <ivp/builder/ivp_build_terrain_tile.h>

#include <ivp/base/ivp_allocator.h>
#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>

#include "base/ivp_le_stream.h"
#include "math/ivp_finite.h"

#include <math.h>
#include <string.h>

/* ── 3D Greedy AABB Voxel Tile Builder ──────────────────────────────────── */

static inline size_t vox_idx(int32_t x, int32_t y, int32_t z, int32_t dx, int32_t dz)
{
    return ((size_t)y * (size_t)dz + (size_t)z) * (size_t)dx + (size_t)x;
}

static ivp_compact_ledge_t *build_aabb_ledge(const ivp_allocator_t *alloc,
                                             double x0, double y0, double z0,
                                             double x1, double y1, double z1)
{
    static const int box_faces[6 * 4] = {
        0, 1, 3, 2, /* -X */
        4, 6, 7, 5, /* +X */
        0, 4, 5, 1, /* -Y */
        2, 3, 7, 6, /* +Y */
        0, 2, 6, 4, /* -Z */
        1, 5, 7, 3  /* +Z */
    };
    static const int box_sizes[6] = { 4, 4, 4, 4, 4, 4 };
    const double pts[8 * 3] = {
        x0, y0, z0,
        x0, y0, z1,
        x0, y1, z0,
        x0, y1, z1,
        x1, y0, z0,
        x1, y0, z1,
        x1, y1, z0,
        x1, y1, z1
    };
    return ivp_build_ledge_from_polygons(alloc, pts, 8, box_faces, box_sizes, 6);
}

/* Tiles store floats: every line of the grid must stay finite and apart from the
 * next one, or cells collapse. */
static bool grid_fits_float(double origin, double step, int32_t cells)
{
    float prev = (float)origin;
    for (int32_t i = 1; i <= cells; ++i) {
        const float at = (float)(origin + (double)i * step);
        if (!ivp_is_finite_float(at) || !(at > prev)) return false;
        prev = at;
    }
    return true;
}

ivp_terrain_tile_asset_t *ivp_terrain_tile_build_from_voxels(
    const uint8_t *occupancy_yzx,
    int32_t dim_x,
    int32_t dim_y,
    int32_t dim_z,
    ivp_real_t voxel_size,
    const float tile_origin_os[3],
    bool weld_internal_edges,
    ivp_result_t *result)
{
    if (!occupancy_yzx || dim_x <= 0 || dim_y <= 0 || dim_z <= 0 ||
        !ivp_is_finite_double((double)voxel_size) || !(voxel_size > IVP_REAL(0.0))) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    const double ox = tile_origin_os ? (double)tile_origin_os[0] : 0.0;
    const double oy = tile_origin_os ? (double)tile_origin_os[1] : 0.0;
    const double oz = tile_origin_os ? (double)tile_origin_os[2] : 0.0;
    if (!ivp_is_finite_double(ox) || !ivp_is_finite_double(oy) || !ivp_is_finite_double(oz)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    size_t vol = 0u;
    if (ivp_mul_overflow_size((size_t)dim_x, (size_t)dim_y, &vol) ||
        ivp_mul_overflow_size(vol, (size_t)dim_z, &vol) ||
        vol > (1u << 22)) {
        ivp_result_set(result, IVP_ERR_CAPACITY_EXCEEDED);
        return NULL;
    }
    if (!grid_fits_float(ox, (double)voxel_size, dim_x) ||
        !grid_fits_float(oy, (double)voxel_size, dim_y) ||
        !grid_fits_float(oz, (double)voxel_size, dim_z)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    uint8_t *visited = (uint8_t *)ivp_alloc(alloc, vol);
    if (!visited) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(visited, 0, vol);

    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);

    ivp_compact_ledge_t **ledges = NULL;
    size_t ledge_count = 0u;
    size_t ledge_cap = 0u;
    bool oom = false;

    const double vs = (double)voxel_size;
    for (int32_t y = 0; y < dim_y && !oom; ++y) {
        for (int32_t z = 0; z < dim_z && !oom; ++z) {
            for (int32_t x = 0; x < dim_x && !oom; ++x) {
                const size_t si = vox_idx(x, y, z, dim_x, dim_z);
                if (!occupancy_yzx[si] || visited[si]) continue;

                int32_t ex = x + 1;
                while (ex < dim_x) {
                    const size_t idx = vox_idx(ex, y, z, dim_x, dim_z);
                    if (!occupancy_yzx[idx] || visited[idx]) break;
                    ex++;
                }

                int32_t ez = z + 1;
                while (ez < dim_z) {
                    bool row_ok = true;
                    for (int32_t ix = x; ix < ex; ++ix) {
                        const size_t idx = vox_idx(ix, y, ez, dim_x, dim_z);
                        if (!occupancy_yzx[idx] || visited[idx]) {
                            row_ok = false;
                            break;
                        }
                    }
                    if (!row_ok) break;
                    ez++;
                }

                int32_t ey = y + 1;
                while (ey < dim_y) {
                    bool slab_ok = true;
                    for (int32_t iz = z; iz < ez && slab_ok; ++iz) {
                        for (int32_t ix = x; ix < ex; ++ix) {
                            const size_t idx = vox_idx(ix, ey, iz, dim_x, dim_z);
                            if (!occupancy_yzx[idx] || visited[idx]) {
                                slab_ok = false;
                                break;
                            }
                        }
                    }
                    if (!slab_ok) break;
                    ey++;
                }

                for (int32_t iy = y; iy < ey; ++iy) {
                    for (int32_t iz = z; iz < ez; ++iz) {
                        for (int32_t ix = x; ix < ex; ++ix) {
                            visited[vox_idx(ix, iy, iz, dim_x, dim_z)] = 1u;
                        }
                    }
                }

                if (ledge_count >= (size_t)IVP_LEDGE_SOUP_MAX_LEDGES) {
                    ivp_free(alloc, visited, vol);
                    ivp_ledge_soup_destroy(&soup);
                    for (size_t i = 0u; i < ledge_count; ++i) {
                        ivp_compact_ledge_free(alloc, ledges[i]);
                    }
                    if (ledges) ivp_free(alloc, ledges, ledge_cap * sizeof(*ledges));
                    ivp_result_set(result, IVP_ERR_CAPACITY_EXCEEDED);
                    return NULL;
                }
                if (ledge_count == ledge_cap) {
                    const size_t next_cap = ledge_cap ? ledge_cap * 2u : 64u;
                    ivp_compact_ledge_t **nl = (ivp_compact_ledge_t **)ivp_realloc(
                        alloc, ledges, ledge_cap * sizeof(*nl), next_cap * sizeof(*nl));
                    if (!nl) {
                        oom = true;
                        break;
                    }
                    ledges = nl;
                    ledge_cap = next_cap;
                }

                ivp_compact_ledge_t *l = build_aabb_ledge(
                    alloc,
                    ox + (double)x * vs, oy + (double)y * vs, oz + (double)z * vs,
                    ox + (double)ex * vs, oy + (double)ey * vs, oz + (double)ez * vs);
                if (!l) {
                    oom = true;
                    break;
                }
                if (ivp_ledge_soup_add(&soup, l) != 0) {
                    ivp_compact_ledge_free(alloc, l);
                    oom = true;
                    break;
                }
                ledges[ledge_count++] = l;
            }
        }
    }

    ivp_free(alloc, visited, vol);

    if (ledge_count == 0u && !oom) {
        ivp_ledge_soup_destroy(&soup);
        if (ledges) ivp_free(alloc, ledges, ledge_cap * sizeof(*ledges));
        ivp_result_set(result, IVP_OK);
        return NULL; /* empty tile */
    }

    ivp_compact_surface_t *surf = NULL;
    if (!oom) {
        ivp_ledge_soup_template_t tmpl;
        ivp_ledge_soup_template_init(&tmpl);
        tmpl.merge_points = IVP_SLMP_NO_MERGE;
        tmpl.free_input_compact_ledges = false;
        surf = ivp_ledge_soup_compile_ex(&soup, &tmpl);
        if (!surf) oom = true;
    }

    ivp_ledge_soup_destroy(&soup);
    for (size_t i = 0u; i < ledge_count; ++i) {
        ivp_compact_ledge_free(alloc, ledges[i]);
    }
    if (ledges) ivp_free(alloc, ledges, ledge_cap * sizeof(*ledges));

    if (oom || !surf) {
        if (surf) ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_create_from_surface(
        surf, true, true, weld_internal_edges, result);
    if (!tile) {
        ivp_compact_surface_free(alloc, surf);
    }
    return tile;
}

/* ── Heightfield Tile Builder ───────────────────────────────────────────── */

static ivp_compact_ledge_t *build_extruded_tri_prism(const ivp_allocator_t *alloc,
                                                     const double a[3],
                                                     const double b[3],
                                                     const double c[3],
                                                     double thickness)
{
    /* The ground lies on the +Y side of the surface for a positive thickness,
     * so the outward winding of the surface turns around with its sign. */
    if (thickness > 0.0) {
        const double *swap = b;
        b = c;
        c = swap;
    }
    /* Vertices: 0..2 surface triangle, 3..5 the same triangle inside the ground */
    const double pts[6 * 3] = {
        a[0], a[1], a[2],
        b[0], b[1], b[2],
        c[0], c[1], c[2],
        a[0], a[1] + thickness, a[2],
        b[0], b[1] + thickness, b[2],
        c[0], c[1] + thickness, c[2]
    };
    /* CCW outward faces:
     * Surface: (0, 1, 2); inside: (3, 5, 4);
     * Sides: (0, 3, 4, 1), (1, 4, 5, 2), (2, 5, 3, 0) */
    static const int faces[3 + 3 + 3 * 4] = {
        0, 1, 2,
        3, 5, 4,
        0, 3, 4, 1,
        1, 4, 5, 2,
        2, 5, 3, 0
    };
    static const int sizes[5] = { 3, 3, 4, 4, 4 };
    return ivp_build_ledge_from_polygons(alloc, pts, 6, faces, sizes, 5);
}

ivp_terrain_tile_asset_t *ivp_terrain_tile_build_from_heightfield(
    const float *heights_zx,
    int32_t samples_x,
    int32_t samples_z,
    ivp_real_t cell_size_x,
    ivp_real_t cell_size_z,
    const float tile_origin_os[3],
    ivp_real_t thickness,
    bool weld_internal_edges,
    ivp_result_t *result)
{
    if (!heights_zx || samples_x < 2 || samples_z < 2 ||
        !ivp_is_finite_double((double)cell_size_x) || !(cell_size_x > IVP_REAL(0.0)) ||
        !ivp_is_finite_double((double)cell_size_z) || !(cell_size_z > IVP_REAL(0.0)) ||
        !ivp_is_finite_double((double)thickness)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    const double ox = tile_origin_os ? (double)tile_origin_os[0] : 0.0;
    const double oy = tile_origin_os ? (double)tile_origin_os[1] : 0.0;
    const double oz = tile_origin_os ? (double)tile_origin_os[2] : 0.0;
    if (!ivp_is_finite_double(ox) || !ivp_is_finite_double(oy) || !ivp_is_finite_double(oz)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const size_t cells_x = (size_t)(samples_x - 1);
    const size_t cells_z = (size_t)(samples_z - 1);
    size_t max_tris = 0u;
    size_t n_samples = 0u;
    if (ivp_mul_overflow_size((size_t)samples_x, (size_t)samples_z, &n_samples) ||
        ivp_mul_overflow_size(cells_x, cells_z, &max_tris) ||
        ivp_mul_overflow_size(max_tris, 2u, &max_tris) ||
        max_tris > (size_t)IVP_LEDGE_SOUP_MAX_LEDGES) {
        ivp_result_set(result, IVP_ERR_CAPACITY_EXCEEDED);
        return NULL;
    }
    if (!grid_fits_float(ox, (double)cell_size_x, samples_x - 1) ||
        !grid_fits_float(oz, (double)cell_size_z, samples_z - 1)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const double thick = (double)thickness;
    for (size_t i = 0u; i < n_samples; ++i) {
        if (!ivp_is_finite_float(heights_zx[i])) {
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        const double y_top = oy + (double)heights_zx[i];
        const double y_bot = y_top + thick;
        if (!ivp_is_finite_double(y_top) || !ivp_is_finite_double(y_bot) ||
            fabs(y_top) > (double)FLT_MAX || fabs(y_bot) > (double)FLT_MAX ||
            (thick != 0.0 && (float)y_top == (float)y_bot)) {
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_compact_ledge_t **ledges =
        (ivp_compact_ledge_t **)ivp_alloc(alloc, max_tris * sizeof(*ledges));
    if (!ledges) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);
    size_t built = 0u;
    bool oom = false;

    const double sx = (double)cell_size_x;
    const double sz = (double)cell_size_z;

    for (int32_t iz = 0; iz < samples_z - 1 && !oom; ++iz) {
        for (int32_t ix = 0; ix < samples_x - 1 && !oom; ++ix) {
            const double p00[3] = {
                ox + (double)ix * sx,
                oy + (double)heights_zx[(size_t)iz * (size_t)samples_x + (size_t)ix],
                oz + (double)iz * sz
            };
            const double p10[3] = {
                ox + (double)(ix + 1) * sx,
                oy + (double)heights_zx[(size_t)iz * (size_t)samples_x + (size_t)(ix + 1)],
                oz + (double)iz * sz
            };
            const double p01[3] = {
                ox + (double)ix * sx,
                oy + (double)heights_zx[(size_t)(iz + 1) * (size_t)samples_x + (size_t)ix],
                oz + (double)(iz + 1) * sz
            };
            const double p11[3] = {
                ox + (double)(ix + 1) * sx,
                oy + (double)heights_zx[(size_t)(iz + 1) * (size_t)samples_x + (size_t)(ix + 1)],
                oz + (double)(iz + 1) * sz
            };

            /* CCW from +Y: tri0 = (p00, p01, p11), tri1 = (p00, p11, p10) */
            const double *tris[2][3] = {
                { p00, p01, p11 },
                { p00, p11, p10 }
            };
            for (int t = 0; t < 2; ++t) {
                ivp_compact_ledge_t *l = NULL;
                if (thick != 0.0) {
                    l = build_extruded_tri_prism(alloc, tris[t][0], tris[t][1], tris[t][2],
                                                 thick);
                } else {
                    l = ivp_build_triangle_ledge(alloc, tris[t][0], tris[t][1], tris[t][2]);
                }
                if (!l) {
                    oom = true;
                    break;
                }
                if (ivp_ledge_soup_add(&soup, l) != 0) {
                    ivp_compact_ledge_free(alloc, l);
                    oom = true;
                    break;
                }
                ledges[built++] = l;
            }
        }
    }

    ivp_compact_surface_t *surf = NULL;
    if (!oom && built > 0u) {
        ivp_ledge_soup_template_t tmpl;
        ivp_ledge_soup_template_init(&tmpl);
        tmpl.merge_points = IVP_SLMP_NO_MERGE;
        tmpl.free_input_compact_ledges = false;
        surf = ivp_ledge_soup_compile_ex(&soup, &tmpl);
        if (!surf) oom = true;
    }

    ivp_ledge_soup_destroy(&soup);
    for (size_t i = 0u; i < built; ++i) {
        ivp_compact_ledge_free(alloc, ledges[i]);
    }
    ivp_free(alloc, ledges, max_tris * sizeof(*ledges));

    if (oom || !surf) {
        if (surf) ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_create_from_surface(
        surf, true, true, weld_internal_edges, result);
    if (!tile) {
        ivp_compact_surface_free(alloc, surf);
    }
    return tile;
}

/* ivp_build_terrain_tile.h -- Procedural voxel & heightfield tile builders
 * producing immutable refcounted ivp_terrain_tile_asset_t objects for
 * ivp_surman_mutable_tiles_t and ivp_world_t terrains.
 */
#ifndef IVP_BUILD_TERRAIN_TILE_H
#define IVP_BUILD_TERRAIN_TILE_H

#ifndef IVP_ENABLE_TERRAIN
#define IVP_ENABLE_TERRAIN 1
#endif

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_types.h>
#include <ivp/geometry/ivp_surman_mutable_tiles.h>

#if IVP_ENABLE_TERRAIN

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Build an immutable terrain tile from a 3D binary voxel occupancy grid
 * indexed as occupancy_yzx[(y * dim_z + z) * dim_x + x] != 0.
 * Runs 3D greedy AABB box merging (X -> Z -> Y), compiles a compact surface
 * with per-tile 4-way QBVH and optional Voronoi internal edge welding.
 * Returns NULL with *result == IVP_OK when the tile contains zero solid voxels. */
ivp_terrain_tile_asset_t *ivp_terrain_tile_build_from_voxels(
    const uint8_t *occupancy_yzx,
    int32_t dim_x,
    int32_t dim_y,
    int32_t dim_z,
    ivp_real_t voxel_size,
    const float tile_origin_os[3],
    bool weld_internal_edges,
    ivp_result_t *result);

/* Build an immutable terrain tile from a 2D heightfield sample grid
 * heights_zx[iz * samples_x + ix] (samples_x >= 2, samples_z >= 2).
 * Heights are y coordinates. When thickness != 0, each surface triangle is
 * extruded by `thickness` meters along y into a solid convex triangular prism
 * (recommended for robust collision against fast bodies). A positive thickness
 * goes towards +Y, which is down in IVP worlds; pass a negative one in a world
 * whose gravity points to -Y. thickness == 0 builds a thin 2-sided triangle soup.
 * Optional Voronoi edge welding eliminates ghost seams across interior quads. */
ivp_terrain_tile_asset_t *ivp_terrain_tile_build_from_heightfield(
    const float *heights_zx,
    int32_t samples_x,
    int32_t samples_z,
    ivp_real_t cell_size_x,
    ivp_real_t cell_size_z,
    const float tile_origin_os[3],
    ivp_real_t thickness,
    bool weld_internal_edges,
    ivp_result_t *result);

#ifdef __cplusplus
}
#endif

#endif /* IVP_ENABLE_TERRAIN */

#endif /* IVP_BUILD_TERRAIN_TILE_H */

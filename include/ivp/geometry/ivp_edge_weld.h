/* ivp_edge_weld.h -- Pre-baked Internal Edge Voronoi Welding for static
 * triangle meshes and compound convex surfaces (ghost-collision elimination).
 *
 * When a sliding rigid body or swept query crosses an internal seam between
 * adjacent triangles or abutting convex boxes (such as voxel chunk colliders),
 * Voronoi feature walks can momentarily report a tilted edge or hidden-wall
 * normal that kicks the sliding body upward or backward ("ghost collision").
 *
 * ivp_edge_weld_t is an immutable, read-only, thread-safe sidecar table keyed
 * by compact-edge / vertex byte offsets inside an ivp_compact_surface_t.
 * Leaving it NULL on unwelded shapes incurs zero overhead and preserves
 * 0-ULP reference rigid parity.
 */
#ifndef IVP_EDGE_WELD_H
#define IVP_EDGE_WELD_H

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_result.h>
#include <ivp/geometry/ivp_compact_edge.h>
#include <ivp/geometry/ivp_compact_surface.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ivp_edge_weld ivp_edge_weld_t;

typedef enum ivp_weld_edge_flags {
    IVP_WELD_FLAG_COPLANAR         = 1u << 0, /* adjacent exterior faces are coplanar */
    IVP_WELD_FLAG_CONCAVE          = 1u << 1, /* valley seam between exterior faces */
    IVP_WELD_FLAG_CONVEX           = 1u << 2, /* convex ridge with bounded active cone */
    IVP_WELD_FLAG_INTERNAL         = 1u << 3, /* 100% occluded hidden internal face */
    IVP_WELD_FLAG_PARTIAL_INTERNAL = 1u << 4, /* partially occluded face (e.g. cliff/step) */
    IVP_WELD_FLAG_FLAT_BEHIND      = 1u << 5  /* vertex of a sheet that is flat from behind too */
} ivp_weld_edge_flags_t;

typedef struct ivp_welded_edge_record {
    uint32_t edge_offset; /* byte offset of ivp_compact_edge_t from surface base */
    uint32_t flags;       /* ivp_weld_edge_flags_t */
    float    edge_dir[3]; /* unit edge tangent in object space */
    float    n_a[3];      /* unit outward normal of exterior face A (object space) */
    float    n_b[3];      /* unit outward normal of exterior face B (object space) */
} ivp_welded_edge_record_t;

typedef struct ivp_welded_vertex_record {
    uint32_t ledge_offset; /* byte offset of owning ivp_compact_ledge_t from surface base */
    uint16_t point_index;  /* point index inside owning ledge's point array */
    uint16_t flags;        /* ivp_weld_edge_flags_t */
    float    normal[3];    /* unit welded outward normal (object space) */
} ivp_welded_vertex_record_t;

typedef struct ivp_welded_face_record {
    uint32_t tri_offset;        /* byte offset of ivp_compact_triangle_t from surface base */
    uint32_t flags;             /* IVP_WELD_FLAG_INTERNAL or IVP_WELD_FLAG_PARTIAL_INTERNAL */
    uint32_t candidate_count;   /* 1..4 bordering coplanar/exterior surface planes */
    float    cand_normal[4][3]; /* unit outward normal of each bordering exterior face */
    float    cand_plane_d[4];   /* dot(cand_normal[k], point_on_exterior_face) */
    float    occ_u[3];          /* tangent U axis for PARTIAL_INTERNAL occluded bounds */
    float    occ_v[3];          /* tangent V axis for PARTIAL_INTERNAL occluded bounds */
    float    occ_uv_bounds[4];  /* [u_min, u_max, v_min, v_max] of occluded patch */
} ivp_welded_face_record_t;

/* Build an immutable internal-edge Voronoi weld table over `surface`.
 * Detects both shared triangle edges (trimeshes) and abutting/collinear seams
 * between adjacent convex ledges (e.g. greedy-meshed voxel chunk boxes).
 * `surface` must outlive the returned table while queried. */
ivp_edge_weld_t *ivp_edge_weld_build(const ivp_compact_surface_t *surface,
                                     const ivp_allocator_t *allocator,
                                     ivp_result_t *result);

/* Reconstruct an immutable weld table directly from pre-baked sorted records
 * (used by .ivpasset offline deserialization for zero-build loading). */
ivp_edge_weld_t *ivp_edge_weld_create_from_raw(
    const ivp_compact_surface_t *surface,
    const ivp_welded_edge_record_t *edges,
    uint32_t edge_count,
    const ivp_welded_vertex_record_t *vertices,
    uint32_t vertex_count,
    const ivp_welded_face_record_t *faces,
    uint32_t face_count,
    const ivp_allocator_t *allocator,
    ivp_result_t *result);

void ivp_edge_weld_destroy(ivp_edge_weld_t *weld, const ivp_allocator_t *allocator);

uint32_t ivp_edge_weld_edge_count(const ivp_edge_weld_t *weld);
uint32_t ivp_edge_weld_vertex_count(const ivp_edge_weld_t *weld);
uint32_t ivp_edge_weld_face_count(const ivp_edge_weld_t *weld);
size_t   ivp_edge_weld_memory_bytes(const ivp_edge_weld_t *weld);

const ivp_welded_edge_record_t   *ivp_edge_weld_edges(const ivp_edge_weld_t *weld);
const ivp_welded_vertex_record_t *ivp_edge_weld_vertices(const ivp_edge_weld_t *weld);
const ivp_welded_face_record_t   *ivp_edge_weld_faces(const ivp_edge_weld_t *weld);

/* Clamp an outward object-space contact normal reported on an edge, vertex, or
 * face of the welded surface into its active Voronoi normal cone. Sheets (ledges
 * of two triangles) are welded on the side which the normal points to.
 * Returns true if the normal was modified. */
bool ivp_edge_weld_clamp_edge_normal(const ivp_edge_weld_t *weld,
                                     const ivp_compact_edge_t *edge,
                                     const float in_normal_os[3],
                                     float out_normal_os[3]);

bool ivp_edge_weld_clamp_vertex_normal(const ivp_edge_weld_t *weld,
                                       const ivp_compact_edge_t *edge,
                                       const float in_normal_os[3],
                                       float out_normal_os[3]);

bool ivp_edge_weld_clamp_face_normal(const ivp_edge_weld_t *weld,
                                     const ivp_compact_edge_t *edge,
                                     const float contact_pt_os[3],
                                     const float in_normal_os[3],
                                     float out_normal_os[3]);

#ifdef __cplusplus
}
#endif

#endif /* IVP_EDGE_WELD_H */

/* ivp_soft_internal.h -- Private internals for ivp_softbody and the
 * priority-460 single interleaved multiphysics coupling bus.
 */
#ifndef IVP_SOFT_INTERNAL_H
#define IVP_SOFT_INTERNAL_H

#include <ivp/softbody/ivp_softbody.h>
#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_assert.h>
#include <ivp/containers/ivp_pvec.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/dynamics/ivp_object.h>

#include "base/ivp_arena_internal.h"
#include "base/ivp_le_stream.h"
#include "base/ivp_simd_internal.h"
#include "dynamics/ivp_sim_internal.h"
#include "dynamics/ivp_world_arena.h"

#include <math.h>
#include <stdalign.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define IVP_SOFT_MAX_SUBSTEPS           16
#define IVP_SOFT_DEFAULT_SUBSTEPS       6
#define IVP_SOFT_LOCAL_EVENTS_CAP       32u
#define IVP_SOFT_SLAB_ALIGN             32u
/* How far a contact may move a node, in penetrations */
#define IVP_SOFT_MAX_LEVER              1.5f

/* Shared canonical tetrahedron face vertex winding (face f is opposite vertex f;
 * inward-CW when det(Dm) > 0, so (c - a) x (b - a) points strictly outward). */
static const uint32_t k_ivp_soft_tet_face_verts[4][3] = {
    { 1u, 3u, 2u }, /* opposite v0 */
    { 0u, 2u, 3u }, /* opposite v1 */
    { 0u, 3u, 1u }, /* opposite v2 */
    { 0u, 1u, 2u }  /* opposite v3 */
};

/* Shared exact closest-point-on-triangle (Ericson Voronoi regions, float & double). */
static inline void ivp_soft_closest_pt_tri_f(const float p[3],
                                             const float a[3],
                                             const float b[3],
                                             const float c[3],
                                             float out_bary[3],
                                             float out_pt[3])
{
    const float ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const float ac[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
    const float ap[3] = { p[0] - a[0], p[1] - a[1], p[2] - a[2] };
    const float d1 = ab[0] * ap[0] + ab[1] * ap[1] + ab[2] * ap[2];
    const float d2 = ac[0] * ap[0] + ac[1] * ap[1] + ac[2] * ap[2];
    if (d1 <= 0.0f && d2 <= 0.0f) {
        out_bary[0] = 1.0f; out_bary[1] = 0.0f; out_bary[2] = 0.0f;
        out_pt[0] = a[0]; out_pt[1] = a[1]; out_pt[2] = a[2];
        return;
    }
    const float bp[3] = { p[0] - b[0], p[1] - b[1], p[2] - b[2] };
    const float d3 = ab[0] * bp[0] + ab[1] * bp[1] + ab[2] * bp[2];
    const float d4 = ac[0] * bp[0] + ac[1] * bp[1] + ac[2] * bp[2];
    if (d3 >= 0.0f && d4 <= d3) {
        out_bary[0] = 0.0f; out_bary[1] = 1.0f; out_bary[2] = 0.0f;
        out_pt[0] = b[0]; out_pt[1] = b[1]; out_pt[2] = b[2];
        return;
    }
    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        out_bary[0] = 1.0f - v; out_bary[1] = v; out_bary[2] = 0.0f;
        out_pt[0] = a[0] + v * ab[0];
        out_pt[1] = a[1] + v * ab[1];
        out_pt[2] = a[2] + v * ab[2];
        return;
    }
    const float cp[3] = { p[0] - c[0], p[1] - c[1], p[2] - c[2] };
    const float d5 = ab[0] * cp[0] + ab[1] * cp[1] + ab[2] * cp[2];
    const float d6 = ac[0] * cp[0] + ac[1] * cp[1] + ac[2] * cp[2];
    if (d6 >= 0.0f && d5 <= d6) {
        out_bary[0] = 0.0f; out_bary[1] = 0.0f; out_bary[2] = 1.0f;
        out_pt[0] = c[0]; out_pt[1] = c[1]; out_pt[2] = c[2];
        return;
    }
    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        out_bary[0] = 1.0f - w; out_bary[1] = 0.0f; out_bary[2] = w;
        out_pt[0] = a[0] + w * ac[0];
        out_pt[1] = a[1] + w * ac[1];
        out_pt[2] = a[2] + w * ac[2];
        return;
    }
    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        out_bary[0] = 0.0f; out_bary[1] = 1.0f - w; out_bary[2] = w;
        out_pt[0] = b[0] + w * (c[0] - b[0]);
        out_pt[1] = b[1] + w * (c[1] - b[1]);
        out_pt[2] = b[2] + w * (c[2] - b[2]);
        return;
    }
    const float denom = 1.0f / (va + vb + vc);
    const float v = vb * denom;
    const float w = vc * denom;
    out_bary[0] = 1.0f - v - w;
    out_bary[1] = v;
    out_bary[2] = w;
    out_pt[0] = a[0] + ab[0] * v + ac[0] * w;
    out_pt[1] = a[1] + ab[1] * v + ac[1] * w;
    out_pt[2] = a[2] + ab[2] * v + ac[2] * w;
}

static inline void ivp_soft_closest_pt_tri_d(const double p[3],
                                             const double a[3],
                                             const double b[3],
                                             const double c[3],
                                             double out_bary[3],
                                             double out_pt[3])
{
    const double ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const double ac[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
    const double ap[3] = { p[0] - a[0], p[1] - a[1], p[2] - a[2] };
    const double d1 = ab[0] * ap[0] + ab[1] * ap[1] + ab[2] * ap[2];
    const double d2 = ac[0] * ap[0] + ac[1] * ap[1] + ac[2] * ap[2];
    if (d1 <= 0.0 && d2 <= 0.0) {
        out_bary[0] = 1.0; out_bary[1] = 0.0; out_bary[2] = 0.0;
        out_pt[0] = a[0]; out_pt[1] = a[1]; out_pt[2] = a[2];
        return;
    }
    const double bp[3] = { p[0] - b[0], p[1] - b[1], p[2] - b[2] };
    const double d3 = ab[0] * bp[0] + ab[1] * bp[1] + ab[2] * bp[2];
    const double d4 = ac[0] * bp[0] + ac[1] * bp[1] + ac[2] * bp[2];
    if (d3 >= 0.0 && d4 <= d3) {
        out_bary[0] = 0.0; out_bary[1] = 1.0; out_bary[2] = 0.0;
        out_pt[0] = b[0]; out_pt[1] = b[1]; out_pt[2] = b[2];
        return;
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        out_bary[0] = 1.0 - v; out_bary[1] = v; out_bary[2] = 0.0;
        out_pt[0] = a[0] + v * ab[0];
        out_pt[1] = a[1] + v * ab[1];
        out_pt[2] = a[2] + v * ab[2];
        return;
    }
    const double cp[3] = { p[0] - c[0], p[1] - c[1], p[2] - c[2] };
    const double d5 = ab[0] * cp[0] + ab[1] * cp[1] + ab[2] * cp[2];
    const double d6 = ac[0] * cp[0] + ac[1] * cp[1] + ac[2] * cp[2];
    if (d6 >= 0.0 && d5 <= d6) {
        out_bary[0] = 0.0; out_bary[1] = 0.0; out_bary[2] = 1.0;
        out_pt[0] = c[0]; out_pt[1] = c[1]; out_pt[2] = c[2];
        return;
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        out_bary[0] = 1.0 - w; out_bary[1] = 0.0; out_bary[2] = w;
        out_pt[0] = a[0] + w * ac[0];
        out_pt[1] = a[1] + w * ac[1];
        out_pt[2] = a[2] + w * ac[2];
        return;
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        out_bary[0] = 0.0; out_bary[1] = 1.0 - w; out_bary[2] = w;
        out_pt[0] = b[0] + w * (c[0] - b[0]);
        out_pt[1] = b[1] + w * (c[1] - b[1]);
        out_pt[2] = b[2] + w * (c[2] - b[2]);
        return;
    }
    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    out_bary[0] = 1.0 - v - w;
    out_bary[1] = v;
    out_bary[2] = w;
    out_pt[0] = a[0] + ab[0] * v + ac[0] * w;
    out_pt[1] = a[1] + ab[1] * v + ac[1] * w;
    out_pt[2] = a[2] + ab[2] * v + ac[2] * w;
}

/* Canonicalize -0.0f and tiny subnormals to +0.0f (prevents 0x80000000
 * false-pointer patterns and guarantees cross-platform determinism). */
static inline float ivp_soft_canon_f32(float v)
{
    if (v > -1.0e-30f && v < 1.0e-30f) return 0.0f;
    return v;
}

static inline ivp_real_t ivp_soft_canon_real(ivp_real_t v)
{
    if (v > IVP_REAL(-1.0e-30) && v < IVP_REAL(1.0e-30)) return IVP_REAL(0.0);
    return v;
}

static inline size_t ivp_soft_align_up(size_t value, size_t align)
{
    return (value + (align - 1u)) & ~(align - 1u);
}

/* ── Immutable topology asset (64-byte aligned, atomically refcounted) ──── */

typedef struct ivp_soft_bend_pair {
    uint32_t v0;       /* shared edge start */
    uint32_t v1;       /* shared edge end   */
    uint32_t v2;       /* wing vertex in tri_a */
    uint32_t v3;       /* wing vertex in tri_b */
    uint32_t tri_a;
    uint32_t tri_b;
    float    rest_angle;
    float    edge_len;
} ivp_soft_bend_pair_t;

typedef struct ivp_soft_rod_bend {
    uint32_t seg0;
    uint32_t seg1;
    float    rest_darboux[4]; /* unit quaternion q0* * q1 (x,y,z,w) */
    float    mean_len;
} ivp_soft_rod_bend_t;

typedef struct ivp_soft_color_table {
    uint32_t *order;       /* element indices grouped by color */
    uint32_t *offsets;     /* color_count + 1 prefix sums      */
    uint32_t  count;       /* number of elements               */
    uint32_t  color_count; /* number of independent colors     */
} ivp_soft_color_table_t;

struct ivp_soft_mesh {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_softbody_kind_t kind;
    size_t              total_bytes;

    uint32_t            node_count;
    uint32_t            max_node_capacity; /* node_count + tear extra, rounded up to 8 */
    ivp_real_t         *rest_pos_x;
    ivp_real_t         *rest_pos_y;
    ivp_real_t         *rest_pos_z;
    uint8_t            *rest_pinned;
    float              *unit_mass;         /* lumped mass at density = 1.0 */

    /* 3D Tet data */
    uint32_t            tet_count;
    uint32_t           *tet_indices;       /* 4 * tet_count */
    float              *tet_dm_inv;        /* 9 * tet_count (col-major 3x3) */
    float              *tet_rest_vol;      /* tet_count */
    int32_t            *tet_neighbors;     /* 4 * tet_count (-1 = boundary) */
    ivp_soft_color_table_t tet_colors;

    /* 2D Cloth / Surface triangle data */
    uint32_t            tri_count;         /* cloth tris or initial boundary tris */
    uint32_t           *tri_indices;       /* 3 * tri_count */
    uint32_t           *tri_owner_tet;     /* tet_count > 0: owning tet index per surface tri */
    float              *tri_rest_area;     /* tri_count */
    float              *tri_rest_inv;      /* 4 * tri_count (2x2 inverse metric) */
    float              *tri_rest_edge_len; /* 3 * tri_count: |(1-0)|, |(2-1)|, |(0-2)| */
    ivp_soft_color_table_t tri_colors;

    uint32_t            bend_count;
    ivp_soft_bend_pair_t *bends;
    ivp_soft_color_table_t bend_colors;

    /* 1D Cosserat rod data */
    uint32_t            edge_count;
    uint32_t           *edge_indices;      /* 2 * edge_count */
    float              *edge_rest_len;     /* edge_count */
    float              *edge_rest_q;       /* 4 * edge_count (x,y,z,w) */
    ivp_soft_color_table_t edge_colors;

    uint32_t            rod_bend_count;
    ivp_soft_rod_bend_t *rod_bends;
    ivp_soft_color_table_t rod_bend_colors;

    /* Embedded high-resolution surface mesh (optional) */
    uint32_t            embedded_vertex_count;
    uint32_t           *embedded_tet;      /* embedded_vertex_count */
    float              *embedded_bary;     /* 4 * embedded_vertex_count */
    uint32_t            embedded_tri_count;
    uint32_t           *embedded_tris;     /* 3 * embedded_tri_count */
    uint32_t           *embedded_tri_tets; /* 3 * embedded_tri_count (cohesive cell owner tets) */
};

/* ── Dynamic 4-Way SIMD Deformable QBVH (pure numeric, lives in slab) ──── */

#define IVP_DQBVH_CHILD_EMPTY INT32_MIN

typedef struct ivp_dqbvh_node {
    float   min_x[4];
    float   max_x[4];
    float   min_y[4];
    float   max_y[4];
    float   min_z[4];
    float   max_z[4];
    int32_t child[4];      /* >= 0: internal node index; < 0 (!= INT32_MIN): -(prim_start + 1) */
    int32_t leaf_count[4]; /* > 0 when child[k] < 0 */
    int32_t parent;
    int32_t parent_lane;
    uint32_t pad[2];
} ivp_dqbvh_node_t;

typedef struct ivp_soft_tri_pair {
    uint32_t a;
    uint32_t b;
} ivp_soft_tri_pair_t;

#define IVP_SOFT_NEAR_PER_TRI 24u
#define IVP_SOFT_NEAR_PER_SEGMENT 16u

/* Self-collision of cloth and rods: the pairs of triangles or segments that can meet
 * while no two nodes move more than `slack` towards each other. Kept for one PSI at
 * most. */
typedef struct ivp_soft_near_pairs {
    ivp_soft_tri_pair_t *pairs;  /* slab: from the front, and from the end triangles
                                  * with a common edge */
    ivp_real_t          *at;     /* slab: x, y and z of all nodes at the time */
    uint32_t             cap;
    uint32_t             count;
    uint32_t             wing_count;
    double               slack;
    bool                 valid;
    bool                 this_substep; /* found in the running substep */
    int                  substeps_left;
} ivp_soft_near_pairs_t;

typedef struct ivp_dqbvh {
    ivp_dqbvh_node_t *nodes;         /* points into softbody numeric slab */
    uint32_t         *prim_indices;  /* points into softbody numeric slab */
    /* Boxes of the last refit, IVP_SOFT_BOX_STRIDE floats each: min, 0, max, 0 */
    float            *prim_boxes;    /* of each entry of prim_indices */
    float            *node_boxes;    /* of each node of the body */
    uint32_t          node_count;
    uint32_t          node_cap;
    uint32_t          prim_count;
    uint32_t          prim_cap;
    int32_t           root_index;
    float             root_min[3];
    float             root_max[3];
} ivp_dqbvh_t;

/* ── Pure-numeric SoA nodal storage (lives inside slab_raw) ─────────────── */

typedef struct ivp_soft_nodes_soa {
    uint32_t    count;
    uint32_t    capacity;
    ivp_real_t *last_psi_x;
    ivp_real_t *last_psi_y;
    ivp_real_t *last_psi_z;
    ivp_real_t *pos_x;
    ivp_real_t *pos_y;
    ivp_real_t *pos_z;
    ivp_real_t *sub_prev_x;
    ivp_real_t *sub_prev_y;
    ivp_real_t *sub_prev_z;
    ivp_real_t *interp_x;   /* start of the substep while the bus runs */
    ivp_real_t *interp_y;
    ivp_real_t *interp_z;
    float      *vel_x;
    float      *vel_y;
    float      *vel_z;
    float      *inv_mass;
    float      *rest_inv_mass;
    uint8_t    *pinned_mask;
    uint32_t   *orig_node_id; /* maps split tear nodes back to rest node */
} ivp_soft_nodes_soa_t;

/* ── Soft-body internal events (buffered per-softbody, drained on main thread) */

typedef enum ivp_soft_event_kind {
    IVP_SOFT_EV_NONE          = 0,
    IVP_SOFT_EV_TORN          = 1,
    IVP_SOFT_EV_ANCHOR_BROKEN = 2
} ivp_soft_event_kind_t;

typedef struct ivp_soft_event {
    ivp_soft_event_kind_t    kind;
    ivp_softbody_handle_t    soft_handle;
    ivp_soft_anchor_handle_t anchor_handle;
    ivp_object_t            *rigid_obj;
    uint32_t                 element_index;
    ivp_vec3r_t              point_ws;
    ivp_vec3r_t              normal_ws;
    ivp_real_t               stress_or_force;
} ivp_soft_event_t;

typedef void (*ivp_soft_event_sink_fn)(ivp_environment_t *env,
                                       const ivp_soft_event_t *ev);

/* ── Soft-body runtime instance ─────────────────────────────────────────── */

/* Rows 0-2 of a segment hold its bend-twist constraint with the segment before,
 * rows 3-5 its stretch-shear constraint. */
typedef struct ivp_soft_rod_joint {
    double d3[3];    /* axis of the frame */
    double bend[9];  /* change of the bend when the frame turns; the frame before has the opposite one */
    double inv_len;
    double w_turn;   /* inverse inertia of the frame */
    double turn[3];  /* of the frame, in this step */
    float *lambda_bt;
} ivp_soft_rod_joint_t;

typedef struct ivp_softbody_inst {
    bool                  alive;
    uint32_t              slot;
    uint32_t              generation;
    uint64_t              create_seq;      /* monotonic creation order (slot-independent!) */
    uint32_t              prev_live, next_live; /* creation order across slot reuse and realloc */
    ivp_soft_mesh_t      *mesh;            /* immutable refcounted mesh asset */
    ivp_soft_material_t   material;
    const char           *name;
    void                 *client_data;
    int                   collision_group;
    uint32_t              layer_mask;
    int                   substeps_per_psi;
    bool                  self_collision;
    bool                  two_way_rigid;

    /* Single contiguous pure-numeric SoA slab (exempted via no_reloc span!) */
    unsigned char        *slab_raw;
    size_t                slab_bytes;

    /* Pointers into slab_raw (relocated automatically by ivp_world_arena) */
    ivp_soft_nodes_soa_t  nodes;

    /* Mutable element topology & XPBD lambdas (all inside slab_raw) */
    uint32_t             *tet_nodes;       /* 4 * tet_count (mutated on tear) */
    uint8_t              *tet_alive;       /* tet_count (1 = intact, 0 = torn) */
    float                *tet_lambda_dev;  /* tet_count */
    float                *tet_lambda_vol;  /* tet_count */
    uint32_t             *dyn_tet_order;   /* optional post-fracture recolored order (in slab) */
    uint32_t             *dyn_tet_offsets; /* optional post-fracture recolored offsets (in slab) */
    uint32_t              dyn_tet_color_count;
    bool                  has_dyn_tet_colors;

    uint32_t             *tri_nodes;       /* 3 * tri_cap (cloth or surface+fracture tris) */
    uint32_t             *tri_owner_tet;   /* tri_cap (for tet volumes) */
    uint8_t              *tri_alive;       /* tri_cap (for cloth tearing) */
    uint8_t              *tri_features;  /* self-collision: bits 0-2 nodes, 3-5 edges
                                          * (k, k + 1) that this triangle tests */
    ivp_soft_near_pairs_t near;
    /* While collisions are solved: was a node moved in this pass and in the last one, by
     * how much are the boxes of the tree grown (-1: they are from an earlier pass), and
     * the space the body sweeps */
    bool                  moved, moved_before;
    float                 boxes_margin;
    float                 swept_box[8];
    /* The slot + 1 of the tetrahedral body that this cloth or rod is led out of in this
     * substep and in the last one, or 0, and the direction. node_has_tri marks the nodes.
     * led_left is the distance after which it should be out, led_far what it was at first,
     * and led_tries counts the directions in which something was in the way. */
    uint32_t              led_from, led_from_before;
    double                led_way[3];
    double                led_left, led_far;
    uint32_t              led_tries;
    uint8_t              *node_has_tri;  /* scratch for tri_features and led_from */
    float                *tri_lambda_s;    /* 3 * tri_count (cloth in-plane FEM lambdas) */
    uint32_t              active_tri_count;
    uint32_t              tri_cap;

    uint32_t             *bend_nodes;      /* 4 * bend_count (mutated on cloth tear) */
    uint8_t              *bend_alive;      /* bend_count */
    float                *bend_lambda;     /* bend_count */

    /* Cosserat rod segment orientation quaternions (4 floats x,y,z,w each) */
    float                *rod_last_q;      /* 4 * edge_count (PSI start) */
    float                *rod_q;           /* 4 * edge_count (current) */
    float                *rod_interp_q;    /* 4 * edge_count (AT interpolated) */
    float                *rod_sub_q;       /* 4 * edge_count (substep start) */
    float                *rod_omega;       /* 3 * edge_count (world-space angular velocity) */
    float                *rod_lambda_ss;   /* 3 * edge_count */
    float                *rod_lambda_bt;   /* 3 * rod_bend_count */
    /* Scratch memory of soft_solve_cosserat_rod, per segment */
    ivp_soft_rod_joint_t *rod_joints;
    double               *rod_factor;      /* 36 * edge_count (Cholesky factors of the blocks) */
    double               *rod_coupling;    /* 36 * edge_count (with the segment before) */
    double               *rod_rhs;         /* 6 * edge_count */
    uint32_t             *rod_node_chain;  /* node_capacity (last chain that holds the node) */
    uint8_t              *rod_edge_alive;  /* edge_count */

    /* Embedded mesh dynamic buffers (inside slab_raw) */
    float                *embedded_deformed;    /* 3 * embedded_vertex_count */
    uint32_t             *active_embedded_tris; /* 3 * embedded_tri_count */
    uint32_t              active_embedded_tri_count;

    /* Dynamic 4-way SIMD QBVH (node/prim arrays inside slab_raw) */
    ivp_dqbvh_t           qbvh;
    bool                  qbvh_topology_dirty;

    /* Aerodynamic wind */
    ivp_vec3r_t           wind_vel_ws;
    ivp_real_t            wind_drag;
    ivp_real_t            wind_lift;

    /* Broadphase AABB, swept AT-raycast AABB & motion/sleep state */
    ivp_vec3r_t           aabb_min;
    ivp_vec3r_t           aabb_max;
    ivp_vec3r_t           fat_aabb_min;
    ivp_vec3r_t           fat_aabb_max;
    ivp_vec3r_t           raycast_aabb_min; /* swept union of [last_psi, next_psi] */
    ivp_vec3r_t           raycast_aabb_max;
    float                 calm_time;
    bool                  is_sleeping;
    bool                  stepped_in_bus;
    uint32_t              tear_count;
    uint32_t              broken_anchor_count;
    ivp_time_t            cached_interp_time;
    bool                  cached_interp_valid;

    /* Per-PSI arena-allocated scratch slices (populated in pre_psi on main thread,
     * owned exclusively by this softbody's disjoint island during parallel solve). */
    uint64_t              sleep_support_key; /* what it fell asleep on */
    bool                  sleep_support_valid;
    ivp_object_t        **overlap_objs;
    uint32_t              overlap_count;
    uint32_t             *active_anchors;      /* indices into sys->anchors sorted by create_seq */
    uint32_t              active_anchor_count;

    /* Per-instance event ring (thread-local to this softbody's island) */
    ivp_soft_event_t      local_events[IVP_SOFT_LOCAL_EVENTS_CAP];
    uint32_t              local_event_count;
} ivp_softbody_inst_t;

/* ── Soft-body rigid/world anchor ───────────────────────────────────────── */

typedef struct ivp_soft_anchor {
    bool         alive;
    bool         broken_pending;   /* set by owning island worker; retired serially in post_psi */
    uint32_t     slot;
    uint32_t     generation;
    uint64_t     create_seq;       /* monotonic creation order */
    uint32_t     soft_slot;
    uint32_t     soft_gen;
    uint32_t     node_index;
    ivp_object_t *rigid_obj;       /* NULL = static world anchor */
    ivp_vec3r_t  anchor_pos_os;    /* world space if rigid_obj == NULL, else object space */
    ivp_real_t   compliance;
    ivp_real_t   break_force;
    float        lambda;
    double       hold_ws[3];       /* impulse of this PSI that holds the body at a pinned node */
} ivp_soft_anchor_t;

/* ── Priority-460 Single Interleaved Multiphysics Bus Controller ────────── */

typedef struct ivp_mp_bus_ctrl {
    ivp_sim_ctrl_t           base; /* MUST be first for ivp_sim_ctrl_t* cast */
    struct ivp_soft_system  *sys;
    ivp_pvec_t               controlled_cores; /* ivp_core_t* in this island */
    uint32_t                *soft_slots;
    uint32_t                 soft_count;
    uint32_t                 soft_cap;
#if IVP_ENABLE_CHARACTER
    uint32_t                *char_slots;
    uint32_t                 char_count;
    uint32_t                 char_cap;
#endif
    bool                     attached;
    bool                     in_use;
    /* In soft_arena, valid from pre_psi to post_sim_units */
    ivp_softbody_inst_t        **scratch_softs;
    struct ivp_mp_shadow_rigid  *scratch_proxies;
    struct mp_rigid_set         *scratch_set;
    uint32_t                     scratch_proxy_cap;
} ivp_mp_bus_ctrl_t;

/* ── Environment-owned soft-body & multiphysics manager (lazy NULL init) ── */

typedef struct ivp_soft_system {
    ivp_environment_t     *env;
    const ivp_allocator_t *allocator;
    ivp_arena_t            soft_arena; /* per-PSI scratch arena (idle-cleared for CoW) */

    ivp_softbody_inst_t   *bodies;
    uint32_t               body_cap;
    uint32_t               body_count;
    uint32_t               first_live, last_live;
    uint64_t               next_body_seq;

    ivp_soft_anchor_t     *anchors;
    uint32_t               anchor_cap;
    uint32_t               anchor_count;
    uint64_t               next_anchor_seq;

    /* Pooled priority-460 bus controllers (one per coupled mixed island) */
    ivp_mp_bus_ctrl_t    **bus_ctrls;
    uint32_t               bus_ctrl_count;
    uint32_t               bus_ctrl_cap;

    /* When true (ivp_world_t), host world & snapshots own all ivp_soft_mesh_t refs. */
    bool                   external_mesh_pinning;

    /* Optional world event sink (NULL in classic ivp_environment_t mode) */
    ivp_soft_event_sink_fn event_sink;
} ivp_soft_system_t;

/* ── Internal cross-module entry points ─────────────────────────────────── */

/* ivp_soft_system.c lifecycle hooks invoked from ivp_environment.c / ivp_world.c */
void ivp_soft_system_destroy(ivp_environment_t *env);
void ivp_soft_system_pre_psi(ivp_environment_t *env);
void ivp_soft_system_post_sim_units(ivp_environment_t *env);
void ivp_soft_system_on_object_deleted(ivp_environment_t *env, ivp_object_t *obj);
void ivp_soft_system_reset_time(ivp_environment_t *env, double offset);

/* CoW snapshot & rewind hooks invoked from ivp_world.c / ivp_rewind.c */
void   ivp_soft_system_set_external_mesh_pinning(ivp_environment_t *env, bool external);
size_t ivp_soft_system_collect_live_meshes(const ivp_environment_t *env,
                                           ivp_soft_mesh_t **out_meshes,
                                           size_t max_meshes);
void   ivp_soft_system_clear_idle_arenas(ivp_environment_t *env);
size_t ivp_soft_system_collect_no_reloc_spans(const ivp_environment_t *env,
                                              uintptr_t arena_base,
                                              size_t arena_used,
                                              ivp_no_reloc_span_t *out_spans,
                                              size_t max_spans);
void   ivp_soft_system_set_event_sink(ivp_environment_t *env,
                                      ivp_soft_event_sink_fn sink);
uint64_t ivp_soft_system_hash_body(const ivp_environment_t *env,
                                   ivp_softbody_handle_t handle,
                                   uint64_t seed);

/* ivp_multiphysics_bus.c */
bool ivp_mp_bus_ctrl_is_parallel_safe(const ivp_sim_ctrl_t *c);
ivp_mp_bus_ctrl_t *ivp_mp_bus_ctrl_create(ivp_soft_system_t *sys);
void ivp_mp_bus_ctrl_destroy(ivp_mp_bus_ctrl_t *ctrl);
void ivp_mp_bus_ctrl_detach(ivp_mp_bus_ctrl_t *ctrl, bool silently);
void ivp_mp_bus_ctrl_drop_scratch(ivp_mp_bus_ctrl_t *ctrl);
bool ivp_mp_bus_ctrl_assign(ivp_mp_bus_ctrl_t *ctrl,
                            ivp_core_t *const *cores, uint32_t core_count,
                            const uint32_t *soft_slots, uint32_t soft_count,
                            const uint32_t *char_slots, uint32_t char_count,
                            uint64_t group_seq,
                            bool wake_cores);
void ivp_mp_bus_solve_free_soft_group(ivp_soft_system_t *sys,
                                      ivp_softbody_inst_t **sbs,
                                      uint32_t sb_count,
                                      const uint32_t *char_slots,
                                      uint32_t char_count,
                                      double dt_psi,
                                      bool allow_inner_parallel);

/* ivp_deform_qbvh.c */
uint32_t ivp_dqbvh_calc_max_nodes(uint32_t prim_cap);
void     ivp_dqbvh_build(ivp_softbody_inst_t *sb);
void     ivp_dqbvh_refit(ivp_softbody_inst_t *sb, float fat_margin);
void     ivp_dqbvh_refit_swept(ivp_softbody_inst_t *sb, float fat_margin);
#define IVP_SOFT_BOX_STRIDE 8u
#define IVP_SOFT_PAIR_BATCH 128u

static inline bool ivp_soft_boxes_meet(const float *a, const float *b)
{
#if IVP_ARM64_NEON
    /* By the signs of the differences: with -frounding-math, clang splits vector
     * comparisons into scalar ones. */
    const float32x4_t ab = vsubq_f32(vld1q_f32(b + 4), vld1q_f32(a));
    const float32x4_t ba = vsubq_f32(vld1q_f32(a + 4), vld1q_f32(b));
    return vminvq_s32(vorrq_s32(vreinterpretq_s32_f32(ab), vreinterpretq_s32_f32(ba))) >= 0;
#else
    return (a[0] <= b[4]) & (b[0] <= a[4]) & (a[1] <= b[5]) & (b[1] <= a[5]) &
           (a[2] <= b[6]) & (b[2] <= a[6]);
#endif
}

/* Finds all pairs of triangles whose boxes come within 2 * margin of each other and
 * hands them to fn in batches. Refits the tree first; `swept` boxes also cover the
 * start of the substep (nodes.interp_*). fn may move nodes, which leaves the boxes
 * behind. */
typedef void (*ivp_soft_tri_pairs_fn)(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                      uint32_t count, void *user);
void     ivp_dqbvh_visit_self_pairs(ivp_softbody_inst_t *sb, float margin, bool swept,
                                    ivp_soft_tri_pairs_fn fn, void *user);
/* The same between two bodies. Both must have been refitted (ivp_dqbvh_refit_substep). */
void     ivp_dqbvh_visit_body_pairs(ivp_softbody_inst_t *sb_a, ivp_softbody_inst_t *sb_b,
                                    ivp_soft_tri_pairs_fn fn, void *user);
/* The first of each pair is a segment of the rod. */
void     ivp_dqbvh_visit_rod_pairs(ivp_softbody_inst_t *rod, ivp_softbody_inst_t *sb,
                                   ivp_soft_tri_pairs_fn fn, void *user);
/* The triangles whose boxes hold the point, in ascending order. False if there are
 * more than `cap` of them, or no tree. */
bool     ivp_dqbvh_collect_at(const ivp_softbody_inst_t *sb, const float p[3],
                              uint32_t *out, uint32_t cap, uint32_t *count);
/* Boxes that cover the substep so far */
void     ivp_dqbvh_refit_substep(ivp_softbody_inst_t *sb, float margin);
/* Only the boxes of the nodes, not the tree */
void     ivp_dqbvh_refit_node_boxes(ivp_softbody_inst_t *sb, float margin, bool swept);
bool     ivp_dqbvh_raycast_interp(const ivp_softbody_inst_t *sb,
                                  const ivp_vec3r_t *start_ws,
                                  const ivp_vec3r_t *dir_unit_ws,
                                  ivp_real_t max_length,
                                  ivp_soft_ray_hit_t *out_hit);

/* ivp_soft_self_collision.c */
/* `alone`: no other body in the island */
void ivp_soft_collision_begin_substep(ivp_softbody_inst_t *sb, bool alone, bool first, int substeps_left);
/* Collisions of the bodies of an island with themselves and each other.
 * crossings_only: only undo what later solvers of the substep pushed through. */
void ivp_soft_solve_collisions(ivp_softbody_inst_t *const *sbs, uint32_t count, bool crossings_only);

/* ivp_soft_neohookean.c */
void ivp_soft_solve_internal_substep(ivp_soft_system_t *sys,
                                     ivp_softbody_inst_t *sb,
                                     float h,
                                     bool allow_inner_parallel);
void ivp_soft_apply_wind_forces(ivp_softbody_inst_t *sb, float h);
/* Cosine from which a face counts as in the way of a cloth that is led out */
#define IVP_SOFT_LED_BLOCKED 0.3
/* Moves nodes of sb_v that are in (with from_inside) or close to the tetrahedral body
 * sb_t out of it, but not back against `through`, if it is given: a cloth passes through
 * the body in that direction. Returns whether any node was moved. */
bool ivp_soft_push_nodes_out_of_tets(ivp_softbody_inst_t *sb_v, ivp_softbody_inst_t *sb_t,
                                     float min_dist, float mu_fric, bool from_inside,
                                     const double *through);
void ivp_soft_evaluate_fracture(const ivp_soft_system_t *sys, ivp_softbody_inst_t *sb);
void ivp_soft_rod_predict(ivp_softbody_inst_t *sb, float h);
void ivp_soft_rod_update_velocity(ivp_softbody_inst_t *sb, float inv_h);
void ivp_soft_update_embedded_mesh(ivp_softbody_inst_t *sb, bool use_interp);
void ivp_soft_record_local_event(ivp_softbody_inst_t *sb,
                                 const ivp_soft_event_t *ev);

/* Helper: object-space to world-space transform using core pose */
static inline void ivp_soft_object_point_to_core_space(
    const ivp_object_t *obj, const ivp_vec3r_t *p_os, ivp_vec3r_t *out_cs)
{
    ivp_vec3r_t p = *p_os;
    if (obj->q_core_f_object) {
        ivp_mat3r_t r;
        ivp_quat_to_mat3(obj->q_core_f_object, &r);
        ivp_vec3r_t rot_p;
        rot_p.k[0] = r.rows[0].k[0] * p.k[0] + r.rows[0].k[1] * p.k[1] + r.rows[0].k[2] * p.k[2];
        rot_p.k[1] = r.rows[1].k[0] * p.k[0] + r.rows[1].k[1] * p.k[1] + r.rows[1].k[2] * p.k[2];
        rot_p.k[2] = r.rows[2].k[0] * p.k[0] + r.rows[2].k[1] * p.k[1] + r.rows[2].k[2] * p.k[2];
        p = rot_p;
    }
    if (!obj->shift_core_f_object_is_zero) {
        p.k[0] += obj->shift_core_f_object.k[0];
        p.k[1] += obj->shift_core_f_object.k[1];
        p.k[2] += obj->shift_core_f_object.k[2];
    }
    *out_cs = p;
}

static inline void ivp_soft_world_point_to_object_space(
    const ivp_object_t *obj, const ivp_vec3r_t *p_ws, ivp_vec3r_t *out_os)
{
    const ivp_core_t *core = obj->physical_core;
    const ivp_transform_r_t *m = &core->m_world_f_core_last_psi;
    const ivp_real_t dx = p_ws->k[0] - m->pos.k[0];
    const ivp_real_t dy = p_ws->k[1] - m->pos.k[1];
    const ivp_real_t dz = p_ws->k[2] - m->pos.k[2];
    ivp_vec3r_t p_cs;
    p_cs.k[0] = m->rot.rows[0].k[0] * dx + m->rot.rows[1].k[0] * dy + m->rot.rows[2].k[0] * dz;
    p_cs.k[1] = m->rot.rows[0].k[1] * dx + m->rot.rows[1].k[1] * dy + m->rot.rows[2].k[1] * dz;
    p_cs.k[2] = m->rot.rows[0].k[2] * dx + m->rot.rows[1].k[2] * dy + m->rot.rows[2].k[2] * dz;
    if (!obj->shift_core_f_object_is_zero) {
        p_cs.k[0] -= obj->shift_core_f_object.k[0];
        p_cs.k[1] -= obj->shift_core_f_object.k[1];
        p_cs.k[2] -= obj->shift_core_f_object.k[2];
    }
    if (obj->q_core_f_object) {
        ivp_mat3r_t r;
        ivp_quat_to_mat3(obj->q_core_f_object, &r);
        out_os->k[0] = r.rows[0].k[0] * p_cs.k[0] + r.rows[1].k[0] * p_cs.k[1] + r.rows[2].k[0] * p_cs.k[2];
        out_os->k[1] = r.rows[0].k[1] * p_cs.k[0] + r.rows[1].k[1] * p_cs.k[1] + r.rows[2].k[1] * p_cs.k[2];
        out_os->k[2] = r.rows[0].k[2] * p_cs.k[0] + r.rows[1].k[2] * p_cs.k[1] + r.rows[2].k[2] * p_cs.k[2];
    } else {
        *out_os = p_cs;
    }
}

#if IVP_ENABLE_TERRAIN
/* Wake sleeping softbodies whose world AABB overlaps a dirty terrain tile. */
struct ivp_dirty_region;
void     ivp_soft_system_wake_region(ivp_environment_t *env,
                                     const struct ivp_dirty_region *region);
#endif

/* KCC <-> Softbody two-way coupling helpers (query barycentric support,
 * evaluate moving deformed support point, distribute impulse to nodes). */
bool     ivp_soft_system_query_element_support(const ivp_environment_t *env,
                                               ivp_softbody_handle_t handle,
                                               uint32_t element_index,
                                               const double query_pt_ws[3],
                                               double out_bary[3],
                                               double out_pos_ws[3],
                                               double out_vel_ws[3]);

bool     ivp_soft_system_eval_element_bary(const ivp_environment_t *env,
                                           ivp_softbody_handle_t handle,
                                           uint32_t element_index,
                                           const double bary[3],
                                           double out_pos_ws[3],
                                           double out_vel_ws[3]);

void     ivp_soft_system_apply_element_impulse(ivp_environment_t *env,
                                               ivp_softbody_handle_t handle,
                                               uint32_t element_index,
                                               const double bary[3],
                                               const double impulse_ws[3]);

/* Canonical little-endian .ivpasset payload codec owned by ivp_soft_mesh.c. */
bool             ivp_soft_mesh_write_le(const ivp_soft_mesh_t *mesh,
                                        ivp_le_writer_t *w);
ivp_soft_mesh_t *ivp_soft_mesh_read_le(ivp_le_reader_t *r,
                                       ivp_result_t *result);

#endif /* IVP_SOFT_INTERNAL_H */

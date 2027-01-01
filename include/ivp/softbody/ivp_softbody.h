/* ivp_softbody.h -- Native deformable soft-body, cloth shell, and Cosserat rod
 * physics for libivp.
 *
 * Non-interference contract:
 *   - Pure rigid-body environments keep env->pl->soft_system == NULL (zero
 *     allocations, zero ov_tree writes, zero RNG/movement-check drift, 0 ULP
 *     parity impact across all reference scenarios).
 *   - Coupled soft-rigid islands execute through a single interleaved
 *     priority-460 (IVP_CP_STIFF_SPRINGS) multiphysics bus controller that
 *     reads/writes synchronous core->speed and core->rot_speed only.
 *   - Dynamic nodal SoA buffers live in pure-numeric no_reloc spans inside
 *     ivp_world_arena_t for bit-exact cross-thread 4 KiB CoW snapshot
 *     compatibility.
 */
#ifndef IVP_SOFTBODY_H
#define IVP_SOFTBODY_H

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_time.h>
#include <ivp/base/ivp_types.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_handle.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/math/ivp_transform.h>
#include <ivp/math/ivp_vec3.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Opaque immutable topology asset & generational handles ─────────────── */

typedef struct ivp_soft_mesh ivp_soft_mesh_t;
typedef ivp_handle_t         ivp_softbody_handle_t;
typedef ivp_handle_t         ivp_soft_anchor_handle_t;

static inline ivp_softbody_handle_t ivp_softbody_handle_invalid(void)
{
    return ivp_handle_invalid();
}

static inline bool ivp_softbody_handle_is_valid(ivp_softbody_handle_t h)
{
    return ivp_handle_is_valid(h);
}

static inline ivp_soft_anchor_handle_t ivp_soft_anchor_handle_invalid(void)
{
    return ivp_handle_invalid();
}

static inline bool ivp_soft_anchor_handle_is_valid(ivp_soft_anchor_handle_t h)
{
    return ivp_handle_is_valid(h);
}

/* ── Soft-body continuum kinds & physical material ──────────────────────── */

typedef enum ivp_softbody_kind {
    IVP_SOFTBODY_TET_VOLUME   = 0, /* 3D Stable Neo-Hookean tetrahedral FEM */
    IVP_SOFTBODY_CLOTH_SHELL  = 1, /* 2D in-plane FEM + dihedral bending    */
    IVP_SOFTBODY_COSSERAT_ROD = 2  /* 1D stretch-shear + bend-twist rod     */
} ivp_softbody_kind_t;

typedef struct ivp_soft_material {
    ivp_material_t surface;              /* friction, elasticity, adhesion                 */
    ivp_real_t     density;              /* kg/m^3 (default: 1000.0)                       */
    ivp_real_t     youngs_modulus;       /* Pa (jelly ~2e4, rubber ~1e6, cloth ~5e5)       */
    ivp_real_t     poissons_ratio;       /* [0.05, 0.5] (default: 0.45; 0.5=incompressible)*/
    ivp_real_t     bending_stiffness;    /* shell: Pa*m^3; rod: N*m^2, for bend (EI) and twist (GJ) */
    ivp_real_t     strain_rate_damping;  /* Rayleigh strain-rate damping [0.0, 1.0]        */
    ivp_real_t     fracture_stress;      /* Peak tensile stress threshold Pa (0 = intact)  */
    ivp_real_t     thickness;            /* Contact half-thickness / rod radius m (0.02)   */
    ivp_real_t     cloth_warp_scale;     /* 2D cloth warp (u) stiffness multiplier (1.0)   */
    ivp_real_t     cloth_weft_scale;     /* 2D cloth weft (v) stiffness multiplier (1.0)   */
    ivp_real_t     cloth_shear_scale;    /* 2D cloth in-plane shear multiplier (1.0)       */
} ivp_soft_material_t;

void ivp_soft_material_init(ivp_soft_material_t *mat);

/* ── Immutable refcounted topology asset (shared across threads & snapshots) */

typedef struct ivp_soft_mesh_desc {
    ivp_softbody_kind_t kind;
    uint32_t            node_count;
    const ivp_real_t   *rest_positions_os;     /* 3 * node_count */
    const uint8_t      *node_pinned_flags;     /* optional: 1 = initially pinned */
    uint32_t            max_tear_extra_nodes;  /* extra node slots for tearing (0 = auto; at most what the mesh can use) */

    uint32_t            tet_count;
    const uint32_t     *tet_indices;           /* 4 * tet_count */
    uint32_t            tri_count;
    const uint32_t     *tri_indices;           /* 3 * tri_count */
    uint32_t            edge_count;
    const uint32_t     *edge_indices;          /* 2 * edge_count */
    ivp_vec3r_t         rod_reference_up_os;   /* Cosserat rod reference normal (default 0,1,0) */

    /* Optional embedded high-resolution surface mesh (barycentrically bound
     * with cohesive cell tracking to prevent cross-seam stringing on tear). */
    uint32_t            embedded_vertex_count;
    const float        *embedded_positions_os; /* 3 * embedded_vertex_count */
    uint32_t            embedded_tri_count;
    const uint32_t     *embedded_tri_indices;  /* 3 * embedded_tri_count */
} ivp_soft_mesh_desc_t;

void             ivp_soft_mesh_desc_init(ivp_soft_mesh_desc_t *desc);
ivp_soft_mesh_t *ivp_soft_mesh_create(const ivp_soft_mesh_desc_t *desc,
                                      ivp_result_t *result);
ivp_soft_mesh_t *ivp_soft_mesh_create_from_voxel_grid(
    const uint8_t *occupancy_zyx,
    int32_t dim_x, int32_t dim_y, int32_t dim_z,
    ivp_real_t voxel_size,
    bool fracture_enabled,
    ivp_result_t *result);
ivp_soft_mesh_t *ivp_soft_mesh_retain(ivp_soft_mesh_t *mesh);
void             ivp_soft_mesh_release(ivp_soft_mesh_t *mesh);

ivp_softbody_kind_t ivp_soft_mesh_kind(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_node_count(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_tet_count(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_tri_count(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_edge_count(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_embedded_vertex_count(const ivp_soft_mesh_t *mesh);
uint32_t            ivp_soft_mesh_embedded_tri_count(const ivp_soft_mesh_t *mesh);
size_t              ivp_soft_mesh_memory_bytes(const ivp_soft_mesh_t *mesh);

/* ── Classic ivp_environment_t soft-body API ────────────────────────────── */

typedef struct ivp_softbody_desc {
    ivp_soft_mesh_t    *mesh;             /* required (retained internally) */
    ivp_transform_r_t   world_from_mesh;  /* initial world transform        */
    ivp_soft_material_t material;
    const char         *name;             /* optional debug name (borrowed) */
    void               *client_data;
    int                 collision_group;  /* 0 = none                       */
    uint32_t            layer_mask;       /* default: 0xFFFFFFFF            */
    int                 substeps_per_psi; /* default: 6 (clamped to 1..16)  */
    bool                self_collision;   /* default: true                  */
    bool                two_way_rigid;    /* default: true                  */
} ivp_softbody_desc_t;

void         ivp_softbody_desc_init(ivp_softbody_desc_t *desc);
ivp_result_t ivp_softbody_create(ivp_environment_t *env,
                                 const ivp_softbody_desc_t *desc,
                                 ivp_softbody_handle_t *out_handle);
ivp_result_t ivp_softbody_destroy(ivp_environment_t *env,
                                  ivp_softbody_handle_t handle);
bool         ivp_softbody_is_alive(const ivp_environment_t *env,
                                   ivp_softbody_handle_t handle);

/* Holds a node at a point of a body. The point should lie on the body or close
 * to it: a light body on a lever much longer than its radius can be shaken ever
 * faster where something else holds the same node, as the body moves once per
 * PSI and the nodes once per substep. */
ivp_result_t ivp_softbody_attach_node_to_object(
    ivp_environment_t        *env,
    ivp_softbody_handle_t     soft_handle,
    uint32_t                  node_index,
    ivp_object_t             *rigid_object,    /* NULL = world static anchor */
    const ivp_vec3r_t        *anchor_point_ws,
    ivp_real_t                compliance,
    ivp_real_t                break_force,
    ivp_soft_anchor_handle_t *out_anchor);

ivp_result_t ivp_softbody_detach_anchor(ivp_environment_t *env,
                                        ivp_soft_anchor_handle_t anchor);
bool         ivp_softbody_anchor_is_alive(const ivp_environment_t *env,
                                          ivp_soft_anchor_handle_t anchor);

ivp_result_t ivp_softbody_set_wind(ivp_environment_t *env,
                                   ivp_softbody_handle_t handle,
                                   const ivp_vec3r_t *wind_velocity_ws,
                                   ivp_real_t drag_coeff,
                                   ivp_real_t lift_coeff);

void         ivp_softbody_apply_explosion(ivp_environment_t *env,
                                          const ivp_vec3r_t *center_ws,
                                          ivp_real_t radius,
                                          ivp_real_t peak_pressure_pa);

ivp_result_t ivp_softbody_add_node_impulse(ivp_environment_t *env,
                                           ivp_softbody_handle_t handle,
                                           uint32_t node_index,
                                           const ivp_vec3r_t *impulse_ws);

ivp_result_t ivp_softbody_set_node_position(ivp_environment_t *env,
                                            ivp_softbody_handle_t handle,
                                            uint32_t node_index,
                                            const ivp_vec3r_t *pos_ws,
                                            bool pin_node);

ivp_result_t ivp_softbody_wake(ivp_environment_t *env,
                               ivp_softbody_handle_t handle);

/* Runtime diagnostics */
typedef struct ivp_softbody_stats {
    uint32_t   active_nodes;
    uint32_t   active_elements;   /* alive tets / tris / rod edges */
    uint32_t   active_surface_tris;
    uint32_t   tear_count;
    uint32_t   broken_anchor_count;
    ivp_real_t kinetic_energy;
    ivp_real_t total_volume;      /* 3D tet volume sum (0 for cloth/rod) */
    ivp_vec3r_t center_of_mass_ws;
    ivp_vec3r_t linear_momentum_ws;
    bool       is_sleeping;
} ivp_softbody_stats_t;

ivp_result_t ivp_softbody_get_stats(const ivp_environment_t *env,
                                    ivp_softbody_handle_t handle,
                                    ivp_softbody_stats_t *out_stats);

/* AT sub-PSI synchronized render view (interpolated between [last_psi, next_psi]). */
typedef struct ivp_softbody_render_view {
    uint32_t          node_count;
    const ivp_real_t *interp_pos_x;
    const ivp_real_t *interp_pos_y;
    const ivp_real_t *interp_pos_z;
    uint32_t          active_tri_count;          /* exterior + exposed fracture faces */
    const uint32_t   *active_tri_indices;        /* 3 * active_tri_count              */
    uint32_t          embedded_vertex_count;
    const float      *embedded_deformed_ws;      /* 3 * embedded_vertex_count         */
    uint32_t          active_embedded_tri_count; /* tear-masked cohesive triangles    */
    const uint32_t   *active_embedded_tris;
    ivp_vec3r_t       aabb_min;
    ivp_vec3r_t       aabb_max;
    bool              is_sleeping;
} ivp_softbody_render_view_t;

ivp_result_t ivp_softbody_get_render_view_at(ivp_environment_t *env,
                                             ivp_softbody_handle_t handle,
                                             ivp_time_t at_time,
                                             ivp_softbody_render_view_t *out_view);

/* AT sub-PSI synchronized surface raycast. */
typedef struct ivp_soft_ray_hit {
    ivp_softbody_handle_t handle;
    ivp_real_t            hit_distance;
    ivp_vec3r_t           hit_point_ws;
    ivp_vec3r_t           hit_normal_ws;
    uint32_t              tri_index;
    uint32_t              nearest_node;
    float                 barycentric[3];
} ivp_soft_ray_hit_t;

bool ivp_softbody_raycast_at(ivp_environment_t *env,
                             ivp_time_t at_time,
                             const ivp_vec3r_t *start_ws,
                             const ivp_vec3r_t *dir_unit_ws,
                             ivp_real_t max_length,
                             uint32_t layer_mask,
                             ivp_soft_ray_hit_t *out_hit);

#ifdef __cplusplus
}
#endif

#endif /* IVP_SOFTBODY_H */

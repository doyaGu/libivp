/* ivp_mindist_core.c — port of IVP_Mindist / IVP_Mindist_Manager and friends
 *
 * Reference: ivp_physics/ivp_mindist.cxx, ivp_mindist_macros.hxx,
 * ivp_mindist_recursive.cxx, ivp_oo_watcher.cxx, ivp_coll_del_root_mindist.cxx,
 * ivp_surface_manager/ivp_surman_polygon.cxx (get_all_ledges_within_radius).
 */
#include <ivp/collision/ivp_collision_core.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_surman.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/base/ivp_assert.h>
#include <ivp/base/ivp_message.h>
#include <ivp/diagnostics/ivp_debug_manager.h>
#include <ivp/diagnostics/ivp_statistic_manager.h>
#ifdef IVP_HOME_BUILD
#include <ivp/diagnostics/ivp_clustering_visualizer.h>
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include "collision/ivp_lvec.h"
#include "collision/ivp_mindist_debug.h"
#include "collision/ivp_mindist_event_internal.h"
#include "collision/ivp_mindist_region_internal.h"
#include "collision/ivp_ov_query.h"
#include <ivp/collision/ivp_ray_solver.h>
#include "dynamics/ivp_env_pipeline.h"
#include "collision/ivp_recheck_diagnostics.h"
#include "collision/ivp_collision_diff.h"
#include "dynamics/ivp_env_internal.h"
#include "dynamics/ivp_env_hot.h"
#include "solver/ivp_friction_internal.h"
#include "math/ivp_x87.h"


#ifdef IVP_BENCHMARK_DIAGNOSTICS
static ivp_recheck_diagnostics_t recheck_diagnostics;
void ivp_recheck_diagnostics_reset(void)
{
    recheck_diagnostics = (ivp_recheck_diagnostics_t){0};
    ivp_contact_recalc_diagnostics_reset();
}
ivp_recheck_diagnostics_t ivp_recheck_diagnostics_get(void)
{
    return recheck_diagnostics;
}
ivp_recheck_diagnostics_t *ivp_recheck_diagnostics_mutable(void)
{
    return &recheck_diagnostics;
}
#endif

/* phantom glue (ivp_controller_phantom.c) */
void  ivp_phantom_mindist_entered_volume(void *controller_phantom, ivp_mindist_t *md);
void  ivp_phantom_mindist_left_volume(void *controller_phantom, ivp_mindist_t *md);
float ivp_phantom_get_exit_policy_extra_radius(void *controller_phantom);

/* ivp_lcls (ivp_mindist_minimize.c) */
D ivp_lcls_calc_qlen_PF_F_space(const ivp_compact_ledge_t *ledge, const ivp_compact_triangle_t *tri,
                                const ivp_vec3r_t *object_pos);

/* ── IVP_Mindist_Settings ───────────────────────────────────────────────── */

void ivp_mindist_settings_set_collision_tolerance(ivp_mindist_settings_t *s, double t)
{
    s->real_coll_dist = (float)(0.1f * t);
    s->min_coll_dists = (float)((double)s->real_coll_dist + 0.9f * t);
    s->minimum_friction_dist = (float)((double)s->min_coll_dists + 0.0f * t);
    for (int i = IVP_MAX_STEPS_FOR_COLLDIST_DECREASE - 1; i >= 0; i--) {
        s->coll_dists[i] = (float)((double)s->min_coll_dists +
                                   ((double)i / (double)IVP_MAX_STEPS_FOR_COLLDIST_DECREASE) *
                                       (double)(s->minimum_friction_dist - s->min_coll_dists));
    }
    s->friction_dist = (float)((double)s->minimum_friction_dist + 1.0f * t);
    s->keeper_dist = (float)((double)s->friction_dist + 0.3f * t);
    /* ivp_sqrtf(IVP_DOUBLE) of a float product */
    s->speed_after_keeper_dist = (float)sqrt((double)(2.0f * (s->keeper_dist - s->min_coll_dists) * 9.81f));
    s->distance_keepers_safety = (float)(0.01f * t);
    s->max_distance_for_friction = (float)((double)s->friction_dist + 2.5f * t);
    s->max_distance_for_impact_system = (float)((double)s->friction_dist + 20.0f * t);
    s->min_vertical_speed_at_collision = (float)(2.0f * t);
    s->mindist_change_force_dist = s->min_coll_dists * 0.1f;
}

void ivp_mindist_settings_init(ivp_mindist_settings_t *s)
{
    ivp_mindist_settings_set_collision_tolerance(s, 0.01f);
    s->event_queue_min_delta_time_base = 1.0f;
    s->max_spawned_mindist_count = 1000;
}

ivp_real_t ivp_mindist_get_coll_dist(const ivp_mindist_t *md)
{
    return ivp_mindist_collision_distance(md);
}

/* ── object helpers ─────────────────────────────────────────────────────── */

static const ivp_compact_ledge_t *ball_ledge(void)
{
    return ivp_surman_ball_dummy_ledge();
}

static inline bool obj_is_ball(const ivp_object_t *o) { return o->type == IVP_OBJECT_BALL; }

static const ivp_compact_ledgetree_node_t *obj_ledgetree_root(const ivp_object_t *o)
{
    const ivp_surman_t *sm = o->surman;
    if (!sm) return NULL;
    /* only managers that expose a ledgetree (IVP_SurfaceManager_Polygon);
     * grid / custom managers are queried through get_all_ledges_within_radius */
    return sm->vtable->get_ledgetree_root ? sm->vtable->get_ledgetree_root(sm) : NULL;
}

/* IVP_SurfaceManager::get_single_convex */
static const ivp_compact_ledge_t *obj_get_single_convex(const ivp_object_t *o)
{
    if (obj_is_ball(o)) return ball_ledge();
    const ivp_compact_ledgetree_node_t *root = obj_ledgetree_root(o);
    if (root) {
        if (ivp_ledgetree_is_terminal(root)) return ivp_ledgetree_get_compact_ledge(root);
        return ivp_ledgetree_get_compact_hull(root);
    }
    return o->surman ? ivp_surman_get_single_convex(o->surman) : NULL;
}

/* IVP_SurfaceManager_Polygon_Solver::traverse_cluster */
#define LEDGE_COLLECTION_INLINE_CAP 32

typedef struct ledge_collection {
    const ivp_compact_ledge_t *inline_items[LEDGE_COLLECTION_INLINE_CAP];
    const ivp_compact_ledge_t **items;
    int count;
    ivp_pvec_t overflow;
    bool using_overflow;
    bool failed;
} ledge_collection_t;

static void ledge_collection_init(ledge_collection_t *collection,
                                  const ivp_allocator_t *allocator)
{
    collection->items = collection->inline_items;
    collection->count = 0;
    collection->using_overflow = false;
    collection->failed = false;
    ivp_pvec_init_with_allocator(&collection->overflow, allocator);
}

static void ledge_collection_destroy(ledge_collection_t *collection)
{
    if (collection->using_overflow) {
        ivp_pvec_clear(&collection->overflow);
    }
}

static bool ledge_collection_add(ledge_collection_t *collection,
                                 const ivp_compact_ledge_t *ledge)
{
    if (collection->failed) return false;
    if (!collection->using_overflow) {
        if (collection->count < LEDGE_COLLECTION_INLINE_CAP) {
            collection->inline_items[collection->count++] = ledge;
            return true;
        }
        if (!ivp_pvec_reserve(&collection->overflow, LEDGE_COLLECTION_INLINE_CAP * 2)) {
            collection->failed = true;
            return false;
        }
        for (int i = 0; i < collection->count; ++i) {
            (void)ivp_pvec_add(&collection->overflow, (void *)collection->inline_items[i]);
        }
        collection->using_overflow = true;
    }
    if (ivp_pvec_add(&collection->overflow, (void *)ledge) < 0) {
        collection->failed = true;
        return false;
    }
    collection->items = (const ivp_compact_ledge_t **)collection->overflow.elems;
    collection->count = collection->overflow.n;
    return true;
}

static void traverse_cluster_recursive(const ivp_compact_ledgetree_node_t *node,
                                       const ivp_vec3r_t *visitor_pos_os, D radius,
                                       ledge_collection_t *out)
{
    if (out->failed) return;
    const D work = (D)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    ivp_vec3r_t dist_vec;
    ivp_vec3f_t center;
    lvf_set3(&center, node->center[0], node->center[1], node->center[2]);
    lvp_subtract2_fp(&dist_vec, &center, visitor_pos_os);
    D check_dist = radius + (D)node->radius;
    if (lvp_quad_length(&dist_vec) > check_dist * check_dist) return;
    float work2 = (float)(work * (D)node->radius);
    /* uchar * IVP_FLOAT is a float product */
    if ((D)fabs((double)dist_vec.k[0]) >= ((D)((float)node->box_sizes[0] * work2) + radius)) return;
    if ((D)fabs((double)dist_vec.k[1]) >= ((D)((float)node->box_sizes[1] * work2) + radius)) return;
    if ((D)fabs((double)dist_vec.k[2]) >= ((D)((float)node->box_sizes[2] * work2) + radius)) return;
    const ivp_compact_ledge_t *hull = ivp_ledgetree_get_compact_hull(node);
    if (hull) {
        (void)ledge_collection_add(out, hull);
        return;
    }
    if (ivp_ledgetree_is_terminal(node)) {
        const ivp_compact_ledge_t *ledge = ivp_ledgetree_get_compact_ledge(node);
        if (ivp_ledge_get_n_triangles(ledge) == 2) {
            D qdist = ivp_lcls_calc_qlen_PF_F_space(ledge, ivp_ledge_get_first_triangle(ledge), visitor_pos_os);
            if (qdist > radius * radius) return;
        }
        (void)ledge_collection_add(out, ledge);
        return;
    }
    traverse_cluster_recursive(ivp_ledgetree_left_son(node), visitor_pos_os, radius, out);
    traverse_cluster_recursive(ivp_ledgetree_right_son(node), visitor_pos_os, radius, out);
}

static void traverse_cluster(const ivp_compact_ledgetree_node_t *root,
                             const ivp_vec3r_t *visitor_pos_os, D radius,
                             ledge_collection_t *out)
{
    const D work = (D)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const ivp_compact_ledgetree_node_t *stack[128];
    unsigned sp = 0u;
    stack[sp++] = root;
    while (sp > 0u && !out->failed) {
        const ivp_compact_ledgetree_node_t *node = stack[--sp];
        ivp_vec3r_t dist_vec;
        ivp_vec3f_t center;
        lvf_set3(&center, node->center[0], node->center[1], node->center[2]);
        lvp_subtract2_fp(&dist_vec, &center, visitor_pos_os);
        D check_dist = radius + (D)node->radius;
        if (lvp_quad_length(&dist_vec) > check_dist * check_dist) continue;
        float work2 = (float)(work * (D)node->radius);
        if ((D)fabs((double)dist_vec.k[0]) >= ((D)((float)node->box_sizes[0] * work2) + radius)) continue;
        if ((D)fabs((double)dist_vec.k[1]) >= ((D)((float)node->box_sizes[1] * work2) + radius)) continue;
        if ((D)fabs((double)dist_vec.k[2]) >= ((D)((float)node->box_sizes[2] * work2) + radius)) continue;
        const ivp_compact_ledge_t *hull = ivp_ledgetree_get_compact_hull(node);
        if (hull) {
            (void)ledge_collection_add(out, hull);
            continue;
        }
        if (ivp_ledgetree_is_terminal(node)) {
            const ivp_compact_ledge_t *ledge = ivp_ledgetree_get_compact_ledge(node);
            if (ivp_ledge_get_n_triangles(ledge) == 2) {
                D qdist = ivp_lcls_calc_qlen_PF_F_space(ledge, ivp_ledge_get_first_triangle(ledge), visitor_pos_os);
                if (qdist > radius * radius) continue;
            }
            (void)ledge_collection_add(out, ledge);
            continue;
        }
        const ivp_compact_ledgetree_node_t *left = ivp_ledgetree_left_son(node);
        const ivp_compact_ledgetree_node_t *right = ivp_ledgetree_right_son(node);
        if (sp + 2u <= 128u) {
            stack[sp++] = right;
            stack[sp++] = left;
        } else {
            traverse_cluster_recursive(left, visitor_pos_os, radius, out);
            traverse_cluster_recursive(right, visitor_pos_os, radius, out);
        }
    }
}

static const ivp_compact_ledgetree_node_t *ledge_get_ledgetree_node(const ivp_compact_ledge_t *l)
{
    IVP_ASSERT(!ivp_ledge_is_terminal(l));   /* ivp_compact_ledge.hxx:213 */
    return (const ivp_compact_ledgetree_node_t *)((const char *)l + l->node_or_client);
}

static void obj_ledge_collect_cb(void *ctx, const ivp_compact_ledge_t *ledge)
{
    (void)ledge_collection_add((ledge_collection_t *)ctx, ledge);
}

/* IVP_SurfaceManager::get_all_ledges_within_radius */
static bool obj_get_all_ledges_within_radius(const ivp_object_t *o, const ivp_vec3r_t *visitor_pos_os, D radius,
                                             const ivp_compact_ledge_t *root_ledge, ledge_collection_t *out)
{
    if (obj_is_ball(o)) {
        if (lvp_quad_length(visitor_pos_os) > radius * radius) return true;
        return ledge_collection_add(out, ball_ledge());
    }
    if (o->surman && o->surman->vtable->get_all_ledges_within_radius) {
        /* surface manager port of IVP_SurfaceManager::get_all_ledges_within_radius */
        double vp[3] = { (double)visitor_pos_os->k[0], (double)visitor_pos_os->k[1], (double)visitor_pos_os->k[2] };
        o->surman->vtable->get_all_ledges_within_radius(o->surman, vp, (double)radius, root_ledge, NULL,
                                                        obj_ledge_collect_cb, out);
        return !out->failed;
    }
    if (!root_ledge) {
        const ivp_compact_ledgetree_node_t *root_node = obj_ledgetree_root(o);
        if (!root_node) {
            const ivp_compact_ledge_t *l = o->surman ? ivp_surman_get_single_convex(o->surman) : NULL;
            if (l) (void)ledge_collection_add(out, l);
            return !out->failed;
        }
        traverse_cluster(root_node, visitor_pos_os, radius, out);
        return !out->failed;
    }
    if (ivp_ledge_is_terminal(root_ledge)) {
        if (ivp_ledge_get_n_triangles(root_ledge) == 2) {
            D qdist = ivp_lcls_calc_qlen_PF_F_space(root_ledge, ivp_ledge_get_first_triangle(root_ledge), visitor_pos_os);
            if (qdist > radius * radius) return true;
        }
        return ledge_collection_add(out, root_ledge);
    }
    const ivp_compact_ledgetree_node_t *root_node = ledge_get_ledgetree_node(root_ledge);
    if (ivp_ledgetree_is_terminal(root_node)) {
        traverse_cluster(root_node, visitor_pos_os, radius, out);
        return !out->failed;
    }
    traverse_cluster(ivp_ledgetree_left_son(root_node), visitor_pos_os, radius, out);
    traverse_cluster(ivp_ledgetree_right_son(root_node), visitor_pos_os, radius, out);
    return !out->failed;
}

static inline bool obj_is_moving(const ivp_object_t *o) { return IVP_MTIS_IS_MOVING(o->object_movement_state) != 0; }

/* ── synapse ────────────────────────────────────────────────────────────── */

const ivp_compact_ledge_t *ivp_md_synapse_get_ledge(const ivp_md_synapse_t *s)
{
    return ivp_edge_get_compact_ledge(s->edge);
}

struct ivp_core *ivp_md_synapse_get_core(const ivp_md_synapse_t *s) { return s->l_obj->physical_core; }

static void syn_remove_exact_from_object(ivp_md_synapse_t *s)
{
    if (s->next) s->next->prev = s->prev;
    if (s->prev) s->prev->next = s->next;
    else {
        IVP_ASSERT(s->l_obj->exact_synapses == s);
        s->l_obj->exact_synapses = s->next;
    }
    IVP_IF(1) {   /* ivp_mindist_macros.hxx:19 */
        s->next = s->prev = s;
    }
}

static void syn_insert_exact_in_object(ivp_md_synapse_t *s)
{
    IVP_ASSERT(s->next == s);
    IVP_ASSERT(s->prev == s);
    s->next = s->l_obj->exact_synapses;
    if (s->next) s->next->prev = s;
    s->prev = NULL;
    s->l_obj->exact_synapses = s;
}

static void syn_remove_invalid_from_object(ivp_md_synapse_t *s)
{
    if (s->next) s->next->prev = s->prev;
    if (s->prev) s->prev->next = s->next;
    else {
        IVP_ASSERT(s->l_obj->invalid_synapses == s);
        s->l_obj->invalid_synapses = s->next;
    }
    IVP_IF(1) {   /* ivp_mindist_macros.hxx:51 */
        s->next = s->prev = s;
    }
}

static void syn_insert_invalid_in_object(ivp_md_synapse_t *s)
{
    s->next = s->l_obj->invalid_synapses;
    if (s->next) s->next->prev = s;
    s->prev = NULL;
    s->l_obj->invalid_synapses = s;
}

static float syn_insert_in_hull_manager(ivp_md_synapse_t *s, double rel_hull_time)
{
    ivp_time_t t = ivp_env_get_current_time(s->l_obj->owner);
    return ivp_hull_mgr_insert_synapse(s->l_obj->hull_manager, &s->lh, t, rel_hull_time);
}

static float syn_insert_lazy_in_hull_manager(ivp_md_synapse_t *s, double rel_hull_time)
{
    ivp_time_t t = ivp_env_get_current_time(s->l_obj->owner);
    return ivp_hull_mgr_insert_lazy_synapse(s->l_obj->hull_manager, &s->lh, t, rel_hull_time);
}

static void mindist_hull_limit_exceeded_event(ivp_mindist_t *md, float hull_intrusion_value);
static void mindist_recursive_rec_hull_limit_exceeded_event(ivp_mindist_t *md);
static void mindist_recursive_recheck_childs(ivp_mindist_t *md, double dist_intra);

static void synapse_hull_limit_exceeded(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm, float v)
{
    (void)hm;
    ivp_md_synapse_t *s = (ivp_md_synapse_t *)lh;
    mindist_hull_limit_exceeded_event(s->mindist, v);
}

static void synapse_hull_manager_deleted(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm)
{
    (void)hm;
    ivp_md_synapse_t *s = (ivp_md_synapse_t *)lh;
    ivp_collision_delete(&s->mindist->coll);
}

static void synapse_hull_manager_reset(ivp_listener_hull_t *lh, float dt, float center_dt)
{
    ivp_md_synapse_t *s = (ivp_md_synapse_t *)lh;
    s->mindist->sum_angular_hull_time += (double)(dt - center_dt);
}

static const ivp_listener_hull_vt_t synapse_vt = {
    IVP_HULL_ELEM_POLYGON,
    synapse_hull_limit_exceeded,
    synapse_hull_manager_deleted,
    synapse_hull_manager_reset
};

static void syn_init(ivp_md_synapse_t *s, ivp_mindist_t *md, ivp_object_t *obj, const ivp_compact_edge_t *e,
                     ivp_synapse_polygon_status_t st)
{
    ivp_listener_hull_init(&s->lh, &synapse_vt);
    s->next = s->prev = NULL;
    /* IVP_Synapse::init_synapse_real */
    s->mindist = md;
    s->l_obj = obj;
    IVP_IF(1) {   /* ivp_mindist.hxx:93 */
        s->next = s->prev = s;
    }
    ivp_md_synapse_update(s, e, st);
}

/* ── mindist collision vtable ───────────────────────────────────────────── */

static void mindist_get_objects(ivp_collision_t *c, struct ivp_object *out[2])
{
    ivp_mindist_t *md = (ivp_mindist_t *)c;
    out[0] = md->synapse[0].l_obj;
    out[1] = md->synapse[1].l_obj;
}

static void mindist_get_ledges(ivp_collision_t *c, const ivp_compact_ledge_t *out[2])
{
    ivp_mindist_t *md = (ivp_mindist_t *)c;
    out[0] = ivp_edge_get_compact_ledge(md->synapse[0].edge);
    out[1] = ivp_edge_get_compact_ledge(md->synapse[1].edge);
}

static void mindist_destroy(ivp_collision_t *c);

static void collision_default_delegator_deleted(ivp_collision_t *c, ivp_collision_delegator_t *d)
{
    (void)d;
    ivp_collision_delete(c);
}

static const ivp_collision_vt_t mindist_collision_vt = {
    mindist_get_objects,
    mindist_get_ledges,
    collision_default_delegator_deleted,
    mindist_destroy
};

static void mindist_simulate_time_event(ivp_time_event_t *ev, struct ivp_environment *env);

/* IVP_Mindist_Recursive delegator part */
static void rec_collision_is_going_to_be_deleted_event(ivp_collision_delegator_t *d, ivp_collision_t *c);
static void rec_change_spawned_mindist_count(ivp_collision_delegator_t *d, int change);
static int  rec_get_spawned_mindist_count(ivp_collision_delegator_t *d);

static const ivp_collision_delegator_vt_t rec_delegator_vt = {
    rec_collision_is_going_to_be_deleted_event,
    rec_change_spawned_mindist_count,
    rec_get_spawned_mindist_count
};

static inline ivp_mindist_t *rec_from_delegator(ivp_collision_delegator_t *d) {
    return (ivp_mindist_t *)((char *)d - offsetof(ivp_mindist_t, rec_delegator));
}

ivp_mindist_t *ivp_mindist_create(struct ivp_environment *env, ivp_collision_delegator_t *del, bool recursive)
{
    IVP_ASSERT(del);   /* ivp_mindist.cxx:110 */
    const ivp_allocator_t *allocator = ivp_env_get_allocator(env);
    ivp_mindist_t *md = (ivp_mindist_t *)ivp_alloc(allocator, sizeof(*md));
    if (!md) return NULL;
    memset(md, 0, sizeof(*md));
    ivp_time_event_init(&md->coll.te, mindist_simulate_time_event);
    md->coll.cvt = &mindist_collision_vt;
    md->coll.delegator = del;
    md->coll.fvector_index[0] = md->coll.fvector_index[1] = -1;
    md->coll_type = IVP_COLL_NONE;
    md->synapse_sort_flag = 0;
    md->recalc_result = IVP_MDRR_OK;
    md->is_in_phantom_set = false;
    md->mindist_status = IVP_MD_UNINITIALIZED;
    md->mindist_function = IVP_MF_COLLISION;
    md->coll_dist_selector = IVP_MAX_STEPS_FOR_COLLDIST_DECREASE - 1;
    md->coll_dist_decrease_counter = 0;
    md->sum_extra_radius = 0;
    md->len_numerator = 0;
    md->contact_dot_diff_center = 0;
    md->disable_halfspace_optimization = false;
    md->sum_angular_hull_time = 0.0;
    md->recalc_time_stamp = 0;
    md->next = md->prev = NULL;
    md->last_visited_triangle = NULL;
    md->env = env;
    md->is_recursive = recursive;
    if (recursive) {
        md->rec_delegator.dvt = &rec_delegator_vt;
        md->recursive_status = IVP_MR_NORMAL;
        ivp_coll_fvector_init_with_allocator(&md->mindists, allocator);
        md->spawned_mindist_count = 0;
    }
    /* ivp_mindist.cxx:115 (every build) */
    ivp_env_get_statistic_manager(env)->sum_of_mindists++;
    ivp_env_get_statistic_manager(env)->mindists_generated++;
    return md;
}

/* Release a mindist that was allocated for a pending collision set but was
 * never initialized or published.  Calling the regular collision destructor
 * here would notify a delegator that has never seen this collision. */
static void mindist_discard_uninitialized(ivp_mindist_t *md)
{
    if (!md) return;
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);
    if (md->is_recursive) ivp_coll_fvector_clear(&md->mindists);
    ivp_statistic_manager_t *statistics = ivp_env_get_statistic_manager(md->env);
    statistics->sum_of_mindists--;
    statistics->mindists_generated--;
    ivp_free(ivp_env_get_allocator(md->env), md, sizeof(*md));
}

static void rec_delete_all_children(ivp_mindist_t *md)
{
    for (int i = md->mindists.n - 1; i >= 0; i--) {
        if (i >= md->mindists.n) continue;
        ivp_collision_t *c = md->mindists.elems[i];
        ivp_collision_delete(c);
    }
    ivp_coll_fvector_clear(&md->mindists);
}

/* IVP_SurfaceManager::add_reference_to_ledge / remove_reference_to_ledge of
 * a polygon synapse (IVP_Mindist::init_mindist / ~IVP_Mindist). */
static void syn_add_reference_to_ledge(const ivp_md_synapse_t *syn)
{
    if (syn->l_obj->surman) ivp_surman_add_reference_to_ledge(syn->l_obj->surman, ivp_edge_get_compact_ledge(syn->edge));
}

static void syn_remove_reference_to_ledge(const ivp_md_synapse_t *syn)
{
    if (syn->l_obj->surman) ivp_surman_remove_reference_to_ledge(syn->l_obj->surman, ivp_edge_get_compact_ledge(syn->edge));
}

static void mindist_destroy(ivp_collision_t *c)
{
    ivp_mindist_t *md = (ivp_mindist_t *)c;
    if (md->is_recursive) {
        rec_delete_all_children(md);
    }
    /* ~IVP_Mindist */
#ifdef IVP_DEBUG_BUILD
    if (ivp_env_get_current_mindist(md->env) == md) {   /* ivp_mindist.cxx:130 */
        (void)ivp_env_check_objects_for_collision_detection(md->env, md->synapse[0].l_obj, md->synapse[1].l_obj);
    }
#endif
    IVP_ASSERT(ivp_env_get_current_mindist(md->env) != md);
    /* ivp_mindist.cxx:139 (every build) */
    ivp_env_get_statistic_manager(md->env)->sum_of_mindists--;
    ivp_env_get_statistic_manager(md->env)->mindists_deleted++;
    ivp_mindist_mgr_t *mm = ivp_env_get_mindist_mgr(md->env);
    if (md->is_in_phantom_set) ivp_mindist_mgr_mindist_left_phantom(md);
    switch (md->mindist_status) {
    case IVP_MD_EXACT:          ivp_mindist_mgr_remove_exact_mindist(mm, md); break;
    case IVP_MD_HULL:
    case IVP_MD_HULL_RECURSIVE: ivp_mindist_mgr_remove_hull_mindist(mm, md); break;
    case IVP_MD_INVALID:        ivp_mindist_mgr_remove_invalid_mindist(mm, md); break;
    default: break;
    }
    IVP_ASSERT(md->coll.te.index == IVP_MINLIST_UNUSED);   /* ivp_mindist.cxx:166 */
    if (md->coll.te.index != IVP_MINLIST_UNUSED) {
        /* the reference only asserts (its release build leaves the event
         * queued); libivp also removes it */
        ivp_time_manager_remove_event(ivp_env_get_time_manager(md->env), &md->coll.te);
        md->coll.te.index = IVP_MINLIST_UNUSED;
    }
    /* remove the ledge references of the polygon synapses (init_mindist) */
    for (int i = 0; i < 2; i++) {
        const ivp_md_synapse_t *syn = &md->synapse[i];
        if (syn->l_obj && syn->edge && !obj_is_ball(syn->l_obj)) syn_remove_reference_to_ledge(syn);
    }
    md->coll.delegator->dvt->collision_is_going_to_be_deleted_event(md->coll.delegator, &md->coll);
    ivp_free(ivp_env_get_allocator(md->env), md, sizeof(*md));
}

/* ── print (ivp_mindist.cxx:182-268, "#if defined(DEBUG) || 1") ─────────── */

void ivp_md_synapse_print(const ivp_md_synapse_t *s)
{
    const char *stat_text = NULL;
    ivp_message("(syn) ");
    switch (ivp_md_synapse_get_status(s)) {
    case IVP_ST_POINT:    stat_text = "Point"; break;
    case IVP_ST_EDGE:     stat_text = "Edge"; break;
    case IVP_ST_TRIANGLE: stat_text = "Triangle"; break;
    case IVP_ST_BALL:     stat_text = "Ball"; break;
    case IVP_ST_BACKSIDE: stat_text = "Backside"; break;
    default: IVP_CORE(); break;
    }
    ivp_message("%s.\n", stat_text);
}

void ivp_mindist_print(ivp_mindist_t *md, const char *text)
{
    (void)text;
    ivp_message("syn0: ");
    ivp_md_synapse_print(&md->synapse[0]);
    ivp_message("\nsyn1: ");
    ivp_md_synapse_print(&md->synapse[1]);
    ivp_message("\n");
}

void ivp_mindist_mgr_print_mindists(ivp_mindist_mgr_t *mm)
{
    ivp_mindist_t *mdist;
    ivp_debug_printf("\n--------------------------\n");
    for (mdist = mm->exact_mindists; mdist; mdist = mdist->next) {
        ivp_mindist_print(mdist, "exact:");
    }
    for (mdist = mm->invalid_mindists; mdist; mdist = mdist->next) {
        ivp_mindist_print(mdist, "invalid:");
    }
}

/* ── init_mindist ───────────────────────────────────────────────────────── */

void ivp_mindist_init_mindist(ivp_mindist_t *md, struct ivp_object *pop0, struct ivp_object *pop1,
                              const ivp_compact_edge_t *e0, const ivp_compact_edge_t *e1)
{
    ivp_md_synapse_t *syn0 = &md->synapse[0];
    ivp_md_synapse_t *syn1 = &md->synapse[1];
    switch (pop1->type) {
    case IVP_OBJECT_POLYGON:
        syn_init(syn1, md, pop1, e1, IVP_ST_POINT);
        syn_add_reference_to_ledge(syn1);
        break;
    case IVP_OBJECT_BALL:
        if (obj_is_ball(pop0)) {
            bool swap_ball_synapses;
            ivp_client_data_compare_fn_t compare = pop0->owner->client_data_compare;
            if (compare) {
                /* IVP_Environment::client_data_is_less (host order) */
                swap_ball_synapses = compare(pop0->client_data, pop1->client_data);
            } else if (!ivp_build_uses_reference_internal_state()) {
                swap_ball_synapses =
                    ivp_object_order_key(pop0) <
                    ivp_object_order_key(pop1);
            } else {
                swap_ball_synapses =
                    (uintptr_t)pop0->client_data <
                    (uintptr_t)pop1->client_data;
            }
            if (swap_ball_synapses) {
                ivp_md_synapse_t *h = syn0; syn0 = syn1; syn1 = h;
            }
        } else {
            ivp_md_synapse_t *h = syn0; syn0 = syn1; syn1 = h;
        }
        syn_init(syn1, md, pop1, e1, IVP_ST_BALL);
        break;
    default:
        IVP_CORE();   /* ivp_mindist.cxx:303 */
        break;
    }
    switch (pop0->type) {
    case IVP_OBJECT_POLYGON:
        syn_init(syn0, md, pop0, e0, IVP_ST_POINT);
        syn_add_reference_to_ledge(syn0);
        break;
    case IVP_OBJECT_BALL:
        syn_init(syn0, md, pop0, e0, IVP_ST_BALL);
        break;
    default:
        IVP_CORE();   /* ivp_mindist.cxx:315 */
        break;
    }
    md->sum_extra_radius = pop0->extra_radius + pop1->extra_radius;
    ivp_mindist_mgr_t *mm = ivp_env_get_mindist_mgr(pop0->owner);
    if (pop0->controller_phantom || pop1->controller_phantom) {
        md->mindist_function = IVP_MF_PHANTOM;
        ivp_mindist_mgr_insert_and_recalc_phantom_mindist(mm, md);
    } else {
        ivp_mindist_mgr_insert_and_recalc_exact_mindist(mm, md);
    }
}

/* ── IVP_Mindist_Manager ────────────────────────────────────────────────── */

void ivp_mindist_mgr_init(ivp_mindist_mgr_t *mm, struct ivp_environment *env)
{
    mm->scanning_universe = false;
    mm->environment = env;
    mm->exact_mindists = NULL;
    mm->invalid_mindists = NULL;
    const ivp_allocator_t *allocator = env ? ivp_env_get_allocator(env)
                                             : ivp_default_allocator();
    ivp_pvec_init_with_allocator(&mm->wheel_look_ahead_mindists, allocator);
    ivp_pvec_init_with_allocator(&mm->recheck_colliding_elements, allocator);
    ivp_pvec_init_with_allocator(&mm->recheck_new_objects, allocator);
    mm->recheck_depth = 0;
    mm->recheck_diff_storage = NULL;
}

void ivp_mindist_mgr_destroy(ivp_mindist_mgr_t *mm)
{
    ivp_mindist_t *md, *next;
    for (md = mm->exact_mindists; md; md = next) {
        next = md->next;
        ivp_collision_delete(&md->coll);
    }
    for (md = mm->invalid_mindists; md; md = next) {
        next = md->next;
        ivp_collision_delete(&md->coll);
    }
    ivp_pvec_clear(&mm->wheel_look_ahead_mindists);
    ivp_pvec_clear(&mm->recheck_colliding_elements);
    ivp_pvec_clear(&mm->recheck_new_objects);
    if (mm->recheck_diff_storage)
        ivp_collision_diff_storage_free(mm->recheck_diff_storage, ivp_env_get_allocator(mm->environment));
    mm->recheck_diff_storage = NULL;
}

/* Both the allocation preflight and the live commit reproduce the
 * reference Diff_Hash partition.  The only difference is whether a swap is
 * allowed to update collision-vector backlinks. */
typedef struct ivp_ledge_partition {
    ivp_collision_t **elements;
    int count;
    int found;
    ivp_coll_fvector_t *live_vector;
    unsigned streak;
    bool indexed;
} ivp_ledge_partition_t;

static void ledge_partition_swap(ivp_ledge_partition_t *partition,
                                 int first, int second)
{
    if (partition->live_vector) {
        ivp_coll_fvector_swap(partition->live_vector, first, second);
        return;
    }
    ivp_collision_t *tmp = partition->elements[first];
    partition->elements[first] = partition->elements[second];
    partition->elements[second] = tmp;
}

static const ivp_compact_ledge_t *mindist_ledge(const ivp_mindist_t *md, int side)
{
    return ivp_tri_get_compact_ledge_impl(ivp_edge_get_triangle(md->synapse[side].edge));
}

static bool ledge_pair_matches(ivp_collision_t *c, const ivp_compact_ledge_t *l0,
                               const ivp_compact_ledge_t *l1)
{
    if (c->cvt == &mindist_collision_vt) {
        const ivp_mindist_t *md = (const ivp_mindist_t *)c;
        return mindist_ledge(md, 0) == l0 && mindist_ledge(md, 1) == l1;
    }
    const ivp_compact_ledge_t *ls[2];
    c->cvt->get_ledges(c, ls);
    return ls[0] == l0 && ls[1] == l1;
}

/* Scratch shared by the two separate passes. Slots store a vector index
 * plus one, with zero terminating the probe. Only the remaining suffix
 * needs reverse mappings. Larger vectors keep the reference scan. */
enum { LEDGE_INDEX_LIMIT = 512 };
typedef struct ledge_index {
    uint16_t slots[LEDGE_INDEX_LIMIT * 2];
    uint16_t position[LEDGE_INDEX_LIMIT];
    unsigned mask;
} ledge_index_t;

static unsigned ledge_hash(const ivp_compact_ledge_t *l0,
                           const ivp_compact_ledge_t *l1)
{
    uintptr_t a = (uintptr_t)l0 >> 4;
    uintptr_t b = (uintptr_t)l1 >> 4;
    return (unsigned)((a * 31u) ^ b ^ (a >> 10) ^ (b >> 10));
}

static bool ledge_index_build(ledge_index_t *index, const ivp_ledge_partition_t *p)
{
    unsigned size = 128;
    while (size < 2u * (unsigned)(p->count - p->found)) size *= 2;
    index->mask = size - 1;
    memset(index->slots, 0, size * sizeof(index->slots[0]));
    for (int i = p->found; i < p->count; ++i) {
        ivp_collision_t *c = p->elements[i];
        if (c->cvt != &mindist_collision_vt) return false;
        const ivp_mindist_t *md = (const ivp_mindist_t *)c;
        if (!md->synapse[0].edge || !md->synapse[1].edge) return false;
        unsigned h = ledge_hash(mindist_ledge(md, 0), mindist_ledge(md, 1)) & index->mask;
        while (index->slots[h]) h = (h + 1) & index->mask;
        index->slots[h] = (uint16_t)(i + 1);
        index->position[i] = (uint16_t)h;
    }
    return true;
}

static bool ledge_partition_check(ivp_ledge_partition_t *p, ledge_index_t *index,
                                  const ivp_compact_ledge_t *l0,
                                  const ivp_compact_ledge_t *l1)
{
    /* Amortize setup over runs of hits. Never bypass a custom getter. */
    if (p->count - p->found >= 48 && p->count <= LEDGE_INDEX_LIMIT &&
        ++p->streak == 4) {
        p->indexed = ledge_index_build(index, p);
    }
    int match = p->count;
    if (p->indexed) {
        /* The earliest remaining vector position wins for duplicate pairs,
         * regardless of probe order. Consumed slots keep the chain intact. */
        unsigned h = ledge_hash(l0, l1) & index->mask;
        while (index->slots[h]) {
            int i = index->slots[h] - 1;
            if (i >= p->found && i < match && ledge_pair_matches(p->elements[i], l0, l1))
                match = i;
            h = (h + 1) & index->mask;
        }
    } else {
        for (int i = p->found; i < p->count; ++i) {
            if (ledge_pair_matches(p->elements[i], l0, l1)) {
                match = i;
                break;
            }
        }
    }
    if (match == p->count) {
        /* Allocation or initialization callbacks can run before the next
         * query. Discard all cached positions before returning a miss. */
        p->indexed = false;
        p->streak = 0;
        return false;
    }
    if (match > p->found) {
        ledge_partition_swap(p, p->found, match);
        if (p->indexed) {
            uint16_t displaced = index->position[p->found];
            index->slots[index->position[match]] = (uint16_t)(p->found + 1);
            index->slots[displaced] = (uint16_t)(match + 1);
            index->position[match] = displaced;
        }
    }
    ++p->found;
    return true;
}

void ivp_mindist_mgr_create_exact_mindists(struct ivp_object *pop0, struct ivp_object *pop1, double scan_radius,
                                           ivp_coll_fvector_t *mindists,
                                           const ivp_compact_ledge_t *single_ledge0,
                                           const ivp_compact_ledge_t *single_ledge1,
                                           const ivp_compact_ledge_t *root_ledge0,
                                           const ivp_compact_ledge_t *root_ledge1,
                                           ivp_collision_delegator_t *oo_watcher)
{
    struct ivp_environment *env = pop0->owner;
    const ivp_allocator_t *allocator = ivp_env_get_allocator(env);
    ledge_collection_t ledges0, ledges1;
    ledge_collection_init(&ledges0, allocator);
    ledge_collection_init(&ledges1, allocator);
    ivp_mindist_t *inline_pending[LEDGE_COLLECTION_INLINE_CAP];
    ivp_mindist_t **pending_items = inline_pending;
    int pending_count = 0;
    ivp_pvec_t pending_overflow;
    bool pending_using_overflow = false;
    ivp_pvec_init_with_allocator(&pending_overflow, allocator);
    ivp_collision_t *inline_existing[LEDGE_COLLECTION_INLINE_CAP];
    ivp_coll_fvector_t existing_order;
    ivp_coll_fvector_init_with_allocator(&existing_order, allocator);
    bool committed = false;
    ivp_time_t now = ivp_env_get_current_time(env);
    if (!single_ledge0) {
        ivp_vec3r_t pos1, visitor_os0;
        D dt = (D)ivp_time_diff(now, pop1->physical_core->time_of_last_psi);
        lvp_add_multiple2(&pos1, &pop1->physical_core->pos_world_f_core_last_psi, &pop1->physical_core->delta_world_f_core_psis, dt);
        /* IVP_FLOAT upper_limit_radius + IVP_FLOAT extra radius, then + IVP_DOUBLE */
        D search_radius_0 = (D)((float)pop1->physical_core->upper_limit_radius + pop0->extra_radius) + (D)scan_radius;
        ivp_cache_obj_t *cache0 = ivp_object_get_cache_object_no_lock(pop0);
        lvm_vimult4(&cache0->m_world_f_object, &pos1, &visitor_os0);
        if (!obj_get_all_ledges_within_radius(pop0, &visitor_os0, search_radius_0,
                                              root_ledge0, &ledges0)) goto cleanup;
    } else {
        if (!ledge_collection_add(&ledges0, single_ledge0)) goto cleanup;
    }
    if (!single_ledge1) {
        ivp_vec3r_t pos0, visitor_os1;
        D dt = (D)ivp_time_diff(now, pop0->physical_core->time_of_last_psi);
        lvp_add_multiple2(&pos0, &pop0->physical_core->pos_world_f_core_last_psi, &pop0->physical_core->delta_world_f_core_psis, dt);
        D search_radius_1 = (D)((float)pop0->physical_core->upper_limit_radius + pop1->extra_radius) + (D)scan_radius;
        ivp_cache_obj_t *cache1 = ivp_object_get_cache_object_no_lock(pop1);
        lvm_vimult4(&cache1->m_world_f_object, &pos0, &visitor_os1);
        if (!obj_get_all_ledges_within_radius(pop1, &visitor_os1, search_radius_1,
                                              root_ledge1, &ledges1)) goto cleanup;
    } else {
        if (!ledge_collection_add(&ledges1, single_ledge1)) goto cleanup;
    }
#ifdef IVP_HOME_BUILD
    {
        /* IVP_SUPREME_SUPPORT (ivp_mindist.cxx:439-442):
         *   ivp_global_clustering_visualizer.shortrange.analyze_collision(pop0, search_radius_1,
         *                                                                pop1, search_radius_0);
         * As written the reference hook does not compile (search_radius_0 /
         * search_radius_1 are declared inside the two "if (!single_ledgeX)"
         * blocks above).  The evidently intended values are the radii of the
         * two ledge searches: search_radius_1 is the sphere around pop0 within
         * which pop1's ledges are searched (pop0 is the intruder of pop1) and
         * vice versa.  They are recomputed here with the same formula, also
         * for a side whose search a single_ledge skipped (recursive children,
         * where the visualizer still traverses the whole ledgetree of the
         * private property): the radius only depends on the core radius, the
         * extra radius and scan_radius, it touches no engine state, and the
         * visualizer then shows the same intruder sphere as for a full
         * search.  Passing 0 instead would traverse with a zero radius
         * intruder and skip the intruder sphere (visualize_request_for_intruder_radius
         * is only sent for radius > 0), hiding the pair. */
        D vis_search_radius_0 = (D)((float)pop1->physical_core->upper_limit_radius + pop0->extra_radius) + (D)scan_radius;
        D vis_search_radius_1 = (D)((float)pop0->physical_core->upper_limit_radius + pop1->extra_radius) + (D)scan_radius;
        ivp_clustering_visualizer_t *cv = ivp_clustering_visualizer_get_global();
        ivp_clustering_visualizer_global_lock();
        ivp_clustering_visualizer_shortrange_analyze_collision(&cv->shortrange, pop0,
                                                               (ivp_real_t)vis_search_radius_1, pop1,
                                                               (ivp_real_t)vis_search_radius_0);
        ivp_clustering_visualizer_global_unlock();
    }
#endif

    /* Work out every allocation before changing the live collision vector.
     * The working copy reproduces Diff_Hash's swaps without touching collision
     * backlink indices. */
    ivp_collision_t **existing_elems = inline_existing;
    if (mindists->n > LEDGE_COLLECTION_INLINE_CAP) {
        if (!ivp_coll_fvector_reserve(&existing_order, mindists->n)) goto cleanup;
        existing_elems = existing_order.elems;
        existing_order.n = mindists->n;
    }
    if (mindists->n > 0) {
        memcpy(existing_elems, mindists->elems,
               (size_t)mindists->n * sizeof(*mindists->elems));
    }
    ledge_index_t index;
    ivp_ledge_partition_t pending_partition = {
        .elements = existing_elems,
        .count = mindists->n,
        .found = 0,
        .live_vector = NULL
    };
    for (int i = ledges0.count - 1; i >= 0; i--) {
        const ivp_compact_ledge_t *l0 = ledges0.items[i];
        for (int j = ledges1.count - 1; j >= 0; j--) {
            const ivp_compact_ledge_t *l1 = ledges1.items[j];
            if (ledge_partition_check(&pending_partition, &index, l0, l1)) continue;
            bool recursive = !ivp_ledge_is_terminal(l0) || !ivp_ledge_is_terminal(l1);
            ivp_mindist_t *pending = ivp_mindist_create(env, oo_watcher, recursive);
            if (!pending) goto cleanup;
            if (!pending_using_overflow && pending_count < LEDGE_COLLECTION_INLINE_CAP) {
                inline_pending[pending_count++] = pending;
            } else {
                if (!pending_using_overflow) {
                    if (!ivp_pvec_reserve(&pending_overflow, LEDGE_COLLECTION_INLINE_CAP * 2)) {
                        mindist_discard_uninitialized(pending);
                        goto cleanup;
                    }
                    for (int k = 0; k < pending_count; ++k) {
                        (void)ivp_pvec_add(&pending_overflow, inline_pending[k]);
                    }
                    pending_using_overflow = true;
                }
                if (ivp_pvec_add(&pending_overflow, pending) < 0) {
                    mindist_discard_uninitialized(pending);
                    goto cleanup;
                }
                pending_items = (ivp_mindist_t **)pending_overflow.elems;
                pending_count = pending_overflow.n;
            }
        }
    }
    if (pending_count > INT_MAX - mindists->n ||
        !ivp_coll_fvector_reserve(mindists, mindists->n + pending_count)) {
        goto cleanup;
    }
    if ((pop0->physical_core->car_wheel || pop1->physical_core->car_wheel) &&
        pending_count > 0) {
        ivp_mindist_mgr_t *manager = ivp_env_get_mindist_mgr(env);
        if (pending_count > INT_MAX - manager->wheel_look_ahead_mindists.n ||
            !ivp_pvec_reserve(&manager->wheel_look_ahead_mindists,
                              manager->wheel_look_ahead_mindists.n +
                                  pending_count)) {
            goto cleanup;
        }
    }

    ivp_ledge_partition_t live_partition = {
        .elements = mindists->elems,
        .count = mindists->n,
        .found = 0,
        .live_vector = mindists
    };
    int next_pending = 0;
    for (int i = ledges0.count - 1; i >= 0; i--) {
        const ivp_compact_ledge_t *l0 = ledges0.items[i];
        const ivp_compact_triangle_t *tri0 = ivp_ledge_get_first_triangle(l0);
        for (int j = ledges1.count - 1; j >= 0; j--) {
            const ivp_compact_ledge_t *l1 = ledges1.items[j];
            if (ledge_partition_check(&live_partition, &index, l0, l1)) {
#ifdef IVP_DEBUG_BUILD
                {
                    ivp_collision_t *found =
                        live_partition.elements[live_partition.found - 1];
                    ivp_object_t *object[2];
                    found->cvt->get_objects(found, object);
                    IVP_ASSERT(object[0] == pop0);
                    IVP_ASSERT(object[1] == pop1);
                }
#endif
                continue;
            }
            IVP_ASSERT(next_pending < pending_count);
            ivp_mindist_t *nm = pending_items[next_pending++];
            const ivp_compact_triangle_t *tri1 = ivp_ledge_get_first_triangle(l1);
            ivp_mindist_init_mindist(nm, pop0, pop1,
                                     ivp_tri_get_first_edge(tri0),
                                     ivp_tri_get_first_edge(tri1));
        }
    }
    IVP_ASSERT(next_pending == pending_count);
    /* delete unused collisions */
    for (int x = mindists->n - 1; x >= live_partition.found; x--) {
        if (x >= mindists->n) continue;
        ivp_collision_t *c = mindists->elems[x];
        ivp_collision_delete(c);
    }
    /* add new collisions */
    for (int x = pending_count - 1; x >= 0; x--) {
        int added = ivp_coll_fvector_add(
            mindists, (ivp_collision_t *)pending_items[x]);
        IVP_ASSERT(added >= 0);
        IVP_USE(added);
    }
    committed = true;

cleanup:
    if (!committed) {
        for (int i = pending_count - 1; i >= 0; i--) {
            mindist_discard_uninitialized(pending_items[i]);
        }
    }
    if (pending_using_overflow) {
        ivp_pvec_clear(&pending_overflow);
    }
    ivp_coll_fvector_clear(&existing_order);
    ledge_collection_destroy(&ledges0);
    ledge_collection_destroy(&ledges1);
}

void ivp_mindist_mgr_insert_exact_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:542 */
    md->mindist_status = IVP_MD_EXACT;
    md->next = mm->exact_mindists;
    md->prev = NULL;
    if (md->next) md->next->prev = md;
    mm->exact_mindists = md;
    syn_insert_exact_in_object(&md->synapse[0]);
    syn_insert_exact_in_object(&md->synapse[1]);
    if (md->synapse[0].l_obj->physical_core->car_wheel || md->synapse[1].l_obj->physical_core->car_wheel) {
        if (md->mindist_function != IVP_MF_PHANTOM) {
            int added = ivp_pvec_add(&mm->wheel_look_ahead_mindists, md);
            IVP_ASSERT(added >= 0);
            IVP_USE(added);
        }
    }
}

void ivp_mindist_mgr_insert_invalid_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:572 */
    md->mindist_status = IVP_MD_INVALID;
    md->next = mm->invalid_mindists;
    md->prev = NULL;
    if (md->next) md->next->prev = md;
    mm->invalid_mindists = md;
    syn_insert_invalid_in_object(&md->synapse[0]);
    syn_insert_invalid_in_object(&md->synapse[1]);
}

void ivp_mindist_exact_mindist_went_invalid(ivp_mindist_t *md, struct ivp_mindist_mgr *mm)
{
    if (md->is_recursive) {
        /* IVP_Mindist_Recursive::exact_mindist_went_invalid */
        if (rec_get_spawned_mindist_count(&md->rec_delegator) >
            ivp_env_get_mindist_settings(md->env)->max_spawned_mindist_count) {
            ivp_mindist_mgr_remove_exact_mindist(mm, md);
            ivp_mindist_mgr_insert_invalid_mindist(mm, md);
            return;
        }
        const ivp_compact_ledge_t *l0 = ivp_edge_get_compact_ledge(md->synapse[0].edge);
        const ivp_compact_ledge_t *l1 = ivp_edge_get_compact_ledge(md->synapse[1].edge);
        if (ivp_ledge_is_terminal(l0)) {
            md->recursive_status = IVP_MR_SECOND_SYNAPSE_RECURSIVE;
        } else if (ivp_ledge_is_terminal(l1)) {
            md->recursive_status = IVP_MR_FIRST_SYNAPSE_RECURSIVE;
        } else {
            D rad0 = (D)ledge_get_ledgetree_node(l0)->radius;
            D rad1 = (D)ledge_get_ledgetree_node(l1)->radius;
            md->recursive_status = rad0 > rad1 ? IVP_MR_FIRST_SYNAPSE_RECURSIVE : IVP_MR_SECOND_SYNAPSE_RECURSIVE;
        }
        ivp_mindist_mgr_remove_exact_mindist(mm, md);
        double dist0, dist1;
        ivp_env_get_coll_range_intra_objects(md->env, md->synapse[0].l_obj, md->synapse[1].l_obj, &dist0, &dist1);
        ivp_mindist_mgr_insert_lazy_hull_mindist(md, (float)(dist0 + dist1));
        md->mindist_status = IVP_MD_HULL_RECURSIVE;
        /* recheck_recursive_childs */
        mindist_recursive_recheck_childs(md, dist0 + dist1);
        return;
    }
    ivp_mindist_mgr_remove_exact_mindist(mm, md);
    ivp_mindist_mgr_insert_invalid_mindist(mm, md);
}

void ivp_mindist_mgr_insert_and_recalc_exact_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:597 */
    IVP_ASSERT(md->mindist_function != IVP_MF_PHANTOM);
    md->mindist_status = IVP_MD_EXACT;
    md->next = mm->exact_mindists;
    md->prev = NULL;
    if (md->next) md->next->prev = md;
    ivp_md_synapse_t *syn0 = &md->synapse[0];
    ivp_md_synapse_t *syn1 = &md->synapse[1];
    syn_insert_exact_in_object(syn0);
    syn_insert_exact_in_object(syn1);
    mm->exact_mindists = md;
    ivp_mindist_recalc_mindist(md);
    if (syn0->l_obj->physical_core->car_wheel || syn1->l_obj->physical_core->car_wheel) {
        int added = ivp_pvec_add(&mm->wheel_look_ahead_mindists, md);
        IVP_ASSERT(added >= 0);
        IVP_USE(added);
    }
    if (md->recalc_result == IVP_MDRR_OK) {
        unsigned allow_hull_bit = (unsigned)syn0->l_obj->physical_core->movement_state | (unsigned)syn1->l_obj->physical_core->movement_state;
        bool allow_hull_conversion = !(allow_hull_bit >= IVP_MT_GET_MINDIST);
        ivp_mindist_update_exact_mindist_events(md, allow_hull_conversion, IVP_EH_NOW);
    } else {
        ivp_mindist_exact_mindist_went_invalid(md, mm);
    }
}

static float phantom_exit_extra(ivp_mindist_t *md)
{
    ivp_object_t *o0 = md->synapse[0].l_obj;
    if (o0->controller_phantom) return ivp_phantom_get_exit_policy_extra_radius(o0->controller_phantom);
    ivp_object_t *o1 = md->synapse[1].l_obj;
    if (o1->controller_phantom) return ivp_phantom_get_exit_policy_extra_radius(o1->controller_phantom);
    return 0.0f;
}

void ivp_mindist_mgr_insert_and_recalc_phantom_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:652 */
    IVP_ASSERT(md->mindist_function == IVP_MF_PHANTOM);
    ivp_mindist_recalc_invalid_mindist(md);
    float uncertanty;
    if (md->recalc_result == IVP_MDRR_OK) {
        if (md->len_numerator > 0.0f) {
            if (md->is_in_phantom_set) ivp_mindist_mgr_mindist_left_phantom(md);
            ivp_mindist_mgr_insert_exact_mindist(mm, md);
            ivp_mindist_update_exact_mindist_events(md, true, IVP_EH_BIG_DELAY);
            return;
        }
        uncertanty = -md->len_numerator;
    } else {
        uncertanty = md->sum_extra_radius;
    }
    if (!md->is_in_phantom_set) ivp_mindist_mgr_mindist_entered_phantom(md);
    uncertanty += phantom_exit_extra(md);
    ivp_mindist_mgr_insert_lazy_hull_mindist(md, uncertanty);
}

/* remove_exact / remove_invalid / remove_hull_mindist reset mindist_status
 * only in IVP_IF(1) like the reference: its release build keeps the stale
 * status.  Never observable: every removal is followed by an insert (which
 * sets the status) or by the destruction of the mindist; the only status
 * read in between (recalc_invalid_mindist in insert_and_recalc_phantom_mindist
 * after remove_hull_mindist) short-circuits on IVP_MF_PHANTOM. */
void ivp_mindist_mgr_remove_exact_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    if (md->coll.te.index != IVP_MINLIST_UNUSED) {
        ivp_time_manager_remove_event(ivp_env_get_time_manager(mm->environment), &md->coll.te);
        md->coll.te.index = IVP_MINLIST_UNUSED;
    }
    IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);
    IVP_IF(1) {   /* ivp_mindist.cxx:1499 */
        md->mindist_status = IVP_MD_UNINITIALIZED;
    }
    if (md->next) md->next->prev = md->prev;
    if (md->prev) md->prev->next = md->next;
    else mm->exact_mindists = md->next;
    syn_remove_exact_from_object(&md->synapse[0]);
    syn_remove_exact_from_object(&md->synapse[1]);
    int i = ivp_pvec_index_of(&mm->wheel_look_ahead_mindists, md);
    if (i >= 0) ivp_pvec_remove_at_allow_resort(&mm->wheel_look_ahead_mindists, i);
}

void ivp_mindist_mgr_remove_invalid_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_INVALID);
    IVP_IF(1) {   /* ivp_mindist.cxx:1532 */
        md->mindist_status = IVP_MD_UNINITIALIZED;
    }
    if (md->next) md->next->prev = md->prev;
    if (md->prev) md->prev->next = md->next;
    else mm->invalid_mindists = md->next;
    syn_remove_invalid_from_object(&md->synapse[0]);
    syn_remove_invalid_from_object(&md->synapse[1]);
}

void ivp_mindist_mgr_remove_hull_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    (void)mm;
    IVP_ASSERT(md->mindist_status == IVP_MD_HULL || md->mindist_status == IVP_MD_HULL_RECURSIVE);
    IVP_IF(1) {   /* ivp_mindist.cxx:1557 */
        md->mindist_status = IVP_MD_UNINITIALIZED;
    }
    ivp_md_synapse_t *syn0 = &md->synapse[0];
    ivp_md_synapse_t *syn1 = &md->synapse[1];
    ivp_hull_mgr_remove_synapse(syn0->l_obj->hull_manager, &syn0->lh);
    ivp_hull_mgr_remove_synapse(syn1->l_obj->hull_manager, &syn1->lh);
}

void ivp_mindist_mgr_insert_hull_mindist2(ivp_mindist_t *md, float hull_time0, float hull_time1)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:1569 */
    md->mindist_status = IVP_MD_HULL;
    float center0 = syn_insert_in_hull_manager(&md->synapse[0], (double)hull_time0);
    float center1 = syn_insert_in_hull_manager(&md->synapse[1], (double)hull_time1);
    md->sum_angular_hull_time = (double)center0 + (double)center1;
}

static void split_hull_time(ivp_mindist_t *md, float hull_time, float eps, float *t0, float *t1)
{
    ivp_object_t *obj0 = md->synapse[0].l_obj;
    ivp_object_t *obj1 = md->synapse[1].l_obj;
    if (!obj_is_moving(obj0)) { *t0 = eps; *t1 = hull_time; return; }
    if (!obj_is_moving(obj1)) { *t0 = hull_time; *t1 = eps; return; }
    float speed0 = obj0->physical_core->max_surface_rot_speed + obj0->physical_core->current_speed + P_FLOAT_EPS;
    float speed1 = obj1->physical_core->max_surface_rot_speed + obj1->physical_core->current_speed + P_FLOAT_EPS;
    float speed_corr_0 = speed0 + 0.1f * speed1;
    float speed_corr_1 = speed1 + 0.1f * speed0;
    float sum_speed = speed_corr_0 + speed_corr_1;
    float factor = hull_time / sum_speed;
    *t0 = factor * speed_corr_0;
    *t1 = factor * speed_corr_1;
}

void ivp_mindist_mgr_insert_hull_mindist(ivp_mindist_t *md, float hull_time)
{
    float t0, t1;
    split_hull_time(md, hull_time, 0.0f, &t0, &t1);
    ivp_mindist_mgr_insert_hull_mindist2(md, t0, t1);
}

void ivp_mindist_mgr_insert_lazy_hull_mindist2(ivp_mindist_t *md, float hull_time0, float hull_time1)
{
    IVP_ASSERT(md->mindist_status == IVP_MD_UNINITIALIZED);   /* ivp_mindist.cxx:1615 */
    md->mindist_status = IVP_MD_HULL;
    syn_insert_lazy_in_hull_manager(&md->synapse[0], (double)hull_time0);
    syn_insert_lazy_in_hull_manager(&md->synapse[1], (double)hull_time1);
}

void ivp_mindist_mgr_insert_lazy_hull_mindist(ivp_mindist_t *md, float hull_time)
{
    float t0, t1;
    split_hull_time(md, hull_time, P_FLOAT_EPS, &t0, &t1);
    ivp_mindist_mgr_insert_lazy_hull_mindist2(md, t0, t1);
    /* ivp_mindist.cxx:1630 / 1638 / 1656: one trace per branch of the split */
    if (!obj_is_moving(md->synapse[0].l_obj)) {
        IVP_IF(ivp_check_debug_mindist(md)) {
            ivp_message("%32s into hull, htimes %f: %f\n", "insert_lazy_hull_mindist", P_DOUBLE_EPS, (double)hull_time);
        }
    } else if (!obj_is_moving(md->synapse[1].l_obj)) {
        IVP_IF(ivp_check_debug_mindist(md)) {
            ivp_message("%32s into hull, htimes %f: %f\n", "insert_lazy_hull_mindist", (double)hull_time, P_DOUBLE_EPS);
        }
    } else {
        IVP_IF(ivp_check_debug_mindist(md)) {
            ivp_message("%32s into hull, htimes %f: %f\n", "insert_lazy_hull_mindist", (double)t0, (double)t1);
        }
    }
}

void ivp_mindist_mgr_mindist_entered_phantom(ivp_mindist_t *md)
{
    if (md->is_in_phantom_set) return;
    md->is_in_phantom_set = true;
    md->disable_halfspace_optimization = true;
    ivp_object_t *o0 = md->synapse[0].l_obj;
    if (o0->controller_phantom) ivp_phantom_mindist_entered_volume(o0->controller_phantom, md);
    ivp_object_t *o1 = md->synapse[1].l_obj;
    if (o1->controller_phantom) ivp_phantom_mindist_entered_volume(o1->controller_phantom, md);
}

void ivp_mindist_mgr_mindist_left_phantom(ivp_mindist_t *md)
{
    if (!md->is_in_phantom_set) return;
    md->disable_halfspace_optimization = false;
    md->is_in_phantom_set = false;
    ivp_object_t *o0 = md->synapse[0].l_obj;
    if (o0->controller_phantom) ivp_phantom_mindist_left_volume(o0->controller_phantom, md);
    ivp_object_t *o1 = md->synapse[1].l_obj;
    if (o1->controller_phantom) ivp_phantom_mindist_left_volume(o1->controller_phantom, md);
}

void ivp_mindist_mgr_recalc_exact_mindist(ivp_mindist_mgr_t *mm, ivp_mindist_t *md)
{
    ivp_mindist_recalc_mindist(md);
    if (md->mindist_function == IVP_MF_COLLISION) {
        if (md->recalc_result == IVP_MDRR_OK) return;
        ivp_mindist_exact_mindist_went_invalid(md, mm);
        return;
    }
    float uncertanty;
    if (md->recalc_result == IVP_MDRR_OK) {
        if (md->len_numerator > 0.0f) {
            if (md->is_in_phantom_set) ivp_mindist_mgr_mindist_left_phantom(md);
            return;
        }
        uncertanty = -md->len_numerator;
    } else {
        uncertanty = md->sum_extra_radius;
    }
    ivp_object_t *o0 = md->synapse[0].l_obj;
    ivp_object_t *o1 = md->synapse[1].l_obj;
    if (o0->controller_phantom && o1->controller_phantom) return;
    uncertanty += phantom_exit_extra(md);
    if (!md->is_in_phantom_set) {
        ivp_mindist_mgr_mindist_entered_phantom(md);
        ivp_mindist_mgr_remove_exact_mindist(mm, md);
        ivp_mindist_mgr_insert_lazy_hull_mindist(md, uncertanty);
    }
}

void ivp_mindist_mgr_recalc_all_exact_mindists(ivp_mindist_mgr_t *mm)
{
    ivp_mindist_t *md, *next;
    for (md = mm->exact_mindists; md; md = next) {
        next = md->next;
        IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);   /* ivp_mindist.cxx:977 */
        ivp_mindist_mgr_recalc_exact_mindist(mm, md);
    }
}

void ivp_mindist_mgr_recalc_all_exact_mindists_events(ivp_mindist_mgr_t *mm)
{
    ivp_mindist_t *md, *next;
    for (md = mm->exact_mindists; md; md = next) {
        next = md->next;
        IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);   /* ivp_mindist.cxx:920 */
        ivp_mindist_update_exact_mindist_events(md, true, IVP_EH_SMALL_DELAY);
    }
}

void ivp_mindist_mgr_recalc_all_exact_wheel_mindist(ivp_mindist_mgr_t *mm)
{
    for (int i = ivp_pvec_len(&mm->wheel_look_ahead_mindists) - 1; i >= 0; i--) {
        if (i >= ivp_pvec_len(&mm->wheel_look_ahead_mindists)) continue;
        ivp_mindist_t *md = (ivp_mindist_t *)ivp_pvec_at(&mm->wheel_look_ahead_mindists, i);
        IVP_ASSERT(md->mindist_function != IVP_MF_PHANTOM);   /* ivp_mindist.cxx:936 */
        ivp_mindist_mgr_recalc_exact_mindist(mm, md);
        ivp_md_synapse_t *syn0 = ivp_mindist_get_sorted_synapse(md, 0);
        ivp_md_synapse_t *syn1 = ivp_mindist_get_sorted_synapse(md, 1);
        if (ivp_md_synapse_get_status(syn0) != IVP_ST_BALL) { ivp_md_synapse_t *t = syn0; syn0 = syn1; syn1 = t; }
        if (syn1->edge == md->last_visited_triangle) continue;
        if (ivp_md_synapse_get_status(syn1) == IVP_ST_TRIANGLE && ivp_md_synapse_get_status(syn0) == IVP_ST_BALL) {
            float md_len = md->len_numerator;
            if (md_len < ivp_env_get_mindist_settings(md->env)->max_distance_for_friction) {
                if (ivp_ledge_is_terminal(ivp_md_synapse_get_ledge(syn1))) {
                    ivp_mindist_create_cp_in_advance_pretension(md, syn0->l_obj, md_len);
                    md->last_visited_triangle = syn1->edge;
                }
            }
        }
    }
}

/* ── update_exact_mindist_events ────────────────────────────────────────── */

void ivp_mindist_update_exact_mindist_events(ivp_mindist_t *md, bool allow_hull_conversion,
                                             ivp_mindist_event_hint_t event_hint)
{
    IVP_IF(1) {   /* ivp_mindist.cxx:990 */
        IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);
        ivp_debug_manager_t *dm = ivp_env_get_debug_manager(md->env);
        if (dm->file_out_impacts) {
            fprintf(dm->out_deb_file, "doing_mindist_events %x at %f\n", (unsigned)((uintptr_t)md & 0x0000ffffU),
                    (double)ivp_env_get_current_time(md->env));
        }
    }
    ivp_md_synapse_t *syn0 = ivp_mindist_get_sorted_synapse(md, 0);
    ivp_md_synapse_t *syn1 = ivp_mindist_get_sorted_synapse(md, 1);
    struct ivp_core *core0 = syn0->l_obj->physical_core;
    struct ivp_core *core1 = syn1->l_obj->physical_core;
    struct ivp_environment *env = md->env;
    ivp_mindist_event_solver_t mim;
#if IVP_X87_ARITHMETIC
    mim.worst_case_speed = (D)ivp_x87_collision_speed_bound(core0->current_speed, core1->current_speed,
                                                          core0->max_surface_rot_speed, core1->max_surface_rot_speed);
#else
    const D surface_speed = (D)(core0->max_surface_rot_speed + core1->max_surface_rot_speed);
    mim.worst_case_speed = surface_speed + (D)core0->current_speed + (D)core1->current_speed;
#endif
    mim.event_type_out = IVP_COLL_NONE;
    if (md->coll.te.index != IVP_MINLIST_UNUSED) {
        ivp_time_manager_remove_event(ivp_env_get_time_manager(env), &md->coll.te);
        md->coll.te.index = IVP_MINLIST_UNUSED;
    }
    {
        D coll_dist = ivp_mindist_collision_distance(md);
        D hull_check_len = coll_dist + (D)ivp_env_get_delta_psi_time(env) * mim.worst_case_speed * 2.1f;
        ivp_mindist_mgr_t *mm = ivp_env_get_mindist_mgr(env);
        if ((D)md->len_numerator > hull_check_len) {
            if (allow_hull_conversion) {
                ivp_mindist_mgr_remove_exact_mindist(mm, md);
                ivp_mindist_mgr_insert_hull_mindist(md, (float)((D)md->len_numerator - coll_dist));
            }
            return;
        }
    }
    {
        /* core->speed is an IVP_U_Float_Point: float dot products */
        ivp_vec3f_t sp1, sp0;
        lvf_set_p(&sp1, &core1->speed);
        lvf_set_p(&sp0, &core0->speed);
        D proj = lvf_dot(&sp1, &md->contact_plane) - lvf_dot(&sp0, &md->contact_plane);
        mim.projected_center_speed = proj;
        D rot0 = lvf_dot(&md->contact_plane, &core0->rotation_axis_world_space);
        rot0 *= rot0;
        rot0 = LV_SQRT(1.001f - rot0) * (D)core0->max_surface_rot_speed;
        D rot1 = lvf_dot(&md->contact_plane, &core1->rotation_axis_world_space);
        rot1 *= rot1;
        rot1 = LV_SQRT(1.001f - rot1) * (D)core1->max_surface_rot_speed;
        mim.max_coll_speed = rot0 + rot1 + mim.projected_center_speed;
        mim.t_now = ivp_env_get_current_time(env);
        mim.t_max = ivp_env_get_next_psi_time(env);
    }
    D len = (D)md->len_numerator;
    const ivp_mindist_settings_t *settings = ivp_env_get_mindist_settings(env);
    if (mim.max_coll_speed < (D)settings->speed_after_keeper_dist) {
        if (mim.max_coll_speed < P_DOUBLE_EPS) return;
    }
    D d_time = (D)ivp_time_diff(mim.t_max, mim.t_now);
    D d_len = d_time * mim.max_coll_speed;
    D sec_dist = ivp_mindist_collision_distance(md) + d_len;
    IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1071 */
        ivp_message("%32s  event  len_now %g, sec_dist:%g\n", "update_exact_mindist_events", (double)md->len_numerator,
                    (double)sec_dist);
    }
    if (len >= sec_dist) return;
    if (md->mindist_function == IVP_MF_PHANTOM) return;
    mim.mindist = md;
    mim.environment = env;
    if (md->coll_dist_selector > 0) {
        if (md->coll_dist_decrease_counter++ > 2) {
            md->coll_dist_selector -= 1;
            md->coll_dist_decrease_counter = 0;
        }
    }
    ivp_mindist_event_solver_calc_time_of_next_event(&mim);
    ivp_time_t next_event = mim.event_time_out;
    IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1108 */
        ivp_message("%32s     calc_time_of_next_event called: ", "''");
        if (mim.event_type_out != IVP_COLL_NONE) ivp_message("event at %f\n", (double)next_event);
        else ivp_message("no\n");
    }
    if (mim.event_type_out != IVP_COLL_NONE) {
        if (ivp_time_diff(next_event, mim.t_now) < (double)P_FLOAT_RES) {
            if (event_hint == IVP_EH_NOW) {
                next_event = mim.t_now;
            } else {
                D mdist = len - (D)settings->real_coll_dist;
                D dt = (D)ivp_env_get_delta_psi_time(env);
                D base = (D)settings->event_queue_min_delta_time_base;
                ivp_time_t now = ivp_env_get_current_time(env);
                if ((event_hint == IVP_EH_BIG_DELAY) || (mim.event_type_out & 0x0f)) {
                    /* IVP_Time + a + b == (IVP_Time + a) + b */
                    if (mdist >= P_DOUBLE_RES) next_event = (now + (double)(mdist / mim.worst_case_speed)) + (double)((base * 1e-4f) * dt);
                    else next_event = now + (double)((base * 1e-3f) * dt);
                } else {
                    if (mdist >= P_DOUBLE_RES) next_event = (now + (double)(0.1f * mdist / mim.worst_case_speed)) + (double)((base * 1e-7f) * dt);
                    else next_event = now + (double)((base * 1e-5f) * dt);
                }
                if (ivp_time_diff(next_event, ivp_env_get_next_psi_time(env)) >= 0.0) return;
            }
        }
        ivp_time_manager_t *tm = ivp_env_get_time_manager(env);
        float event_time = (float)ivp_time_diff(next_event, tm->base_time);
        md->coll.te.index = ivp_minlist_add(&tm->min_hash, &md->coll.te, event_time);
        IVP_ASSERT(md->coll.te.index != IVP_MINLIST_UNUSED);   /* ivp_mindist.cxx:1171 */
        md->coll_type = (uint8_t)mim.event_type_out;
    }
}

/* ── hull events ────────────────────────────────────────────────────────── */

static void mindist_hull_limit_exceeded_event(ivp_mindist_t *md, float hull_intrusion_value)
{
    if (md->mindist_status == IVP_MD_HULL_RECURSIVE) {
#ifdef IVP_BENCHMARK_DIAGNOSTICS
        recheck_diagnostics.hull_recursive_events++;
#endif
        mindist_recursive_rec_hull_limit_exceeded_event(md);
        return;
    }
    IVP_ASSERT(md->mindist_status == IVP_MD_HULL);   /* ivp_mindist.cxx:1215 */
    ivp_md_synapse_t *syn0 = ivp_mindist_get_sorted_synapse(md, 0);
    ivp_md_synapse_t *syn1 = ivp_mindist_get_sorted_synapse(md, 1);
    ivp_object_t *obj0 = syn0->l_obj;
    ivp_object_t *obj1 = syn1->l_obj;
    ivp_hull_mgr_t *m0 = obj0->hull_manager;
    ivp_hull_mgr_t *m1 = obj1->hull_manager;
    struct ivp_core *core0 = obj0->physical_core;
    struct ivp_core *core1 = obj1->physical_core;
    ivp_time_t current_time = ivp_env_get_current_time(obj0->owner);
    ivp_vec3r_t center0, center1, diff;
    lvp_add_multiple2(&center0, &core0->pos_world_f_core_last_psi, &core0->delta_world_f_core_psis,
                      (D)ivp_time_diff(current_time, core0->time_of_last_psi));
    lvp_add_multiple2(&center1, &core1->pos_world_f_core_last_psi, &core1->delta_world_f_core_psis,
                      (D)ivp_time_diff(current_time, core1->time_of_last_psi));
    lvp_subtract2(&diff, &center0, &center1);
    /* IVP_FLOAT + IVP_FLOAT, then + P_DOUBLE_EPS */
    D speed0 = (D)(core0->current_speed + core0->max_surface_rot_speed) + P_DOUBLE_EPS;
    D speed1 = (D)(core1->current_speed + core1->max_surface_rot_speed) + P_DOUBLE_EPS;
    D speed = speed0 + speed1;
    /* IVP_DOUBLE qdistance = diff.quad_length() (only read by the traces) */
    IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1255 */
        D qdistance = lvp_quad_length(&diff);
        ivp_message("%32s center_distance %f old_dist %f\n", "hull_limit_exceeded_event", (double)LV_SQRT(qdistance),
                    (double)md->len_numerator);
    }
    if (!md->disable_halfspace_optimization) {
        D new_contact_dot_diff_center = lvp_dot_f(&diff, &md->contact_plane);
        D delta_center_distance = (D)md->contact_dot_diff_center - new_contact_dot_diff_center;
        D a0 = (D)ivp_hull_mgr_get_angular_hull_time(m0, current_time);
        D a1 = (D)ivp_hull_mgr_get_angular_hull_time(m1, current_time);
        D sum_angular = a0 + a1;
        D angular_movement = sum_angular - (D)md->sum_angular_hull_time;
        D estimated_distance = (D)md->len_numerator - angular_movement - delta_center_distance + (D)hull_intrusion_value;
        const D look_ahead_factor = 6.0f;
        IVP_IF(0 && md->contact_plane.k[1] == -1.0f && !md->mindist_function) {   /* ivp_mindist.cxx:1281 */
            ivp_message("sum_angular %f   angular_movement %f    sum_angular_hull_time %f\n", (double)sum_angular,
                        (double)angular_movement, md->sum_angular_hull_time);
        }
        if (estimated_distance > speed * (D)ivp_env_get_delta_psi_time(obj0->owner) * look_ahead_factor) {
#ifdef IVP_BENCHMARK_DIAGNOSTICS
            recheck_diagnostics.hull_halfspace_extensions++;
#endif
            IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1295 */
                D qdistance = lvp_quad_length(&diff);
                ivp_message("%32s estimated_distance into hull dist: %f error %f speed %f\n", "hull_limit_exceeded_event",
                            (double)LV_SQRT(qdistance), (double)estimated_distance, (double)speed);
            }
            md->sum_angular_hull_time = (double)sum_angular;
            md->contact_dot_diff_center = (float)new_contact_dot_diff_center;
            md->len_numerator = (float)(estimated_distance - (D)hull_intrusion_value);
            D dist_factor = estimated_distance / speed;
            D dist0 = dist_factor * speed0;
            D dist1 = dist_factor * speed1;
            IVP_IF(0 && md->contact_plane.k[1] == -1.0f && !md->mindist_function) {   /* ivp_mindist.cxx:1307 */
                ivp_message("est_dist %f, center_dist %f   sum_angular %f\n", (double)md->len_numerator,
                            (double)delta_center_distance, (double)sum_angular);
            }
            ivp_hull_mgr_update_synapse(syn0->l_obj->hull_manager, &syn0->lh, current_time, (double)dist0);
            ivp_hull_mgr_update_synapse(syn1->l_obj->hull_manager, &syn1->lh, current_time, (double)dist1);
            return;
        }
    }
    /* ivp_mindist.cxx:1325 "if (0) { ... }" (dead small object sphere check,
     * incl. its IVP_IF(ivp_check_debug_mindist(this)) trace at :1338): not
     * ported, dead code in every reference build. */
    ivp_mindist_mgr_t *mgr = ivp_env_get_mindist_mgr(obj0->owner);
    ivp_mindist_mgr_remove_hull_mindist(mgr, md);
    if (md->mindist_function != IVP_MF_PHANTOM) {
#ifdef IVP_BENCHMARK_DIAGNOSTICS
        recheck_diagnostics.hull_exact_promotions++;
#endif
        ivp_mindist_mgr_insert_and_recalc_exact_mindist(mgr, md);
    } else {
#ifdef IVP_BENCHMARK_DIAGNOSTICS
        recheck_diagnostics.hull_phantom_promotions++;
#endif
        ivp_mindist_mgr_insert_and_recalc_phantom_mindist(mgr, md);
    }
}

/* ── simulate_time_event ────────────────────────────────────────────────── */

static void mindist_simulate_time_event(ivp_time_event_t *ev, struct ivp_environment *env)
{
    (void)env;
    ivp_env_pcount(env, IVP_PE_AT_INIT);
    ivp_mindist_t *md = (ivp_mindist_t *)ev;
    IVP_ASSERT(md->coll.te.index == IVP_MINLIST_UNUSED);   /* ivp_mindist.cxx:1414 */
    IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1418 */
        D md_len = (D)md->len_numerator;
        ivp_message("%32s COLL_TYPE %X: old_len=%g\n", "Time_Event_Mindist_Coll", (unsigned)md->coll_type, (double)md_len);
    }
    ivp_mindist_recalc_mindist(md);
    IVP_ASSERT(md->mindist_function != IVP_MF_PHANTOM);   /* ivp_mindist.cxx:1425 */
    IVP_IF(ivp_check_debug_mindist(md)) {   /* ivp_mindist.cxx:1428 */
        D md_len = (D)md->len_numerator;
        ivp_message("%32s COLL_TYPE %X: current_len=%g\n", "Time_Event_Mindist_Coll", (unsigned)md->coll_type,
                    (double)md_len);
    }
    if (md->recalc_result == IVP_MDRR_OK) {
        if ((md->coll_type & 0x0f) == 0) {
            IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);   /* ivp_mindist.cxx:1438 */
            float md_len = md->len_numerator;
            float sec_dist = (float)(ivp_mindist_collision_distance(md) +
                                     (D)ivp_env_get_mindist_settings(md->env)->mindist_change_force_dist);
            if (md_len < sec_dist) {
                ivp_mindist_do_impact(md);
            } else {
                ivp_mindist_update_exact_mindist_events(md, false, IVP_EH_BIG_DELAY);
            }
        } else {
            ivp_mindist_update_exact_mindist_events(md, false, IVP_EH_SMALL_DELAY);
        }
    }
    ivp_env_pcount(env, IVP_PE_AT_END);
}

/* ── IVP_Mindist_Recursive ──────────────────────────────────────────────── */

static void rec_change_spawned_mindist_count(ivp_collision_delegator_t *d, int change)
{
    ivp_mindist_t *md = rec_from_delegator(d);
    md->spawned_mindist_count += change;
    if (md->coll.delegator->dvt->change_spawned_mindist_count)
        md->coll.delegator->dvt->change_spawned_mindist_count(md->coll.delegator, change);
}

static int rec_get_spawned_mindist_count(ivp_collision_delegator_t *d)
{
    ivp_mindist_t *md = rec_from_delegator(d);
    int parent = md->coll.delegator->dvt->get_spawned_mindist_count
                     ? md->coll.delegator->dvt->get_spawned_mindist_count(md->coll.delegator) : -1;
    if (parent > 0) return parent;
    return md->spawned_mindist_count;
}

static void rec_collision_is_going_to_be_deleted_event(ivp_collision_delegator_t *d, ivp_collision_t *c)
{
    ivp_mindist_t *md = rec_from_delegator(d);
    if (ivp_coll_fvector_index_of(&md->mindists, c) < 0) return;
    ivp_coll_fvector_remove_allow_resort(&md->mindists, c);
    rec_change_spawned_mindist_count(d, -1);
}

static void mindist_recursive_recheck_childs(ivp_mindist_t *md, double dist_intra)
{
    ivp_object_t *obj0 = md->synapse[0].l_obj;
    ivp_object_t *obj1 = md->synapse[1].l_obj;
    if (rec_get_spawned_mindist_count(&md->rec_delegator) >
        ivp_env_get_mindist_settings(md->env)->max_spawned_mindist_count) return;
    const ivp_compact_ledge_t *sl[2] = { NULL, NULL };
    const ivp_compact_ledge_t *rl[2] = { NULL, NULL };
    int rs = md->recursive_status;
    if (rs < 0 || rs > 1) return;
    sl[1 - rs] = ivp_edge_get_compact_ledge(md->synapse[1 - rs].edge);
    rl[rs] = ivp_edge_get_compact_ledge(md->synapse[rs].edge);
    int l = md->mindists.n;
    ivp_mindist_mgr_create_exact_mindists(obj0, obj1, dist_intra, &md->mindists, sl[0], sl[1], rl[0], rl[1],
                                          &md->rec_delegator);
    l = md->mindists.n - l;
    rec_change_spawned_mindist_count(&md->rec_delegator, l);
}

static void rec_invalid_mindist_went_exact(ivp_mindist_t *md)
{
    rec_delete_all_children(md);
    ivp_mindist_mgr_t *mm = ivp_env_get_mindist_mgr(md->env);
    ivp_mindist_mgr_remove_hull_mindist(mm, md);
    ivp_mindist_mgr_insert_exact_mindist(mm, md);
    md->mindist_function = IVP_MF_COLLISION;
}

static void mindist_recursive_rec_hull_limit_exceeded_event(ivp_mindist_t *md)
{
    ivp_mindist_recalc_invalid_mindist(md);
    if (md->recalc_result == IVP_MDRR_OK) {
        if (md->len_numerator > ivp_env_get_mindist_settings(md->env)->friction_dist) {
            rec_invalid_mindist_went_exact(md);
            return;
        }
    }
    ivp_object_t *obj0 = md->synapse[0].l_obj;
    ivp_object_t *obj1 = md->synapse[1].l_obj;
    double dist0, dist1;
    ivp_env_get_coll_range_intra_objects(md->env, obj0, obj1, &dist0, &dist1);
    ivp_env_get_statistic_manager(md->env)->range_intra_exceeded++;   /* ivp_mindist_recursive.cxx:281 (every build) */
    mindist_recursive_recheck_childs(md, dist0 + dist1);
    ivp_time_t t_now = ivp_env_get_current_time(md->env);
    ivp_hull_mgr_update_synapse(obj0->hull_manager, &md->synapse[0].lh, t_now, dist0);
    ivp_hull_mgr_update_synapse(obj1->hull_manager, &md->synapse[1].lh, t_now, dist1);
}

/* IVP_Mindist_Recursive::do_impact; returns true if handled recursively */
bool ivp_mindist_recursive_do_impact(ivp_mindist_t *md)
{
    ivp_md_synapse_t *syn0 = &md->synapse[0];
    ivp_md_synapse_t *syn1 = &md->synapse[1];
    if (rec_get_spawned_mindist_count(&md->rec_delegator) >
        ivp_env_get_mindist_settings(md->env)->max_spawned_mindist_count) return false;
    IVP_ASSERT(md->mindist_status == IVP_MD_EXACT);   /* ivp_mindist_recursive.cxx:34 */
    int s0 = (int)ivp_md_synapse_get_status(syn0), s1 = (int)ivp_md_synapse_get_status(syn1);
    switch (s0) {
    case IVP_ST_BALL:
    case IVP_ST_POINT:
        switch (s1) {
        case IVP_ST_BALL:
        case IVP_ST_POINT:
            return false;
        case IVP_ST_EDGE:
            if (!ivp_edge_get_is_virtual(syn1->edge)) return false;
            md->recursive_status = IVP_MR_SECOND_SYNAPSE_RECURSIVE;
            break;
        case IVP_ST_TRIANGLE:
            if (!ivp_tri_get_is_virtual(ivp_edge_get_triangle(syn1->edge))) return false;
            md->recursive_status = IVP_MR_SECOND_SYNAPSE_RECURSIVE;
            break;
        default:
            IVP_CORE();   /* ivp_mindist_recursive.cxx:56 (the reference then continues with the recursive split) */
            return false;
        }
        break;
    case IVP_ST_EDGE:
        switch (s1) {
        case IVP_ST_BALL:
        case IVP_ST_POINT:
            if (!ivp_tri_get_is_virtual(ivp_edge_get_triangle(syn0->edge))) return false;
            md->recursive_status = IVP_MR_FIRST_SYNAPSE_RECURSIVE;
            break;
        case IVP_ST_EDGE:
            if (!ivp_edge_get_is_virtual(syn1->edge)) {
                if (!ivp_edge_get_is_virtual(syn0->edge)) return false;
                md->recursive_status = IVP_MR_FIRST_SYNAPSE_RECURSIVE;
                break;
            }
            if (!ivp_edge_get_is_virtual(syn0->edge)) {
                md->recursive_status = IVP_MR_SECOND_SYNAPSE_RECURSIVE;
                break;
            }
            {
                const ivp_compact_ledge_t *l0 = ivp_edge_get_compact_ledge(syn0->edge);
                const ivp_compact_ledge_t *l1 = ivp_edge_get_compact_ledge(syn1->edge);
                D rad0 = (D)ledge_get_ledgetree_node(l0)->radius;
                D rad1 = (D)ledge_get_ledgetree_node(l1)->radius;
                md->recursive_status = rad0 > rad1 ? IVP_MR_FIRST_SYNAPSE_RECURSIVE : IVP_MR_SECOND_SYNAPSE_RECURSIVE;
            }
            break;
        default:
            IVP_CORE();   /* ivp_mindist_recursive.cxx:108 */
            return false;
        }
        break;
    case IVP_ST_TRIANGLE:
        if (!ivp_tri_get_is_virtual(ivp_edge_get_triangle(syn0->edge))) return false;
        md->recursive_status = IVP_MR_FIRST_SYNAPSE_RECURSIVE;
        break;
    default:
        IVP_CORE();   /* ivp_mindist_recursive.cxx:117 */
        return false;
    }
    ivp_mindist_mgr_t *mm = ivp_env_get_mindist_mgr(md->env);
    ivp_mindist_mgr_remove_exact_mindist(mm, md);
    double dist0, dist1;
    ivp_env_get_coll_range_intra_objects(md->env, syn0->l_obj, syn1->l_obj, &dist0, &dist1);
    ivp_mindist_mgr_insert_lazy_hull_mindist(md, (float)(dist0 + dist1));
    md->mindist_status = IVP_MD_HULL_RECURSIVE;
    mindist_recursive_recheck_childs(md, dist0 + dist1);
    return true;
}

/* ── IVP_OO_Watcher ─────────────────────────────────────────────────────── */

static void oo_hull_limit_exceeded(ivp_oo_watcher_t *w);

static void synapse_oo_limit_exceeded(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm, float v)
{
    (void)hm; (void)v;
    oo_hull_limit_exceeded(((ivp_synapse_oo_t *)lh)->watcher);
}

static void oo_watcher_destroy(ivp_collision_t *c);

/* IVP_OO_Watcher::simulate_time_event (ivp_mindist.hxx:225): never queued */
static void oo_watcher_simulate_time_event(ivp_time_event_t *ev, struct ivp_environment *env)
{
    (void)ev;
    (void)env;
    IVP_CORE();
}

static void synapse_oo_manager_deleted(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm)
{
    (void)hm;
    oo_watcher_destroy(&((ivp_synapse_oo_t *)lh)->watcher->coll);
}

static const ivp_listener_hull_vt_t synapse_oo_vt = {
    IVP_HULL_ELEM_OO_WATCHER,
    synapse_oo_limit_exceeded,
    synapse_oo_manager_deleted,
    NULL
};

static void oo_get_objects(ivp_collision_t *c, struct ivp_object *out[2])
{
    ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)c;
    out[0] = w->synapses[0].object;
    out[1] = w->synapses[1].object;
}

static void oo_get_ledges(ivp_collision_t *c, const ivp_compact_ledge_t *out[2])
{
    (void)c;
    out[0] = NULL;
    out[1] = NULL;
}

static const ivp_collision_vt_t oo_collision_vt = {
    oo_get_objects,
    oo_get_ledges,
    collision_default_delegator_deleted,
    oo_watcher_destroy
};

static void oo_del_collision_is_going_to_be_deleted_event(ivp_collision_delegator_t *d, ivp_collision_t *c)
{
    ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)((char *)d - offsetof(ivp_oo_watcher_t, del));
    ivp_coll_fvector_remove_allow_resort(&w->mindists, c);
}

static const ivp_collision_delegator_vt_t oo_delegator_vt = {
    oo_del_collision_is_going_to_be_deleted_event,
    NULL,
    NULL
};

static void oo_hull_limit_exceeded(ivp_oo_watcher_t *w)
{
#ifdef IVP_BENCHMARK_DIAGNOSTICS
    recheck_diagnostics.hull_oo_events++;
#endif
    ivp_object_t *obj0 = w->synapses[0].object;
    ivp_object_t *obj1 = w->synapses[1].object;
    double dist0, dist1;
    ivp_env_get_statistic_manager(w->env)->range_intra_exceeded++;   /* ivp_oo_watcher.cxx:23 (every build) */
    ivp_env_get_coll_range_intra_objects(w->env, obj0, obj1, &dist0, &dist1);
    ivp_mindist_mgr_create_exact_mindists(obj0, obj1, dist0 + dist1, &w->mindists, NULL, NULL, NULL, NULL, &w->del);
    ivp_time_t t_now = ivp_env_get_current_time(w->env);
    ivp_hull_mgr_update_synapse(obj0->hull_manager, &w->synapses[0].lh, t_now, dist0);
    ivp_hull_mgr_update_synapse(obj1->hull_manager, &w->synapses[1].lh, t_now, dist1);
}

ivp_oo_watcher_t *ivp_oo_watcher_create(ivp_collision_delegator_t *del, struct ivp_object *obj0,
                                        struct ivp_object *obj1)
{
    const ivp_allocator_t *allocator = ivp_env_get_allocator(obj0->owner);
    ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)ivp_alloc(allocator, sizeof(*w));
    if (!w) return NULL;
    memset(w, 0, sizeof(*w));
    w->coll.te.index = IVP_MINLIST_UNUSED;
    w->coll.te.simulate_time_event = oo_watcher_simulate_time_event;
    w->coll.cvt = &oo_collision_vt;
    w->coll.delegator = del;
    w->coll.fvector_index[0] = w->coll.fvector_index[1] = -1;
    w->del.dvt = &oo_delegator_vt;
    w->env = obj0->owner;
    ivp_coll_fvector_init_with_allocator(&w->mindists, allocator);
    struct ivp_object *objs[2] = { obj0, obj1 };
    for (int i = 0; i < 2; i++) {
        ivp_synapse_oo_t *s = &w->synapses[i];
        ivp_listener_hull_init(&s->lh, &synapse_oo_vt);
        s->object = objs[i];
        ivp_hull_mgr_insert_synapse(objs[i]->hull_manager, &s->lh, ivp_env_get_current_time(w->env), P_FLOAT_MAX);
        s->watcher = w;
    }
    oo_hull_limit_exceeded(w);
    return w;
}

static void oo_watcher_destroy(ivp_collision_t *c)
{
    ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)c;
    for (int i = w->mindists.n - 1; i >= 0; i--) {
        if (i >= w->mindists.n) continue;
        ivp_collision_delete(w->mindists.elems[i]);
    }
    ivp_coll_fvector_clear(&w->mindists);
    w->coll.delegator->dvt->collision_is_going_to_be_deleted_event(w->coll.delegator, &w->coll);
    /* ~IVP_Synapse_OO */
    for (int i = 0; i < 2; i++) {
        ivp_hull_mgr_remove_synapse(w->synapses[i].object->hull_manager, &w->synapses[i].lh);
    }
    ivp_free(ivp_env_get_allocator(w->env), w, sizeof(*w));
}

/* ── IVP_Collision_Delegator_Root_Mindist ───────────────────────────────── */

static void root_object_is_removed(ivp_collision_delegator_root_t *r, struct ivp_object *o)
{
    ivp_ov_element_t *ov = o->ov_element;
    if (!ov) return;
    for (int i = ov->collision_fvector.n - 1; i >= 0; i--) {
        if (i >= ov->collision_fvector.n) continue;
        ivp_collision_t *coll = ov->collision_fvector.elems[i];
        coll->cvt->delegator_is_going_to_be_deleted_event(coll, &r->base);
    }
}

static void root_env_deleted(ivp_collision_delegator_root_t *r, struct ivp_environment *env)
{
    ivp_free(ivp_env_get_allocator(env), r, sizeof(*r));
}

static void root_collision_is_going_to_be_deleted_event(ivp_collision_delegator_t *d, ivp_collision_t *t)
{
    (void)d;
    ivp_object_t *objs[2];
    t->cvt->get_objects(t, objs);
    if (objs[0]->ov_element) ivp_ov_element_remove_oo_collision(objs[0]->ov_element, t);
    if (objs[1]->ov_element) ivp_ov_element_remove_oo_collision(objs[1]->ov_element, t);
}

static ivp_collision_t *root_delegate_collisions_for_object(ivp_collision_delegator_root_t *r,
                                                            struct ivp_object *obj0, struct ivp_object *obj1)
{
    if (!obj0 || !obj1 || !obj0->ov_element || !obj1->ov_element) return NULL;
    if (obj0->ov_element->collision_fvector.n == INT_MAX ||
        obj1->ov_element->collision_fvector.n == INT_MAX) {
        return NULL;
    }
    if (!ivp_coll_fvector_reserve(&obj0->ov_element->collision_fvector,
                                  obj0->ov_element->collision_fvector.n + 1) ||
        !ivp_coll_fvector_reserve(&obj1->ov_element->collision_fvector,
                                  obj1->ov_element->collision_fvector.n + 1)) {
        return NULL;
    }
    ivp_collision_t *coll;
    const ivp_compact_ledge_t *l0 = obj_get_single_convex(obj0);
    const ivp_compact_ledge_t *l1 = obj_get_single_convex(obj1);
    if (l0 && l1) {
        const ivp_compact_triangle_t *tri0 = ivp_ledge_get_first_triangle(l0);
        const ivp_compact_triangle_t *tri1 = ivp_ledge_get_first_triangle(l1);
        bool rec = !ivp_ledge_is_terminal(l0) || !ivp_ledge_is_terminal(l1);
        if (obj0->physical_core->car_wheel || obj1->physical_core->car_wheel) {
            ivp_mindist_mgr_t *manager = ivp_env_get_mindist_mgr(obj0->owner);
            if (!ivp_pvec_ensure(&manager->wheel_look_ahead_mindists)) {
                return NULL;
            }
        }
        ivp_mindist_t *md = ivp_mindist_create(obj0->owner, &r->base, rec);
        if (!md) return NULL;
        /* reference: ov elements get the collision AFTER init_mindist */
        ivp_mindist_init_mindist(md, obj0, obj1, ivp_tri_get_first_edge(tri0), ivp_tri_get_first_edge(tri1));
        coll = &md->coll;
    } else {
        ivp_oo_watcher_t *watcher = ivp_oo_watcher_create(&r->base, obj0, obj1);
        if (!watcher) return NULL;
        coll = &watcher->coll;
    }
    ivp_ov_element_add_oo_collision(obj0->ov_element, coll);
    ivp_ov_element_add_oo_collision(obj1->ov_element, coll);
    return coll;
}

static const ivp_collision_delegator_vt_t root_delegator_vt = {
    root_collision_is_going_to_be_deleted_event,
    NULL,
    NULL
};

static const ivp_collision_delegator_root_vt_t root_vt = {
    root_object_is_removed,
    root_delegate_collisions_for_object,
    root_env_deleted
};

ivp_collision_delegator_root_t *ivp_collision_delegator_root_mindist_create(struct ivp_environment *env)
{
    if (!env) return NULL;
    const ivp_allocator_t *allocator = ivp_env_get_allocator(env);
    ivp_collision_delegator_root_t *r =
        (ivp_collision_delegator_root_t *)ivp_alloc(allocator, sizeof(*r));
    if (!r) return NULL;
    memset(r, 0, sizeof(*r));
    r->base.dvt = &root_delegator_vt;
    r->rvt = &root_vt;
    return r;
}

/* ── recheck_ov_element / enable_collision_detection ────────────────────── */

/* Only the two built-in, pure getters are stable during the partition. User
 * collision implementations keep their original callback sequence. */
static ivp_object_t *recheck_collision_key(const ivp_collision_t *c, const ivp_object_t *owner)
{
    ivp_object_t *a, *b;
    if (c->cvt == &mindist_collision_vt) {
        const ivp_mindist_t *md = (const ivp_mindist_t *)c;
        a = md->synapse[0].l_obj; b = md->synapse[1].l_obj;
    } else if (c->cvt == &oo_collision_vt) {
        const ivp_oo_watcher_t *w = (const ivp_oo_watcher_t *)c;
        a = w->synapses[0].object; b = w->synapses[1].object;
    } else return NULL;
    return a == owner ? b : b == owner ? a : NULL;
}

static void recheck_ov_element(ivp_mindist_mgr_t *mm, struct ivp_object *object,
                              bool preserve_registration)
{
    ivp_ov_element_t *elem = object->ov_element;
    if (!elem) return;
    const bool top_level = mm->recheck_depth++ == 0;
#ifdef IVP_BENCHMARK_DIAGNOSTICS
    recheck_diagnostics.rechecks++;
    if (!top_level) recheck_diagnostics.recursive_rechecks++;
    if (mm->recheck_depth > recheck_diagnostics.max_depth)
        recheck_diagnostics.max_depth = mm->recheck_depth;
#endif
    struct ivp_environment *env = mm->environment;
    const ivp_allocator_t *allocator = ivp_env_get_allocator(env);
    ivp_pvec_t local_colliding_elements;
    ivp_pvec_t local_new_objects;
    ivp_pvec_init_with_allocator(&local_colliding_elements, allocator);
    ivp_pvec_init_with_allocator(&local_new_objects, allocator);
    ivp_collision_diff_storage_t *local_diff_storage = NULL;
    ivp_pvec_t *colliding_elements = top_level ? &mm->recheck_colliding_elements
                                                : &local_colliding_elements;
    ivp_pvec_t *new_objects = top_level ? &mm->recheck_new_objects : &local_new_objects;
    ivp_pvec_remove_all(colliding_elements);
    ivp_pvec_remove_all(new_objects);
    struct ivp_core *core = object->physical_core;
    ivp_ov_tree_t *ovt = ivp_env_get_ov_tree(env);
    ivp_vec3f_t center;
    lvf_set_p(&center, &core->m_world_f_core_last_psi.pos);   /* core->get_position_PSI() */
    if (!preserve_registration) {
        ivp_ov_tree_remove_ov_element(ovt, elem);
        elem->center = center;
    }
    ivp_env_get_statistic_manager(env)->range_world_exceeded++;   /* ivp_mindist.cxx:787 (every build) */
    ivp_hull_mgr_t *hm = object->hull_manager;
    if (!mm->scanning_universe) {
        double hull_time = ivp_env_get_coll_range_in_world(env, object);
        double real_check_sphere = hull_time + (double)core->upper_limit_radius;
        if (ivp_env_has_universe_manager(env)) {
            if (IVP_MTIS_CAN_COLLIDE(object->object_movement_state)) {
                mm->scanning_universe = true;
                ivp_env_universe_ensure_objects(env, object, center.k, real_check_sphere);
                mm->scanning_universe = false;
            }
        }
        ivp_pvec_t *saved_collision_partners = ovt->collision_partners;
        double radius = 0.0;
        ivp_result_t insert_result = preserve_registration
            ? ivp_ov_tree_update_ov_element(ovt, elem, &center, real_check_sphere,
                                           colliding_elements, &radius)
            : ivp_ov_tree_insert_ov_element_ex(ovt, elem, real_check_sphere,
                                               real_check_sphere, colliding_elements, &radius);
        ovt->collision_partners = saved_collision_partners;
        if (insert_result != IVP_OK) goto cleanup;
        double real_hull_time = radius - (double)core->upper_limit_radius;
        ivp_ov_element_add_to_hull_manager(elem, hm, real_hull_time);
    } else {
        double real_check_sphere = (double)core->upper_limit_radius;
        ivp_pvec_t *saved_collision_partners = ovt->collision_partners;
        ivp_result_t insert_result = preserve_registration
            ? ivp_ov_tree_update_ov_element(ovt, elem, &center, real_check_sphere, NULL, NULL)
            : ivp_ov_tree_insert_ov_element_ex(ovt, elem, real_check_sphere,
                                               real_check_sphere, NULL, NULL);
        ovt->collision_partners = saved_collision_partners;
        if (insert_result != IVP_OK) goto cleanup;
        ivp_ov_element_add_to_hull_manager(elem, hm, (double)P_DOUBLE_EPS);
        goto cleanup;
    }
#ifdef IVP_BENCHMARK_DIAGNOSTICS
    uint64_t candidates = (uint64_t)ivp_pvec_len(colliding_elements);
    uint64_t old_collisions = (uint64_t)elem->collision_fvector.n;
    recheck_diagnostics.candidates += candidates;
    recheck_diagnostics.old_collisions += old_collisions;
    recheck_diagnostics.potential_search_pairs += candidates * old_collisions;
    if (candidates > recheck_diagnostics.max_candidates)
        recheck_diagnostics.max_candidates = candidates;
    if (old_collisions > recheck_diagnostics.max_old_collisions)
        recheck_diagnostics.max_old_collisions = old_collisions;
#endif
#ifdef IVP_DEBUG_BUILD
    /* IVP_Diff_Hash constructor: IVP_OO_CMP::calc_hash_index(c, object) of
     * every old collision (ivp_mindist.cxx:720) */
    for (int i = elem->collision_fvector.n - 1; i >= 0; i--) {
        ivp_collision_t *c = elem->collision_fvector.elems[i];
        ivp_object_t *objects[2];
        c->cvt->get_objects(c, objects);
        IVP_ASSERT(objects[0] == object || objects[1] == object);
    }
#endif
    ivp_collision_diff_t dh;
    /* User filters can mutate or recursively recheck this very vector. Only
     * allow-all filtering has a callback-free partition interval. */
    ivp_collision_diff_begin(&dh, &elem->collision_fvector, object,
                             ivp_pvec_len(colliding_elements),
                             top_level ? &mm->recheck_diff_storage : &local_diff_storage,
                             ivp_env_get_allocator(env),
                             env->collision_filter.type == IVP_CFILTER_ALLOW_ALL
                                 ? recheck_collision_key : NULL);
    for (int i = ivp_pvec_len(colliding_elements) - 1; i >= 0; i--) {
        ivp_ov_element_t *el = (ivp_ov_element_t *)ivp_pvec_at(colliding_elements, i);
        ivp_object_t *obj0 = object;
        ivp_object_t *obj1 = el->real_object;
        if (!IVP_MTIS_CAN_COLLIDE(obj0->object_movement_state) && !IVP_MTIS_CAN_COLLIDE(obj1->object_movement_state))
            continue;
        if (obj0->friction_core == obj1->friction_core) continue;
        struct ivp_core *c0 = obj0->physical_core, *c1 = obj1->physical_core;
        if ((c0->pinned && c1->pinned) || (c0->pinned && c1->physical_unmoveable) ||
            (c0->physical_unmoveable && c1->pinned))
            continue;
        if (!ivp_env_check_objects_for_collision_detection(env, obj0, obj1)) continue;
        if (ivp_collision_diff_check(&dh, obj1)) continue;
        if (ivp_pvec_add(new_objects, obj1) < 0) goto cleanup;
    }
    /* delete unused collisions */
    for (int x = elem->collision_fvector.n - 1; x >= dh.found; x--) {
        if (x >= elem->collision_fvector.n) continue;
        ivp_collision_t *c = elem->collision_fvector.elems[x];
        /* reference HACKHACK (E3 2003): never delete the mindist that is calling us up the stack */
        if ((void *)c != (void *)ivp_env_get_current_mindist(env)) {
            ivp_collision_delete(c);
        } else {
            ivp_env_set_defer_delete_mindist(env, true);
        }
    }
    /* create new ones */
    for (int x = ivp_pvec_len(new_objects) - 1; x >= 0; x--) {
        ivp_object_t *obj1 = (ivp_object_t *)ivp_pvec_at(new_objects, x);
        for (int k = ivp_env_get_collision_delegator_root_count(env) - 1; k >= 0; k--) {
            ivp_collision_delegator_root_t *cdr = ivp_env_get_collision_delegator_root(env, k);
            ivp_collision_t *coll = cdr->rvt->delegate_collisions_for_object(cdr, object, obj1);
            if (coll) break;
        }
    }
cleanup:
    if (top_level) {
        ivp_pvec_remove_all(&mm->recheck_new_objects);
        ivp_pvec_remove_all(&mm->recheck_colliding_elements);
    } else {
        ivp_collision_diff_storage_free(local_diff_storage, ivp_env_get_allocator(env));
        ivp_pvec_clear(&local_new_objects);
        ivp_pvec_clear(&local_colliding_elements);
    }
    IVP_ASSERT(mm->recheck_depth > 0);
    mm->recheck_depth--;
}

void ivp_mindist_mgr_recheck_ov_element(ivp_mindist_mgr_t *mm, struct ivp_object *object)
{
    recheck_ov_element(mm, object, false);
}

void ivp_mindist_mgr_recheck_ov_element_preserving_registration(
    ivp_mindist_mgr_t *mm, struct ivp_object *object)
{
    recheck_ov_element(mm, object, true);
}

void ivp_mindist_mgr_enable_collision_detection_for_object(ivp_mindist_mgr_t *mm, struct ivp_object *object)
{
    if (object->ov_element) {
        ivp_ov_element_destroy(object->ov_element);
        object->ov_element = NULL;
    }
    object->ov_element = ivp_ov_element_create(object);
    ivp_mindist_mgr_recheck_ov_element(mm, object);
}

#if IVP_ENABLE_TERRAIN
/* ── Surgical local region invalidation for mutable tiled terrain ───────── */

static void region_record_partner(ivp_region_partners_t *list, const ivp_object_t *obj)
{
    const uint64_t key = ivp_object_order_key(obj);
    uint32_t at = list->count;
    while (at && list->items[at - 1u].order > key) --at;
    if (at && list->items[at - 1u].order == key) return;

    if (list->count == list->capacity) {
        const ivp_allocator_t *alloc = ivp_default_allocator();
        const uint32_t capacity = list->capacity * 2u;
        ivp_region_partner_t *items = ivp_alloc(alloc, (size_t)capacity * sizeof(*items));
        if (!items) {
            list->oom = true;
            return;
        }
        memcpy(items, list->items, (size_t)list->count * sizeof(*items));
        if (list->items != list->local)
            ivp_free(alloc, list->items, (size_t)list->capacity * sizeof(*items));
        list->items = items;
        list->capacity = capacity;
    }
    memmove(list->items + at + 1u, list->items + at,
            (size_t)(list->count - at) * sizeof(*list->items));
    list->items[at].handle = ivp_environment_get_object_handle(obj);
    list->items[at].order = key;
    ++list->count;
}

static void region_clear_partners(ivp_region_partners_t *list)
{
    if (list->items != list->local)
        ivp_free(ivp_default_allocator(), list->items, (size_t)list->capacity * sizeof(*list->items));
    list->items = list->local;
    list->capacity = IVP_REGION_INLINE_WATCHERS;
    list->count = 0u;
    list->oom = false;
}

static void region_push_body(ivp_region_invalidation_t *inv, ivp_object_t *obj)
{
    if (obj && obj != inv->terrain_obj && obj->physical_core && !obj->physical_core->physical_unmoveable)
        region_record_partner(&inv->wake, obj);
}

/* `p_os`: point of the terrain surface, in terrain space */
static bool region_has_point(const ivp_dirty_region_t *region, const double p_os[3])
{
    const double tolerance = 1.0e-3;
    for (size_t i = 0; i < region->count; ++i) {
        const ivp_dirty_tile_box_t *box = &region->boxes[i];
        bool inside = true;
        for (int k = 0; k < 3; ++k) {
            if (p_os[k] < box->min_os[k] - tolerance || p_os[k] > box->max_os[k] + tolerance) inside = false;
        }
        if (inside) return true;
    }
    return false;
}

static bool region_body_is_inside(const ivp_region_invalidation_t *inv, const ivp_object_t *obj)
{
    for (const ivp_md_synapse_t *syn = obj->invalid_synapses; syn; syn = syn->next) {
        const ivp_mindist_t *md = syn->mindist;
        const ivp_md_synapse_t *other = &md->synapse[&md->synapse[0] == syn ? 1 : 0];
        if (other->l_obj != inv->terrain_obj || !other->edge) continue;
        const ivp_compact_poly_point_t *pt =
            ivp_edge_get_start_point(other->edge, ivp_edge_get_compact_ledge(other->edge));
        const double p[3] = { (double)pt->k[0], (double)pt->k[1], (double)pt->k[2] };
        if (region_has_point(inv->region, p)) return true;
    }
    return false;
}

typedef struct region_ray_ctx {
    const ivp_region_invalidation_t *inv;
    ivp_vec3r_t start_ws;
    ivp_vec3r_t dir_ws;
    bool        hit;
} region_ray_ctx_t;

static void region_ray_hit(void *opaque, ivp_object_t *object, const ivp_compact_ledge_t *ledge,
                           const ivp_compact_triangle_t *triangle, double hit_dist,
                           const double normal_os[3])
{
    (void)object; (void)ledge; (void)triangle; (void)normal_os;
    region_ray_ctx_t *ctx = (region_ray_ctx_t *)opaque;
    ivp_vec3r_t ws, os;
    for (int k = 0; k < 3; ++k)
        ws.k[k] = (ivp_real_t)((double)ctx->start_ws.k[k] + hit_dist * (double)ctx->dir_ws.k[k]);
    ivp_transform_inv_point(&os, ctx->inv->region->pose, &ws);
    const double p[3] = { (double)os.k[0], (double)os.k[1], (double)os.k[2] };
    if (region_has_point(ctx->inv->region, p)) ctx->hit = true;
}

/* A fast body may have passed a thin tile completely. */
static bool region_body_went_through(const ivp_region_invalidation_t *inv, const ivp_core_t *core)
{
    region_ray_ctx_t ctx = { inv, core->pos_world_f_core_last_psi, { { 0 } }, false };
    ivp_vec3r_t end;
    ivp_core_inline_calc_at_position(core, ivp_env_get_current_time(inv->terrain_obj->owner), &end);
    double length = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double d = (double)end.k[k] - (double)ctx.start_ws.k[k];
        length += d * d;
    }
    length = sqrt(length);
    if (!(length > 1.0e-6)) return false;
    for (int k = 0; k < 3; ++k)
        ctx.dir_ws.k[k] = (ivp_real_t)(((double)end.k[k] - (double)ctx.start_ws.k[k]) / length);
    const ivp_ray_solver_template_t templ = {
        ctx.start_ws, ctx.dir_ws, (ivp_real_t)length, IVP_RAY_SOLVER_ALL
    };
    ivp_ray_solver_t ray;
    ivp_ray_solver_init(&ray, &templ, region_ray_hit, &ctx);
    ivp_surman_insert_all_ledges_hitting_ray(inv->terrain_obj->surman, &ray, inv->terrain_obj);
    return ctx.hit;
}

/* The step under way was planned without the new tile. If it has carried the
 * body into the tile, take the step back: the body stays where its last PSI
 * put it, keeps its velocity, and the next PSI finds the collision. */
static void region_take_back_step(const ivp_region_invalidation_t *inv, ivp_object_t *obj)
{
    ivp_core_t *core = obj->physical_core;
    if (!core || core->physical_unmoveable || !IVP_MTIS_SIMULATED(core->movement_state)) return;
    if (!region_body_is_inside(inv, obj) && !region_body_went_through(inv, core)) return;
    ivp_vec3r_set_zero(&core->delta_world_f_core_psis);
    core->q_world_f_core_next_psi = core->q_world_f_core_last_psi;
    for (int c = ivp_core_n_objects(core) - 1; c >= 0; --c) {
        ivp_object_t *part = ivp_core_object_at(core, c);
        if (part->cache_object) ivp_object_invalid_cache_object(part);
        ivp_object_recalc_invalid_mindists_of_object(part);
    }
    ivp_core_update_exact_mindist_events_of_core(core);
}

static void region_refresh_watcher(ivp_object_t *terrain, ivp_object_handle_t partner)
{
    ivp_object_t *other = ivp_environment_get_object_by_handle(terrain->owner, partner);
    if (!other || !other->ov_element) return;
    /* Both objects register the pair. Search the partner's current list
     * rather than rescanning all pairs on a large terrain for each edit. */
    const ivp_coll_fvector_t *pairs = &other->ov_element->collision_fvector;
    for (int i = 0; i < pairs->n; ++i) {
        ivp_collision_t *coll = pairs->elems[i];
        if (!coll || coll->cvt != &oo_collision_vt) continue;
        ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)coll;
        if (w->synapses[0].object == terrain || w->synapses[1].object == terrain) {
            oo_hull_limit_exceeded(w);
            return;
        }
    }
}

static void region_wake_body_now(ivp_object_t *other, uint32_t *woken_count)
{
    if (!other || !other->physical_core || other->physical_core->physical_unmoveable) return;
    ivp_object_ensure_in_simulation_now(other);
    /* Also clear calm timers so IVP_MT_CALM bodies do not freeze on the next PSI. */
    ivp_core_reset_freeze_check_values(other->physical_core);
    if (woken_count) (*woken_count)++;
}

/* Shared by tile selection and softbody wakeup. R[i][j] projects
 * tile axis j onto world axis i (box/box separating axis test). */
bool ivp_region_tile_overlaps_aabb(const ivp_transform_r_t *pose,
                                  const ivp_dirty_tile_box_t *tile,
                                  const double min_ws[3], const double max_ws[3])
{
    double a[3], b[3], delta[3], r[3][3], abs_r[3][3];
    for (int i = 0; i < 3; ++i) {
        a[i] = 0.5 * max_ws[i] - 0.5 * min_ws[i];
        b[i] = 0.5 * (tile->max_os[i] - tile->min_os[i]);
        delta[i] = (double)pose->pos.k[i] - (0.5 * min_ws[i] + 0.5 * max_ws[i]);
        for (int j = 0; j < 3; ++j) {
            r[i][j] = (double)pose->rot.rows[i].k[j];
            abs_r[i][j] = fabs(r[i][j]) + 8.0 * DBL_EPSILON;
            delta[i] += r[i][j] * (0.5 * (tile->min_os[j] + tile->max_os[j]));
        }
    }
    /* Six face normals. */
    for (int i = 0; i < 3; ++i) {
        double ra = 0, rb = 0, local = 0;
        for (int j = 0; j < 3; ++j) {
            rb += b[j] * abs_r[i][j];
            ra += a[j] * abs_r[j][i];
            local += delta[j] * r[j][i];
        }
        if (fabs(delta[i]) > a[i] + rb || fabs(local) > b[i] + ra) return false;
    }
    /* Nine cross products of edge directions. */
    for (int i = 0; i < 3; ++i) {
        const int u = (i + 1) % 3, v = (i + 2) % 3;
        for (int j = 0; j < 3; ++j) {
            const int p = (j + 1) % 3, q = (j + 2) % 3;
            const double ra = a[u] * abs_r[v][j] + a[v] * abs_r[u][j];
            const double rb = b[p] * abs_r[i][q] + b[q] * abs_r[i][p];
            if (fabs(delta[v] * r[u][j] - delta[u] * r[v][j]) > ra + rb) return false;
        }
    }
    return true;
}

static bool region_overlaps_sphere(const ivp_region_invalidation_t *inv,
                                   const ivp_vec3r_t *center_ws, double radius)
{
    for (int k = 0; k < 3; ++k) {
        const double v = (double)center_ws->k[k];
        if (v < inv->dirty_min_ws[k] - radius || v > inv->dirty_max_ws[k] + radius) return false;
    }
    const ivp_dirty_region_t *region = inv->region;
    ivp_vec3r_t local;
    ivp_transform_inv_point(&local, region->pose, center_ws);
    for (size_t i = 0; i < region->count; ++i) {
        const ivp_dirty_tile_box_t *box = &region->boxes[i];
        double d2 = 0.0;
        for (int k = 0; k < 3; ++k) {
            const double v = (double)local.k[k];
            const double lo = box->min_os[k] - inv->margin;
            const double hi = box->max_os[k] + inv->margin;
            const double gap = v < lo ? lo - v : (v > hi ? v - hi : 0.0);
            d2 += gap * gap;
        }
        if (d2 <= radius * radius) return true;
    }
    return false;
}

/* `reach`: distance the body may still travel */
static bool region_overlaps_body(const ivp_region_invalidation_t *inv, const ivp_object_t *obj,
                                 double reach)
{
    const ivp_core_t *core = obj->physical_core;
    return region_overlaps_sphere(inv, &core->m_world_f_core_last_psi.pos,
                                  (double)core->upper_limit_radius + (double)obj->extra_radius +
                                      reach);
}

/* How far the step under way carries the object */
static double region_step_travel(const ivp_object_t *obj)
{
    const ivp_core_t *core = obj->physical_core;
    double d2 = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double v = (double)core->delta_world_f_core_psis.k[k];
        d2 += v * v;
    }
    return sqrt(d2) * ivp_env_get_delta_psi_time(obj->owner);
}

/* How far the object can move before its watcher looks for new ledge pairs.
 * Until then the watcher knows only the ledges it found at its last scan. */
static double region_watcher_slack(const ivp_synapse_oo_t *synapse)
{
    const ivp_hull_mgr_t *hm = synapse->object->hull_manager;
    /* out of memory kept the watcher out of the list: no later scan is due */
    if (synapse->lh.minlist_index == IVP_MINLIST_UNUSED) return (double)P_FLOAT_MAX;
    const double limit = (double)hm->sorted_synapses.elems[synapse->lh.minlist_index].value;
    const double slack = limit - (double)hm->hull_value_last_vpsi;
    const double travel = region_step_travel(synapse->object);
    return slack > travel ? slack : travel;
}

typedef struct region_ov_ctx {
    const ivp_ov_tree_t       *tree;
    ivp_region_invalidation_t *inv;
    bool                       wake_now;
} region_ov_ctx_t;

static bool region_ov_node_overlap(void *opaque, const ivp_ov_node_t *node)
{
    const region_ov_ctx_t *ctx = (const region_ov_ctx_t *)opaque;
    float luf[3], cubesize = 0.0f;
    ivp_ov_tree_get_luf_coordinates_ws(ctx->tree, node, luf, &cubesize);
    for (int k = 0; k < 3; ++k) {
        if ((double)luf[k] > ctx->inv->dirty_max_ws[k] ||
            (double)luf[k] + (double)cubesize < ctx->inv->dirty_min_ws[k]) return false;
    }
    return true;
}

static bool region_ov_obj_filter(void *opaque, ivp_object_t *obj)
{
    const region_ov_ctx_t *ctx = (const region_ov_ctx_t *)opaque;
    return obj && obj != ctx->inv->terrain_obj &&
           obj->physical_core && !obj->physical_core->physical_unmoveable;
}

static void region_ov_visit_obj(void *opaque, ivp_object_t *obj)
{
    region_ov_ctx_t *ctx = (region_ov_ctx_t *)opaque;
    if (!region_overlaps_body(ctx->inv, obj, 0.0)) return;
    if (ctx->wake_now) region_wake_body_now(obj, &ctx->inv->woken_bodies);
    else region_push_body(ctx->inv, obj);
}

void ivp_mindist_region_begin_invalidation(ivp_region_invalidation_t *inv,
                                           ivp_object_t *terrain_obj,
                                           const ivp_dirty_region_t *region,
                                           ivp_edge_is_dirty_fn edge_dirty_fn,
                                           void *edge_dirty_ctx)
{
    memset(inv, 0, sizeof(*inv));
    inv->terrain_obj = terrain_obj;
    inv->refresh.items = inv->refresh.local;
    inv->wake.items = inv->wake.local;
    inv->refresh.capacity = inv->wake.capacity = IVP_REGION_INLINE_WATCHERS;
    if (!terrain_obj || !terrain_obj->owner || !region || !region->count) return;

    struct ivp_environment *env = terrain_obj->owner;
    ivp_env_begin_deferred_deletion(env);   /* friction listeners; until the end of the invalidation */
    inv->defers_deletion = true;
    const double fric_dist = (double)ivp_env_get_mindist_settings(env)->friction_dist;
    inv->margin = (2.5 * fric_dist > 0.08) ? (2.5 * fric_dist) : 0.08;
    inv->region = region;
    ivp_dirty_tile_box_t bounds = region->boxes[0];
    for (size_t i = 1; i < region->count; ++i) {
        const ivp_dirty_tile_box_t *box = &region->boxes[i];
        for (int k = 0; k < 3; ++k) {
            if (box->min_os[k] < bounds.min_os[k]) bounds.min_os[k] = box->min_os[k];
            if (box->max_os[k] > bounds.max_os[k]) bounds.max_os[k] = box->max_os[k];
        }
    }
    for (int k = 0; k < 3; ++k) {
        bounds.min_os[k] -= inv->margin;
        bounds.max_os[k] += inv->margin;
    }
    ivp_region_aabb_os_to_ws(region->pose, bounds.min_os, bounds.max_os,
                              inv->dirty_min_ws, inv->dirty_max_ws);

    /* 1. Contact deletion emits events immediately, before the next PSI
     *    ordering pass. Restore their order before selecting contacts. */
    ivp_friction_mgr_restore_object_contact_order(terrain_obj);
    ivp_fr_synapse_t *fsyn = terrain_obj->fr_synapses;
    while (fsyn) {
        ivp_fr_synapse_t *next = fsyn->next;
        ivp_contact_pt_t *cp = fsyn->contact_point;
        if (cp) {
            ivp_vec3r_t cp_ws;
            lvp_set_f(&cp_ws, &cp->last_contact_point_ws);
            const bool dirty_edge = edge_dirty_fn && fsyn->edge &&
                                    edge_dirty_fn(fsyn->edge, edge_dirty_ctx);
            if (dirty_edge || region_overlaps_sphere(inv, &cp_ws, 0.0)) {
                ivp_object_t *partner = (cp->synapse[0].l_obj == terrain_obj)
                                            ? cp->synapse[1].l_obj
                                            : cp->synapse[0].l_obj;
                region_push_body(inv, partner);
                ivp_fr_system_t *fr_sys = cp->l_friction_system;
                if (!fr_sys) {
                    ivp_contact_pt_destroy(cp);
                } else {
                    ivp_fr_system_delete_friction_distance(fr_sys, cp);
                    if (fr_sys->friction_dist_number == 0) {
                        ivp_fr_system_destroy(fr_sys);
                    }
                }
                inv->invalidated_contacts++;
            }
        }
        fsyn = next;
    }

    /* 2. Walk terrain_obj's active OO watchers: delete ONLY child mindists
     *    referencing dirty edges, and record affected watchers + partners. */
    ivp_ov_element_t *ov = terrain_obj->ov_element;
    if (ov) {
        for (int i = ov->collision_fvector.n - 1; i >= 0; --i) {
            if (i >= ov->collision_fvector.n) continue;
            ivp_collision_t *coll = ov->collision_fvector.elems[i];
            if (!coll || coll->cvt != &oo_collision_vt) continue;

            ivp_oo_watcher_t *w = (ivp_oo_watcher_t *)coll;
            const ivp_synapse_oo_t *partner =
                &w->synapses[w->synapses[0].object == terrain_obj ? 1 : 0];
            ivp_object_t *other = partner->object;
            if (!other || !other->physical_core) continue;

            bool touched = false;
            if (edge_dirty_fn) {
                for (int j = w->mindists.n - 1; j >= 0; --j) {
                    if (j >= w->mindists.n) continue;
                    ivp_collision_t *mc = w->mindists.elems[j];
                    if (!mc || mc->cvt != &mindist_collision_vt) continue;
                    ivp_mindist_t *md = (ivp_mindist_t *)mc;
                    const ivp_compact_edge_t *terr_edge =
                        (md->synapse[0].l_obj == terrain_obj)
                            ? md->synapse[0].edge
                            : ((md->synapse[1].l_obj == terrain_obj) ? md->synapse[1].edge : NULL);
                    if (terr_edge && edge_dirty_fn(terr_edge, edge_dirty_ctx)) {
                        ivp_collision_delete(mc);
                        inv->invalidated_mindists++;
                        touched = true;
                    }
                }
            }

            if (touched || region_overlaps_body(inv, other, 0.0)) {
                region_record_partner(&inv->refresh, other);
                region_push_body(inv, other);
            } else if (region_overlaps_body(inv, other, region_watcher_slack(partner))) {
                /* On its way: it needs the new ledges, not a wake-up. */
                region_record_partner(&inv->refresh, other);
            }
        }
    }

    /* 3. The OV tree also finds sleepers whose watchers were culled on freeze. */
    if (env->pl && env->pl->ov_tree.root) {
        region_ov_ctx_t rctx = { &env->pl->ov_tree, inv, false };
        ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                   IVP_OV_QUERY_FORWARD,
                                   region_ov_node_overlap, region_ov_obj_filter,
                                   region_ov_visit_obj, &rctx);
    }
}

void ivp_mindist_region_end_invalidation(ivp_region_invalidation_t *inv)
{
    if (!inv) return;
    ivp_object_t *tobj = inv->terrain_obj;

    /* If a sculpted tile expanded terrain bounds beyond upper_limit_radius,
     * expand the static object's broadphase sphere and recheck OV tree once. */
    if (tobj && tobj->surman && tobj->physical_core && tobj->owner && tobj->owner->pl) {
        float center_os[3] = { 0.0f, 0.0f, 0.0f };
        float new_rad = 0.0f, new_dev = 0.0f;
        ivp_surman_get_mass_center(tobj->surman, center_os);
        ivp_surman_get_radius_and_deviation(tobj->surman, center_os, &new_rad, &new_dev);
        if (new_rad > (float)tobj->physical_core->upper_limit_radius + 1.0e-4f) {
            tobj->physical_core->upper_limit_radius = (ivp_real_t)new_rad;
            tobj->physical_core->max_surface_deviation = (ivp_real_t)new_dev;
            if (tobj->ov_element) {
                ivp_mindist_mgr_recheck_ov_element(&tobj->owner->pl->mindist_mgr, tobj);
            }
        }
    }

    if (inv->refresh.oom && tobj && tobj->ov_element) {
        /* OOM fallback: safely refresh every active OO watcher on terrain_obj */
        ivp_ov_element_t *ov = tobj->ov_element;
        for (int i = ov->collision_fvector.n - 1; i >= 0; --i) {
            if (i >= ov->collision_fvector.n) continue;
            ivp_collision_t *coll = ov->collision_fvector.elems[i];
            if (coll && coll->cvt == &oo_collision_vt) {
                oo_hull_limit_exceeded((ivp_oo_watcher_t *)coll);
            }
        }
    } else {
        for (uint32_t i = 0u; i < inv->refresh.count; ++i)
            region_refresh_watcher(tobj, inv->refresh.items[i].handle);
    }

    /* Every body near the new tiles is known to a watcher by now. */
    if (tobj && tobj->ov_element) {
        const ivp_ov_element_t *ov = tobj->ov_element;
        for (int i = ov->collision_fvector.n - 1; i >= 0; --i) {
            ivp_collision_t *coll = ov->collision_fvector.elems[i];
            if (!coll || coll->cvt != &oo_collision_vt) continue;
            const ivp_oo_watcher_t *w = (const ivp_oo_watcher_t *)coll;
            ivp_object_t *other = w->synapses[w->synapses[0].object == tobj ? 1 : 0].object;
            if (region_overlaps_body(inv, other, region_step_travel(other)))
                region_take_back_step(inv, other);
        }
    }

    for (uint32_t i = 0u; i < inv->wake.count; ++i) {
        ivp_object_t *other = ivp_environment_get_object_by_handle(tobj->owner, inv->wake.items[i].handle);
        region_wake_body_now(other, &inv->woken_bodies);
    }
    if (inv->wake.oom && tobj && tobj->owner && tobj->owner->pl && tobj->owner->pl->ov_tree.root) {
        /* OOM fallback: wake every movable body overlapping dirty region directly */
        region_ov_ctx_t wctx = { &tobj->owner->pl->ov_tree, inv, true };
        ivp_ov_query_visit_objects(wctx.tree, wctx.tree->root, IVP_OV_QUERY_FORWARD,
                                   region_ov_node_overlap, region_ov_obj_filter,
                                   region_ov_visit_obj, &wctx);
    }

    region_clear_partners(&inv->refresh);
    region_clear_partners(&inv->wake);
    if (inv->defers_deletion) ivp_env_end_deferred_deletion(tobj->owner);
}
#endif /* IVP_ENABLE_TERRAIN */

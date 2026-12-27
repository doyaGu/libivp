/* test_internal_state_stability.c -- internal-layout perturbation regressions. */
#include "ivp_test.h"
#include "ivp_test_fault_allocator.h"

#include "collision/ivp_ov_query.h"
#include "dynamics/ivp_env_pipeline.h"
#include "dynamics/ivp_sim_internal.h"
#include "solver/ivp_friction_internal.h"

#include <ivp/builder/ivp_build_surface.h>
#include <ivp/collision/ivp_collision_core.h>
#include <ivp/collision/ivp_ray_solver.h>
#include <ivp/collision/ivp_sphere_solver.h>
#include <ivp/controllers/ivp_attacher_to_cores.h>
#include <ivp/controllers/ivp_forcefield.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_merge_core.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/dynamics/ivp_phantom.h>
#include <ivp/dynamics/ivp_universe_manager.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/geometry/ivp_surman.h>
#if IVP_ENABLE_TERRAIN
#include <ivp/events/ivp_listener_collision.h>
#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#endif

#include <stdint.h>
#include <string.h>

#define STRONG_ISLAND_COUNT 6
#define STRONG_OBJECTS_PER_ISLAND 4
#define STRONG_OBJECT_COUNT \
    (STRONG_ISLAND_COUNT * STRONG_OBJECTS_PER_ISLAND)
#define STRONG_POOL_WARMUP_COUNT STRONG_OBJECT_COUNT
#define STRONG_PARALLEL_OBJECT_COUNT 256
#define STRONG_PARALLEL_WORKERS 4
#define STRONG_REVIVE_OBJECT_COUNT 8
#define STRONG_CLUSTER_OBJECT_COUNT 6
#define STRONG_CLUSTER_VISIT_CAPACITY 128
#define STRONG_PHANTOM_CORE_COUNT 8
#define STRONG_ATTACHER_CORE_COUNT 8
#define STRONG_FORCEFIELD_CORE_COUNT 8
#define STRONG_EVENT_LISTENER_COUNT 3

enum strong_perturbation {
    STRONG_PERTURB_CLIENT_POINTERS = 1u << 0,
    STRONG_PERTURB_OV_TREE = 1u << 1,
    STRONG_PERTURB_SIM_UNITS = 1u << 2,
    STRONG_PERTURB_ARENAS = 1u << 3,
    STRONG_PERTURB_CONTACT_LISTS = 1u << 4,
    STRONG_PERTURB_MINDIST_MANAGER = 1u << 5,
    STRONG_PERTURB_OBJECT_MINDISTS = 1u << 6,
    STRONG_PERTURB_ALL = (1u << 7) - 1u
};

typedef struct strong_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_OBJECT_COUNT];
    uintptr_t client_tokens[STRONG_OBJECT_COUNT];
    int controller_operations[2];
    ivp_controller_handle_t controller_handles[2];
} strong_scene_t;

#define STRONG_CUBE_COUNT 16
#define STRONG_CUBE_OBJECT_COUNT (STRONG_CUBE_COUNT + 1)

typedef struct strong_cube_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_CUBE_OBJECT_COUNT];
    ivp_compact_surface_t *ground_surface;
    ivp_surman_polygon_t ground_surman;
    ivp_compact_surface_t *cube_surfaces[STRONG_CUBE_COUNT];
    ivp_surman_polygon_t cube_surmans[STRONG_CUBE_COUNT];
    bool shared_surface;
} strong_cube_scene_t;

#define STRONG_COMPOUND_PART_COUNT 3

typedef struct strong_compound_scene {
    ivp_environment_t *environment;
    ivp_object_t *ground;
    ivp_object_t *parts[STRONG_COMPOUND_PART_COUNT];
} strong_compound_scene_t;

static ivp_environment_t *strong_environment_create(int worker_count)
{
    ivp_environment_config_t config;
    ivp_environment_config_init(&config);
    config.parallel_worker_count = worker_count;
    config.disable_performance_counter = true;
    ivp_vec3r_set_zero(&config.gravity);
    return ivp_environment_create(&config);
}

static ivp_environment_t *strong_gravity_environment_create(void)
{
    ivp_environment_config_t config;
    ivp_environment_config_init(&config);
    config.disable_performance_counter = true;
    return ivp_environment_create(&config);
}

static void reverse_pvec(ivp_pvec_t *vector)
{
    int first = 0;
    int last = ivp_pvec_len(vector) - 1;
    while (first < last) {
        ivp_pvec_swap(vector, first, last);
        first++;
        last--;
    }
}

static void scramble_ov_node(ivp_ov_node_t *node)
{
    if (!node) return;
    reverse_pvec(&node->elements);
    reverse_pvec(&node->children);
    for (int i = 0; i < ivp_pvec_len(&node->children); i++) {
        scramble_ov_node((ivp_ov_node_t *)ivp_pvec_at(&node->children, i));
    }
}

static void reverse_sim_unit_slot(ivp_sim_unit_t **head)
{
    ivp_sim_unit_t *node = *head;
    ivp_sim_unit_t *new_head = NULL;
    while (node) {
        ivp_sim_unit_t *next = node->next_sim_unit;
        node->next_sim_unit = node->prev_sim_unit;
        node->prev_sim_unit = next;
        new_head = node;
        node = next;
    }
    *head = new_head;
}

static void reverse_cluster_tree(ivp_cluster_t *cluster)
{
    for (ivp_object_t *child = cluster->first_child; child;) {
        ivp_object_t *next = child->next_in_cluster;
        if (child->type == IVP_OBJECT_CLUSTER) {
            reverse_cluster_tree((ivp_cluster_t *)child);
        }
        child = next;
    }

    ivp_object_t *child = cluster->first_child;
    ivp_object_t *new_head = NULL;
    while (child) {
        ivp_object_t *next = child->next_in_cluster;
        child->next_in_cluster = child->prev_in_cluster;
        child->prev_in_cluster = next;
        new_head = child;
        child = next;
    }
    cluster->first_child = new_head;
}

static void set_core_set_iteration_order(
    ivp_set_t *set,
    ivp_object_t *const *objects,
    int object_count,
    bool reverse)
{
    ivp_vhash_t *hash = &set->hash;
    int capacity = ivp_vhash_capacity(hash);
    memset(hash->elems, 0,
           (size_t)capacity * sizeof(hash->elems[0]));
    for (int i = 0; i < object_count; i++) {
        int object_index = reverse
                               ? object_count - 1 - i
                               : i;
        hash->elems[i].elem = objects[object_index]->physical_core;
    }
    hash->nelems = object_count;
}

static void scramble_sim_unit_contents(ivp_sim_unit_t *unit)
{
    reverse_pvec(&unit->sim_unit_cores);
    reverse_pvec(&unit->controller_cores);
    for (int i = 0; i < ivp_pvec_len(&unit->controller_cores); i++) {
        ivp_su_ctrl_list_t *controller =
            (ivp_su_ctrl_list_t *)ivp_pvec_at(&unit->controller_cores, i);
        reverse_pvec(&controller->cores_controlled_by);
    }
    for (int i = 0; i < ivp_pvec_len(&unit->sim_unit_cores); i++) {
        ivp_core_t *core =
            (ivp_core_t *)ivp_pvec_at(&unit->sim_unit_cores, i);
        reverse_pvec(&core->controllers_of_core);
    }
}

static void scramble_sim_unit_slot_contents(ivp_sim_unit_t *head)
{
    for (ivp_sim_unit_t *unit = head; unit;
         unit = unit->next_sim_unit) {
        scramble_sim_unit_contents(unit);
    }
}

static void scramble_sim_unit_lists(ivp_environment_t *environment)
{
    ivp_sim_units_manager_t *manager =
        &environment->pl->sim_units_manager;
    reverse_sim_unit_slot(&manager->sim_units_slot0);
    reverse_sim_unit_slot(&manager->still_slot);
    scramble_sim_unit_slot_contents(manager->sim_units_slot0);
    scramble_sim_unit_slot_contents(manager->still_slot);
}

static void reverse_contact_list(ivp_fr_system_t *system)
{
    ivp_contact_pt_t *contact = system->first_friction_dist;
    ivp_contact_pt_t *new_head = NULL;
    while (contact) {
        ivp_contact_pt_t *next = contact->next_dist_in_friction;
        contact->next_dist_in_friction = contact->prev_dist_in_friction;
        contact->prev_dist_in_friction = next;
        new_head = contact;
        contact = next;
    }
    system->first_friction_dist = new_head;
}

static void reverse_mindist_list(ivp_mindist_t **head)
{
    ivp_mindist_t *mindist = *head;
    ivp_mindist_t *new_head = NULL;
    while (mindist) {
        ivp_mindist_t *next = mindist->next;
        mindist->next = mindist->prev;
        mindist->prev = next;
        new_head = mindist;
        mindist = next;
    }
    *head = new_head;
}

static void reverse_object_mindist_list(ivp_md_synapse_t **head)
{
    ivp_md_synapse_t *synapse = *head;
    ivp_md_synapse_t *new_head = NULL;
    while (synapse) {
        ivp_md_synapse_t *next = synapse->next;
        synapse->next = synapse->prev;
        synapse->prev = next;
        new_head = synapse;
        synapse = next;
    }
    *head = new_head;
}

static void scramble_mindist_manager(ivp_environment_t *environment)
{
    ivp_mindist_mgr_t *manager = &environment->pl->mindist_mgr;
    reverse_mindist_list(&manager->exact_mindists);
    reverse_mindist_list(&manager->invalid_mindists);
    reverse_pvec(&manager->wheel_look_ahead_mindists);
}

static void scramble_object_mindists(ivp_object_t *const *objects,
                                     int object_count)
{
    for (int i = 0; i < object_count; i++) {
        reverse_object_mindist_list(&objects[i]->exact_synapses);
        reverse_object_mindist_list(&objects[i]->invalid_synapses);
    }
}

static void scramble_contact_lists(ivp_object_t *const *objects,
                                   int object_count)
{
    ivp_fr_system_t *seen[128];
    int seen_count = 0;
    for (int i = 0; i < object_count; i++) {
        for (ivp_fr_synapse_t *synapse = objects[i]->fr_synapses;
             synapse; synapse = synapse->next) {
            ivp_fr_system_t *system =
                synapse->contact_point->l_friction_system;
            bool already_seen = false;
            for (int j = 0; j < seen_count; j++) {
                if (seen[j] == system) {
                    already_seen = true;
                    break;
                }
            }
            if (already_seen) continue;
            IVP_ASSERT(seen_count <
                       (int)(sizeof(seen) / sizeof(seen[0])));
            if (seen_count >=
                (int)(sizeof(seen) / sizeof(seen[0]))) {
                return;
            }
            seen[seen_count++] = system;
            reverse_contact_list(system);
            for (int j = 0;
                 j < ivp_pvec_len(&system->fr_pairs_of_objs);
                 j++) {
                ivp_fr_core_pair_t *pair =
                    (ivp_fr_core_pair_t *)ivp_pvec_at(
                        &system->fr_pairs_of_objs, j);
                reverse_pvec(&pair->fr_dists);
            }
            for (int j = 0;
                 j < ivp_pvec_len(&system->cores_of_friction_system);
                 j++) {
                ivp_core_t *core =
                    (ivp_core_t *)ivp_pvec_at(
                        &system->cores_of_friction_system, j);
                ivp_fr_info_for_core_t *info =
                    ivp_core_get_friction_info(core, system);
                if (info) reverse_pvec(&info->friction_springs);
            }
            reverse_pvec(&system->cores_of_friction_system);
            reverse_pvec(&system->moveable_cores_of_friction_system);
            reverse_pvec(&system->fr_pairs_of_objs);
        }
    }
    for (int i = 0; i < object_count; i++) {
        ivp_fr_synapse_t *synapse = objects[i]->fr_synapses;
        ivp_fr_synapse_t *new_head = NULL;
        while (synapse) {
            ivp_fr_synapse_t *next = synapse->next;
            synapse->next = synapse->prev;
            synapse->prev = next;
            new_head = synapse;
            synapse = next;
        }
        objects[i]->fr_synapses = new_head;
    }
}

static bool contact_lists_follow_creation_order(
    ivp_object_t *const *objects, int object_count)
{
    for (int i = 0; i < object_count; i++) {
        ivp_fr_synapse_t *previous = NULL;
        uint64_t previous_key = 0u;
        for (ivp_fr_synapse_t *synapse = objects[i]->fr_synapses;
             synapse; synapse = synapse->next) {
            uint64_t key = synapse->contact_point->creation_sequence;
            if (synapse->prev != previous || key == 0u ||
                (previous && previous_key >= key)) {
                return false;
            }
            previous = synapse;
            previous_key = key;
        }
    }
    return true;
}

static void reset_arena_without_writing(ivp_arena_t *arena)
{
    ivp_arena_begin_transaction(arena);
    ivp_arena_end_transaction(arena);
}

static bool poison_arena(ivp_arena_t *arena, size_t bytes,
                         unsigned char value)
{
    ivp_arena_begin_transaction(arena);
    void *storage = ivp_arena_alloc(arena, bytes);
    if (storage) memset(storage, value, bytes);
    ivp_arena_end_transaction(arena);
    return storage != NULL;
}

static void strong_ordered_controller(
    const ivp_event_sim_t *event_sim, ivp_object_t *object, void *ctx)
{
    (void)event_sim;
    int operation = *(const int *)ctx;
    if (operation == 0) {
        object->physical_core->speed.k[0] += IVP_REAL(0.125);
    } else {
        object->physical_core->speed.k[0] *= IVP_REAL(1.0009765625);
    }
}

static void strong_noop_controller(
    const ivp_event_sim_t *event_sim, ivp_object_t *object, void *ctx)
{
    (void)event_sim;
    (void)object;
    (void)ctx;
}

static bool strong_scene_init(strong_scene_t *scene, unsigned perturbations,
                              int pool_warmup_count)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_environment_create(1);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.65);
    object_template.mass = IVP_REAL(1.0);
    object_template.material.friction = IVP_REAL(0.8);
    object_template.material.elasticity = IVP_REAL(0.0);
    object_template.speed_damp_factor = IVP_REAL(0.0);
    object_template.enable_collision_detection = false;
    ivp_vec3r_set_zero(&object_template.rot_speed_damp_factor);

    ivp_object_t *warmup_objects[STRONG_POOL_WARMUP_COUNT] = {0};
    if (pool_warmup_count < 0 ||
        pool_warmup_count > STRONG_POOL_WARMUP_COUNT) {
        return false;
    }
    object_template.start_in_simulation = false;
    for (int i = 0; i < pool_warmup_count; i++) {
        warmup_objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!warmup_objects[i]) return false;
    }
    for (int i = 0; i < pool_warmup_count; i++) {
        ivp_environment_destroy_object(scene->environment,
                                       warmup_objects[i]);
    }
    if (pool_warmup_count > 0) {
        ivp_controller_handle_t warmup_controllers[2];
        for (int i = 0; i < 2; i++) {
            warmup_controllers[i] = ivp_environment_add_controller(
                scene->environment, 1300, strong_noop_controller, NULL);
            if (!ivp_controller_handle_is_valid(warmup_controllers[i])) {
                return false;
            }
        }
        for (int i = 0; i < 2; i++) {
            if (!ivp_environment_remove_controller(
                    scene->environment, warmup_controllers[i])) {
                return false;
            }
        }
    }
    object_template.start_in_simulation = true;

    static const double offsets[STRONG_OBJECTS_PER_ISLAND][2] = {
        { -0.5, -0.5 }, { 0.5, -0.5 },
        { 0.5, 0.5 }, { -0.5, 0.5 }
    };
    for (int island = 0; island < STRONG_ISLAND_COUNT; island++) {
        for (int local = 0; local < STRONG_OBJECTS_PER_ISLAND; local++) {
            int index = island * STRONG_OBJECTS_PER_ISLAND + local;
            ivp_vec3r_set(&object_template.position,
                          (ivp_real_t)((double)island * 8.0 +
                                       offsets[local][0]),
                          (ivp_real_t)(0.125 * (double)(local & 1)),
                          (ivp_real_t)offsets[local][1]);
            int token_index =
                (perturbations & STRONG_PERTURB_CLIENT_POINTERS)
                    ? STRONG_OBJECT_COUNT - 1 - index
                    : index;
            object_template.client_data = &scene->client_tokens[token_index];
            scene->objects[index] = ivp_environment_create_object(
                scene->environment, &object_template, NULL);
            if (!scene->objects[index]) return false;
            ivp_vec3r_set(&scene->objects[index]->physical_core->speed,
                          (ivp_real_t)(-0.15 * offsets[local][0]),
                          (ivp_real_t)(0.01 * (double)(local - 1)),
                          (ivp_real_t)(-0.15 * offsets[local][1]));
        }
    }

    for (int i = 0; i < STRONG_OBJECT_COUNT; i++) {
        if (perturbations & STRONG_PERTURB_OV_TREE) {
            scramble_ov_node(scene->environment->pl->ov_tree.root);
        }
        ivp_object_enable_collision_detection(scene->objects[i], true);
    }
    for (int i = 0; i < 2; i++) {
        scene->controller_operations[i] = i;
        scene->controller_handles[i] = ivp_environment_add_controller(
            scene->environment, 1300, strong_ordered_controller,
            &scene->controller_operations[i]);
        if (!ivp_controller_handle_is_valid(
                scene->controller_handles[i])) {
            return false;
        }
    }
    return true;
}

static bool real_bits_equal(ivp_real_t a, ivp_real_t b)
{
    return memcmp(&a, &b, sizeof(a)) == 0;
}

static bool float_bits_equal(float a, float b)
{
    return memcmp(&a, &b, sizeof(a)) == 0;
}

static bool vec3r_bits_equal(const ivp_vec3r_t *a,
                             const ivp_vec3r_t *b)
{
    return real_bits_equal(a->k[0], b->k[0]) &&
           real_bits_equal(a->k[1], b->k[1]) &&
           real_bits_equal(a->k[2], b->k[2]);
}

static bool vec3f_bits_equal(const ivp_vec3f_t *a,
                             const ivp_vec3f_t *b)
{
    return float_bits_equal(a->k[0], b->k[0]) &&
           float_bits_equal(a->k[1], b->k[1]) &&
           float_bits_equal(a->k[2], b->k[2]);
}

static bool quatr_bits_equal(const ivp_quatr_t *a,
                             const ivp_quatr_t *b)
{
    return real_bits_equal(a->x, b->x) &&
           real_bits_equal(a->y, b->y) &&
           real_bits_equal(a->z, b->z) &&
           real_bits_equal(a->w, b->w);
}

static bool visible_core_state_equal(const ivp_core_t *a,
                                     const ivp_core_t *b)
{
    return vec3r_bits_equal(&a->pos_world_f_core_last_psi,
                            &b->pos_world_f_core_last_psi) &&
           quatr_bits_equal(&a->q_world_f_core_last_psi,
                            &b->q_world_f_core_last_psi) &&
           quatr_bits_equal(&a->q_world_f_core_next_psi,
                            &b->q_world_f_core_next_psi) &&
           vec3r_bits_equal(&a->speed, &b->speed) &&
           vec3f_bits_equal(&a->rot_speed, &b->rot_speed) &&
           a->movement_state == b->movement_state;
}

static bool strong_scenes_equal(const strong_scene_t *a,
                                const strong_scene_t *b)
{
    if (ivp_environment_get_time(a->environment) !=
        ivp_environment_get_time(b->environment)) {
        return false;
    }
    for (int i = 0; i < STRONG_OBJECT_COUNT; i++) {
        if (!visible_core_state_equal(a->objects[i]->physical_core,
                                      b->objects[i]->physical_core) ||
            a->objects[i]->object_movement_state !=
                b->objects[i]->object_movement_state) {
            return false;
        }
    }
    return true;
}

static void report_strong_scene_difference(const strong_scene_t *a,
                                           const strong_scene_t *b)
{
    for (int i = 0; i < STRONG_OBJECT_COUNT; i++) {
        const ivp_core_t *ca = a->objects[i]->physical_core;
        const ivp_core_t *cb = b->objects[i]->physical_core;
        if (visible_core_state_equal(ca, cb) &&
            a->objects[i]->object_movement_state ==
                b->objects[i]->object_movement_state) {
            continue;
        }
        fprintf(stderr,
                "object %d pos=(%a,%a,%a)/(%a,%a,%a) "
                "speed=(%a,%a,%a)/(%a,%a,%a) movement=%u/%u\n",
                i,
                (double)ca->pos_world_f_core_last_psi.k[0],
                (double)ca->pos_world_f_core_last_psi.k[1],
                (double)ca->pos_world_f_core_last_psi.k[2],
                (double)cb->pos_world_f_core_last_psi.k[0],
                (double)cb->pos_world_f_core_last_psi.k[1],
                (double)cb->pos_world_f_core_last_psi.k[2],
                (double)ca->speed.k[0], (double)ca->speed.k[1],
                (double)ca->speed.k[2], (double)cb->speed.k[0],
                (double)cb->speed.k[1], (double)cb->speed.k[2],
                (unsigned)ca->movement_state,
                (unsigned)cb->movement_state);
        return;
    }
}

static bool strong_cube_scene_init(strong_cube_scene_t *scene,
                                   bool shared_surface)
{
    memset(scene, 0, sizeof(*scene));
    scene->shared_surface = shared_surface;
    scene->environment = strong_gravity_environment_create();
    if (!scene->environment) return false;

    scene->ground_surface =
        ivp_build_box_surface(NULL, 20.0f, 0.5f, 20.0f);
    if (!scene->ground_surface) return false;
    ivp_surman_polygon_init(&scene->ground_surman,
                            scene->ground_surface);

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_POLYGON;
    object_template.mass = IVP_REAL(1.0e6);
    ivp_vec3r_set(&object_template.rot_inertia,
                  IVP_REAL(1.0e6), IVP_REAL(1.0e6), IVP_REAL(1.0e6));
    object_template.rot_inertia_is_factor = false;
    object_template.material.friction = IVP_REAL(0.8);
    object_template.material.elasticity = IVP_REAL(0.0);
    object_template.physical_unmoveable = true;
    ivp_vec3r_set(&object_template.position,
                  IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    scene->objects[0] = ivp_environment_create_object(
        scene->environment, &object_template,
        &scene->ground_surman.base);
    if (!scene->objects[0]) return false;

    if (shared_surface) {
        scene->cube_surfaces[0] =
            ivp_build_box_surface(NULL, 0.5f, 0.5f, 0.5f);
        if (!scene->cube_surfaces[0]) return false;
        ivp_surman_polygon_init(&scene->cube_surmans[0],
                                scene->cube_surfaces[0]);
    }

    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_POLYGON;
    object_template.mass = IVP_REAL(0.6);
    ivp_vec3r_set(&object_template.rot_inertia,
                  IVP_REAL(0.1), IVP_REAL(0.1), IVP_REAL(0.1));
    object_template.rot_inertia_is_factor = false;
    object_template.material.friction = IVP_REAL(0.6);
    object_template.material.elasticity = IVP_REAL(0.05);
    object_template.speed_damp_factor = IVP_REAL(0.02);
    ivp_vec3r_set_zero(&object_template.rot_speed_damp_factor);

    int object_index = 1;
    for (int y = 0; y < 4; y++) {
        for (int x = 0; x < 4; x++) {
            int cube_index = object_index - 1;
            if (!shared_surface) {
                scene->cube_surfaces[cube_index] =
                    ivp_build_box_surface(NULL, 0.5f, 0.5f, 0.5f);
                if (!scene->cube_surfaces[cube_index]) return false;
                ivp_surman_polygon_init(
                    &scene->cube_surmans[cube_index],
                    scene->cube_surfaces[cube_index]);
            }
            ivp_vec3r_set(&object_template.position,
                          (ivp_real_t)(-2.25 + (double)x * 1.5),
                          (ivp_real_t)(-2.0 - (double)y * 1.1),
                          IVP_REAL(0.0));
            int surman_index = shared_surface ? 0 : cube_index;
            scene->objects[object_index] =
                ivp_environment_create_object(
                    scene->environment, &object_template,
                    &scene->cube_surmans[surman_index].base);
            if (!scene->objects[object_index]) return false;
            object_index++;
        }
    }
    return true;
}

static void strong_cube_scene_destroy(strong_cube_scene_t *scene)
{
    if (!scene) return;
    ivp_environment_destroy(scene->environment);
    if (scene->shared_surface) {
        if (scene->cube_surfaces[0]) {
            ivp_compact_surface_free(NULL, scene->cube_surfaces[0]);
        }
    } else {
        for (int i = 0; i < STRONG_CUBE_COUNT; i++) {
            if (scene->cube_surfaces[i]) {
                ivp_compact_surface_free(NULL, scene->cube_surfaces[i]);
            }
        }
    }
    if (scene->ground_surface) {
        ivp_compact_surface_free(NULL, scene->ground_surface);
    }
}

static bool strong_cube_scenes_equal(const strong_cube_scene_t *a,
                                     const strong_cube_scene_t *b)
{
    if (ivp_environment_get_time(a->environment) !=
        ivp_environment_get_time(b->environment)) {
        return false;
    }
    for (int i = 0; i < STRONG_CUBE_OBJECT_COUNT; i++) {
        if (!visible_core_state_equal(a->objects[i]->physical_core,
                                      b->objects[i]->physical_core) ||
            a->objects[i]->object_movement_state !=
                b->objects[i]->object_movement_state) {
            return false;
        }
    }
    return true;
}

static bool strong_compound_scene_init(strong_compound_scene_t *scene)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_gravity_environment_create();
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(2.0);
    object_template.physical_unmoveable = true;
    object_template.mass = IVP_REAL(1000000.0);
    ivp_vec3r_set(&object_template.position,
                  IVP_REAL(0.0), IVP_REAL(3.0), IVP_REAL(0.0));
    scene->ground = ivp_environment_create_object(
        scene->environment, &object_template, NULL);
    if (!scene->ground) return false;

    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.55);
    object_template.mass = IVP_REAL(1.0);
    object_template.material.friction = IVP_REAL(0.8);
    object_template.material.elasticity = IVP_REAL(0.0);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;
    for (int i = 0; i < STRONG_COMPOUND_PART_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(-0.9 + 0.9 * (double)i),
                      IVP_REAL(-3.0), IVP_REAL(0.0));
        scene->parts[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->parts[i]) return false;
    }
    if (!ivp_environment_merge_objects(
            scene->environment, scene->parts,
            STRONG_COMPOUND_PART_COUNT)) {
        return false;
    }
    for (int i = 0; i < STRONG_COMPOUND_PART_COUNT; i++) {
        ivp_object_enable_collision_detection(scene->parts[i], true);
    }
    ivp_object_ensure_in_simulation_now(scene->parts[0]);
    scene->parts[0]->physical_core->speed.k[0] = IVP_REAL(0.05);
    return true;
}

static bool strong_compound_scenes_equal(
    const strong_compound_scene_t *a,
    const strong_compound_scene_t *b)
{
    if (ivp_environment_get_time(a->environment) !=
        ivp_environment_get_time(b->environment)) {
        return false;
    }
    if (!visible_core_state_equal(a->ground->physical_core,
                                  b->ground->physical_core)) {
        return false;
    }
    for (int i = 0; i < STRONG_COMPOUND_PART_COUNT; i++) {
        if (!visible_core_state_equal(a->parts[i]->physical_core,
                                      b->parts[i]->physical_core) ||
            a->parts[i]->object_movement_state !=
                b->parts[i]->object_movement_state) {
            return false;
        }
    }
    return true;
}

static bool run_perturbation(unsigned perturbations)
{
    strong_scene_t baseline = {0};
    strong_scene_t perturbed = {0};
    bool ok = strong_scene_init(&baseline, 0u, 0) &&
              strong_scene_init(&perturbed, perturbations, 0);

    for (int step = 0; ok && step < 32; step++) {
        if (perturbations & STRONG_PERTURB_ARENAS) {
            reset_arena_without_writing(
                &baseline.environment->pl->short_term_mem);
            reset_arena_without_writing(
                &baseline.environment->pl->sim_unit_mem);
            ok = poison_arena(&perturbed.environment->pl->short_term_mem,
                              0x6000u,
                              (unsigned char)(0x5au ^ (unsigned char)step)) &&
                 poison_arena(
                     &perturbed.environment->pl->sim_unit_mem,
                     0x1000u,
                     (unsigned char)(0xa5u ^ (unsigned char)step));
        }
        if (perturbations & STRONG_PERTURB_SIM_UNITS) {
            scramble_sim_unit_lists(perturbed.environment);
        }
        if (perturbations & STRONG_PERTURB_OV_TREE) {
            scramble_ov_node(perturbed.environment->pl->ov_tree.root);
        }
        if (perturbations & STRONG_PERTURB_CONTACT_LISTS) {
            scramble_contact_lists(perturbed.objects,
                                   STRONG_OBJECT_COUNT);
        }
        if (perturbations & STRONG_PERTURB_MINDIST_MANAGER) {
            scramble_mindist_manager(perturbed.environment);
        }
        if (perturbations & STRONG_PERTURB_OBJECT_MINDISTS) {
            scramble_object_mindists(perturbed.objects,
                                     STRONG_OBJECT_COUNT);
        }

        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(perturbed.environment);
        if (!strong_scenes_equal(&baseline, &perturbed)) {
            fprintf(stderr,
                    "visible state diverged at step %d (perturbations=%u)\n",
                    step, perturbations);
            report_strong_scene_difference(&baseline, &perturbed);
            ok = false;
        }
    }

    ivp_environment_destroy(perturbed.environment);
    ivp_environment_destroy(baseline.environment);
    return ok;
}

IVP_TEST(pool_history_does_not_change_visible_state)
{
    strong_scene_t baseline = {0};
    strong_scene_t warmed = {0};
    bool ok = strong_scene_init(&baseline, 0u, 0) &&
              strong_scene_init(&warmed, 0u,
                                STRONG_POOL_WARMUP_COUNT);
    bool object_slots_changed = false;
    bool controller_slots_changed = false;
    for (int i = 0; ok && i < STRONG_OBJECT_COUNT; i++) {
        object_slots_changed = object_slots_changed ||
            baseline.objects[i]->handle.slot !=
                warmed.objects[i]->handle.slot;
        if (baseline.objects[i]->creation_sequence !=
            warmed.objects[i]->creation_sequence) {
            ok = false;
        }
    }
    for (int i = 0; ok && i < 2; i++) {
        controller_slots_changed = controller_slots_changed ||
            baseline.controller_handles[i].slot !=
                warmed.controller_handles[i].slot;
    }
    ok = ok && object_slots_changed && controller_slots_changed;
    for (int step = 0; ok && step < 32; step++) {
        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(warmed.environment);
        if (!strong_scenes_equal(&baseline, &warmed)) {
            fprintf(stderr,
                    "pool history changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    ivp_environment_destroy(warmed.environment);
    ivp_environment_destroy(baseline.environment);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_parallel_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_PARALLEL_OBJECT_COUNT];
} strong_parallel_scene_t;

static bool strong_parallel_scene_init(strong_parallel_scene_t *scene,
                                       int worker_count)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_environment_create(worker_count);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.mass = IVP_REAL(1.0);
    object_template.speed_damp_factor = IVP_REAL(0.0);
    object_template.enable_collision_detection = false;
    ivp_vec3r_set_zero(&object_template.rot_speed_damp_factor);
    for (int i = 0; i < STRONG_PARALLEL_OBJECT_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)((i % 16) * 4),
                      (ivp_real_t)(-(i / 16) * 4),
                      (ivp_real_t)((i % 7) * 3));
        scene->objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->objects[i]) return false;
        ivp_vec3r_set(&scene->objects[i]->physical_core->speed,
                      (ivp_real_t)(0.1 + (double)(i % 5) * 0.01),
                      (ivp_real_t)(-0.03 - (double)(i % 3) * 0.01),
                      (ivp_real_t)(0.02 + (double)(i % 11) * 0.002));
    }
    return true;
}

static bool strong_parallel_scenes_equal(
    const strong_parallel_scene_t *a,
    const strong_parallel_scene_t *b)
{
    if (ivp_environment_get_time(a->environment) !=
        ivp_environment_get_time(b->environment)) {
        return false;
    }
    for (int i = 0; i < STRONG_PARALLEL_OBJECT_COUNT; i++) {
        if (!visible_core_state_equal(a->objects[i]->physical_core,
                                      b->objects[i]->physical_core) ||
            a->objects[i]->object_movement_state !=
                b->objects[i]->object_movement_state) {
            return false;
        }
    }
    return true;
}

IVP_TEST(worker_count_does_not_change_visible_state)
{
    strong_parallel_scene_t serial = {0};
    strong_parallel_scene_t parallel = {0};
    bool ok = strong_parallel_scene_init(&serial, 1) &&
              strong_parallel_scene_init(&parallel,
                                         STRONG_PARALLEL_WORKERS);
    for (int step = 0; ok && step < 8; step++) {
        ivp_environment_simulate_one_psi(serial.environment);
        ivp_environment_simulate_one_psi(parallel.environment);
        if (!strong_parallel_scenes_equal(&serial, &parallel)) {
            fprintf(stderr,
                    "worker count changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    ivp_parallel_stats_t stats;
    ivp_environment_get_parallel_stats(parallel.environment, &stats);
#ifdef IVP_DEBUG_BUILD
    /* Debug consistency and draw hooks keep every controller on the owning
     * thread by design; the state comparison still covers 1-vs-4 config. */
    bool stats_ok = stats.island_dispatches == 0u &&
                    stats.island_tasks == 0u &&
                    stats.max_workers_used == 0;
#else
    bool stats_ok = stats.island_dispatches > 0u &&
                    stats.island_tasks >= STRONG_PARALLEL_OBJECT_COUNT &&
                    stats.max_workers_used == STRONG_PARALLEL_WORKERS;
#endif
    if (!stats_ok) {
        fprintf(stderr,
                "parallel stats: dispatches=%llu tasks=%llu max_workers=%d\n",
                (unsigned long long)stats.island_dispatches,
                (unsigned long long)stats.island_tasks,
                stats.max_workers_used);
    }
    ok = ok && stats_ok;
    ivp_environment_destroy(parallel.environment);
    ivp_environment_destroy(serial.environment);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(arena_history_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_ARENAS));
}

IVP_TEST(sim_unit_list_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_SIM_UNITS));
}

/* disable_simulation performs union-find directly, before the next PSI
 * has a chance to canonicalize the core vector. */
static bool split_freeze_frames(bool reverse, int frames[2])
{
    ivp_environment_t *env = strong_environment_create(0);
    if (!env) return false;
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5);
    t.enable_collision_detection = false;
    t.start_in_simulation = true;
    ivp_object_t *o[3];
    bool ok = false;
    for (int i = 0; i < 3; ++i) {
        t.position = ivp_vec3r((ivp_real_t)(4 * i), 0, 0);
        o[i] = ivp_environment_create_object(env, &t, NULL);
        if (!o[i]) goto done;
    }
    ivp_environment_simulate_one_psi(env);
    ivp_sim_unit_t *unit = o[0]->physical_core->sim_unit;
    ivp_sim_unit_t *absorbed = o[1]->physical_core->sim_unit;
    if (!ivp_sim_unit_fusion_simulation_unities(unit, absorbed)) goto done;
    ivp_sim_unit_delete(absorbed);
    ivp_sim_unit_request_union_find(unit);
    if (reverse) reverse_pvec(&unit->sim_unit_cores);
    (void)ivp_object_disable_simulation(o[0]);
    for (int step = 1; step <= 250; ++step) {
        ivp_environment_simulate_one_psi(env);
        for (int j = 0; j < 2; ++j) {
            if (!frames[j] && o[j + 1]->physical_core->movement_state >= IVP_MT_NOT_SIM)
                frames[j] = step;
        }
    }
    ok = frames[0] && frames[1];
done:
    ivp_environment_destroy(env);
    return ok;
}

IVP_TEST(split_before_psi_preserves_freeze_frames)
{
    int baseline[2] = {0}, reversed[2] = {0};
    IVP_ASSERT_TRUE(split_freeze_frames(false, baseline));
    IVP_ASSERT_TRUE(split_freeze_frames(true, reversed));
    IVP_ASSERT_EQ(baseline[0], reversed[0]);
    IVP_ASSERT_EQ(baseline[1], reversed[1]);
}

IVP_TEST(ov_tree_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_OV_TREE));
}

#define STRONG_OV_QUERY_OBJECT_COUNT 3
#define STRONG_OV_QUERY_FALLBACK_COUNT 70
#define STRONG_OV_QUERY_MAX_COUNT STRONG_OV_QUERY_FALLBACK_COUNT
#define STRONG_OV_QUERY_PREFIX_COUNT 2

typedef struct strong_ov_query_capture {
    uint64_t closest_object;
    uint64_t ray_objects[STRONG_OV_QUERY_MAX_COUNT];
    uint64_t group_objects[STRONG_OV_QUERY_MAX_COUNT];
    uint64_t sphere_objects[STRONG_OV_QUERY_MAX_COUNT];
    uint64_t sphere_prefix[STRONG_OV_QUERY_PREFIX_COUNT];
    int ray_count;
    int group_count;
    int sphere_count;
} strong_ov_query_capture_t;

static bool strong_capture_ov_queries(
    ivp_environment_t *environment,
    strong_ov_query_capture_t *capture,
    int expected_count,
    ivp_real_t ray_length,
    ivp_real_t sphere_radius)
{
    if (expected_count < STRONG_OV_QUERY_PREFIX_COUNT ||
        expected_count > STRONG_OV_QUERY_MAX_COUNT) {
        return false;
    }
    memset(capture, 0, sizeof(*capture));

    ivp_ray_solver_template_t ray_template;
    ray_template.ray_start_point =
        ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ray_template.ray_normized_direction =
        ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ray_template.ray_length = ray_length;
    ray_template.ray_flags = IVP_RAY_SOLVER_ALL;

    ivp_ray_solver_min_t closest;
    ivp_ray_solver_min_init(&closest, &ray_template);
    ivp_ray_solver_check_all_objects(&closest.base, environment);
    const ivp_ray_hit_t *closest_hit =
        ivp_ray_solver_min_get_ray_hit(&closest);
    if (!closest_hit) return false;
    capture->closest_object =
        ivp_object_order_key(closest_hit->hit_object);

    ivp_ray_solver_min_hash_t all_hits;
    ivp_ray_solver_min_hash_init(&all_hits, &ray_template);
    ivp_ray_solver_check_all_objects(&all_hits.base, environment);
    const ivp_ray_hit_t *sorted_hits[STRONG_OV_QUERY_MAX_COUNT];
    capture->ray_count = ivp_ray_solver_min_hash_get_sorted(
        &all_hits, sorted_hits, expected_count);
    if (capture->ray_count != expected_count) return false;
    for (int i = 0; i < expected_count; i++) {
        capture->ray_objects[i] =
            ivp_object_order_key(sorted_hits[i]->hit_object);
    }

    ivp_ray_solver_min_hash_t grouped_hits;
    ivp_ray_solver_min_hash_init(&grouped_hits, &ray_template);
    ivp_ray_solver_t *group_solvers[1] = { &grouped_hits.base };
    ivp_ray_solver_group_t group;
    ivp_ray_solver_group_init(&group, 1, group_solvers);
    ivp_ray_solver_group_check_all_objects(&group, environment);
    capture->group_count = ivp_ray_solver_min_hash_get_sorted(
        &grouped_hits, sorted_hits, expected_count);
    if (capture->group_count != expected_count) return false;
    for (int i = 0; i < expected_count; i++) {
        capture->group_objects[i] =
            ivp_object_order_key(sorted_hits[i]->hit_object);
    }

    ivp_sphere_solver_template_t sphere_template;
    sphere_template.center =
        ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    sphere_template.radius = sphere_radius;
    sphere_template.max_traversal_depth = 0;
    ivp_object_t *sphere_objects[STRONG_OV_QUERY_MAX_COUNT];
    capture->sphere_count = ivp_sphere_solver_check_environment(
        &sphere_template, environment, sphere_objects,
        expected_count);
    if (capture->sphere_count != expected_count) return false;
    for (int i = 0; i < expected_count; i++) {
        capture->sphere_objects[i] =
            ivp_object_order_key(sphere_objects[i]);
    }
    ivp_object_t *sphere_prefix[STRONG_OV_QUERY_PREFIX_COUNT];
    if (ivp_sphere_solver_check_environment(
            &sphere_template, environment, sphere_prefix,
            STRONG_OV_QUERY_PREFIX_COUNT) != expected_count) {
        return false;
    }
    for (int i = 0; i < STRONG_OV_QUERY_PREFIX_COUNT; i++) {
        capture->sphere_prefix[i] =
            ivp_object_order_key(sphere_prefix[i]);
    }
    return true;
}

IVP_TEST(ov_tree_storage_order_does_not_change_query_results)
{
    ivp_environment_t *environment = strong_environment_create(0);
    bool ok = environment != NULL;
    ivp_object_t *objects[STRONG_OV_QUERY_OBJECT_COUNT] = {0};
    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.physical_unmoveable = true;
    object_template.start_in_simulation = false;
    for (int i = 0; ok && i < STRONG_OV_QUERY_OBJECT_COUNT; i++) {
        object_template.ball_radius = (ivp_real_t)(1.0 + 4.0 * i);
        object_template.position =
            ivp_vec3r((ivp_real_t)(4.0 * i), IVP_REAL(0.0),
                      IVP_REAL(0.0));
        objects[i] = ivp_environment_create_object(
            environment, &object_template, NULL);
        ok = objects[i] != NULL;
    }
    ok = ok && objects[0]->ov_element && objects[1]->ov_element &&
         objects[0]->ov_element->node != objects[1]->ov_element->node;

    strong_ov_query_capture_t before;
    strong_ov_query_capture_t after;
    ok = ok && strong_capture_ov_queries(
        environment, &before, STRONG_OV_QUERY_OBJECT_COUNT,
        IVP_REAL(20.0), IVP_REAL(30.0));
    if (ok) {
        scramble_ov_node(environment->pl->ov_tree.root);
        ok = strong_capture_ov_queries(
            environment, &after, STRONG_OV_QUERY_OBJECT_COUNT,
            IVP_REAL(20.0), IVP_REAL(30.0));
    }
    if (ok && memcmp(&before, &after, sizeof(before)) != 0) {
        fprintf(stderr,
                "OV query order changed: closest %llu/%llu, "
                "rays %llu,%llu,%llu/%llu,%llu,%llu, "
                "spheres %llu,%llu,%llu/%llu,%llu,%llu\n",
                (unsigned long long)before.closest_object,
                (unsigned long long)after.closest_object,
                (unsigned long long)before.ray_objects[0],
                (unsigned long long)before.ray_objects[1],
                (unsigned long long)before.ray_objects[2],
                (unsigned long long)after.ray_objects[0],
                (unsigned long long)after.ray_objects[1],
                (unsigned long long)after.ray_objects[2],
                (unsigned long long)before.sphere_objects[0],
                (unsigned long long)before.sphere_objects[1],
                (unsigned long long)before.sphere_objects[2],
                (unsigned long long)after.sphere_objects[0],
                (unsigned long long)after.sphere_objects[1],
                (unsigned long long)after.sphere_objects[2]);
        ok = false;
    }
    ivp_environment_destroy(environment);
    IVP_ASSERT_TRUE(ok);
}

static int strong_rejected_query_allocations;

static void *strong_reject_query_allocation(size_t size, void *context)
{
    (void)size;
    (void)context;
    strong_rejected_query_allocations++;
    return NULL;
}

typedef struct strong_ov_visit_log {
    uint64_t keys[STRONG_OV_QUERY_FALLBACK_COUNT + 1];
    int count;
} strong_ov_visit_log_t;

static bool strong_ov_any_node(void *context, const ivp_ov_node_t *node)
{
    (void)context;
    (void)node;
    return true;
}

static bool strong_ov_any_object(void *context, ivp_object_t *object)
{
    (void)context;
    (void)object;
    return true;
}

static void strong_ov_log_object(void *context, ivp_object_t *object)
{
    strong_ov_visit_log_t *log = (strong_ov_visit_log_t *)context;
    if (log->count <= STRONG_OV_QUERY_FALLBACK_COUNT) {
        log->keys[log->count++] = ivp_object_order_key(object);
    }
}

/* Large queries take nothing from the environment's allocator, and visit the
 * same objects in the same order when they get no scratch at all. */
IVP_TEST(ov_query_allocation_failure_preserves_results)
{
    ivp_environment_t *environment = strong_environment_create(0);
    bool ok = environment != NULL;
    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.5);
    object_template.physical_unmoveable = true;
    object_template.start_in_simulation = false;
    for (int i = 0; ok && i < STRONG_OV_QUERY_FALLBACK_COUNT; i++) {
        ok = ivp_environment_create_object(
                 environment, &object_template, NULL) != NULL;
    }

    strong_ov_query_capture_t baseline;
    strong_ov_query_capture_t fallback;
    ok = ok && strong_capture_ov_queries(
        environment, &baseline, STRONG_OV_QUERY_FALLBACK_COUNT,
        IVP_REAL(4.0), IVP_REAL(1.0));
    ivp_allocator_t saved_allocator = {0};
    if (ok) {
        scramble_ov_node(environment->pl->ov_tree.root);
        saved_allocator = *environment->allocator;
        strong_rejected_query_allocations = 0;
        environment->allocator->alloc = strong_reject_query_allocation;
        ok = strong_capture_ov_queries(
            environment, &fallback, STRONG_OV_QUERY_FALLBACK_COUNT,
            IVP_REAL(4.0), IVP_REAL(1.0));
        *environment->allocator = saved_allocator;
        ok = ok && strong_rejected_query_allocations == 0;
    }
    for (int order = 0; ok && order < 2; order++) {
        static strong_ov_visit_log_t stored, scanned;
        const ivp_ov_tree_t *tree = &environment->pl->ov_tree;
        ivp_allocator_t rejecting = *ivp_default_allocator();
        rejecting.alloc = strong_reject_query_allocation;
        stored.count = scanned.count = 0;
        strong_rejected_query_allocations = 0;
        ivp_ov_query_visit_objects(
            tree, tree->root, (ivp_ov_query_order_t)order, strong_ov_any_node,
            strong_ov_any_object, strong_ov_log_object, &stored);
        ivp_ov_query_visit_objects_scratch(
            &rejecting, tree->root, (ivp_ov_query_order_t)order, strong_ov_any_node,
            strong_ov_any_object, strong_ov_log_object, &scanned);
        ok = strong_rejected_query_allocations > 0 && stored.count > 64 &&
             stored.count == scanned.count &&
             memcmp(stored.keys, scanned.keys,
                    (size_t)stored.count * sizeof(stored.keys[0])) == 0;
    }
    ok = ok && memcmp(&baseline, &fallback, sizeof(baseline)) == 0;
    ivp_environment_destroy(environment);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(client_pointer_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_CLIENT_POINTERS));
}

IVP_TEST(contact_list_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_CONTACT_LISTS));
}

IVP_TEST(mindist_manager_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_MINDIST_MANAGER));
}

IVP_TEST(object_mindist_order_does_not_change_visible_state)
{
    IVP_ASSERT_TRUE(run_perturbation(STRONG_PERTURB_OBJECT_MINDISTS));
}

IVP_TEST(combined_internal_perturbations_do_not_change_visible_state)
{
    bool ok = run_perturbation(STRONG_PERTURB_ALL);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(relocated_and_shared_geometry_do_not_change_visible_state)
{
    strong_cube_scene_t relocated = {0};
    strong_cube_scene_t shared = {0};
    bool ok = strong_cube_scene_init(&relocated, false) &&
              strong_cube_scene_init(&shared, true);
    for (int step = 0; ok && step < 180; step++) {
        ivp_environment_simulate_one_psi(relocated.environment);
        ivp_environment_simulate_one_psi(shared.environment);
        if (!strong_cube_scenes_equal(&relocated, &shared)) {
            fprintf(stderr,
                    "geometry relocation changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    strong_cube_scene_destroy(&shared);
    strong_cube_scene_destroy(&relocated);
    IVP_ASSERT_TRUE(ok);
}

#if IVP_ENABLE_TERRAIN
typedef struct terrain_deletion_log {
    uint64_t last;
    int count;
    bool ordered;
} terrain_deletion_log_t;

static void record_terrain_deletion(void *ctx, const ivp_friction_event_t *event)
{
    terrain_deletion_log_t *log = ctx;
    const uint64_t seq = event->friction_handle->creation_sequence;
    if (seq <= log->last) log->ordered = false;
    log->last = seq;
    ++log->count;
}

static bool terrain_pair_enabled(const ivp_object_t *a, const ivp_object_t *b, void *ctx)
{
    (void)a;
    (void)b;
    return *(const bool *)ctx;
}

IVP_TEST(terrain_growth_rechecks_filtered_watcher)
{
    bool enabled = true;
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.collision_filter = ivp_collision_filter_callback(terrain_pair_enabled, &enabled);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    IVP_ASSERT_NOT_NULL(env);
    ivp_surman_mutable_tiles_desc_t d;
    ivp_surman_mutable_tiles_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1;
    for (int k = 0; k < 3; ++k) {
        d.tile_size[k] = 2;
        d.origin_os[k] = -1;
    }
    ivp_surman_mutable_tiles_t sm;
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_init(&sm, &d, NULL), IVP_OK);
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_POLYGON;
    t.physical_unmoveable = true;
    t.start_in_simulation = false;
    ivp_object_t *ground = ivp_environment_create_object(env, &t, &sm.base);
    IVP_ASSERT_NOT_NULL(ground);
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5);
    t.position = ivp_vec3r(0, -1, 0);
    IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &t, NULL));
    IVP_ASSERT_EQ(ground->ov_element->collision_fvector.n, 1);

    /* Expanding the OV sphere rechecks the filter during the tile edit. */
    enabled = false;
    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_create_from_surface(
        ivp_build_box_surface(NULL, 1, 5, 1), true, false, false, NULL);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_environment_mutable_terrain_set_tile(env, ground, 0, 0, 0, tile), IVP_OK);
    IVP_ASSERT_EQ(ground->ov_element->collision_fvector.n, 0);
    ivp_terrain_tile_release(tile);
    ivp_environment_destroy(env);
    ivp_surman_mutable_tiles_destroy(&sm);
}

IVP_TEST(terrain_edit_orders_friction_events_before_next_psi)
{
    ivp_environment_t *env = strong_gravity_environment_create();
    IVP_ASSERT_NOT_NULL(env);
    ivp_surman_mutable_tiles_desc_t d;
    ivp_surman_mutable_tiles_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1;
    d.tile_size[0] = d.tile_size[2] = 8;
    d.tile_size[1] = 1;
    d.origin_os[0] = d.origin_os[2] = -4;
    d.origin_os[1] = -0.5f;
    ivp_surman_mutable_tiles_t sm;
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_init(&sm, &d, NULL), IVP_OK);
    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_create_from_surface(
        ivp_build_box_surface(NULL, 4, 0.5f, 4), true, false, false, NULL);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 0, 0, 0, tile), IVP_OK);
    ivp_terrain_tile_release(tile);
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_POLYGON;
    t.physical_unmoveable = true;
    t.start_in_simulation = false;
    ivp_object_t *ground = ivp_environment_create_object(env, &t, &sm.base);
    IVP_ASSERT_NOT_NULL(ground);
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5);
    t.material.elasticity = 0;
    for (int x = -1; x <= 1; x += 2) {
        t.position = ivp_vec3r((ivp_real_t)x, IVP_REAL(-1.05), 0);
        IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &t, NULL));
    }
    for (int i = 0; i < 30; ++i) ivp_environment_simulate_one_psi(env);
    IVP_ASSERT_TRUE(ground->fr_synapses && ground->fr_synapses->next);
    scramble_contact_lists(&ground, 1);
    IVP_ASSERT_FALSE(contact_lists_follow_creation_order(&ground, 1));
    terrain_deletion_log_t log = {0, 0, true};
    ivp_collision_listener_t listener;
    ivp_collision_listener_init(&listener, IVP_COLLISION_CB_FRICTION_DELETED, &log);
    listener.friction_deleted_fn = record_terrain_deletion;
    ivp_environment_add_collision_listener_global(env, &listener);
    IVP_ASSERT_EQ(ivp_environment_mutable_terrain_set_tile(env, ground, 0, 0, 0, NULL), IVP_OK);
    IVP_ASSERT_TRUE(log.count >= 2);
    IVP_ASSERT_TRUE(log.ordered);
    ivp_environment_destroy(env);
    ivp_surman_mutable_tiles_destroy(&sm);
}
#endif

IVP_TEST(friction_ties_use_contact_creation_sequence)
{
    ivp_environment_t *env = strong_environment_create(0);
    IVP_ASSERT_NOT_NULL(env);
    ivp_fr_system_t *fs = ivp_fr_system_create(env);
    IVP_ASSERT_NOT_NULL(fs);
    /* Exercise the dynamic controller's ordering pass without any rigid
     * pairs, so the force solve cannot change the contact data. */
    ivp_contact_pt_t cp[4] = {0};
    for (int i = 0; i < 4; ++i) {
        cp[i].creation_sequence = (uint64_t)i + 1u;
        ivp_fr_system_add_dist_to_system(fs, &cp[i]);
    }
    cp[0].has_negative_pull_since = 1;
    cp[2].has_negative_pull_since = -1;
    cp[1].last_gap_len = 0.01f;
    cp[3].now_friction_pressure = 1.0f;
    ivp_sim_es_t es = {0};
    fs->dyn_ctrl.vt->do_simulation(&fs->dyn_ctrl, &es, NULL);
    const int expected[] = {2, 1, 3, 0};
    ivp_contact_pt_t *it = fs->first_friction_dist, *prev = NULL;
    for (int i = 0; i < 4; ++i) {
        IVP_ASSERT_TRUE(it == &cp[expected[i]]);
        IVP_ASSERT_TRUE(it->prev_dist_in_friction == prev);
        prev = it;
        it = it->next_dist_in_friction;
    }
    IVP_ASSERT_NULL(it);
    ivp_fr_system_destroy(fs);
    ivp_environment_destroy(env);
}

IVP_TEST(contact_stack_order_does_not_change_visible_state)
{
    strong_cube_scene_t baseline = {0};
    strong_cube_scene_t perturbed = {0};
    bool ok = strong_cube_scene_init(&baseline, true) &&
              strong_cube_scene_init(&perturbed, true);
    bool reversed_multiple_contacts = false;
    for (int step = 0; ok && step < 180; step++) {
        for (int i = 0; i < STRONG_CUBE_OBJECT_COUNT; i++) {
            for (ivp_fr_synapse_t *synapse =
                     perturbed.objects[i]->fr_synapses;
                 synapse; synapse = synapse->next) {
                ivp_fr_system_t *system =
                    synapse->contact_point->l_friction_system;
                if (system->friction_dist_number > 1) {
                    reversed_multiple_contacts = true;
                    break;
                }
            }
            if (reversed_multiple_contacts) break;
        }
        scramble_contact_lists(perturbed.objects,
                               STRONG_CUBE_OBJECT_COUNT);
        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(perturbed.environment);
        if (!contact_lists_follow_creation_order(
                perturbed.objects, STRONG_CUBE_OBJECT_COUNT)) {
            fprintf(stderr,
                    "contact stack order was not restored at step %d\n",
                    step);
            ok = false;
        }
        if (!strong_cube_scenes_equal(&baseline, &perturbed)) {
            fprintf(stderr,
                    "contact stack order changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    ok = ok && reversed_multiple_contacts;
    strong_cube_scene_destroy(&perturbed);
    strong_cube_scene_destroy(&baseline);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(mindist_stack_order_does_not_change_visible_state)
{
    strong_cube_scene_t baseline = {0};
    strong_cube_scene_t perturbed = {0};
    bool ok = strong_cube_scene_init(&baseline, true) &&
              strong_cube_scene_init(&perturbed, true);
    bool reversed_multiple_mindists = false;
    for (int step = 0; ok && step < 180; step++) {
        int mindist_count = 0;
        for (ivp_mindist_t *mindist =
                 perturbed.environment->pl->mindist_mgr.exact_mindists;
             mindist; mindist = mindist->next) {
            mindist_count++;
        }
        reversed_multiple_mindists =
            reversed_multiple_mindists || mindist_count > 1;
        scramble_mindist_manager(perturbed.environment);
        scramble_object_mindists(perturbed.objects,
                                 STRONG_CUBE_OBJECT_COUNT);
        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(perturbed.environment);
        if (!strong_cube_scenes_equal(&baseline, &perturbed)) {
            fprintf(stderr,
                    "mindist stack order changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    ok = ok && reversed_multiple_mindists;
    strong_cube_scene_destroy(&perturbed);
    strong_cube_scene_destroy(&baseline);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(compound_object_order_does_not_change_visible_state)
{
    strong_compound_scene_t baseline = {0};
    strong_compound_scene_t perturbed = {0};
    bool ok = strong_compound_scene_init(&baseline) &&
              strong_compound_scene_init(&perturbed);
    for (int step = 0; ok && step < 180; step++) {
        reverse_pvec(&perturbed.parts[0]->physical_core->objects);
        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(perturbed.environment);
        if (!strong_compound_scenes_equal(&baseline, &perturbed)) {
            fprintf(stderr,
                    "compound object order changed visible state at step %d\n",
                    step);
            ok = false;
        }
    }
    ivp_environment_destroy(perturbed.environment);
    ivp_environment_destroy(baseline.environment);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_revive_capture {
    uint64_t keys[STRONG_REVIVE_OBJECT_COUNT];
    int count;
} strong_revive_capture_t;

static void strong_capture_revived(ivp_listener_object_t *listener,
                                   ivp_event_object_t *event)
{
    strong_revive_capture_t *capture =
        (strong_revive_capture_t *)listener->user_data;
    IVP_ASSERT(capture->count < STRONG_REVIVE_OBJECT_COUNT);
    if (capture->count < STRONG_REVIVE_OBJECT_COUNT) {
        capture->keys[capture->count++] =
            event->real_object->creation_sequence;
    }
}

static bool strong_queue_revive_scene(
    ivp_environment_t **environment_out,
    ivp_object_t *objects[STRONG_REVIVE_OBJECT_COUNT],
    ivp_listener_object_t *listener,
    strong_revive_capture_t *capture)
{
    ivp_environment_t *environment = strong_environment_create(1);
    if (!environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.mass = IVP_REAL(1.0);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;

    for (int i = 0; i < STRONG_REVIVE_OBJECT_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(4.0 * (double)i),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        objects[i] = ivp_environment_create_object(
            environment, &object_template, NULL);
        if (!objects[i]) {
            ivp_environment_destroy(environment);
            return false;
        }
    }

    memset(capture, 0, sizeof(*capture));
    memset(listener, 0, sizeof(*listener));
    listener->event_object_revived = strong_capture_revived;
    listener->user_data = capture;
    ivp_environment_add_listener_object_global(environment, listener);
    for (int i = 0; i < STRONG_REVIVE_OBJECT_COUNT; i++) {
        ivp_object_ensure_in_simulation(objects[i]);
    }
    *environment_out = environment;
    return true;
}

IVP_TEST(revive_queue_order_does_not_change_observable_order)
{
    ivp_environment_t *baseline = NULL;
    ivp_environment_t *perturbed = NULL;
    ivp_object_t *baseline_objects[STRONG_REVIVE_OBJECT_COUNT] = {0};
    ivp_object_t *perturbed_objects[STRONG_REVIVE_OBJECT_COUNT] = {0};
    ivp_listener_object_t baseline_listener;
    ivp_listener_object_t perturbed_listener;
    strong_revive_capture_t baseline_capture;
    strong_revive_capture_t perturbed_capture;
    bool ok = strong_queue_revive_scene(
                  &baseline, baseline_objects, &baseline_listener,
                  &baseline_capture) &&
              strong_queue_revive_scene(
                  &perturbed, perturbed_objects, &perturbed_listener,
                  &perturbed_capture);
    if (ok) {
        reverse_pvec(&perturbed->pl->core_revive_list);
        ivp_environment_simulate_one_psi(baseline);
        ivp_environment_simulate_one_psi(perturbed);
        ok = baseline_capture.count == STRONG_REVIVE_OBJECT_COUNT &&
             perturbed_capture.count == STRONG_REVIVE_OBJECT_COUNT &&
             memcmp(baseline_capture.keys, perturbed_capture.keys,
                    sizeof(baseline_capture.keys)) == 0;
        for (int i = 0; ok && i < STRONG_REVIVE_OBJECT_COUNT; i++) {
            ok = visible_core_state_equal(
                     baseline_objects[i]->physical_core,
                     perturbed_objects[i]->physical_core) &&
                 baseline_objects[i]->object_movement_state ==
                     perturbed_objects[i]->object_movement_state;
        }
    }
    if (perturbed) {
        ivp_environment_remove_listener_object_global(
            perturbed, &perturbed_listener);
    }
    if (baseline) {
        ivp_environment_remove_listener_object_global(
            baseline, &baseline_listener);
    }
    ivp_environment_destroy(perturbed);
    ivp_environment_destroy(baseline);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_cluster_capture {
    uint64_t keys[STRONG_CLUSTER_VISIT_CAPACITY];
    int count;
} strong_cluster_capture_t;

typedef struct strong_cluster_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_CLUSTER_OBJECT_COUNT];
    ivp_cluster_t *outer_cluster;
    ivp_cluster_t *inner_cluster;
    strong_cluster_capture_t capture;
} strong_cluster_scene_t;

static void strong_capture_cluster_visit(void *context, ivp_object_t *object)
{
    strong_cluster_capture_t *capture =
        (strong_cluster_capture_t *)context;
    IVP_ASSERT(capture->count < STRONG_CLUSTER_VISIT_CAPACITY);
    if (capture->count < STRONG_CLUSTER_VISIT_CAPACITY) {
        capture->keys[capture->count++] = object->creation_sequence;
    }
}

static bool strong_cluster_scene_init(strong_cluster_scene_t *scene)
{
    memset(scene, 0, sizeof(*scene));
    ivp_environment_config_t config;
    ivp_environment_config_init(&config);
    config.disable_performance_counter = true;
    config.delta_psi_time = IVP_REAL(0.01);
    ivp_vec3r_set_zero(&config.gravity);
    scene->environment = ivp_environment_create(&config);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.physical_unmoveable = true;
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = true;
    for (int i = 0; i < STRONG_CLUSTER_OBJECT_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(8.0 * (double)i),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        scene->objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->objects[i]) return false;
    }

    scene->outer_cluster = ivp_environment_create_cluster(
        scene->environment, NULL, NULL);
    scene->inner_cluster = ivp_environment_create_cluster(
        scene->environment, scene->outer_cluster, NULL);
    if (!scene->outer_cluster || !scene->inner_cluster ||
        scene->outer_cluster->base.creation_sequence == 0u ||
        scene->inner_cluster->base.creation_sequence == 0u ||
        scene->outer_cluster->base.creation_sequence ==
            scene->inner_cluster->base.creation_sequence) {
        return false;
    }
    ivp_cluster_add_child(scene->outer_cluster, scene->objects[0]);
    ivp_cluster_add_child(scene->outer_cluster, scene->objects[3]);
    ivp_cluster_add_child(scene->inner_cluster, scene->objects[1]);
    ivp_cluster_add_child(scene->inner_cluster, scene->objects[4]);

    ivp_universe_manager_t manager;
    ivp_universe_manager_init(&manager);
    manager.evict_fn = strong_capture_cluster_visit;
    manager.ctx = &scene->capture;
    manager.num_objects_in_environment_threshold_0 = 1;
    manager.check_objects_per_second_threshold_0 = 600;
    manager.num_objects_in_environment_threshold_1 = INT_MAX;
    ivp_environment_set_universe_manager(scene->environment, &manager);
    return true;
}

static void strong_cluster_scene_destroy(strong_cluster_scene_t *scene)
{
    if (!scene->environment) return;
    ivp_environment_set_universe_manager(scene->environment, NULL);
    ivp_environment_destroy(scene->environment);
    scene->environment = NULL;
}

IVP_TEST(cluster_link_order_does_not_change_observable_order)
{
    strong_cluster_scene_t baseline;
    strong_cluster_scene_t perturbed;
    bool ok = strong_cluster_scene_init(&baseline) &&
              strong_cluster_scene_init(&perturbed);
    for (int step = 0; ok && step < 8; step++) {
        reverse_cluster_tree(
            ivp_environment_get_root_cluster(perturbed.environment));
        ivp_environment_simulate_one_psi(baseline.environment);
        ivp_environment_simulate_one_psi(perturbed.environment);
        ok = baseline.capture.count == perturbed.capture.count &&
             memcmp(baseline.capture.keys, perturbed.capture.keys,
                    (size_t)baseline.capture.count *
                        sizeof(baseline.capture.keys[0])) == 0;
        for (int i = 0; ok && i < STRONG_CLUSTER_OBJECT_COUNT; i++) {
            ok = visible_core_state_equal(
                baseline.objects[i]->physical_core,
                perturbed.objects[i]->physical_core);
        }
    }
    ok = ok && baseline.capture.count >= STRONG_CLUSTER_OBJECT_COUNT;
    strong_cluster_scene_destroy(&perturbed);
    strong_cluster_scene_destroy(&baseline);
    IVP_ASSERT_TRUE(ok);
}

IVP_TEST(cluster_identity_blocks_sequence_reuse)
{
    ivp_environment_t *environment = strong_environment_create(1);
    IVP_ASSERT_NOT_NULL(environment);
    ivp_cluster_t *cluster = ivp_environment_create_cluster(
        environment, NULL, NULL);
    IVP_ASSERT_NOT_NULL(cluster);

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;
    ivp_object_t *first = ivp_environment_create_object(
        environment, &object_template, NULL);
    IVP_ASSERT_NOT_NULL(first);
    uint64_t cluster_key = cluster->base.creation_sequence;
    uint64_t first_key = first->creation_sequence;
    ivp_environment_destroy_object(environment, first);

    ivp_object_t *second = ivp_environment_create_object(
        environment, &object_template, NULL);
    IVP_ASSERT_NOT_NULL(second);
    IVP_ASSERT_TRUE(cluster_key < first_key);
    IVP_ASSERT_TRUE(first_key < second->creation_sequence);
    ivp_environment_destroy_object(environment, second);
    ivp_environment_destroy_cluster(environment, cluster);

    ivp_object_t *fresh = ivp_environment_create_object(
        environment, &object_template, NULL);
    IVP_ASSERT_NOT_NULL(fresh);
    IVP_ASSERT_EQ(fresh->creation_sequence, 1u);
    ivp_environment_destroy(environment);
}

typedef struct strong_phantom_capture {
    ivp_listener_phantom_t listener;
    uint64_t keys[STRONG_PHANTOM_CORE_COUNT];
    int count;
} strong_phantom_capture_t;

typedef struct strong_phantom_scene {
    ivp_environment_t *environment;
    ivp_object_t *owner;
    ivp_object_t *objects[STRONG_PHANTOM_CORE_COUNT];
    ivp_controller_phantom_t *phantom;
    strong_phantom_capture_t capture;
} strong_phantom_scene_t;

typedef struct strong_core_set_capture {
    ivp_set_t *set;
    uint64_t keys[STRONG_PHANTOM_CORE_COUNT];
    int count;
} strong_core_set_capture_t;

static void strong_capture_and_remove_core(void *context, ivp_core_t *core)
{
    strong_core_set_capture_t *capture =
        (strong_core_set_capture_t *)context;
    IVP_ASSERT(capture->count < STRONG_PHANTOM_CORE_COUNT);
    if (capture->count < STRONG_PHANTOM_CORE_COUNT) {
        capture->keys[capture->count++] =
            ivp_core_stable_order_key(core);
    }
    ivp_set_remove(capture->set, core);
}

IVP_TEST(core_set_order_survives_snapshot_allocation_failure)
{
    ivp_environment_t *environment = strong_environment_create(1);
    ivp_set_t cores;
    ivp_set_init(&cores, environment ? environment->allocator : NULL, 16);
    bool ok = environment != NULL && cores.hash.elems != NULL;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;
    for (int i = 0; ok && i < STRONG_PHANTOM_CORE_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(4.0 * (double)(i + 1)),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_object_t *object = ivp_environment_create_object(
            environment, &object_template, NULL);
        ok = object != NULL;
        if (object) ivp_set_add(&cores, object->physical_core);
    }

    strong_core_set_capture_t capture = { .set = &cores };
    ivp_test_fault_allocator_t allocator;
    ivp_test_fault_allocator_init(&allocator, NULL);
    ivp_test_fault_allocator_reset(&allocator, 1);
    if (ok) {
        ivp_core_set_visit_by_identity(
            &cores, &allocator.allocator, NULL,
            strong_capture_and_remove_core, &capture);
        ok = allocator.attempts == 1 &&
             capture.count == STRONG_PHANTOM_CORE_COUNT &&
             ivp_set_count(&cores) == 0;
        for (int i = 1; ok && i < capture.count; i++) {
            ok = capture.keys[i - 1] < capture.keys[i];
        }
    }

    ivp_set_destroy(&cores);
    ivp_environment_destroy(environment);
    IVP_ASSERT_TRUE(ok);
}

static void strong_capture_phantom_left(
    ivp_listener_phantom_t *listener,
    ivp_controller_phantom_t *phantom,
    ivp_core_t *core)
{
    (void)phantom;
    strong_phantom_capture_t *capture =
        (strong_phantom_capture_t *)listener;
    IVP_ASSERT(capture->count < STRONG_PHANTOM_CORE_COUNT);
    if (capture->count < STRONG_PHANTOM_CORE_COUNT) {
        capture->keys[capture->count++] =
            ivp_core_stable_order_key(core);
    }
}

static bool strong_phantom_scene_init(strong_phantom_scene_t *scene)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_environment_create(1);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.mass = IVP_REAL(1.0);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;
    scene->owner = ivp_environment_create_object(
        scene->environment, &object_template, NULL);
    if (!scene->owner) return false;
    for (int i = 0; i < STRONG_PHANTOM_CORE_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(4.0 * (double)(i + 1)),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        scene->objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->objects[i]) return false;
    }

    ivp_template_phantom_t phantom_template;
    ivp_template_phantom_init(&phantom_template);
    phantom_template.manage_intruding_cores = true;
    scene->phantom = ivp_object_convert_to_phantom(
        scene->owner, &phantom_template);
    if (!scene->phantom || !scene->phantom->set_of_cores) return false;
    memset(&scene->capture, 0, sizeof(scene->capture));
    scene->capture.listener.core_left_volume =
        strong_capture_phantom_left;
    ivp_controller_phantom_add_listener(
        scene->phantom, &scene->capture.listener);
    for (int i = 0; i < STRONG_PHANTOM_CORE_COUNT; i++) {
        ivp_set_active_add(scene->phantom->set_of_cores,
                           scene->objects[i]->physical_core);
    }
    return true;
}

IVP_TEST(phantom_hash_order_does_not_change_callback_order)
{
    strong_phantom_scene_t baseline;
    strong_phantom_scene_t perturbed;
    bool ok = strong_phantom_scene_init(&baseline) &&
              strong_phantom_scene_init(&perturbed);
    if (ok) {
        set_core_set_iteration_order(
            &baseline.phantom->set_of_cores->set,
            baseline.objects, STRONG_PHANTOM_CORE_COUNT, false);
        set_core_set_iteration_order(
            &perturbed.phantom->set_of_cores->set,
            perturbed.objects, STRONG_PHANTOM_CORE_COUNT, true);
        ivp_controller_phantom_destroy(baseline.phantom);
        baseline.phantom = NULL;
        ivp_controller_phantom_destroy(perturbed.phantom);
        perturbed.phantom = NULL;
        ok = baseline.capture.count == STRONG_PHANTOM_CORE_COUNT &&
             perturbed.capture.count == STRONG_PHANTOM_CORE_COUNT &&
             memcmp(baseline.capture.keys, perturbed.capture.keys,
                    sizeof(baseline.capture.keys)) == 0;
    }
    ivp_environment_destroy(perturbed.environment);
    ivp_environment_destroy(baseline.environment);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_attacher_capture {
    uint64_t created[STRONG_ATTACHER_CORE_COUNT];
    uint64_t deleted[STRONG_ATTACHER_CORE_COUNT];
    int created_count;
    int deleted_count;
} strong_attacher_capture_t;

typedef struct strong_attacher_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_ATTACHER_CORE_COUNT];
    ivp_set_active_t cores;
    ivp_attacher_to_cores_t attacher;
    strong_attacher_capture_t capture;
} strong_attacher_scene_t;

static void *strong_attacher_create(ivp_attacher_to_cores_t *attacher,
                                    ivp_core_t *core)
{
    strong_attacher_capture_t *capture =
        (strong_attacher_capture_t *)attacher->user_data;
    IVP_ASSERT(capture->created_count < STRONG_ATTACHER_CORE_COUNT);
    if (capture->created_count < STRONG_ATTACHER_CORE_COUNT) {
        capture->created[capture->created_count++] =
            ivp_core_stable_order_key(core);
    }
    return core;
}

static void strong_attacher_delete(ivp_attacher_to_cores_t *attacher,
                                   ivp_core_t *core,
                                   void *attachment)
{
    strong_attacher_capture_t *capture =
        (strong_attacher_capture_t *)attacher->user_data;
    IVP_ASSERT(attachment == core);
    IVP_ASSERT(capture->deleted_count < STRONG_ATTACHER_CORE_COUNT);
    if (capture->deleted_count < STRONG_ATTACHER_CORE_COUNT) {
        capture->deleted[capture->deleted_count++] =
            ivp_core_stable_order_key(core);
    }
}

static const ivp_attacher_to_cores_class_t strong_attacher_class = {
    strong_attacher_create,
    strong_attacher_delete,
    NULL
};

static bool strong_attacher_scene_init(strong_attacher_scene_t *scene,
                                       bool reverse_set_order)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_environment_create(1);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.mass = IVP_REAL(1.0);
    object_template.start_in_simulation = false;
    object_template.enable_collision_detection = false;
    ivp_set_active_init(&scene->cores, scene->environment->allocator, 16);
    for (int i = 0; i < STRONG_ATTACHER_CORE_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(4.0 * (double)(i + 1)),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        scene->objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->objects[i]) return false;
        ivp_set_active_add(&scene->cores,
                           scene->objects[i]->physical_core);
    }
    set_core_set_iteration_order(&scene->cores.set, scene->objects,
                                 STRONG_ATTACHER_CORE_COUNT,
                                 reverse_set_order);
    return ivp_attacher_to_cores_init(
        &scene->attacher, scene->environment, &scene->cores,
        &strong_attacher_class, &scene->capture);
}

IVP_TEST(attacher_hash_order_does_not_change_callback_order)
{
    strong_attacher_scene_t baseline;
    strong_attacher_scene_t perturbed;
    bool ok = strong_attacher_scene_init(&baseline, false) &&
              strong_attacher_scene_init(&perturbed, true);
    if (ok) {
        ok = baseline.capture.created_count ==
                 STRONG_ATTACHER_CORE_COUNT &&
             perturbed.capture.created_count ==
                 STRONG_ATTACHER_CORE_COUNT &&
             memcmp(baseline.capture.created,
                    perturbed.capture.created,
                    sizeof(baseline.capture.created)) == 0;
    }
    if (ok) {
        ivp_set_active_destroy(&baseline.cores);
        ivp_set_active_destroy(&perturbed.cores);
        ok = baseline.capture.deleted_count ==
                 STRONG_ATTACHER_CORE_COUNT &&
             perturbed.capture.deleted_count ==
                 STRONG_ATTACHER_CORE_COUNT &&
             memcmp(baseline.capture.deleted,
                    perturbed.capture.deleted,
                    sizeof(baseline.capture.deleted)) == 0;
    }
    ivp_environment_destroy(perturbed.environment);
    ivp_environment_destroy(baseline.environment);
    IVP_ASSERT_TRUE(ok);
}

static bool strong_attacher_prepare_out_of_order_hash(
    strong_attacher_scene_t *scene)
{
    uint64_t first_key = ivp_core_stable_order_key(
        scene->objects[0]->physical_core);
    for (int capacity = 16; capacity <= 4096; capacity *= 2) {
        ivp_vhash_store_destroy(
            &scene->attacher.core_to_attachment_hash);
        ivp_vhash_store_init(
            &scene->attacher.core_to_attachment_hash,
            &scene->attacher.allocator, capacity);
        for (int i = 0; i < STRONG_ATTACHER_CORE_COUNT; i++) {
            ivp_core_t *core = scene->objects[i]->physical_core;
            ivp_vhash_store_add(
                &scene->attacher.core_to_attachment_hash,
                core, core);
        }
        if (ivp_vhash_store_count(
                &scene->attacher.core_to_attachment_hash) !=
            STRONG_ATTACHER_CORE_COUNT) {
            return false;
        }
        for (int i = ivp_vhash_store_capacity(
                         &scene->attacher.core_to_attachment_hash) - 1;
             i >= 0; i--) {
            ivp_core_t *core = (ivp_core_t *)
                scene->attacher.core_to_attachment_hash.elems[i].key_elem;
            if (core) {
                if (ivp_core_stable_order_key(core) != first_key) {
                    return true;
                }
                break;
            }
        }
    }
    return false;
}

IVP_TEST(attacher_storage_order_does_not_change_destroy_order)
{
    strong_attacher_scene_t scene;
    bool ok = strong_attacher_scene_init(&scene, false) &&
              strong_attacher_prepare_out_of_order_hash(&scene);
    if (ok) {
        scene.capture.deleted_count = 0;
        ivp_attacher_to_cores_destroy(&scene.attacher);
        ok = scene.capture.deleted_count ==
             STRONG_ATTACHER_CORE_COUNT;
        for (int i = 1; ok && i < scene.capture.deleted_count; i++) {
            ok = scene.capture.deleted[i - 1] <
                 scene.capture.deleted[i];
        }
    }
    ivp_set_active_destroy(&scene.cores);
    ivp_environment_destroy(scene.environment);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_forcefield_scene {
    ivp_environment_t *environment;
    ivp_object_t *objects[STRONG_FORCEFIELD_CORE_COUNT];
    ivp_set_active_t cores;
    ivp_forcefield_state_t field;
} strong_forcefield_scene_t;

static bool strong_forcefield_scene_init(strong_forcefield_scene_t *scene,
                                         bool reverse_set_order)
{
    memset(scene, 0, sizeof(*scene));
    scene->environment = strong_environment_create(1);
    if (!scene->environment) return false;

    ivp_object_template_t object_template;
    ivp_object_template_init(&object_template);
    object_template.type = IVP_OBJECT_BALL;
    object_template.ball_radius = IVP_REAL(0.25);
    object_template.mass = IVP_REAL(1.0);
    object_template.start_in_simulation = true;
    object_template.enable_collision_detection = false;
    ivp_set_active_init(&scene->cores, scene->environment->allocator, 16);
    for (int i = 0; i < STRONG_FORCEFIELD_CORE_COUNT; i++) {
        ivp_vec3r_set(&object_template.position,
                      (ivp_real_t)(4.0 * (double)(i + 1)),
                      IVP_REAL(0.0), IVP_REAL(0.0));
        scene->objects[i] = ivp_environment_create_object(
            scene->environment, &object_template, NULL);
        if (!scene->objects[i]) return false;
        ivp_set_active_add(&scene->cores,
                           scene->objects[i]->physical_core);
    }
    set_core_set_iteration_order(&scene->cores.set, scene->objects,
                                 STRONG_FORCEFIELD_CORE_COUNT,
                                 reverse_set_order);
    ivp_vec3r_t acceleration =
        ivp_vec3r(IVP_REAL(0.25), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_forcefield_state_init(&scene->field,
                              IVP_FORCEFIELD_CONSTANT,
                              &acceleration);
    return ivp_forcefield_attach_set(
        &scene->field, scene->environment, &scene->cores, false);
}

IVP_TEST(forcefield_hash_order_does_not_change_attachment_order)
{
    strong_forcefield_scene_t baseline;
    strong_forcefield_scene_t perturbed;
    bool ok = strong_forcefield_scene_init(&baseline, false) &&
              strong_forcefield_scene_init(&perturbed, true);
    if (ok) {
        ok = ivp_pvec_len(&baseline.field.attached_cores) ==
                 STRONG_FORCEFIELD_CORE_COUNT &&
             ivp_pvec_len(&perturbed.field.attached_cores) ==
                 STRONG_FORCEFIELD_CORE_COUNT;
        uint64_t previous_key = 0u;
        for (int i = 0; ok && i < STRONG_FORCEFIELD_CORE_COUNT; i++) {
            ivp_core_t *baseline_core = (ivp_core_t *)ivp_pvec_at(
                &baseline.field.attached_cores, i);
            ivp_core_t *perturbed_core = (ivp_core_t *)ivp_pvec_at(
                &perturbed.field.attached_cores, i);
            uint64_t baseline_key =
                ivp_core_stable_order_key(baseline_core);
            uint64_t perturbed_key =
                ivp_core_stable_order_key(perturbed_core);
            ok = baseline_key == perturbed_key &&
                 (i == 0 || previous_key < baseline_key);
            previous_key = baseline_key;
        }
    }
    if (ok) reverse_pvec(&perturbed.field.attached_cores);
    ivp_forcefield_destroy(&perturbed.field);
    ivp_forcefield_destroy(&baseline.field);
    ivp_set_active_destroy(&perturbed.cores);
    ivp_set_active_destroy(&baseline.cores);
    ivp_environment_destroy(perturbed.environment);
    ivp_environment_destroy(baseline.environment);
    IVP_ASSERT_TRUE(ok);
}

typedef struct strong_event_capture {
    int ids[STRONG_EVENT_LISTENER_COUNT];
    int count;
} strong_event_capture_t;

typedef struct strong_event_listener_context {
    strong_event_capture_t *capture;
    int id;
} strong_event_listener_context_t;

static void strong_capture_event_listener(
    void *context, ivp_environment_t *environment,
    const ivp_event_t *event_data)
{
    (void)environment;
    if (event_data->type != IVP_EVENT_SIM_UNIT_BEGIN) return;
    strong_event_listener_context_t *listener =
        (strong_event_listener_context_t *)context;
    IVP_ASSERT(listener->capture->count <
               STRONG_EVENT_LISTENER_COUNT);
    if (listener->capture->count < STRONG_EVENT_LISTENER_COUNT) {
        listener->capture->ids[listener->capture->count++] =
            listener->id;
    }
}

static bool strong_run_event_listener_scene(bool perturb_registry,
                                            strong_event_capture_t *capture)
{
    memset(capture, 0, sizeof(*capture));
    ivp_environment_t *environment = strong_environment_create(1);
    if (!environment) return false;
    strong_event_listener_context_t listeners[STRONG_EVENT_LISTENER_COUNT];
    strong_event_listener_context_t removed = {capture, -1};
    ivp_event_listener_handle_t removed_handle =
        ivp_event_listener_handle_invalid();
    bool ok = true;
    for (int i = 0; i < STRONG_EVENT_LISTENER_COUNT; i++) {
        listeners[i].capture = capture;
        listeners[i].id = i;
        ivp_event_listener_handle_t handle =
            ivp_environment_add_event_listener(
                environment, strong_capture_event_listener,
                &listeners[i]);
        ok = ok && ivp_event_listener_handle_is_valid(handle);
        if (perturb_registry && i == 0) {
            removed_handle = ivp_environment_add_event_listener(
                environment, strong_capture_event_listener, &removed);
            ok = ok &&
                 ivp_event_listener_handle_is_valid(removed_handle);
        }
    }
    if (ok && perturb_registry) {
        ok = ivp_environment_remove_event_listener(
            environment, removed_handle);
    }
    if (ok) ivp_environment_simulate_one_psi(environment);
    ok = ok && capture->count == STRONG_EVENT_LISTENER_COUNT;
    ivp_environment_destroy(environment);
    return ok;
}

IVP_TEST(event_listener_registry_history_does_not_change_callback_order)
{
    strong_event_capture_t baseline;
    strong_event_capture_t perturbed;
    bool ok = strong_run_event_listener_scene(false, &baseline) &&
              strong_run_event_listener_scene(true, &perturbed) &&
              memcmp(baseline.ids, perturbed.ids,
                     sizeof(baseline.ids)) == 0;
    IVP_ASSERT_TRUE(ok);
}

int main(void)
{
    IVP_REGISTER(arena_history_does_not_change_visible_state);
    IVP_REGISTER(sim_unit_list_order_does_not_change_visible_state);
    IVP_REGISTER(split_before_psi_preserves_freeze_frames);
    IVP_REGISTER(ov_tree_order_does_not_change_visible_state);
    IVP_REGISTER(ov_tree_storage_order_does_not_change_query_results);
    IVP_REGISTER(ov_query_allocation_failure_preserves_results);
    IVP_REGISTER(client_pointer_order_does_not_change_visible_state);
    IVP_REGISTER(contact_list_order_does_not_change_visible_state);
    IVP_REGISTER(mindist_manager_order_does_not_change_visible_state);
    IVP_REGISTER(object_mindist_order_does_not_change_visible_state);
    IVP_REGISTER(combined_internal_perturbations_do_not_change_visible_state);
    IVP_REGISTER(pool_history_does_not_change_visible_state);
    IVP_REGISTER(worker_count_does_not_change_visible_state);
    IVP_REGISTER(relocated_and_shared_geometry_do_not_change_visible_state);
#if IVP_ENABLE_TERRAIN
    IVP_REGISTER(terrain_growth_rechecks_filtered_watcher);
    IVP_REGISTER(terrain_edit_orders_friction_events_before_next_psi);
#endif
    IVP_REGISTER(friction_ties_use_contact_creation_sequence);
    IVP_REGISTER(contact_stack_order_does_not_change_visible_state);
    IVP_REGISTER(mindist_stack_order_does_not_change_visible_state);
    IVP_REGISTER(compound_object_order_does_not_change_visible_state);
    IVP_REGISTER(revive_queue_order_does_not_change_observable_order);
    IVP_REGISTER(cluster_link_order_does_not_change_observable_order);
    IVP_REGISTER(cluster_identity_blocks_sequence_reuse);
    IVP_REGISTER(core_set_order_survives_snapshot_allocation_failure);
    IVP_REGISTER(phantom_hash_order_does_not_change_callback_order);
    IVP_REGISTER(attacher_hash_order_does_not_change_callback_order);
    IVP_REGISTER(attacher_storage_order_does_not_change_destroy_order);
    IVP_REGISTER(forcefield_hash_order_does_not_change_attachment_order);
    IVP_REGISTER(event_listener_registry_history_does_not_change_callback_order);
    IVP_RUN_ALL();
}

/* test_matrix_cache.c — IVP_U_Matrix_Cache index behavior
 *
 * Reference 8a9c33e (ivp_3d_solver.hxx): calc_matrix_at clamps the index to
 * [0, IVP_3D_SOLVER_MAX_STEPS_PER_PSI] and checks time and index only for a
 * request that was in range.  Out-of-range requests use the boundary slot
 * and report no assertion failure.
 */
#include "ivp_test.h"

#include <ivp/dynamics/ivp_environment.h>
#include "collision/ivp_matrix_cache.h"

#include <string.h>

static int g_mc_assert_count;

static void mc_count_assert(const char *expr, const char *file, int line,
                            const char *func, const char *msg, void *userdata)
{
    (void)expr; (void)file; (void)line; (void)func; (void)msg; (void)userdata;
    g_mc_assert_count++;
}

/* every slot preset, so no matrix is calculated */
static void mc_preset(matrix_cache_t *mc)
{
    memset(mc, 0, sizeof(*mc));
    mc->base_time = 1.0;
    mc->base_matrix = &mc->matrizes[0];
    mc->initialized = UINT32_MAX;
}

IVP_TEST(matrix_cache_in_range_index)
{
    matrix_cache_t mc;
    mc_preset(&mc);
    g_mc_assert_count = 0;
    ivp_set_assert_handler(mc_count_assert, NULL);
    ivp_transform_r_t *m = mc_calc_matrix_at(&mc, 1.0 + 3.0 / IVP_3D_SOLVER_STEPS_PER_SECOND, 3);
    ivp_set_assert_handler(NULL, NULL);
    IVP_ASSERT_TRUE(m == &mc.matrizes[3]);
    IVP_ASSERT_EQ(g_mc_assert_count, 0);
}

IVP_TEST(matrix_cache_negative_index_uses_first_slot)
{
    matrix_cache_t mc;
    mc_preset(&mc);
    g_mc_assert_count = 0;
    ivp_set_assert_handler(mc_count_assert, NULL);
    ivp_transform_r_t *m = mc_calc_matrix_at(&mc, 1.0 - 2.0 / IVP_3D_SOLVER_STEPS_PER_SECOND, -2);
    ivp_set_assert_handler(NULL, NULL);
    IVP_ASSERT_TRUE(m == &mc.matrizes[0]);
    IVP_ASSERT_EQ(g_mc_assert_count, 0);
}

IVP_TEST(matrix_cache_large_index_uses_last_slot)
{
    matrix_cache_t mc;
    mc_preset(&mc);
    const int index = IVP_3D_SOLVER_MAX_STEPS_PER_PSI + 5;
    g_mc_assert_count = 0;
    ivp_set_assert_handler(mc_count_assert, NULL);
    ivp_transform_r_t *m = mc_calc_matrix_at(&mc, 1.0 + (double)index / IVP_3D_SOLVER_STEPS_PER_SECOND, index);
    ivp_set_assert_handler(NULL, NULL);
    IVP_ASSERT_TRUE(m == &mc.matrizes[IVP_3D_SOLVER_MAX_STEPS_PER_PSI]);
    IVP_ASSERT_EQ(g_mc_assert_count, 0);
}

IVP_TEST(matrix_cache_reinitialization_and_repeated_samples)
{
    ivp_environment_t env = {0};
    ivp_object_t obj = {0};
    ivp_core_t core = {0};
    ivp_cache_obj_t co = {0};
    matrix_cache_t mc;
    obj.owner = &env;
    obj.physical_core = &core;
    obj.shift_core_f_object_is_zero = true;
    co.object = &obj;
    core.q_world_f_core_last_psi = ivp_quatr_identity();
    core.q_world_f_core_next_psi = core.q_world_f_core_last_psi;
    core.pos_world_f_core_last_psi.k[0] = IVP_REAL(4.0);
    const int last = IVP_3D_SOLVER_MAX_STEPS_PER_PSI;
    const ivp_time_t t = (double)last / IVP_3D_SOLVER_STEPS_PER_SECOND;

    obj.object_movement_state = IVP_MT_NOT_SIM;
    mc_init(&mc, &co);
    IVP_ASSERT_TRUE(mc_calc_matrix_at(&mc, t, last) == &co.m_world_f_object);
    obj.object_movement_state = IVP_MT_MOVING;
    mc_init(&mc, &co);
    IVP_ASSERT_TRUE(mc_calc_matrix_at_now(&mc, 0.0, 0) == &co.m_world_f_object);
    ivp_transform_r_t *sample = mc_calc_matrix_at(&mc, t, last);
    IVP_ASSERT_TRUE(sample != &co.m_world_f_object);
    IVP_ASSERT_TRUE(sample->pos.k[0] == IVP_REAL(4.0));
    core.pos_world_f_core_last_psi.k[0] = IVP_REAL(9.0);
    IVP_ASSERT_TRUE(mc_calc_matrix_at(&mc, t, last)->pos.k[0] == IVP_REAL(4.0));
    mc_init(&mc, &co);
    IVP_ASSERT_TRUE(mc_calc_matrix_at(&mc, t, last)->pos.k[0] == IVP_REAL(9.0));
}

int main(void)
{
    IVP_REGISTER(matrix_cache_reinitialization_and_repeated_samples);
    IVP_REGISTER(matrix_cache_in_range_index);
    IVP_REGISTER(matrix_cache_negative_index_uses_first_slot);
    IVP_REGISTER(matrix_cache_large_index_uses_last_slot);
    IVP_RUN_ALL();
}

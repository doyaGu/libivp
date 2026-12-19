/* IVP_Core surface velocity shared by the core and the contact solver. */
#ifndef IVP_CORE_HOT_H
#define IVP_CORE_HOT_H

#include <ivp/dynamics/ivp_core.h>
#include "collision/ivp_lvec.h"
#include "math/ivp_x87.h"

static inline void ivp_core_surface_speed_impl(const ivp_core_t *core, const ivp_vec3f_t *point_cs,
                                               const ivp_vec3f_t *center_speed_ws,
                                               const ivp_vec3f_t *rot_speed_cs, ivp_vec3f_t *speed_out_ws)
{
#if IVP_X87_ARITHMETIC
    ivp_x87_surface_speed(&core->m_world_f_core_last_psi.rot, point_cs,
                          center_speed_ws, rot_speed_cs, speed_out_ws);
#else
    ivp_vec3f_t speed_cs;
    lvf_cross(&speed_cs, rot_speed_cs, point_cs);
    ivp_vec3f_t rotated_speed;
    lvm_vmult3_f(&core->m_world_f_core_last_psi, &speed_cs, &rotated_speed);
    lvf_add2(speed_out_ws, &rotated_speed, center_speed_ws);
#endif
}

#endif

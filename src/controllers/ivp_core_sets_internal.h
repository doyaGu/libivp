/* ivp_core_sets_internal.h -- active sets of cores and replaced cores
 *
 * Attaching, detaching and merging objects deletes the cores they leave.
 * Called for every global object listener while the core is still valid and
 * has its last object; listeners of other kinds are ignored. */
#ifndef IVP_CORE_SETS_INTERNAL_H
#define IVP_CORE_SETS_INTERNAL_H

#include <ivp/dynamics/ivp_core.h>
#include <ivp/events/ivp_listener_object.h>

void ivp_attacher_to_cores_core_replaced(ivp_listener_object_t *listener, ivp_core_t *core);
void ivp_forcefield_core_replaced(ivp_listener_object_t *listener, ivp_core_t *core);

#endif /* IVP_CORE_SETS_INTERNAL_H */

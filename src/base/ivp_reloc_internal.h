/* ivp_reloc_internal.h -- Thread-local relocatable arena base for pointer-keyed
 * internal hash tables.
 *
 * When a relocatable world arena binds its active range [base, base + capacity)
 * on the current thread, pointer-keyed hash tables (ivp_vhash_fast_index,
 * ivp_min_hash, ContactMap) hash arena-internal pointers by their canonical
 * offset (ptr - base) rather than their absolute virtual address.  That makes
 * hash bucket layouts and probe chains 100% invariant across cross-thread
 * snapshot restores into worlds mapped at different virtual addresses.
 *
 * When no relocatable arena is bound (base == 0), ivp_reloc_hash_key()
 * returns the pointer unchanged with a single predicted-not-taken branch.
 */
#ifndef IVP_RELOC_INTERNAL_H
#define IVP_RELOC_INTERNAL_H

#include <stddef.h>
#include <stdint.h>

#if defined(_MSC_VER)
#define IVP_RELOC_THREAD_LOCAL __declspec(thread)
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L && !defined(__STDC_NO_THREADS__)
#define IVP_RELOC_THREAD_LOCAL _Thread_local
#else
#define IVP_RELOC_THREAD_LOCAL __thread
#endif

extern IVP_RELOC_THREAD_LOCAL uintptr_t ivp_reloc_tls_base;
extern IVP_RELOC_THREAD_LOCAL size_t    ivp_reloc_tls_capacity;

typedef struct ivp_reloc_scope {
    uintptr_t prev_base;
    size_t    prev_capacity;
} ivp_reloc_scope_t;

static inline ivp_reloc_scope_t ivp_reloc_tls_push(uintptr_t base, size_t capacity)
{
    ivp_reloc_scope_t scope;
    scope.prev_base = ivp_reloc_tls_base;
    scope.prev_capacity = ivp_reloc_tls_capacity;
    ivp_reloc_tls_base = base;
    ivp_reloc_tls_capacity = capacity;
    return scope;
}

static inline void ivp_reloc_tls_pop(ivp_reloc_scope_t scope)
{
    ivp_reloc_tls_base = scope.prev_base;
    ivp_reloc_tls_capacity = scope.prev_capacity;
}

static inline uintptr_t ivp_reloc_hash_key(uintptr_t ptr)
{
    uintptr_t base = ivp_reloc_tls_base;
    if (base != 0u) {
        uintptr_t off = ptr - base;
        if (off < ivp_reloc_tls_capacity) {
            return off;
        }
    }
    return ptr;
}

#endif /* IVP_RELOC_INTERNAL_H */

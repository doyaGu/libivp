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

#include <ivp/base/ivp_allocator.h>

#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct ivp_no_reloc_span {
    size_t start; /* inclusive byte offset inside arena */
    size_t end;   /* exclusive byte offset inside arena */
} ivp_no_reloc_span_t;

static inline void *ivp_host_aligned64_alloc(size_t size)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    if (size > SIZE_MAX - align - sizeof(void *)) return NULL;
    const size_t total = size + align + sizeof(void *);
    unsigned char *raw = (unsigned char *)ivp_alloc(host, total);
    if (!raw) return NULL;
    const uintptr_t addr = (uintptr_t)(raw + sizeof(void *));
    const uintptr_t aligned = (addr + (align - 1u)) & ~(align - 1u);
    void **back = (void **)(aligned - sizeof(void *));
    *back = raw;
    memset((void *)aligned, 0, size);
    return (void *)aligned;
}

static inline void ivp_host_aligned64_free(void *ptr, size_t size)
{
    if (!ptr) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    void **back = (void **)((uintptr_t)ptr - sizeof(void *));
    ivp_free(host, *back, total);
}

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

/* ivp_world_arena.c -- Relocatable world arena & canonical 4 KiB atomic CoW
 * snapshot engine.
 *
 * Portable across macOS, Linux, Windows, and Emscripten/WASM, independent of
 * IVP_ENABLE_CHECKPOINTS.
 *
 * Relocation is conservative: capture has no type information, so every
 * aligned pointer-sized word whose value lies inside the live arena range is
 * taken for a pointer and rewritten when the image is restored at another
 * base.  A non-pointer word with such a value would be corrupted.  To make
 * that implausible, 64-bit arenas are reserved inside a relocation window:
 *
 *   base = (H << 32) | 0x80000000,  H in [0x4000, 0x7ffe]
 *
 * A word in range then has 0x0000 in its top 16 bits, the window index H in
 * bits 32..47 and a low half in [0x80000000, 0x80000000 + used).  As a double
 * it is subnormal; as two 32-bit fields it is an int32 near INT_MIN (or a float
 * of about -1e-38 or less) followed by exactly H.  Default OS placement gives
 * no such guarantee (macOS arm64 places mappings at 0x1xxxxxxxx, where the
 * high half is the integer 1), so images from arenas outside the window, from
 * arenas over 2 GiB and from 32-bit targets (where any word of a double can
 * collide) are restored only at their own base, where relocation is the
 * identity and therefore exact.
 */
#include "dynamics/ivp_world_arena.h"
#include "base/ivp_reloc_internal.h"

#include <ivp/base/ivp_assert.h>

#include <stdalign.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#elif !defined(__EMSCRIPTEN__)
#include <sys/mman.h>
#include <unistd.h>
#endif

#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define IVP_WORLD_ASAN 1
#endif
#endif
#if !defined(IVP_WORLD_ASAN) && defined(__SANITIZE_ADDRESS__)
#define IVP_WORLD_ASAN 1
#endif
#ifdef IVP_WORLD_ASAN
#include <sanitizer/asan_interface.h>
/* Captures read whole pages, freed and padding bytes included. */
#define ARENA_RAW_READ __attribute__((no_sanitize("address")))
#else
#define ARENA_RAW_READ
#endif

#if defined(__aarch64__) && UINTPTR_MAX == UINT64_MAX && !defined(IVP_WORLD_ASAN)
#include <arm_neon.h>
#define IVP_WORLD_USE_NEON 1
#endif

#define ARENA_ALIGN             16u
#define ARENA_SMALL_MAX         4096u
#define ARENA_SMALL_CLASSES     (ARENA_SMALL_MAX / ARENA_ALIGN)
#define ARENA_LARGE_GRANULE     4096u
#define ARENA_COMMIT_STEP       ((size_t)256u << 10)
#define ARENA_MIN_CAPACITY      ((size_t)256u << 10)
#if UINTPTR_MAX > UINT32_MAX
#define ARENA_DEFAULT_CAPACITY  ((size_t)16u << 20)
#else
#define ARENA_DEFAULT_CAPACITY  ((size_t)4u << 20)
#endif

#define WORLD_IMAGE_MAGIC       UINT64_C(0x495650574F524C44) /* "IVPWORLD" */
#define WORLD_IMAGE_VERSION     2u

/* Relocation window (64-bit only, see the file comment). */
#define RELOC_WINDOW_H_FIRST    0x4000u
#define RELOC_WINDOW_H_COUNT    0x3fffu  /* H in [0x4000, 0x7ffe] */
#define RELOC_WINDOW_H_START    0x1d3bu  /* first slot tried: H = 0x5d3b */
/* Successive tries step by a stride coprime to H_COUNT (3 * 43 * 127), so a
 * few tries sample the whole window: sanitizers and other runtimes reserve
 * large parts of it (ThreadSanitizer on macOS arm64 leaves about a fifth). */
#define RELOC_WINDOW_H_STRIDE   3869u    /* 53 * 73 */
#define RELOC_WINDOW_LOW        UINT64_C(0x80000000)
#define RELOC_WINDOW_MAX_CAP    ((size_t)1u << 31) /* low half stays below 2^32 */
#define RELOC_WINDOW_TRIES      64u

typedef struct world_arena_large {
    size_t size;
    struct world_arena_large *next;
} world_arena_large_t;

typedef struct world_arena_header {
    size_t top;
    void *small[ARENA_SMALL_CLASSES + 1u];
    world_arena_large_t *large;
} world_arena_header_t;

struct ivp_world_arena {
    unsigned char *base;
    size_t         capacity;
    size_t         committed;
    size_t         page_size;
    size_t         allocation_failures;
    bool           cross_base_safe;
#if defined(__EMSCRIPTEN__)
    void          *raw_backing;
    size_t         raw_backing_size;
#endif
};

static IVP_RELOC_THREAD_LOCAL ivp_world_arena_t *g_tls_arena = NULL;
static IVP_RELOC_THREAD_LOCAL void              *g_tls_world = NULL;

static size_t arena_round_up(size_t value, size_t granule)
{
    return (value + granule - 1u) / granule * granule;
}

static size_t arena_header_bytes(void)
{
    return arena_round_up(sizeof(world_arena_header_t), ARENA_ALIGN);
}

static world_arena_header_t *arena_header(const ivp_world_arena_t *arena)
{
    return (world_arena_header_t *)(void *)arena->base;
}

/* ── Portable 64-byte aligned host allocation for CoW pages ─────────────── */

static ivp_cow_page_t *cow_page_alloc(void)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = sizeof(ivp_cow_page_t) + align + sizeof(void *);
    unsigned char *raw = (unsigned char *)ivp_alloc(host, total);
    if (!raw) return NULL;
    uintptr_t addr = (uintptr_t)(raw + sizeof(void *));
    uintptr_t aligned = (addr + (align - 1u)) & ~(align - 1u);
    void **back = (void **)(aligned - sizeof(void *));
    *back = raw;
    return (ivp_cow_page_t *)aligned;
}

static void cow_page_free(ivp_cow_page_t *page)
{
    if (!page) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = sizeof(ivp_cow_page_t) + align + sizeof(void *);
    void **back = (void **)((uintptr_t)page - sizeof(void *));
    ivp_free(host, *back, total);
}

static void cow_page_retain(ivp_cow_page_t *page)
{
    atomic_fetch_add_explicit(&page->refcount, 1u, memory_order_relaxed);
}

static void cow_page_release(ivp_cow_page_t *page)
{
    if (!page) return;
    if (atomic_fetch_sub_explicit(&page->refcount, 1u, memory_order_acq_rel) == 1u) {
        cow_page_free(page);
    }
}

/* ── Bit & hash helpers ─────────────────────────────────────────────────── */

static inline unsigned arena_ctz64(uint64_t x)
{
#if defined(__GNUC__) || defined(__clang__)
    return (unsigned)__builtin_ctzll(x);
#elif defined(_MSC_VER) && defined(_M_X64)
    unsigned long idx = 0;
    _BitScanForward64(&idx, x);
    return (unsigned)idx;
#else
    unsigned n = 0u;
    while ((x & 1u) == 0u) {
        x >>= 1u;
        n++;
    }
    return n;
#endif
}

/* ── ASan-safe raw arena byte copy ──────────────────────────────────────── */

#ifdef IVP_WORLD_ASAN
ARENA_RAW_READ
static void arena_copy_out(unsigned char *dst, const unsigned char *src, size_t size)
{
    const volatile unsigned char *from = src;
    for (size_t i = 0; i < size; ++i) {
        dst[i] = from[i];
    }
}
#else
static void arena_copy_out(unsigned char *dst, const unsigned char *src, size_t size)
{
    memcpy(dst, src, size);
}
#endif

/* ── OS virtual memory backend ──────────────────────────────────────────── */

static size_t arena_os_page_size(void)
{
#if defined(_WIN32)
    SYSTEM_INFO info;
    GetSystemInfo(&info);
    return info.dwPageSize > 0 ? (size_t)info.dwPageSize : 4096u;
#elif defined(__EMSCRIPTEN__)
    return 4096u;
#else
    long page = sysconf(_SC_PAGESIZE);
    return page > 0 ? (size_t)page : 4096u;
#endif
}

#if UINTPTR_MAX > UINT32_MAX && !defined(__EMSCRIPTEN__)
#define IVP_WORLD_RELOC_WINDOW 1

/* Next window slot to try; shared by all threads so concurrent arenas walk
 * different addresses.  Occupied slots are skipped by the OS refusing them. */
static atomic_uint_fast32_t g_reloc_window_next = 0u;

static uintptr_t reloc_window_candidate(void)
{
    const uint_fast32_t k =
        atomic_fetch_add_explicit(&g_reloc_window_next, 1u, memory_order_relaxed);
    const uint64_t h = RELOC_WINDOW_H_FIRST +
                       (RELOC_WINDOW_H_START + (uint64_t)k * RELOC_WINDOW_H_STRIDE) %
                           RELOC_WINDOW_H_COUNT;
    return (uintptr_t)((h << 32) | RELOC_WINDOW_LOW);
}

/* Reserve at window addresses; true when one was granted. */
static bool arena_reserve_in_window(ivp_world_arena_t *arena, size_t capacity)
{
    if (capacity > RELOC_WINDOW_MAX_CAP) return false;
    for (unsigned attempt = 0; attempt < RELOC_WINDOW_TRIES; ++attempt) {
        void *hint = (void *)reloc_window_candidate();
#if defined(_WIN32)
        void *p = VirtualAlloc(hint, capacity, MEM_RESERVE, PAGE_NOACCESS);
        if (p == hint) {
            arena->base = (unsigned char *)p;
            return true;
        }
        if (p) VirtualFree(p, 0, MEM_RELEASE);
#else
        int flags = MAP_PRIVATE | MAP_ANON;
#ifdef MAP_NORESERVE
        flags |= MAP_NORESERVE;
#endif
        /* A hint, not MAP_FIXED: the OS never replaces an existing mapping
         * and returns another address when the slot is taken. */
        void *p = mmap(hint, capacity, PROT_NONE, flags, -1, 0);
        if (p == hint) {
            arena->base = (unsigned char *)p;
            return true;
        }
        if (p != MAP_FAILED) munmap(p, capacity);
#endif
    }
    return false;
}
#endif

static bool arena_reserve(ivp_world_arena_t *arena, size_t capacity)
{
    arena->cross_base_safe = false;
#ifdef IVP_WORLD_RELOC_WINDOW
    if (arena_reserve_in_window(arena, capacity)) {
        arena->cross_base_safe = true;
        return true;
    }
#endif
#if defined(_WIN32)
    arena->base = (unsigned char *)VirtualAlloc(NULL, capacity, MEM_RESERVE,
                                                PAGE_NOACCESS);
    return arena->base != NULL;
#elif defined(__EMSCRIPTEN__)
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t total = capacity + IVP_COW_PAGE_SIZE;
    void *raw = ivp_alloc(host, total);
    if (!raw) return false;
    uintptr_t addr = ((uintptr_t)raw + (IVP_COW_PAGE_SIZE - 1u)) &
                     ~(uintptr_t)(IVP_COW_PAGE_SIZE - 1u);
    arena->raw_backing = raw;
    arena->raw_backing_size = total;
    arena->base = (unsigned char *)addr;
    arena->committed = capacity;
    return true;
#else
    int flags = MAP_PRIVATE | MAP_ANON;
#ifdef MAP_NORESERVE
    flags |= MAP_NORESERVE;
#endif
    void *p = mmap(NULL, capacity, PROT_NONE, flags, -1, 0);
    if (p == MAP_FAILED) return false;
    arena->base = (unsigned char *)p;
    return true;
#endif
}

static bool arena_commit(ivp_world_arena_t *arena, size_t end)
{
    if (end <= arena->committed) return true;
    if (end > arena->capacity) return false;
#if defined(__EMSCRIPTEN__)
    (void)arena;
    return false;
#else
    size_t target = arena->committed + ARENA_COMMIT_STEP;
    if (target < end) target = end;
    target = arena_round_up(target, arena->page_size);
    if (target > arena->capacity) target = arena->capacity;
    size_t len = target - arena->committed;
    unsigned char *start = arena->base + arena->committed;
#if defined(_WIN32)
    if (!VirtualAlloc(start, len, MEM_COMMIT, PAGE_READWRITE)) return false;
#else
    if (mprotect(start, len, PROT_READ | PROT_WRITE) != 0) return false;
#endif
    arena->committed = target;
    return true;
#endif
}

static void arena_release_backing(ivp_world_arena_t *arena)
{
    if (!arena->base) return;
#if defined(_WIN32)
    VirtualFree(arena->base, 0, MEM_RELEASE);
#elif defined(__EMSCRIPTEN__)
    ivp_free(ivp_default_allocator(), arena->raw_backing, arena->raw_backing_size);
    arena->raw_backing = NULL;
    arena->raw_backing_size = 0u;
#else
    munmap(arena->base, arena->capacity);
#endif
    arena->base = NULL;
}

/* ── Arena allocator (stateless global vtable + TLS active arena) ───────── */

static size_t arena_block_size(size_t size)
{
    if (size == 0u) size = 1u;
    return size <= ARENA_SMALL_MAX ? arena_round_up(size, ARENA_ALIGN)
                                   : arena_round_up(size, ARENA_LARGE_GRANULE);
}

/* count_failure: false only for callers that handle a NULL result
 * themselves, so allocation_failures keeps meaning "an allocation that the
 * engine could not report failed". */
static void *arena_alloc(ivp_world_arena_t *arena, size_t size, bool count_failure)
{
    if (!arena) return NULL;
    if (size > arena->capacity) {
        if (count_failure) arena->allocation_failures++;
        return NULL;
    }
    size_t block = arena_block_size(size);
    world_arena_header_t *hdr = arena_header(arena);
    void *ptr = NULL;
    if (block <= ARENA_SMALL_MAX) {
        void **head = &hdr->small[block / ARENA_ALIGN];
        if (*head) {
            ptr = *head;
            *head = *(void **)ptr;
        }
    } else {
        for (world_arena_large_t **link = &hdr->large; *link; link = &(*link)->next) {
            if ((*link)->size == block) {
                world_arena_large_t *found = *link;
                *link = found->next;
                ptr = found;
                break;
            }
        }
    }
    if (!ptr) {
        if (block > arena->capacity - hdr->top || !arena_commit(arena, hdr->top + block)) {
            if (count_failure) arena->allocation_failures++;
            return NULL;
        }
        ptr = arena->base + hdr->top;
        hdr->top += block;
    }
#ifdef IVP_WORLD_ASAN
    ASAN_UNPOISON_MEMORY_REGION(ptr, block);
#endif
    memset(ptr, 0, block);
    return ptr;
}

static void *arena_alloc_cb(size_t size, void *ctx)
{
    (void)ctx;
    return arena_alloc(g_tls_arena, size, true);
}

void *ivp_world_arena_try_alloc(size_t size)
{
    return arena_alloc(g_tls_arena, size, false);
}

static void arena_free_cb(void *ptr, size_t size, void *ctx)
{
    (void)ctx;
    if (!ptr) return;
    ivp_world_arena_t *arena = g_tls_arena;
    if (!arena) return;
    size_t block = arena_block_size(size);
#ifdef IVP_WORLD_ASAN
    ASAN_UNPOISON_MEMORY_REGION(ptr, block);
#endif
    world_arena_header_t *hdr = arena_header(arena);
    if (block <= ARENA_SMALL_MAX) {
        void **head = &hdr->small[block / ARENA_ALIGN];
        *(void **)ptr = *head;
        if (block > sizeof(void *)) {
            memset((unsigned char *)ptr + sizeof(void *), 0, block - sizeof(void *));
        }
        *head = ptr;
    } else {
        world_arena_large_t *fb = (world_arena_large_t *)ptr;
        fb->size = block;
        fb->next = hdr->large;
        if (block > sizeof(*fb)) {
            memset((unsigned char *)ptr + sizeof(*fb), 0, block - sizeof(*fb));
        }
        hdr->large = fb;
    }
}

static void *arena_realloc_cb(void *ptr, size_t old_size, size_t new_size, void *ctx)
{
    if (!ptr) return arena_alloc_cb(new_size, ctx);
    ivp_world_arena_t *arena = g_tls_arena;
    if (!arena) return NULL;
    if (new_size > arena->capacity) {
        arena->allocation_failures++;
        return NULL;
    }
    if (arena_block_size(old_size) == arena_block_size(new_size)) {
        if (new_size > old_size) {
            memset((unsigned char *)ptr + old_size, 0, new_size - old_size);
        }
        return ptr;
    }
    void *grown = arena_alloc_cb(new_size, ctx);
    if (!grown) return NULL;
    memcpy(grown, ptr, old_size < new_size ? old_size : new_size);
    arena_free_cb(ptr, old_size, ctx);
    return grown;
}

static const ivp_allocator_t g_world_allocator = {
    arena_alloc_cb,
    arena_realloc_cb,
    arena_free_cb,
    NULL
};

const ivp_allocator_t *ivp_world_global_allocator(void)
{
    return &g_world_allocator;
}

ivp_world_arena_scope_t ivp_world_arena_tls_enter(ivp_world_arena_t *arena, void *world)
{
    ivp_world_arena_scope_t scope;
    scope.prev_arena = g_tls_arena;
    scope.prev_world = g_tls_world;
    g_tls_arena = arena;
    g_tls_world = world;
    ivp_reloc_scope_t r = ivp_reloc_tls_push(
        arena ? (uintptr_t)arena->base : 0u,
        arena ? arena->capacity : 0u);
    scope.prev_reloc_base = r.prev_base;
    scope.prev_reloc_cap = r.prev_capacity;
    return scope;
}

void ivp_world_arena_tls_leave(ivp_world_arena_scope_t scope)
{
    ivp_reloc_scope_t r;
    r.prev_base = scope.prev_reloc_base;
    r.prev_capacity = scope.prev_reloc_cap;
    ivp_reloc_tls_pop(r);
    g_tls_arena = scope.prev_arena;
    g_tls_world = scope.prev_world;
}

void *ivp_world_arena_tls_world(void)
{
    return g_tls_world;
}

/* ── Arena lifecycle ────────────────────────────────────────────────────── */

ivp_world_arena_t *ivp_world_arena_create(size_t capacity, ivp_result_t *result)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_world_arena_t *arena = (ivp_world_arena_t *)ivp_alloc(host, sizeof(*arena));
    if (!arena) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(arena, 0, sizeof(*arena));
    arena->page_size = arena_os_page_size();
    if (arena->page_size < IVP_COW_PAGE_SIZE) {
        arena->page_size = IVP_COW_PAGE_SIZE;
    }
    size_t req = capacity ? capacity : ARENA_DEFAULT_CAPACITY;
    if (req < ARENA_MIN_CAPACITY) req = ARENA_MIN_CAPACITY;
    arena->capacity = arena_round_up(req, arena->page_size);

    size_t hdr_size = arena_header_bytes();
    if (!arena_reserve(arena, arena->capacity) ||
        hdr_size > arena->capacity ||
        !arena_commit(arena, hdr_size)) {
        arena_release_backing(arena);
        ivp_free(host, arena, sizeof(*arena));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(arena->base, 0, hdr_size);
    arena_header(arena)->top = hdr_size;
    ivp_result_set(result, IVP_OK);
    return arena;
}

void ivp_world_arena_destroy(ivp_world_arena_t *arena)
{
    if (!arena) return;
    arena_release_backing(arena);
    ivp_free(ivp_default_allocator(), arena, sizeof(*arena));
}

unsigned char *ivp_world_arena_base(const ivp_world_arena_t *arena)
{
    return arena ? arena->base : NULL;
}

bool ivp_world_arena_cross_base_safe(const ivp_world_arena_t *arena)
{
    return arena ? arena->cross_base_safe : false;
}

size_t ivp_world_arena_capacity(const ivp_world_arena_t *arena)
{
    return arena ? arena->capacity : 0u;
}

size_t ivp_world_arena_used(const ivp_world_arena_t *arena)
{
    return arena ? arena_header(arena)->top : 0u;
}

size_t ivp_world_arena_failures(const ivp_world_arena_t *arena)
{
    return arena ? arena->allocation_failures : 0u;
}

size_t ivp_world_arena_header_size(void)
{
    return arena_header_bytes();
}

/* ── Canonical 4 KiB block-level atomic CoW capture & restore ───────────── */

static bool offset_in_no_reloc(size_t byte_off,
                               const ivp_no_reloc_span_t *spans,
                               size_t count)
{
    const size_t word_end = byte_off + sizeof(uintptr_t);
    for (size_t i = 0; i < count; ++i) {
        if (byte_off < spans[i].end && word_end > spans[i].start) {
            return true;
        }
    }
    return false;
}

static bool page_overlaps_no_reloc(size_t page_off, size_t page_end,
                                   const ivp_no_reloc_span_t *spans,
                                   size_t count)
{
    for (size_t s = 0; s < count; ++s) {
        if (page_off < spans[s].end && page_end > spans[s].start) {
            return true;
        }
    }
    return false;
}

/* Whether canonicalizing the full live page at raw would give exactly the
 * parent page, data and relocation mask, for a page no no-reloc span
 * overlaps.  One read of each, no copy: most pages of a capture are
 * unchanged, and this is what they cost. */
ARENA_RAW_READ
static bool arena_page_matches(const unsigned char *raw,
                               const ivp_cow_page_t *parent,
                               uintptr_t rel_base, uintptr_t rel_span,
                               uintptr_t base_u)
{
    enum { WORDS = IVP_COW_PAGE_SIZE / sizeof(uintptr_t) };
    for (size_t blk = 0; blk < IVP_COW_MASK_WORDS; ++blk) {
        uint64_t bits = 0u;
        uintptr_t diff = 0u;
        for (size_t i = 0; i < 64u && blk * 64u + i < WORDS; ++i) {
            const size_t w = blk * 64u + i;
            uintptr_t val, want;
            memcpy(&val, raw + w * sizeof(uintptr_t), sizeof(val));
            memcpy(&want, parent->data + w * sizeof(uintptr_t), sizeof(want));
            const uintptr_t is_ptr = (uintptr_t)((val - rel_base) <= rel_span);
            bits |= (uint64_t)is_ptr << i;
            diff |= (val - (base_u & (0u - is_ptr))) ^ want;
        }
        if (diff != 0u || bits != parent->reloc_mask[blk]) return false;
    }
    return true;
}

static void arena_canonicalize_page(const ivp_world_arena_t *arena,
                                    size_t page_idx,
                                    size_t used,
                                    size_t hdr_size,
                                    const ivp_no_reloc_span_t *no_reloc,
                                    size_t no_reloc_count,
                                    unsigned char canon[IVP_COW_PAGE_SIZE],
                                    uint64_t mask[IVP_COW_MASK_WORDS])
{
    const uintptr_t base_u = (uintptr_t)arena->base;
    const size_t page_off = page_idx * IVP_COW_PAGE_SIZE;
    const size_t rem = used - page_off;
    const size_t chunk = rem < IVP_COW_PAGE_SIZE ? rem : IVP_COW_PAGE_SIZE;

    arena_copy_out(canon, arena->base + page_off, chunk);
    if (chunk < IVP_COW_PAGE_SIZE) {
        memset(canon + chunk, 0, IVP_COW_PAGE_SIZE - chunk);
    }
    memset(mask, 0, IVP_COW_MASK_WORDS * sizeof(uint64_t));

    const bool page_has_no_reloc =
        page_overlaps_no_reloc(page_off, page_off + chunk, no_reloc, no_reloc_count);

    const size_t word_count = chunk / sizeof(uintptr_t);
    const uintptr_t rel_span = (uintptr_t)(used - hdr_size);
    const uintptr_t rel_base = base_u + (uintptr_t)hdr_size;
    if (!page_has_no_reloc) {
        size_t w = 0u;
#ifdef IVP_WORLD_USE_NEON
        const uint64x2_t v_rbase = vdupq_n_u64((uint64_t)rel_base);
        const uint64x2_t v_rspan = vdupq_n_u64((uint64_t)rel_span);
        const uint64x2_t v_base = vdupq_n_u64((uint64_t)base_u);
        for (; w + 4u <= word_count; w += 4u) {
            uint64_t *wp = (uint64_t *)(void *)(canon + w * 8u);
            uint64x2_t v0 = vld1q_u64(wp);
            uint64x2_t v1 = vld1q_u64(wp + 2u);
            uint64x2_t m0 = vcleq_u64(vsubq_u64(v0, v_rbase), v_rspan);
            uint64x2_t m1 = vcleq_u64(vsubq_u64(v1, v_rbase), v_rspan);
            uint64x2_t any = vorrq_u64(m0, m1);
            if ((vgetq_lane_u64(any, 0) | vgetq_lane_u64(any, 1)) == 0u) {
                continue;
            }
            uint64_t h0 = vgetq_lane_u64(m0, 0);
            uint64_t h1 = vgetq_lane_u64(m0, 1);
            uint64_t h2 = vgetq_lane_u64(m1, 0);
            uint64_t h3 = vgetq_lane_u64(m1, 1);
            if (h0 | h1) {
                vst1q_u64(wp, vbslq_u64(m0, vsubq_u64(v0, v_base), v0));
                if (h0) mask[w >> 6u] |= (UINT64_C(1) << (w & 63u));
                if (h1) mask[(w + 1u) >> 6u] |= (UINT64_C(1) << ((w + 1u) & 63u));
            }
            if (h2 | h3) {
                vst1q_u64(wp + 2u, vbslq_u64(m1, vsubq_u64(v1, v_base), v1));
                if (h2) mask[(w + 2u) >> 6u] |= (UINT64_C(1) << ((w + 2u) & 63u));
                if (h3) mask[(w + 3u) >> 6u] |= (UINT64_C(1) << ((w + 3u) & 63u));
            }
        }
#endif
        for (; w < word_count; ++w) {
            const size_t w_off = w * sizeof(uintptr_t);
            uintptr_t val;
            memcpy(&val, canon + w_off, sizeof(val));
            if ((val - rel_base) <= rel_span) {
                uintptr_t rel = val - base_u;
                memcpy(canon + w_off, &rel, sizeof(rel));
                mask[w >> 6u] |= (UINT64_C(1) << (w & 63u));
            }
        }
    } else {
        for (size_t w = 0; w < word_count; ++w) {
            const size_t w_off = w * sizeof(uintptr_t);
            if (offset_in_no_reloc(page_off + w_off, no_reloc, no_reloc_count)) {
                continue;
            }
            uintptr_t val;
            memcpy(&val, canon + w_off, sizeof(val));
            if ((val - rel_base) <= rel_span) {
                uintptr_t rel = val - base_u;
                memcpy(canon + w_off, &rel, sizeof(rel));
                mask[w >> 6u] |= (UINT64_C(1) << (w & 63u));
            }
        }
    }
}

ivp_result_t ivp_world_arena_capture(const ivp_world_arena_t *arena,
                                     const ivp_world_image_t *parent,
                                     const ivp_no_reloc_span_t *no_reloc,
                                     size_t no_reloc_count,
                                     ivp_world_image_t *out_image)
{
    if (!arena || !out_image) return IVP_ERR_INVALID_ARG;
    memset(out_image, 0, sizeof(*out_image));

    const size_t used = arena_header(arena)->top;
    const size_t hdr_size = arena_header_bytes();
    if (used < hdr_size || used > arena->committed || (used % ARENA_ALIGN) != 0u) {
        return IVP_ERR_INVALID_ARG;
    }

    const size_t page_count =
        (used + (IVP_COW_PAGE_SIZE - 1u)) / IVP_COW_PAGE_SIZE;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_cow_page_t **pages = (ivp_cow_page_t **)ivp_alloc(
        host, page_count * sizeof(*pages));
    if (!pages) return IVP_ERR_OUT_OF_MEMORY;
    memset(pages, 0, page_count * sizeof(*pages));

    const uintptr_t base_u = (uintptr_t)arena->base;
    size_t shared = 0u;
    size_t unique_bytes = 0u;

    _Alignas(64) unsigned char canon[IVP_COW_PAGE_SIZE];
    uint64_t mask[IVP_COW_MASK_WORDS];

    const uintptr_t rel_span = (uintptr_t)(used - hdr_size);
    const uintptr_t rel_base = base_u + (uintptr_t)hdr_size;
    for (size_t p = 0; p < page_count; ++p) {
        const size_t page_off = p * IVP_COW_PAGE_SIZE;
        ivp_cow_page_t *pp = (parent && p < parent->page_count) ? parent->pages[p] : NULL;
        if (pp && used - page_off >= IVP_COW_PAGE_SIZE &&
            !page_overlaps_no_reloc(page_off, page_off + IVP_COW_PAGE_SIZE,
                                    no_reloc, no_reloc_count) &&
            arena_page_matches(arena->base + page_off, pp, rel_base, rel_span, base_u)) {
            cow_page_retain(pp);
            pages[p] = pp;
            shared++;
            continue;
        }

        arena_canonicalize_page(arena, p, used, hdr_size,
                                no_reloc, no_reloc_count, canon, mask);

        if (pp) {
            if (memcmp(pp->reloc_mask, mask, sizeof(mask)) == 0 &&
                memcmp(pp->data, canon, IVP_COW_PAGE_SIZE) == 0) {
                cow_page_retain(pp);
                pages[p] = pp;
                shared++;
                continue;
            }
        }

        ivp_cow_page_t *fresh = cow_page_alloc();
        if (!fresh) {
            for (size_t k = 0; k < p; ++k) {
                cow_page_release(pages[k]);
            }
            ivp_free(host, pages, page_count * sizeof(*pages));
            return IVP_ERR_OUT_OF_MEMORY;
        }
        atomic_init(&fresh->refcount, 1u);
        memcpy(fresh->reloc_mask, mask, sizeof(mask));
        memcpy(fresh->data, canon, IVP_COW_PAGE_SIZE);
        pages[p] = fresh;
        unique_bytes += IVP_COW_PAGE_SIZE;
    }

    out_image->magic = WORLD_IMAGE_MAGIC;
    out_image->version = WORLD_IMAGE_VERSION;
    out_image->ptr_size = (uint32_t)sizeof(uintptr_t);
    out_image->source_base = base_u;
    out_image->cross_base_safe = arena->cross_base_safe ? 1u : 0u;
    out_image->used_bytes = used;
    out_image->page_count = page_count;
    out_image->shared_pages = shared;
    out_image->unique_bytes = unique_bytes;
    out_image->pages = pages;
    return IVP_OK;
}

ivp_result_t ivp_world_arena_validate_image(const ivp_world_arena_t *arena,
                                            const ivp_world_image_t *image)
{
    if (!arena || !image) return IVP_ERR_INVALID_ARG;
    const size_t hdr_size = arena_header_bytes();
    if (image->magic != WORLD_IMAGE_MAGIC ||
        image->version != WORLD_IMAGE_VERSION ||
        image->ptr_size != (uint32_t)sizeof(uintptr_t) ||
        image->used_bytes < hdr_size ||
        (image->used_bytes % ARENA_ALIGN) != 0u ||
        image->pages == NULL) {
        return IVP_ERR_INVALID_ARG;
    }
    if (image->used_bytes > arena->capacity) {
        return IVP_ERR_CAPACITY_EXCEEDED;
    }
    /* At another base, words flagged as pointers are rewritten: refuse
     * unless the source base made false positives implausible. */
    if (image->source_base != (uintptr_t)arena->base && !image->cross_base_safe) {
        return IVP_ERR_INVALID_STATE;
    }
    const size_t expected_pages =
        (image->used_bytes + (IVP_COW_PAGE_SIZE - 1u)) / IVP_COW_PAGE_SIZE;
    if (image->page_count != expected_pages) {
        return IVP_ERR_INVALID_ARG;
    }
    for (size_t p = 0; p < image->page_count; ++p) {
        if (!image->pages[p]) return IVP_ERR_INVALID_ARG;
    }
    size_t hdr_top = 0u;
    memcpy(&hdr_top,
           image->pages[0]->data + offsetof(world_arena_header_t, top),
           sizeof(hdr_top));
    if (hdr_top != image->used_bytes) {
        return IVP_ERR_INVALID_ARG;
    }
    return IVP_OK;
}

ivp_result_t ivp_world_arena_prepare_restore(ivp_world_arena_t *arena,
                                             const ivp_world_image_t *image)
{
    ivp_result_t valid = ivp_world_arena_validate_image(arena, image);
    if (valid != IVP_OK) return valid;

    if (!arena_commit(arena, image->used_bytes)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
    return IVP_OK;
}

bool ivp_world_arena_matches(const ivp_world_arena_t *arena,
                             const ivp_world_image_t *image,
                             const ivp_no_reloc_span_t *no_reloc,
                             size_t no_reloc_count)
{
    if (ivp_world_arena_validate_image(arena, image) != IVP_OK) {
        return false;
    }
    const size_t used = arena_header(arena)->top;
    const size_t hdr_size = arena_header_bytes();
    if (used != image->used_bytes || used < hdr_size || used > arena->committed) {
        return false;
    }

    _Alignas(64) unsigned char canon[IVP_COW_PAGE_SIZE];
    uint64_t mask[IVP_COW_MASK_WORDS];
    for (size_t p = 0; p < image->page_count; ++p) {
        arena_canonicalize_page(arena, p, used, hdr_size,
                                no_reloc, no_reloc_count, canon, mask);
        const ivp_cow_page_t *page = image->pages[p];
        if (memcmp(page->reloc_mask, mask, sizeof(mask)) != 0 ||
            memcmp(page->data, canon, IVP_COW_PAGE_SIZE) != 0) {
            return false;
        }
    }
    return true;
}

ivp_result_t ivp_world_arena_restore(ivp_world_arena_t *arena,
                                     const ivp_world_image_t *image)
{
    ivp_result_t prep = ivp_world_arena_prepare_restore(arena, image);
    if (prep != IVP_OK) return prep;

#ifdef IVP_WORLD_ASAN
    const size_t old_top = arena_header(arena)->top;
    const size_t span = old_top > image->used_bytes ? old_top : image->used_bytes;
    ASAN_UNPOISON_MEMORY_REGION(arena->base, span);
#endif

    const uintptr_t base_dst = (uintptr_t)arena->base;
    const size_t used = image->used_bytes;

    for (size_t p = 0; p < image->page_count; ++p) {
        const ivp_cow_page_t *page = image->pages[p];
        const size_t page_off = p * IVP_COW_PAGE_SIZE;
        const size_t rem = used - page_off;
        const size_t chunk = rem < IVP_COW_PAGE_SIZE ? rem : IVP_COW_PAGE_SIZE;
        unsigned char *dst = arena->base + page_off;

        memcpy(dst, page->data, chunk);

        for (size_t mw = 0; mw < IVP_COW_MASK_WORDS; ++mw) {
            uint64_t bits = page->reloc_mask[mw];
            while (bits != 0u) {
                unsigned bit = arena_ctz64(bits);
                bits &= bits - 1u;
                size_t w_off = (mw * 64u + bit) * sizeof(uintptr_t);
                if (w_off + sizeof(uintptr_t) > chunk) continue;
                uintptr_t off;
                memcpy(&off, dst + w_off, sizeof(off));
                uintptr_t ptr = base_dst + off;
                memcpy(dst + w_off, &ptr, sizeof(ptr));
            }
        }
    }

    return IVP_OK;
}

void ivp_world_image_destroy(ivp_world_image_t *image)
{
    if (!image) return;
    if (image->pages) {
        for (size_t p = 0; p < image->page_count; ++p) {
            cow_page_release(image->pages[p]);
        }
        ivp_free(ivp_default_allocator(), image->pages,
                 image->page_count * sizeof(*image->pages));
    }
    memset(image, 0, sizeof(*image));
}

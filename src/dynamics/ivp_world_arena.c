/* ivp_world_arena.c -- Relocatable world arena & 4 KiB atomic CoW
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

#ifdef IVP_WORLD_LZ4
#include <lz4.h>
#endif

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
#define WORLD_IMAGE_VERSION     3u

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
    unsigned char *decoded;
    size_t         decoded_capacity;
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
    if (granule == 0u || value > SIZE_MAX - (granule - 1u)) return 0u;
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

_Static_assert(IVP_COW_PAGE_SIZE <= UINT16_MAX, "page size must fit stored length");

static void cow_page_free(ivp_cow_page_t *page)
{
    ivp_free(ivp_default_allocator(), page, ivp_cow_page_bytes(page->stored));
}

static void cow_page_retain(ivp_cow_page_t *page)
{
    atomic_fetch_add_explicit(&page->refcount, 1u, memory_order_relaxed);
}

/* Every new page owns exactly one reference to its optional flat basis. */
static ivp_cow_page_t *cow_page_create(size_t stored, uint16_t decoded,
                                        uintptr_t base, ivp_cow_page_t *basis)
{
    ivp_cow_page_t *page = ivp_alloc(ivp_default_allocator(), ivp_cow_page_bytes(stored));
    if (!page) return NULL;
    atomic_init(&page->refcount, 1u);
    page->base = base;
    page->stored = (uint16_t)stored;
    page->decoded = decoded;
    page->basis = basis;
    if (basis) cow_page_retain(basis);
    return page;
}

static void cow_page_release(ivp_cow_page_t *page)
{
    while (page && atomic_fetch_sub_explicit(&page->refcount, 1u, memory_order_acq_rel) == 1u) {
        ivp_cow_page_t *basis = page->basis;
        cow_page_free(page);
        page = basis;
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
#if defined(_MSC_VER) && !defined(__clang__)
__declspec(no_sanitize_address)
#else
__attribute__((no_sanitize("address")))
#endif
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
    if (capacity > SIZE_MAX - IVP_COW_PAGE_SIZE) return false;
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
    size_t target = arena->committed <= arena->capacity - ARENA_COMMIT_STEP
                        ? arena->committed + ARENA_COMMIT_STEP
                        : arena->capacity;
    if (target < end) target = end;
    size_t rounded = arena_round_up(target, arena->page_size);
    target = (rounded == 0u || rounded > arena->capacity) ? arena->capacity : rounded;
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
    if (arena->capacity == 0u ||
        !arena_reserve(arena, arena->capacity) ||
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
    if (arena->decoded) ivp_free(ivp_default_allocator(), arena->decoded, arena->decoded_capacity);
    ivp_free(ivp_default_allocator(), arena, sizeof(*arena));
}

size_t ivp_world_arena_scratch_bytes(const ivp_world_arena_t *arena)
{
    return arena->decoded_capacity;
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

/* ── Relocatable 4 KiB block-level atomic CoW capture & restore ───────────── */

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

_Static_assert(IVP_COW_WORDS_PER_PAGE % 64u == 0u, "only scan full mask blocks");

/* One 64-bit bitmap per 512 bytes followed by the changed 8-byte words,
 * in increasing address order. The basis is always flat and in the same
 * address space as the encoded bytes. A child has its own relocation mask:
 * even equal bytes may change meaning when the arena grows. */
enum { PATCH_GROUPS = IVP_COW_PAGE_SIZE / 512u, PATCH_HEADER = PATCH_GROUPS * 8u };

#ifdef IVP_COMPACT_WORLD_PAGES
static size_t pack_words(unsigned char *packed, const unsigned char *raw,
                         const ivp_cow_page_t *basis, uintptr_t lo, uintptr_t span,
                         uint64_t *reloc)
{
    size_t cursor = PATCH_HEADER;
    for (size_t g = 0; g < PATCH_GROUPS; ++g) {
        const size_t at = g * 512u;
        uint64_t mask = 0;
#ifdef IVP_WORLD_USE_NEON
        /* Reuse each pair of loads for both the sparse payload and
         * pointer classification. Never reuse a partial mask on overflow. */
        uint64x2_t addresses = vdupq_n_u64(0);
        uint64x2_t bits = vdupq_n_u64(0);
        uint64x2_t weight = {1, 2};
        for (unsigned i = 0; i < 64u; i += 2u) {
            uint64x2_t a, b = vdupq_n_u64(0);
            memcpy(&a, raw + at + i * 8u, sizeof(a));
            if (basis) memcpy(&b, basis->data + at + i * 8u, sizeof(b));
            const uint64x2_t hit = vcleq_u64(vsubq_u64(a, vdupq_n_u64(lo)), vdupq_n_u64(span));
            addresses = vorrq_u64(addresses, vandq_u64(weight, hit));
            bits = vorrq_u64(bits, vbicq_u64(weight, vceqq_u64(a, b)));
            weight = vshlq_n_u64(weight, 2);
        }
        mask = vaddvq_u64(bits);
        reloc[g] = vaddvq_u64(addresses);
#else
        (void)lo;
        (void)span;
        (void)reloc;
        for (unsigned i = 0; i < 64u; ++i) {
            uint64_t a, b = 0;
            memcpy(&a, raw + at + i * 8u, 8u);
            if (basis) memcpy(&b, basis->data + at + i * 8u, 8u);
            if (a != b) mask |= UINT64_C(1) << i;
        }
#endif
        for (uint64_t pending = mask; pending; pending &= pending - 1u) {
            if (cursor >= IVP_COW_PAGE_SIZE - 8u) return IVP_COW_PAGE_SIZE;
            memcpy(packed + cursor, raw + at + arena_ctz64(pending) * 8u, 8u);
            cursor += 8u;
        }
        memcpy(packed + g * 8u, &mask, 8u);
    }
    return cursor;
}
#endif

static bool patch_valid(const unsigned char *data, size_t size)
{
    size_t bytes = PATCH_HEADER;
    for (size_t g = 0; g < PATCH_GROUPS; ++g) {
        uint64_t mask;
        memcpy(&mask, data + g * 8u, 8u);
#if defined(__GNUC__) || defined(__clang__)
        bytes += (size_t)__builtin_popcountll(mask) * 8u;
#else
        while (mask) {
            bytes += 8u;
            mask &= mask - 1u;
        }
#endif
    }
    return bytes == size;
}

static bool page_valid(const ivp_cow_page_t *page)
{
    if (!page) return false;
#ifndef IVP_WORLD_LZ4
    if (page->decoded) return false;
#endif
    const size_t length = page->decoded ? page->decoded : page->stored;
    if (page->decoded && (!page->stored || page->stored >= length)) return false;
    if (length == IVP_COW_PAGE_SIZE) return !page->basis;
    if (length < PATCH_HEADER || length > IVP_COW_PAGE_SIZE || length % 8u ||
        (page->basis && (page->basis->base != page->base || page->basis->decoded ||
                         page->basis->stored != IVP_COW_PAGE_SIZE))) return false;
    return page->decoded || patch_valid(page->data, length);
}

static void copy_words(unsigned char *dst, const ivp_cow_page_t *page,
                       const unsigned char *data, size_t chunk)
{
    if (page->basis) memcpy(dst, page->basis->data, chunk);
    else memset(dst, 0, chunk);
    size_t cursor = PATCH_HEADER;
    for (size_t g = 0; g < PATCH_GROUPS; ++g) {
        uint64_t mask;
        memcpy(&mask, data + g * 8u, 8u);
        /* The tail may include zero-fill deltas past the live watermark.
         * Clip the final bitmap once, before scattering any words. */
        const size_t start = g * 512u;
        if (start >= chunk) break;
        if (chunk - start < 512u)
            mask &= (UINT64_C(1) << ((chunk - start) / 8u)) - 1u;
        while (mask) {
            memcpy(dst + start + arena_ctz64(mask) * 8u, data + cursor, 8u);
            cursor += 8u;
            mask &= mask - 1u;
        }
    }
}

#ifdef IVP_WORLD_LZ4
/* Checked imports expand into staging storage first. Immutable snapshots
 * produced here can expand directly into the live page after preflight. */
static bool expand_page(unsigned char *dst, const ivp_cow_page_t *page, size_t chunk,
                        bool checked)
{
    unsigned char scratch[IVP_COW_PAGE_SIZE];
    unsigned char *out = page->decoded == IVP_COW_PAGE_SIZE && chunk == IVP_COW_PAGE_SIZE
        ? dst : scratch;
    int size = LZ4_decompress_safe((const char *)page->data, (char *)out,
                                   (int)page->stored, (int)page->decoded);
    if (size != page->decoded) return false;
    if (page->decoded != IVP_COW_PAGE_SIZE) {
        if (checked && !patch_valid(out, page->decoded)) return false;
        copy_words(dst, page, out, chunk);
    } else if (out != dst) {
        memcpy(dst, out, chunk);
    }
    return true;
}
#endif

static bool page_copy(unsigned char *dst, const ivp_cow_page_t *page, size_t chunk,
                      bool checked)
{
    if (page->stored == IVP_COW_PAGE_SIZE) {
        memcpy(dst, page->data, chunk);
        return true;
    }
#ifdef IVP_WORLD_LZ4
    if (page->decoded) return expand_page(dst, page, chunk, checked);
#else
    (void)checked;
#endif
    copy_words(dst, page, page->data, chunk);
    return true;
}

/* A page retains the bytes at its own base. A child may share pages from
 * several worlds, so the image's source_base cannot supply this delta. */
static void arena_rebase(unsigned char *dst, const ivp_cow_page_t *page,
                               size_t chunk, uintptr_t base)
{
    const uintptr_t delta = base - page->base;
    if (delta == 0u) return;
    for (size_t mw = 0; mw < IVP_COW_MASK_WORDS; ++mw) {
        uint64_t bits = page->reloc_mask[mw];
        while (bits != 0u) {
            const unsigned bit = arena_ctz64(bits);
            bits &= bits - 1u;
            const size_t off = (mw * 64u + bit) * sizeof(uintptr_t);
            if (off + sizeof(uintptr_t) > chunk) continue;
            uintptr_t value;
            memcpy(&value, dst + off, sizeof(value));
            value += delta;
            memcpy(dst + off, &value, sizeof(value));
        }
    }
}

/* Classify a block of 64 words. For an unfiltered cross-world comparison,
 * also translate live pointers to the parent base in registers. Compare
 * the mask separately because a translated pointer can look like data. */
static inline bool arena_scan_block(const unsigned char *src, uintptr_t lo, uintptr_t span,
                                    const unsigned char *want, uintptr_t delta, uint64_t *mask)
{
#ifdef IVP_WORLD_USE_NEON
    uint64x2_t bits = vdupq_n_u64(0u);
    uint64x2_t diff = vdupq_n_u64(0u);
    uint64x2_t weight = {1u, 2u};
    for (size_t i = 0; i < 64u; i += 2u) {
        uint64x2_t val;
        memcpy(&val, src + i * sizeof(uintptr_t), sizeof(val));
        const uint64x2_t hit = vcleq_u64(vsubq_u64(val, vdupq_n_u64(lo)), vdupq_n_u64(span));
        bits = vorrq_u64(bits, vandq_u64(weight, hit));
        weight = vshlq_n_u64(weight, 2);
        if (want) {
            uint64x2_t expected;
            memcpy(&expected, want + i * sizeof(uintptr_t), sizeof(expected));
            val = vaddq_u64(val, vandq_u64(hit, vdupq_n_u64(delta)));
            diff = vorrq_u64(diff, veorq_u64(val, expected));
        }
    }
    *mask = vaddvq_u64(bits);
    return (vgetq_lane_u64(diff, 0) | vgetq_lane_u64(diff, 1)) == 0u;
#else
    uint64_t bits = 0u;
    uintptr_t diff = 0u;
    for (size_t i = 0; i < 64u; ++i) {
        uintptr_t val;
        memcpy(&val, src + i * sizeof(uintptr_t), sizeof(val));
        const uintptr_t hit = (uintptr_t)((val - lo) <= span);
        bits |= (uint64_t)hit << i;
        if (want) {
            uintptr_t expected;
            memcpy(&expected, want + i * sizeof(uintptr_t), sizeof(expected));
            diff |= (val + (delta & (0u - hit))) ^ expected;
        }
    }
    *mask = bits;
    return diff == 0u;
#endif
}

/* The inclusive upper bound includes one-past-the-end pointers. */
static void arena_page_mask(const unsigned char *data, uintptr_t base, size_t used,
                            size_t page_off, const ivp_no_reloc_span_t *spans,
                            size_t count, uint64_t mask[IVP_COW_MASK_WORDS])
{
    const uintptr_t lo = base + arena_header_bytes();
    const uintptr_t span = used - arena_header_bytes();
    for (size_t blk = 0; blk < IVP_COW_MASK_WORDS; ++blk) {
        const unsigned char *src = data + blk * 64u * sizeof(uintptr_t);
        arena_scan_block(src, lo, span, NULL, 0u, &mask[blk]);
    }

    /* Exclude every word touched by a client id or event, even if the
     * span crosses a page boundary or covers only part of that word. */
    const size_t end = page_off + IVP_COW_PAGE_SIZE;
    for (size_t s = 0; s < count; ++s) {
        if (spans[s].start >= end || spans[s].end <= page_off) continue;
        const size_t first = spans[s].start > page_off ? spans[s].start - page_off : 0u;
        const size_t last = spans[s].end < end ? spans[s].end - page_off : IVP_COW_PAGE_SIZE;
        const size_t a = first / sizeof(uintptr_t);
        const size_t b = (last - 1u) / sizeof(uintptr_t);
        for (size_t k = a / 64u; k <= b / 64u; ++k) {
            const uint64_t left = k == a / 64u ? UINT64_MAX << (a % 64u) : UINT64_MAX;
            const uint64_t right = k == b / 64u ? UINT64_MAX >> (63u - b % 64u) : UINT64_MAX;
            mask[k] &= ~(left & right);
        }
    }
}

/* Never compare beyond top. Under ASan the live page can also contain
 * poisoned bytes, so do all comparisons on the unpoisoned copy. */
static const unsigned char *arena_read_page(const ivp_world_arena_t *arena,
                                             size_t off, size_t used,
                                             unsigned char scratch[IVP_COW_PAGE_SIZE])
{
    const size_t rem = used - off;
#ifndef IVP_WORLD_ASAN
    if (rem >= IVP_COW_PAGE_SIZE) return arena->base + off;
#endif
    const size_t chunk = rem < IVP_COW_PAGE_SIZE ? rem : IVP_COW_PAGE_SIZE;
    arena_copy_out(scratch, arena->base + off, chunk);
    memset(scratch + chunk, 0, IVP_COW_PAGE_SIZE - chunk);
    return scratch;
}

/* Reduce differences in 256-byte groups so a changed page can exit early. */
static bool arena_bytes_equal(const unsigned char *a, const unsigned char *b)
{
#ifdef IVP_WORLD_USE_NEON
    for (size_t off = 0; off < IVP_COW_PAGE_SIZE; off += 256u) {
        uint8x16_t diff = vdupq_n_u8(0u);
        for (size_t i = 0; i < 256u; i += 16u) {
            diff = vorrq_u8(diff, veorq_u8(vld1q_u8(a + off + i), vld1q_u8(b + off + i)));
        }
        if (vmaxvq_u8(diff)) return false;
    }
    return true;
#else
    return memcmp(a, b, IVP_COW_PAGE_SIZE) == 0;
#endif
}

/* A mismatch rules out sharing before unpacking a candidate. Sample
 * half of each cache line and still verify every byte and relocation bit
 * on a hit. Never compare samples across different pointer bases. */
static uint32_t page_sample(const unsigned char *raw)
{
#ifdef IVP_WORLD_USE_NEON
    uint32x4_t a = vdupq_n_u32(0u), b = a;
    for (size_t i = 0; i < IVP_COW_PAGE_SIZE; i += 64u) {
        a = vaddq_u32(a, vreinterpretq_u32_u8(vld1q_u8(raw + i)));
        b = vaddq_u32(b, vreinterpretq_u32_u8(vld1q_u8(raw + i + 32u)));
    }
    return vaddvq_u32(vaddq_u32(a, b));
#else
    uint32_t sum = 0u;
    for (size_t i = 0; i < IVP_COW_PAGE_SIZE; i += 32u) {
        uint32_t words[4];
        memcpy(words, raw + i, sizeof(words));
        sum += words[0] + words[1] + words[2] + words[3];
    }
    return sum;
#endif
}

static bool arena_page_matches(const unsigned char *raw, const ivp_cow_page_t *page,
                               uintptr_t base, size_t used, size_t page_off,
                               const ivp_no_reloc_span_t *spans, size_t count,
                               bool for_capture)
{
    /* Only the encoder may use the hint to decline sharing. Canonical
     * equality depends on bytes and relocation bits alone. */
    if (for_capture && page->base == base && page->stored != IVP_COW_PAGE_SIZE &&
        page_sample(raw) != page->sample) return false;
    const bool filtered =
        page_overlaps_no_reloc(page_off, page_off + IVP_COW_PAGE_SIZE, spans, count);
    if (page->base != base && !filtered && page->stored == IVP_COW_PAGE_SIZE) {
        const uintptr_t lo = base + arena_header_bytes();
        const uintptr_t span = used - arena_header_bytes();
        for (size_t blk = 0; blk < IVP_COW_MASK_WORDS; ++blk) {
            const size_t off = blk * 64u * sizeof(uintptr_t);
            uint64_t bits;
            if (!arena_scan_block(raw + off, lo, span, page->data + off,
                                  page->base - base, &bits) ||
                bits != page->reloc_mask[blk]) return false;
        }
        return true;
    }

    const unsigned char *want = page->data;
    _Alignas(64) unsigned char rebased[IVP_COW_PAGE_SIZE];
    if (page->base != base || page->stored != IVP_COW_PAGE_SIZE) {
        if (!page_copy(rebased, page, IVP_COW_PAGE_SIZE, !for_capture)) return false;
        arena_rebase(rebased, page, IVP_COW_PAGE_SIZE, base);
        want = rebased;
    }
    if (!arena_bytes_equal(raw, want)) return false;

    /* Equal bytes imply equal masks only under the same pointer test.
     * Growth can turn an ordinary word into a pointer at the same base. */
    if (page->base == base && page->unfiltered_used == used && !filtered) {
        return true;
    }
    uint64_t mask[IVP_COW_MASK_WORDS];
    arena_page_mask(raw, base, used, page_off, spans, count, mask);
    return memcmp(mask, page->reloc_mask, sizeof(mask)) == 0;
}

#ifdef IVP_WORLD_LZ4
/* Compress the existing word patch rather than rereading a full page.
 * The flat basis remains pinned, so a compressed delta has the same
 * lifetime and pointer classification as its uncompressed counterpart. */
enum { DENSE_MIN_STORED = 512 };

static int compress_dense_page(const unsigned char *data, unsigned char *encoded,
                               size_t stored)
{
    return LZ4_compress_fast((const char *)data, (char *)encoded,
                             (int)stored, (int)stored - 1, 3);
}

/* Entries preceding the current page are full. Only replace private
 * entries. The retained parent may be in use on another thread. */
static size_t compact_dense_prefix(const ivp_world_image_t *parent,
                                   const ivp_world_image_t *previous,
                                   ivp_cow_page_t **pages, size_t count,
                                   unsigned char *encoded)
{
    size_t saved = 0u;
    for (size_t k = 1; k < count; ++k) {
        ivp_cow_page_t *old = pages[k];
        if (old->stored <= DENSE_MIN_STORED ||
            (k < parent->page_count && old == parent->pages[k]) ||
            (previous && k < previous->page_count && old == previous->pages[k])) continue;
        int size = compress_dense_page(old->data, encoded, old->stored);
        if (size <= 0) continue;
        ivp_cow_page_t *small = cow_page_create((size_t)size, old->stored, old->base, old->basis);
        if (!small) continue;
        small->sample = old->stored == IVP_COW_PAGE_SIZE ? page_sample(old->data) : old->sample;
        small->unfiltered_used = old->unfiltered_used;
        memcpy(small->reloc_mask, old->reloc_mask, sizeof(small->reloc_mask));
        memcpy(small->data, encoded, small->stored);
        saved += old->stored - small->stored;
        pages[k] = small;
        cow_page_release(old);
    }
    return saved;
}
#endif

ivp_result_t ivp_world_arena_capture_ex(const ivp_world_arena_t *arena, bool compact,
                                     const ivp_world_image_t *parent,
                                     const ivp_no_reloc_span_t *no_reloc,
                                     size_t no_reloc_count,
                                     ivp_world_image_t *out_image)
{
    return ivp_world_arena_capture_reusing(arena, compact, parent, NULL,
                                           no_reloc, no_reloc_count, out_image);
}

ivp_result_t ivp_world_arena_capture_reusing(
    const ivp_world_arena_t *arena, bool compact, const ivp_world_image_t *parent,
    const ivp_world_image_t *previous, const ivp_no_reloc_span_t *no_reloc,
    size_t no_reloc_count, ivp_world_image_t *out_image)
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

    const uintptr_t base_u = (uintptr_t)arena->base;
    size_t shared = 0u;
    size_t unique_bytes = 0u;
#ifdef IVP_WORLD_LZ4
    bool dense = false;
#endif

    _Alignas(64) unsigned char scratch[IVP_COW_PAGE_SIZE];
    for (size_t p = 0; p < page_count; ++p) {
        const size_t off = p * IVP_COW_PAGE_SIZE;
        const unsigned char *raw = arena_read_page(arena, off, used, scratch);
        ivp_cow_page_t *pp = (parent && p < parent->page_count) ? parent->pages[p] : NULL;
        if (pp && (compact || pp->stored == IVP_COW_PAGE_SIZE) &&
            arena_page_matches(raw, pp, base_u, used, off, no_reloc, no_reloc_count, true)) {
            cow_page_retain(pp);
            pages[p] = pp;
            shared++;
            continue;
        }

        /* An explicit sector basis may precede a large allocation. The
         * last restored/captured snapshot is another immutable candidate,
         * never proof that live bytes still match. Pin only matching pages. */
        if (compact && previous && p < previous->page_count) {
            ivp_cow_page_t *prior = previous->pages[p];
            if (prior != pp &&
                arena_page_matches(raw, prior, base_u, used, off, no_reloc, no_reloc_count, true)) {
                cow_page_retain(prior);
                pages[p] = prior;
                ++shared;
                continue;
            }
        }

        ivp_cow_page_t *basis = NULL;
        const unsigned char *payload = raw;
        size_t stored = IVP_COW_PAGE_SIZE;
        uint16_t decoded = 0u;
        uint64_t reloc[IVP_COW_MASK_WORDS];
        bool classified = false;
#ifdef IVP_COMPACT_WORLD_PAGES
        /* The first page stays flat for preflight watermark validation. */
        _Alignas(64) unsigned char packed[IVP_COW_PAGE_SIZE];
#ifdef IVP_WORLD_LZ4
        unsigned char encoded[IVP_COW_PAGE_SIZE];
#endif
        if (compact && p && parent) {
            if (pp && pp->base == base_u)
                basis = pp->stored == IVP_COW_PAGE_SIZE ? pp : pp->basis;
            stored = pack_words(packed, raw, basis, base_u + hdr_size, used - hdr_size, reloc);
#ifdef IVP_WORLD_USE_NEON
            classified = stored < IVP_COW_PAGE_SIZE;
#endif
            if (stored < IVP_COW_PAGE_SIZE) payload = packed;
            else basis = NULL;
#ifdef IVP_WORLD_LZ4
            /* Keep sparse captures directly readable. When a world
             * crosses the footprint threshold, revisit the dense pages
             * created here once, skipping borrowed parent pages. */
            if (!dense && unique_bytes + stored > 24u * IVP_COW_PAGE_SIZE) {
                dense = true;
                unique_bytes -= compact_dense_prefix(
                    parent, previous, pages, p, encoded);
            }
            if (dense && stored > DENSE_MIN_STORED) {
                int length = compress_dense_page(payload, encoded, stored);
                if (length > 0) {
                    decoded = (uint16_t)stored;
                    stored = (size_t)length;
                    payload = encoded;
                }
            }
#endif
        }
#endif
        ivp_cow_page_t *fresh = cow_page_create(stored, decoded, base_u, basis);
        if (!fresh) {
            for (size_t k = 0; k < p; ++k) {
                cow_page_release(pages[k]);
            }
            ivp_free(host, pages, page_count * sizeof(*pages));
            return IVP_ERR_OUT_OF_MEMORY;
        }
        fresh->sample = stored < IVP_COW_PAGE_SIZE ? page_sample(raw) : 0u;
        fresh->unfiltered_used =
            page_overlaps_no_reloc(off, off + IVP_COW_PAGE_SIZE, no_reloc, no_reloc_count)
            ? 0u : used;
        memcpy(fresh->data, payload, stored);
        if (classified && fresh->unfiltered_used)
            memcpy(fresh->reloc_mask, reloc, sizeof(reloc));
        else
            arena_page_mask(raw, base_u, used, off, no_reloc, no_reloc_count,
                            fresh->reloc_mask);
        pages[p] = fresh;
        unique_bytes += stored;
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

static ivp_result_t validate_directory(const ivp_world_arena_t *arena,
                                       const ivp_world_image_t *image, size_t *needed)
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
        if (!page_valid(image->pages[p])) return IVP_ERR_INVALID_ARG;
        if (image->pages[p]->decoded) *needed += IVP_COW_PAGE_SIZE;
    }
    if (image->pages[0]->stored != IVP_COW_PAGE_SIZE) return IVP_ERR_INVALID_ARG;
    size_t hdr_top = 0u;
    memcpy(&hdr_top,
           image->pages[0]->data + offsetof(world_arena_header_t, top),
           sizeof(hdr_top));
    if (hdr_top != image->used_bytes) {
        return IVP_ERR_INVALID_ARG;
    }
    return IVP_OK;
}

static ivp_result_t decode_pages(const ivp_world_image_t *image, unsigned char *decoded)
{
#ifdef IVP_WORLD_LZ4
    unsigned char scratch[IVP_COW_PAGE_SIZE];
    for (size_t p = 0; p < image->page_count; ++p) {
        const ivp_cow_page_t *page = image->pages[p];
        if (!page->decoded) continue;
        if (!expand_page(decoded ? decoded : scratch, page, IVP_COW_PAGE_SIZE, true))
            return IVP_ERR_INVALID_ARG;
        if (decoded) decoded += IVP_COW_PAGE_SIZE;
    }
    return IVP_OK;
#else
    (void)image;
    (void)decoded;
    return IVP_ERR_INVALID_ARG;
#endif
}

ivp_result_t ivp_world_arena_validate_image(const ivp_world_arena_t *arena,
                                            const ivp_world_image_t *image)
{
    size_t needed = 0u;
    ivp_result_t valid = validate_directory(arena, image, &needed);
    if (valid != IVP_OK || !needed) return valid;
    return decode_pages(image, NULL);
}

ivp_result_t ivp_world_arena_prepare_restore(ivp_world_arena_t *arena,
                                             const ivp_world_image_t *image)
{
    size_t needed = 0u;
    ivp_result_t valid = validate_directory(arena, image, &needed);
    if (valid != IVP_OK) return valid;
    if (needed > arena->decoded_capacity) {
        const ivp_allocator_t *host = ivp_default_allocator();
        /* Grow the worker's temporary decode area in slabs. Small increases
         * in the number of dense pages should not keep discarding warm VM
         * pages. Retry the exact request on a constrained allocator. */
        const size_t slab = 16u * IVP_COW_PAGE_SIZE;
        size_t capacity = needed <= SIZE_MAX - slab ? arena_round_up(needed, slab) : needed;
        unsigned char *next = (unsigned char *)ivp_alloc(host, capacity);
        if (!next && capacity != needed) {
            capacity = needed;
            next = (unsigned char *)ivp_alloc(host, capacity);
        }
        if (!next) return IVP_ERR_OUT_OF_MEMORY;
        if (arena->decoded) ivp_free(host, arena->decoded, arena->decoded_capacity);
        arena->decoded = next;
        arena->decoded_capacity = capacity;
    }
    if (needed && decode_pages(image, arena->decoded) != IVP_OK) return IVP_ERR_INVALID_ARG;
    if (!arena_commit(arena, image->used_bytes)) return IVP_ERR_OUT_OF_MEMORY;
    return IVP_OK;
}

bool ivp_world_arena_matches(const ivp_world_arena_t *arena,
                             const ivp_world_image_t *image,
                             const ivp_no_reloc_span_t *no_reloc,
                             size_t no_reloc_count)
{
    /* Decode and validate each compressed page once, as it is compared. */
    size_t needed = 0u;
    if (validate_directory(arena, image, &needed) != IVP_OK) {
        return false;
    }
    const size_t used = arena_header(arena)->top;
    const size_t hdr_size = arena_header_bytes();
    if (used != image->used_bytes || used < hdr_size || used > arena->committed) {
        return false;
    }

    _Alignas(64) unsigned char scratch[IVP_COW_PAGE_SIZE];
    for (size_t p = 0; p < image->page_count; ++p) {
        const size_t off = p * IVP_COW_PAGE_SIZE;
        const unsigned char *raw = arena_read_page(arena, off, used, scratch);
        if (!arena_page_matches(raw, image->pages[p], (uintptr_t)arena->base,
                                used, off, no_reloc, no_reloc_count, false)) {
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
    ivp_world_arena_commit_restore(arena, image);
    return IVP_OK;
}

/* A world snapshot can only originate from our encoder. Its page data
 * stays immutable and pinned through commit. Check directory, watermark,
 * base compatibility and backing just as for an imported raw image. */
ivp_result_t ivp_world_arena_prepare_snapshot(ivp_world_arena_t *arena,
                                              const ivp_world_image_t *image)
{
    size_t needed = 0;
    ivp_result_t valid = validate_directory(arena, image, &needed);
    if (valid != IVP_OK) return valid;
    return arena_commit(arena, image->used_bytes) ? IVP_OK : IVP_ERR_OUT_OF_MEMORY;
}

static void commit_pages(ivp_world_arena_t *arena, const ivp_world_image_t *image,
                         const unsigned char *decoded)
{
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

        if (decoded && page->decoded) {
            memcpy(dst, decoded, chunk);
            decoded += IVP_COW_PAGE_SIZE;
        } else {
            bool ok = page_copy(dst, page, chunk, false);
            IVP_ASSERT(ok);
            (void)ok;
        }
        arena_rebase(dst, page, chunk, base_dst);
    }
}

void ivp_world_arena_commit_restore(ivp_world_arena_t *arena, const ivp_world_image_t *image)
{
    commit_pages(arena, image, arena->decoded);
}

void ivp_world_arena_commit_snapshot(ivp_world_arena_t *arena, const ivp_world_image_t *image)
{
    commit_pages(arena, image, NULL);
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

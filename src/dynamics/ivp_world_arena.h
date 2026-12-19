/* ivp_world_arena.h -- Relocatable world arena & 4 KiB atomic CoW
 * snapshot engine.
 */
#ifndef IVP_WORLD_ARENA_H
#define IVP_WORLD_ARENA_H

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_result.h>

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define IVP_COW_PAGE_SIZE      4096u
#define IVP_COW_WORDS_PER_PAGE (IVP_COW_PAGE_SIZE / sizeof(uintptr_t))
#define IVP_COW_MASK_WORDS     ((IVP_COW_WORDS_PER_PAGE + 63u) / 64u)
#define IVP_MAX_NO_RELOC_SPANS 8u

typedef struct ivp_world_arena ivp_world_arena_t;

typedef struct ivp_no_reloc_span {
    size_t start; /* inclusive byte offset inside arena */
    size_t end;   /* exclusive byte offset inside arena */
} ivp_no_reloc_span_t;

typedef struct ivp_cow_page {
    atomic_uint_fast32_t refcount;
    uintptr_t base;
    size_t unfiltered_used; /* arena size at capture, or 0 for a filtered page */
    struct ivp_cow_page *basis; /* retained full page, or NULL for zero fill */
    uint16_t decoded; /* LZ4 output length, or zero for uncompressed data */
    uint16_t stored;              /* IVP_COW_PAGE_SIZE for a full page */
    uint32_t sample; /* rejection hint for encoded pages at the same base */
    uint64_t reloc_mask[IVP_COW_MASK_WORDS];
    unsigned char data[];
} ivp_cow_page_t;

/* Pages need only the default allocator's natural alignment. */
static inline size_t ivp_cow_page_bytes(size_t stored)
{
    return sizeof(ivp_cow_page_t) + stored;
}

typedef struct ivp_world_image {
    uint64_t         magic;
    uint32_t         version;
    uint32_t         ptr_size;
    uintptr_t        source_base;     /* arena base the image was captured at */
    uint32_t         cross_base_safe; /* source arena sat in the relocation window */
    size_t           used_bytes;
    size_t           page_count;
    size_t           shared_pages;
    size_t           unique_bytes;
    ivp_cow_page_t **pages;
} ivp_world_image_t;

/* Process-global stateless allocator bound via TLS active arena. */
const ivp_allocator_t *ivp_world_global_allocator(void);

/* Allocate from the TLS active arena like ivp_world_global_allocator(), but
 * leave ivp_world_arena_failures() unchanged when it returns NULL.  For
 * allocations whose failure the caller handles (free with the global
 * allocator). */
void *ivp_world_arena_try_alloc(size_t size);

typedef struct ivp_world_arena_scope {
    ivp_world_arena_t *prev_arena;
    void              *prev_world;
    uintptr_t          prev_reloc_base;
    size_t             prev_reloc_cap;
} ivp_world_arena_scope_t;

ivp_world_arena_scope_t ivp_world_arena_tls_enter(ivp_world_arena_t *arena, void *world);
void                    ivp_world_arena_tls_leave(ivp_world_arena_scope_t scope);
void                   *ivp_world_arena_tls_world(void);

ivp_world_arena_t *ivp_world_arena_create(size_t capacity, ivp_result_t *result);
void               ivp_world_arena_destroy(ivp_world_arena_t *arena);

unsigned char *ivp_world_arena_base(const ivp_world_arena_t *arena);

/* True when the arena was reserved inside the 64-bit relocation window, so
 * images captured from it may be restored at a different base (see
 * ivp_world_arena.c).  False on 32-bit targets, for arenas over 2 GiB and
 * when the OS did not grant a window address: such images restore only at
 * their own base. */
bool           ivp_world_arena_cross_base_safe(const ivp_world_arena_t *arena);
size_t         ivp_world_arena_capacity(const ivp_world_arena_t *arena);
size_t         ivp_world_arena_used(const ivp_world_arena_t *arena);
size_t         ivp_world_arena_failures(const ivp_world_arena_t *arena);
size_t         ivp_world_arena_header_size(void);

/* Capture relocatable 4 KiB CoW pages from arena.  If parent != NULL, pages with
 * identical bytes after rebasing and identical relocation masks are shared
 * without allocating new pages. */
ivp_result_t ivp_world_arena_capture_ex(const ivp_world_arena_t *arena, bool compact,
                                     const ivp_world_image_t *parent,
                                     const ivp_no_reloc_span_t *no_reloc,
                                     size_t no_reloc_count,
                                     ivp_world_image_t *out_image);

ivp_result_t ivp_world_arena_capture_reusing(
    const ivp_world_arena_t *arena, bool compact, const ivp_world_image_t *parent,
    const ivp_world_image_t *previous, const ivp_no_reloc_span_t *no_reloc,
    size_t no_reloc_count, ivp_world_image_t *out_image);

static inline ivp_result_t ivp_world_arena_capture(const ivp_world_arena_t *arena,
                                     const ivp_world_image_t *parent,
                                     const ivp_no_reloc_span_t *no_reloc,
                                     size_t no_reloc_count,
                                     ivp_world_image_t *out_image)
{
    return ivp_world_arena_capture_ex(arena, true, parent, no_reloc, no_reloc_count, out_image);
}

/* Validate image against arena without modifying live state.  Returns
 * IVP_ERR_INVALID_STATE for an image that is not cross_base_safe when the
 * arena's base differs from the image's source_base. */
ivp_result_t ivp_world_arena_validate_image(const ivp_world_arena_t *arena,
                                            const ivp_world_image_t *image);

/* Validate image and commit backing memory up to image->used_bytes without
 * modifying live bytes.  Once this succeeds, ivp_world_arena_restore() for the
 * same image will not fail. */
ivp_result_t ivp_world_arena_prepare_restore(ivp_world_arena_t *arena,
                                             const ivp_world_image_t *image);

/* Owner-only commit of the exact image that passed preparation. */
void ivp_world_arena_commit_restore(ivp_world_arena_t *arena, const ivp_world_image_t *image);
/* Only for the opaque, immutable snapshots produced by ivp_world_capture.
 * Raw images must use the checked prepare/commit pair above, including
 * decompression into scratch before the first live write. */
ivp_result_t ivp_world_arena_prepare_snapshot(ivp_world_arena_t *arena,
                                              const ivp_world_image_t *image);
void ivp_world_arena_commit_snapshot(ivp_world_arena_t *arena,
                                     const ivp_world_image_t *image);
size_t ivp_world_arena_scratch_bytes(const ivp_world_arena_t *arena);

/* Zero-allocation canonical full-byte equality check between live arena bytes
 * and image (valid even across distinct virtual addresses when portable). */
bool         ivp_world_arena_matches(const ivp_world_arena_t *arena,
                                     const ivp_world_image_t *image,
                                     const ivp_no_reloc_span_t *no_reloc,
                                     size_t no_reloc_count);

/* Restore relocatable CoW image into arena (any VA / any thread).
 * Validates and commits memory before modifying any live bytes. */
ivp_result_t ivp_world_arena_restore(ivp_world_arena_t *arena,
                                     const ivp_world_image_t *image);

/* Release all CoW pages owned by image. */
void ivp_world_image_destroy(ivp_world_image_t *image);

#endif /* IVP_WORLD_ARENA_H */

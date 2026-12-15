/* Single-owner DFS experiment. Keeps only the current mark materialized in
 * sparse mode. A push saves the old 256-byte blocks needed to undo that
 * edge. A pop reconstructs the parent without touching the live simulation.
 * The dense control keeps one reusable full before-image per depth.
 * Neither mode supports publishing a mark or restoring a non-top mark. */
#ifndef IVP_TAS_UNDO_H
#define IVP_TAS_UNDO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { TAS_DEPTH = 32, TAS_BLOCK = 256 };

typedef struct {
    unsigned char *data;
    size_t capacity;
} tas_buffer_t;

typedef struct {
    size_t offset;
    unsigned char bytes[TAS_BLOCK];
} tas_change_t;

typedef struct {
    size_t size, changes;
    tas_buffer_t saved;
} tas_mark_t;

typedef struct {
    bool sparse;
    size_t depth;
    tas_mark_t marks[TAS_DEPTH];
    tas_buffer_t current, incoming;
} tas_log_t;

static bool tas_reserve(tas_buffer_t *buffer, size_t size)
{
    if (size <= buffer->capacity) return true;
    unsigned char *next = realloc(buffer->data, size);
    if (!next) return false;
    buffer->data = next;
    buffer->capacity = size;
    return true;
}

/* Callers export a complete same-address arena, including the allocator's
 * watermark. Nothing reachable from an existing mark changes on failure. */
static unsigned char *tas_begin(tas_log_t *log, size_t size)
{
    if (log->depth == TAS_DEPTH || size == 0) return NULL;
    tas_buffer_t *dst = log->sparse ? &log->incoming : &log->marks[log->depth].saved;
    /* A pop may need to restore a larger ancestor without allocating. */
    if (log->sparse && size < log->current.capacity) size = log->current.capacity;
    return tas_reserve(dst, size) ? dst->data : NULL;
}

static bool tas_push(tas_log_t *log, size_t size)
{
    tas_mark_t *mark = &log->marks[log->depth];
    mark->size = size;
    mark->changes = 0;
    if (log->sparse) {
        size_t old = log->depth ? log->marks[log->depth - 1].size : 0;
        for (size_t off = 0; off < old; off += TAS_BLOCK) {
            size_t n = old - off < TAS_BLOCK ? old - off : TAS_BLOCK;
            if (off + n <= size &&
                !memcmp(log->current.data + off, log->incoming.data + off, n)) continue;
            if (mark->changes == mark->saved.capacity / sizeof(tas_change_t)) {
                size_t cap = mark->changes ? 2 * mark->changes : 16;
                if (cap > SIZE_MAX / sizeof(tas_change_t) ||
                    !tas_reserve(&mark->saved, cap * sizeof(tas_change_t))) return false;
            }
            tas_change_t *entry = (tas_change_t *)(void *)mark->saved.data + mark->changes++;
            entry->offset = off;
            memcpy(entry->bytes, log->current.data + off, n);
        }
        tas_buffer_t tmp = log->current;
        log->current = log->incoming;
        log->incoming = tmp;
    }
    ++log->depth;
    return true;
}

static const unsigned char *tas_top(const tas_log_t *log)
{
    if (!log->depth) return NULL;
    return log->sparse ? log->current.data : log->marks[log->depth - 1].saved.data;
}

static void tas_pop(tas_log_t *log)
{
    tas_mark_t *mark = &log->marks[--log->depth];
    if (log->sparse && log->depth) {
        size_t size = log->marks[log->depth - 1].size;
        const tas_change_t *entries = (const tas_change_t *)(const void *)mark->saved.data;
        for (size_t i = 0; i < mark->changes; ++i) {
            size_t off = entries[i].offset;
            size_t n = size - off < TAS_BLOCK ? size - off : TAS_BLOCK;
            memcpy(log->current.data + off, entries[i].bytes, n);
        }
    }
}

static size_t tas_capacity(const tas_log_t *log)
{
    size_t bytes = log->current.capacity + log->incoming.capacity;
    for (size_t i = 0; i < TAS_DEPTH; ++i) bytes += log->marks[i].saved.capacity;
    return bytes;
}

static void tas_destroy(tas_log_t *log)
{
    for (size_t i = 0; i < TAS_DEPTH; ++i) free(log->marks[i].saved.data);
    free(log->current.data);
    free(log->incoming.data);
    memset(log, 0, sizeof(*log));
}
#endif

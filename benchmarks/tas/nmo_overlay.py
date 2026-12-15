"""Generate a benchmark-only libnmo provider in an out-of-tree directory.

Targets the checkpoint provider at libnmo 66a1d94c. Keep engine, file, host,
shape lifetime and checked region import paths identical across all modes.
Only a single DFS worker may use the two experimental modes.
"""
import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('libnmo', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--check-bytes', action='store_true',
                    help='retain independent physics images for untimed verification')
args = parser.parse_args()
source = (args.libnmo / 'src/physics_ivp/checkpoint.c').resolve()
out = args.output.resolve()
if (out / 'checkpoint.c').resolve() == source:
    raise ValueError('use a scratch directory')
out.mkdir(parents=True, exist_ok=True)
code = source.read_text()


def edit(before, after):
    global code
    if code.count(before) != 1:
        raise ValueError(f'unexpected provider version near {before!r}')
    code = code.replace(before, after)


edit('struct nmo_ivp_workspace {', '''#include "tas/undo.h"
struct nmo_ivp_workspace {
    tas_log_t log;
    bool local;''')
edit('struct nmo_ivp_image {', '''struct nmo_ivp_image {
    tas_log_t *log;
    size_t depth;''')
edit('    p->region = region;', '''    const char *mode = getenv("IVP_TAS_MODE");
    p->workspace->local = mode && (!strcmp(mode, "dense") || !strcmp(mode, "undo"));
    p->workspace->log.sparse = mode && !strcmp(mode, "undo");
    p->region = region;''')
edit('    free(p->workspace->outgoing);', '''    tas_destroy(&p->workspace->log);
    free(p->workspace->outgoing);''')
edit('    unsigned char *export_buf = NULL;\n    if (root) {', '''    unsigned char *export_buf = NULL;
    bool local = root && workspace->local;
    if (local) {
        if (!valid_full_image(p, root)) goto fail;
        export_buf = tas_begin(&workspace->log, image->size);
        if (!export_buf) goto fail;
    } else if (root) {''')
edit('static nmo_ivp_image_t *capture(', '''static bool valid_full_image(const nmo_physics_ivp_t *, const nmo_ivp_image_t *);
static nmo_ivp_image_t *capture(''')
edit('    if (root &&\n        (root->info.region_id', '''    if (root && !local &&
        (root->info.region_id''')
edit('    if (root)\n        remember_image(workspace, image);', '''    if (local) {
        if (!tas_push(&workspace->log, image->size)) goto fail;
        image->log = &workspace->log;
        image->depth = image->log->depth;
    } else if (root)
        remember_image(workspace, image);''')
edit('    if (workspace->cached_serial == image->serial) {', '''    if (image->log) {
        if (image->log != &workspace->log || image->depth != image->log->depth)
            return NULL;
        const unsigned char *top = tas_top(image->log);
        return ivp_memory_region_validate_image(p->region, image->info, top,
                                                 image->size) == IVP_OK ? top : NULL;
    }
    if (workspace->cached_serial == image->serial) {''')
edit('    nmo_region_patch_free(&image->patch);', '''    if (image->log) {
        if (image->depth != image->log->depth) abort();
        tas_pop(image->log);
    }
    nmo_region_patch_free(&image->patch);''')
edit('    if (image->root) {\n        bool valid = decode', '''    if (image->log) {
        if (image->log != &p->workspace->log || image->depth != image->log->depth)
            return false;
        decoded = tas_top(image->log);
    } else if (image->root) {
        bool valid = decode''')
edit('    return nmo_platform_heap_bytes(workspace, sizeof(*workspace)) +',
     '    return tas_capacity(&workspace->log) + nmo_platform_heap_bytes(workspace, sizeof(*workspace)) +')
if args.check_bytes:
    edit('    image->serial = ++workspace->last_serial;', '''    if (root) {
        image->bytes = malloc(image->size);
        if (!image->bytes) goto fail;
        memcpy(image->bytes, export_buf, image->size);
    }
    image->serial = ++workspace->last_serial;''')
    edit('        tas_pop(image->log);', '''        if (memcmp(image->bytes, tas_top(image->log), image->size)) abort();
        tas_pop(image->log);''')
    edit('    (void)st;', '''    unsigned char *live = malloc(image->size);
    ivp_memory_image_info_t restored;
    if (st != IVP_OK || !live ||
        ivp_memory_region_export(p->region, live, image->size, &restored) != IVP_OK ||
        restored.size != image->size || memcmp(live, image->bytes, image->size)) abort();
    free(live);''')
(out / 'checkpoint.c').write_text(code)
(out / 'override.cmake').write_text('''function(tas_override)
  get_target_property(files nmo_physics_ivp SOURCES)
  list(REMOVE_ITEM files checkpoint.c)
  list(APPEND files "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/checkpoint.c")
  set_property(TARGET nmo_physics_ivp PROPERTY SOURCES "${files}")
  target_include_directories(nmo_physics_ivp PRIVATE "${CMAKE_SOURCE_DIR}/src/physics_ivp"
                             "${NMO_IVP_SOURCE_DIR}/benchmarks")
endfunction()
cmake_language(DEFER CALL tas_override)
''')

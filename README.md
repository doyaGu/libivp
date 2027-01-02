# libivp

libivp is a C17 port of the IVP (Ipion Virtual Physics) engine, written in
C++ by Ipion Software GmbH in 1999–2000. It provides rigid bodies,
continuous collision detection, impulse-based contact and constraint
solving, and a controller and actuator system with springs, motors,
buoyancy, force fields and vehicles.

The 49 parity scenarios exercise two arithmetic modes:

- With `IVP_REFERENCE_TARGET=NATIVE`, x87 emulation off and
  `IVP_STABLE_INTERNAL_STATE=OFF`, libivp
  is compared bit for bit with the original C++ IVP using native arithmetic
  on the same platform. The macOS arm64 CI checks both Qhull backends in
  Release and Debug.
- With software x87 arithmetic and transcendentals enabled, compare libivp
  trajectories across platforms using the same internal-state policy.

`IVP_STABLE_INTERNAL_STATE=ON` removes dependencies on incidental container
order and allocator history. In the native arithmetic comparison, its expected
trajectory differences from the reference are listed in `tools/parity/`.

## Building

You need CMake 3.20 or later and a C17 compiler. The default build uses the
reference engine's bundled Qhull, kept in `src/builder/qhull_ipion`; with
`IVP_REENTRANT_QHULL=ON` CMake fetches the pinned Qhull 2020.2 instead. The
examples also fetch SDL3.

```bash
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

With `IVP_BUILD_BENCHMARKS=ON`, build the optional world snapshot benchmark
explicitly. It reports median times in microseconds for 8, 30 and 120 moving
balls. The branch column measures capture after restoring into a second
world and stepping it once. Cross-world measurements show `NA` on targets
without portable snapshots.

```bash
cmake --build build --target ivp_world_benchmark
./build/ivp_world_benchmark
```

To use libivp from another CMake project, add it as a subdirectory and link
the `ivp` target:

```cmake
project(my_app LANGUAGES C)
set(IVP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(libivp)
target_link_libraries(my_app PRIVATE ivp)
```

### Options

| Option | Default | Description |
|---|---|---|
| `IVP_REAL_DOUBLE` | ON | `double` for `ivp_real_t`, like the reference `IVP_DOUBLE` (OFF: `float`) |
| `IVP_ENABLE_X87_EMULATION` | OFF | Use `SOFT` arithmetic when `IVP_X87_ARITHMETIC` is empty; off, IVP runs on hardware binary64, several times faster |
| `IVP_X87_ARITHMETIC` | Follows `IVP_ENABLE_X87_EMULATION` | `OFF`, `SOFT` or `HARD` for the restored arithmetic sequences |
| `IVP_X87_ARITHMETIC_TRANSCENDENTAL` | Follows `IVP_X87_ARITHMETIC` | `OFF`, `SOFT` or `HARD` for the original IVP math wrappers |
| `IVP_REFERENCE_TARGET` | RETAIL | Reference build. Both use scalar solver rows. RETAIL uses Ballance hull merge order and binary32 contact damping. NATIVE uses native Qhull merge order and binary64 contact damping. |
| `IVP_STABLE_INTERNAL_STATE` | OFF | Use history-independent internals; OFF preserves the reference's address- and history-sensitive behavior |
| `IVP_EDIT_LOCALITY` | OFF | Adding or removing objects changes only the objects they interact with; requires `IVP_STABLE_INTERNAL_STATE=ON` and changes trajectories |
| `IVP_COMPACT_WORLD_PAGES` | OFF | Encode sparse changes on immutable `ivp_world_t` snapshot pages |
| `IVP_WORLD_LZ4` | OFF | Compress dense compact world pages with LZ4 (requires `IVP_COMPACT_WORLD_PAGES=ON`) |
| `IVP_ENABLE_CHECKPOINTS` | OFF | Memory regions with in-place checkpoints, and rewinding to any recorded step |
| `IVP_ENABLE_SOFTBODY` | ON | Soft bodies (`ivp_softbody.h`): tetrahedral volumes, cloth and Cosserat rods, coupled both ways with rigid bodies; also the soft-mesh part of `.ivpasset` |
| `IVP_ENABLE_TERRAIN` | ON | Static terrain in a grid of voxel or heightfield tiles that can be replaced while the world runs (`ivp_surman_mutable_tiles.h`, `ivp_build_terrain_tile.h`) |
| `IVP_ENABLE_CHARACTER` | ON | Capsule character controller (`ivp_character.h`): walking, steps, slopes, moving platforms, pushing bodies |
| `IVP_REENTRANT_QHULL` | OFF | Like the reference: OFF uses the reference engine's bundled Qhull (process-global, hull builds serialized); ON fetches Qhull 2020.2 (`8.0.2`) `libqhull_r`, whose hull builds can run concurrently |
| `IVP_ENABLE_ASSERTS` | OFF | Assertions and the reference debug code in Release (always on in Debug) |
| `IVP_CONTAINER_DEBUG` | OFF | Iterator, bounds and canary checks on containers |
| `IVP_ENABLE_STATS` | OFF | Runtime statistics counters |
| `IVP_BUILD_TESTS` | ON | Unit tests |
| `IVP_BUILD_BENCHMARKS` | `IVP_BUILD_TESTS` | Standalone performance benchmarks (`ivp_benchmark`, `ivp_world_benchmark`) |
| `IVP_BENCHMARK_DIAGNOSTICS` | OFF | Intrusive benchmark operation counts |
| `IVP_ENABLE_SCENARIO_TESTS` | OFF | Scenario JSONL producer and invariant tests |
| `IVP_ENABLE_PARITY_TESTS` | OFF | Compare scenario output with the reference JSONL |
| `IVP_BUILD_EXAMPLES` | OFF | Graphical examples (enables the render module) |
| `IVP_BUILD_RENDER` | OFF | Render module: SDL3 GPU natively, WebGL2 under Emscripten |
| `IVP_ENABLE_ASAN` / `IVP_ENABLE_UBSAN` / `IVP_ENABLE_TSAN` | OFF | Address, UndefinedBehavior and Thread sanitizers |
| `IVP_HOME_BUILD` | OFF | Clustering visualizer engine hooks (reference `IVP_HOME_BUILD`) |
| `IVP_MD_INTERPOLATION` | OFF | Buoyancy multidimensional interpolation (the reference compiles it out) |

The soft-body, terrain and character options are independent of each other
and are not part of the reference engine. A world that uses none of them
simulates as if they were off. The `ivp` CMake target passes the settings to
the code that links it. The headers assume ON where a macro is missing, so
other build systems must define the options that are off to `0`.

`SOFT` uses the pure-C `libx87` library for 80-bit x87 arithmetic.
FetchContent pins `libx87` to commit `2092cb0`. The backend
(`src/math/ivp_x87.c` on `libx87::x87`) uses certified hardware
double-double shortcuts (`<libx87/cert.h>`) that return the same bits. Its
intermediates use a 64-bit significand and follow the active C rounding
mode. Scalar `double` results are stored at binary64 precision before
returning to C on every target. `HARD` requires a 32-bit x86 target and uses
the host x87 when its precision and rounding allow it. Hardware
transcendental results follow the executing CPU.
The arithmetic backend covers inverse square root, vector normalization,
double-precision vector length, quaternion multiplication and small-angle
updates. The reference target fixes solver row windows, the bundled Qhull
merge order and contact energy decay write-backs for either arithmetic backend.
The 64-bit native reference uses four-coefficient VecFPU windows and padded
row storage. The retail reference uses scalar rows on every host.
The transcendental setting controls sine, cosine, arcsine, arccosine,
arctangent, and exponential calls through the IVP math wrappers.

For bitwise trajectory comparisons across targets, use `SOFT` for both
selections with the same reference target. `IVP_STABLE_INTERNAL_STATE`
controls allocation- and history-sensitive behavior inside the solver and
whether the hull builder derives its Qhull roundoff tolerances from the input.

Set both selections to `OFF` to use the host's own arithmetic. Compare
this mode with the original C++ IVP on the same platform using
`IVP_REFERENCE_TARGET=NATIVE`, both selections set to `OFF`,
floating-point contraction disabled, and `IVP_STABLE_INTERNAL_STATE=OFF`
in libivp. This keeps the reference
engine's original hull tolerances. On WebAssembly, compile both scenario
runners with `-fno-builtin-sin -fno-builtin-cos` to use the same runtime
libm when initializing scenes.

Existing CMake caches using `IVP_REFERENCE_INTERNAL_STATE` are migrated to the
inverse `IVP_STABLE_INTERNAL_STATE` value. When both are set, the new option
takes precedence. Pass
`-DIVP_STABLE_INTERNAL_STATE=OFF` or configure a fresh directory to select the
new default in a previously configured build.

Library code is compiled with `-ffp-contract=off -fno-fast-math
-frounding-math` (`/fp:strict` on MSVC). Don't build it with fast-math or
FMA contraction: results would no longer match the reference.

### WebAssembly

With Emscripten the library, the tests and the examples build for
WebAssembly; the tests and the examples' headless checks run under node, and
the example pages are checked in headless Chrome when one is installed.

```bash
emcmake cmake -B build-wasm -S . -DCMAKE_BUILD_TYPE=Release -DIVP_BUILD_EXAMPLES=ON
cmake --build build-wasm
ctest --test-dir build-wasm -L unit -LE threading      # under node
ctest --test-dir build-wasm -L browser                 # the pages in headless Chrome
python3 -m http.server -d build-wasm/examples 8000      # http://localhost:8000/
```

The wasm build is single-threaded: an environment with
`parallel_worker_count` above 1, or a world scheduler with more than one
worker, fails to create. CMake refuses `IVP_ENABLE_CHECKPOINTS` there
(Emscripten's `mmap` commits the whole reserved region at once).
WebAssembly has only round-to-nearest, so `-frounding-math` is left out, and
results are not compared with the reference: libm differs, and some layouts
differ on a 32-bit target.

## Example

A ball dropped onto a static box. IVP worlds are Y down: gravity points
along +Y, so "above the ground" means a smaller Y.

```c
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_surman.h>
#include <stdio.h>

int main(void)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);

    /* A static 20 x 1 x 20 box as the ground, its top face at y = 0. */
    ivp_compact_surface_t *ground_surf = ivp_build_box_surface(NULL, 10.0f, 0.5f, 10.0f);
    ivp_surman_polygon_t ground_sm;
    ivp_surman_polygon_init(&ground_sm, ground_surf);

    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_POLYGON;
    t.mass = IVP_REAL(1e6);
    t.physical_unmoveable = true;
    ivp_vec3r_set(&t.position, IVP_REAL(0.0), IVP_REAL(0.5), IVP_REAL(0.0));
    ivp_environment_create_object(env, &t, &ground_sm.base);

    /* A 1 kg ball of radius 0.5, its center 5 m above the ground. */
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.mass = IVP_REAL(1.0);
    t.ball_radius = IVP_REAL(0.5);
    t.material.elasticity = IVP_REAL(0.6);
    ivp_vec3r_set(&t.position, IVP_REAL(0.0), IVP_REAL(-5.0), IVP_REAL(0.0));
    ivp_object_t *ball = ivp_environment_create_object(env, &t, NULL);

    for (int frame = 0; frame <= 180; frame++) {
        if (frame % 30 == 0) {
            ivp_vec3r_t p;
            ivp_object_get_position(ball, &p);
            printf("t=%.1fs  height=%.3f\n", frame / 60.0, -(double)p.k[1] - 0.5);
        }
        ivp_environment_simulate_dtime(env, IVP_REAL(1.0) / 60);
    }

    ivp_environment_destroy(env);
    ivp_compact_surface_free(NULL, ground_surf);
    return 0;
}
```

The ball bounces a few times and comes to rest on the box. Surfaces and
surface managers are borrowed by the objects that use them, so free them
after the environment.

`ivp_object_get_position()` and `ivp_object_get_orientation()` read the core's
pose stored at the last PSI. They do not sample the current environment time
or include the core-to-object offset. For rendering an object's current world
pose, use `ivp_object_get_m_world_f_object_AT()`; for a current mass-centre
position, use `ivp_core_get_at_position()` with the environment time. Physics
controllers should retain the sampling time and coordinate frame required by
their reference algorithm.

### Rewinding and rollout searches

Build with `IVP_ENABLE_CHECKPOINTS=ON` to use `ivp_rewind_step()` and
`ivp_rewind_seek()`. The environment and all mutable simulation/controller
state must use one memory region. A recording restores that region in place,
in the same process; it is not a portable save file or a clone into another
world. Replay callbacks must depend only on their recorded inputs, PSI and
region state.

A step after seeking backwards discards the recorded future. Keep the search
tree, candidate action sequences and scores outside the region, and size the
keyframe ring so the search root remains reachable. Each parallel rollout
needs an independent world, region and rewinder. The world scheduler advances
environments directly and bypasses rewind recording; an application executor
must call `ivp_rewind_step()` on each recorded slot instead, with one owner
per slot and matching floating-point environments on its workers.

The default `IVP_STABLE_INTERNAL_STATE=OFF` preserves the reference's address
and allocation-history sensitivity. Scheduling one world on a different
worker does not change its result, but independently reconstructed worlds
need not match. Select `IVP_STABLE_INTERNAL_STATE=ON` when equivalent search
slots must agree despite those histories. With native arithmetic, this mode
differs from the reference in 23 scenarios with bundled Qhull and 24 with
reentrant Qhull. Only the latter includes `fast_impacts`. Use reference
internal state and disable x87 emulation for native C++ IVP parity.

Reference mode retains the C++ engine's `short` impact counter per core.
The configured default limit of 70,000 collisions per PSI exceeds its range.
Stable mode uses an `int` counter so that limit can take effect.

### Graphical examples

`examples/` has 51 examples on an SDL3 GPU renderer, from falling balls and
stacks to constraints, buoyancy, ray casting and drivable vehicles, plus
`example_gallery`, a launcher with a card for each one.

```bash
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release -DIVP_BUILD_EXAMPLES=ON
cmake --build build
./build/examples/example_gallery
./build/examples/example_shapes --headless    # self-check without a window
```

Building them needs `glslangValidator`. `examples/README.md` lists the
examples and their controls. They also run in a browser (WebAssembly and
WebGL2; see WebAssembly above).

## Layout

Each module has a source directory `src/<module>/` and a public header
directory `include/ivp/<module>/`.

| Module | Contents |
|---|---|
| `base` | Allocator, memory regions and checkpoints, arena, asserts, messages, scalar types, time |
| `math` | Vectors, matrices, quaternions, transforms, geometry helpers |
| `containers` | Arrays, pointer vectors, sets, hash maps, min-heap, min-list |
| `geometry` | Compact surfaces, ledges and edges, ledge trees, compact grids, surface managers, 4-way BVH, edge welding, replaceable terrain tiles |
| `builder` | Convex hulls (Qhull), ledge and halfspace soups, BVH, concave decomposition (GEOMPACK), 3DS import, terrain tiles from voxels and heightfields |
| `collision` | OV tree, hull managers, mindists and their solvers, time events, ray and sphere solvers, ray, sweep and overlap queries (`ivp_spatial_query.h`) |
| `dynamics` | Cores, objects, environment and PSI loop, simulation units, clusters, phantoms, rewinding, parallel worlds |
| `controllers` | Actuators, constraints, springs, buoyancy, force fields, motion, vehicles, attacher, controller factory, character controller |
| `solver` | Impact solver, contact points and friction, LCS solver |
| `softbody` | Optional soft bodies, cloth and rods, and their coupling with rigid bodies |
| `serialize` | Binary `.ivpasset` files for prebuilt shapes and soft meshes |
| `events` | Object, collision and PSI listeners |
| `utility` | Active values, strings, interpolation |
| `diagnostics` | Performance counter, statistics, debug managers |
| `render` | Optional SDL3 GPU renderer used by the examples |

## Parity with the reference engine

The parity workflow builds the C++ reference engine and its scenario runner
and compares their output with libivp's. It needs the reference checked
out next to this repository, a C++17 compiler and Python 3:

```bash
git clone https://github.com/doyaGu/ivp.git ../ivp
git -C ../ivp checkout 8edf734  # reference revision pinned by CI
tools/regen_reference.sh     # build the reference, write tools/testdata/ref_*.jsonl
tools/parity/check.sh                    # bundled Qhull
tools/parity/check.sh --reentrant-qhull  # Qhull 8.0.2
```

Both commands check all 49 scenarios in Release and Debug. Reference
internals must match every scenario. Stable internals must reproduce the
[exact difference set for the selected backend](tools/parity/README.md).
With edit locality enabled, both backends must reproduce the same 39 differences.
Every run must exit successfully and produce a complete trace. Release
stderr must match. Debug compares assertion expressions in order, including
repetitions. For `grid_terrain`, the [Debug baseline](tools/parity/grid_terrain_debug_assertions.py)
pins both sides independently. The C++ runner and reference mode each report
20,576 alignment assertions, mainline 20,659 and edit locality 20,695 on
both Qhull backends. All other Debug scenarios compare directly with C++.

## License

libivp is released under the [MIT License](LICENSE). Qhull, GEOMPACK and
SDL3 keep their own licenses; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

# Same-address rollback experiment

This directory contains a single-worker depth-first search (DFS) benchmark.
The code is opt-in and leaves the installed libivp API and normal libnmo
build unchanged.

- **baseline** uses libnmo's sector-root-relative compressed IVP images.
- **undo** keeps a materialized IVP image for the current node. Each push
  exports the live region once and logs the parent's differing 256-byte
  blocks. Popping applies those blocks to reconstruct the parent in memory.
- **dense** keeps one reusable, complete IVP before-image per active depth.

Both experiments still import the complete IVP region on rollback. They
avoid encoding persistent child images and leave libnmo's engine region,
geometry pinning, callbacks, host state and file transactions in place.
Neither uses first-write tracking. Only the most recent child can be
restored and child handles must be released in reverse order. The overlay
aborts on a non-LIFO release. Use a separate build for this benchmark.

## Physics-only control

Configure libivp with `IVP_ENABLE_CHECKPOINTS=ON` and
`IVP_BUILD_BENCHMARKS=ON`, then build and run `ivp_tas_benchmark`. This
control uses the native region checkpoint for its baseline. It exercises
a ball, a ground plane and eight boxes. It checks raw bytes after rollback
in an untimed pass, checks position and speed on all 340 edges, then reports
median process CPU milliseconds per tree over 15 rounds.

## Ballance experiment

Tested on macOS arm64 with a local libnmo checkout based on `66a1d94c`.
Use a matching checkout with the Ballance harness and a local game installation.
The generator checks the source fragments it modifies and writes a private
copy of the IVP provider under the build directory. CMake 3.20+ and Python
with the libnmo Ballance harness dependencies are required. Set `nmo`,
`game`, `build` and `lua` to absolute paths for libnmo, Ballance, an isolated
build directory and the unpacked Lua 5.5.1 source tree.

Run from the libivp repository root.

```sh
python3 benchmarks/tas/nmo_overlay.py "$nmo" "$build/overlay"
cmake -S "$nmo" -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DNMO_ENABLE_CHECKPOINTS=ON -DNMO_BUILD_SHARED=ON -DNMO_USE_CCACHE=ON \
  -DNMO_BUILD_TESTS=OFF -DNMO_USE_ISOCLINE=OFF -DNMO_LUA_SOURCE_DIR="$lua" \
  -DNMO_IVP_SOURCE_DIR="$PWD" -DIVP_X87_ARITHMETIC=OFF \
  -DCMAKE_PROJECT_libnmo_INCLUDE="$build/overlay/override.cmake"
cmake --build "$build" --target nmo_cli
python3 -B benchmarks/tas/search.py "$nmo" "$build" "$game" --rounds 18 > runs.jsonl
```

For a separate untimed verification, rebuild with independent copies of
all IVP before-images. Each release checks the reconstructed top and each
restore exports and compares all live IVP bytes against the saved copy.
Regenerate without `--check-bytes` and rebuild before timing again.

```sh
python3 benchmarks/tas/nmo_overlay.py "$nmo" "$build/overlay" --check-bytes
cmake --build "$build" --target nmo_cli
python3 -B benchmarks/tas/search.py "$nmo" "$build" "$game" --verify --rounds 0
```

## Comparing two native builds

Use two ordinary checkpoint-enabled libnmo builds with matching data and
compiler settings. The harness uses the candidate's data directory for both
and selects each build's CLI and macOS shared library. The two modes are
called `before` and `after` and alternate their order each round.

```sh
python3 -B benchmarks/tas/search.py "$nmo" "$after" "$game" --baseline-build "$before" --verify --rounds 0
python3 -B benchmarks/tas/search.py "$nmo" "$after" "$game" --baseline-build "$before" --rounds 12 > native.jsonl
```

Here `--verify` includes body and IVP observations in the comparison. Use
libnmo's node benchmark for full-byte checks of native checkpoints.

Use `--samples` to retain individual restore, capture and rollback times in
nanoseconds. Each worker creates its root once, outside the search timer.
Its `root_capture_ns` is repeated on every row. Add it only to the first
tree to measure cold startup. Keep round -1 when checking latency spikes.
Use `--dfs-only` to start directly with a tree, or `--root-only --frames 8`
for 256 eight-frame probes per round. Run each root length in a separate
invocation to include its first cold probe.

## Native DFS subtrees

For a candidate supporting libnmo's single-worker `probe_tree`, pass
`--dfs-only --tree-levels 4` to send the bottom four levels as one request
per frontier node. Both builds return the full ordered observations. The
outer search can keep using individual handles for pruning or expansion.
For example, a depth-six tree has 16 such subtrees and 4,096 leaves.

```sh
python3 -B benchmarks/tas/search.py "$nmo" "$after" "$game" --baseline-build "$before" \
    --dfs-only --tree-levels 4 --depth 6 --samples --rounds 6 --allow-no-survivor
python3 -B benchmarks/tas/search.py "$nmo" "$after" "$game" --baseline-build "$before" \
    --dfs-only --tree-levels 4 --depth 6 --samples --rounds 6 --frames 1 --replay-last
```

`--replay-last` trades an intermediate capture for re-executing the
penultimate command between leaf siblings. It is useful for short inputs.
In Python, `PoolSim.probe_tree(levels, replay_last=True)` takes an ordered
list of alternative step or steer commands for each level and returns
one state per edge in depth-first preorder. Each request is limited to
32 levels and 512 edges. Nodes inside the subtree are temporary.

With `--allow-no-survivor`, a tree with no surviving leaf records
`best: null` and checks the last input sequence against its recorded
endpoint. It still requires the same observations and an unchanged root.

## Reading the results

The harness starts at frame 360 of sector 1 in Levels 1 and 6 with
`--headless-search --pool 1`. Four key masks (1, 4, 5, 9) are held for 1,
8 or 30 frames per edge. Each depth-4 tree has 84 intermediate captures
and 256 leaf probes. The depth-1 control repeats root probes only.
The timed interval includes the Python protocol, state observations,
releases and the final restore. Replay of the surviving route with the
highest final X coordinate and hashing of all observations happen outside
the timer. All modes must reproduce the same observations and root state.
The fixed search tree measures short-horizon exploration with a simple score.

Discard round -1. For each level, depth, frame length and round, compute
`100 * (baseline_ms / candidate_ms - 1)`. Take the median of these paired
throughput changes. The overlay runs rotate over all six permutations.
On macOS the harness also samples the CLI's CPU time, cycles and retired
instructions where available. The workspace field covers the worker's
reported reusable buffers and excludes the live node handles and images.

## Dynamic pruning in the BallanceToolkit sector seeker

Use a checkpoint-enabled libnmo CLI with the single-worker `advance_tree`
operation and a BallanceToolkit checkout with `PoolSim.try_fork_tree`.
Point `toolkit` at the toolkit checkout, `cli` at the nmo executable,
`game` at the installation and `out` at a fresh results directory.

```sh
mkdir -p "$out"
NMO="$cli" PYTHONPATH="$toolkit" python3 -B benchmarks/tas/pruned_search.py \
    --game "$game" --out "$out" --cases 1.1 6.2 6.3 2.1 1.2 \
    --seed 1 --tries 3500 --rounds 6 > "$out/runs.jsonl"
```

Each case is level.sector. The script launches a fresh solver and native
pool for each run. It alternates order within pairs on the same CLI.
The baseline disables tree expansion on that pool. The candidate groups
the first commands of siblings under each parent, sharing identical
commands. It retains resumable handles at the first decision boundary.
Subsequent commands, settling, pruning and scoring stay in the seeker.
No speculative descendants are added to the search budget.

Round -1 enables full IVP observations and the search journal. It checks
every candidate's parent, commands and state digest, the survivors and
frontier of each merge, and the chosen route against independent replay.
The compressed journal for each case is written once. Timed rounds run
without the observer and check the route hash, frame counts and attempts.
`search_ms` measures Seeker.seek. `to_goal_ms` starts with solver construction,
including startup and guide preparation, and stops at the same goal.
Neither includes input resolution, final shutdown or replay. A missing goal
fails the run. For separate verification and timing use `--rounds 0` and
`--timing-only`, respectively, with distinct output files.

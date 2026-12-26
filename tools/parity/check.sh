#!/bin/bash
# Full parity check of the libivp build domains (reference development,
# mainline, mainline with edit locality) against the reference engine.
#
#   tools/parity/check.sh [--release] [--debug] [--sweep "dt:steps ..."]
#                         [--reentrant-qhull]
#
# Without options: --release --debug.
#   --release  reference built with -ffp-contract=off (NDEBUG) vs Release
#              builds of the three libivp policies
#   --debug    reference built with -DDEBUG and without NDEBUG vs Debug
#              builds of the three libivp policies
#   --sweep    extra release runs of every scenario at the given step sizes
#              (reference development and mainline),
#              e.g. --sweep "0.016666666666666666:900 0.0125:1200"
#              (JSONL only)
#   --reentrant-qhull  build the reference and libivp with Qhull 8.0.2
#              libqhull_r (IVP_REENTRANT_QHULL=ON) instead of the bundled
#              Qhull both engines default to; builds go to build/parity_reentrant
#
# Builds go to $IVP_PARITY_DIR (default build/parity); the reference sources
# are taken from $IVP_REF_SRC (default ../ivp).  Exit code 1 if any
# comparison violates its policy.  The reference-development build uses the
# same Qhull as the reference and must be 49/49 identical.
# Mainline must match the exact difference set selected for this Qhull
# backend in common.sh. Both backends with IVP_EDIT_LOCALITY use
# edit_locality_expected_differences.txt.  Debug mainline runs may differ
# in debug text only for the scenarios of
# mainline_debug_text_differences.txt.  The scenario list is
# tools/scenarios.txt ($SCENARIOS restricts it).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
for arg in "$@"; do
  [ "$arg" = --reentrant-qhull ] && export PARITY_REENTRANT_QHULL=ON
done
source "$HERE/common.sh"
DO_REL=0; DO_DBG=0; SWEEP=""
while [ $# -gt 0 ]; do
  case "$1" in
    --release) DO_REL=1 ;; --debug) DO_DBG=1 ;;
    --sweep) shift; SWEEP="${1:-}"; DO_REL=1 ;;
    --reentrant-qhull) ;;
    *) parity_die "unknown option $1" ;;
  esac
  shift
done
echo "=== Qhull: IVP_REENTRANT_QHULL=$PARITY_REENTRANT_QHULL on both engines ==="
[ $DO_REL = 0 ] && [ $DO_DBG = 0 ] && { DO_REL=1; DO_DBG=1; }
parity_check_ref_src
FAIL=0
EXPECTED_LOCALITY="$HERE/edit_locality_expected_differences.txt"
EXPECTED_MAINLINE_DEBUG_TEXT="$HERE/mainline_debug_text_differences.txt"

build_lib() { # <dir> <build type> <stable internals> [edit locality]
  mkdir -p "$1"
  cmake -B "$1" -S "$PARITY_REPO" -DCMAKE_BUILD_TYPE="$2" \
    -DIVP_REFERENCE_TARGET=NATIVE $PARITY_X87_CMAKE_OPTIONS \
    -DIVP_ENABLE_SCENARIO_TESTS=ON \
    -DIVP_STABLE_INTERNAL_STATE="$3" \
    -DIVP_REENTRANT_QHULL="$PARITY_REENTRANT_QHULL" \
    -DIVP_EDIT_LOCALITY="${4:-OFF}" > "$1.cmake.log" &&
    cmake --build "$1" --target test_scenarios -j"$IVP_JOBS" > "$1.build.log" ||
    parity_die "libivp $2 build failed (see $1.build.log)"
}

# run_policy <flavor> <name> <expected differences> <compare options...>
run_policy() {
  local flavor="$1" name="$2" expected="$3"
  shift 3
  "$HERE/run_scenarios.sh" lib \
    "$IVP_PARITY_DIR/lib_${name}_${flavor}/test_scenarios" \
    "$IVP_PARITY_DIR/out/lib_${name}_${flavor}"
  "$HERE/compare.sh" "$@" --expect-differences "$expected" \
    "$IVP_PARITY_DIR/out/ref_${flavor}" \
    "$IVP_PARITY_DIR/out/lib_${name}_${flavor}" \
    > "$IVP_PARITY_DIR/out/${flavor}_${name}.txt"; local r=$?
  report_comparison "$IVP_PARITY_DIR/out/${flavor}_${name}.txt" "$r"
}

report_comparison() { # <result file> <compare exit code>
  # Expose the actual baseline checks to the outer verification suites.
  grep '^grid_terrain .* asserts:BASELINE(' "$1" || true
  tail -1 "$1"
  if [ "$2" != 0 ]; then
    FAIL=1
    grep -E 'status:(UNEXPECTED|MISSING)' "$1" | head -5
  fi
}

if [ $DO_REL = 1 ]; then
  "$HERE/build_reference.sh" release > /dev/null || parity_die "reference release build failed"
  build_lib "$IVP_PARITY_DIR/lib_reference_release" Release OFF
  build_lib "$IVP_PARITY_DIR/lib_mainline_release" Release ON
  build_lib "$IVP_PARITY_DIR/lib_locality_release" Release ON ON
  REF_RUNNER="$(parity_ref_dir release)/runner/legacy_runner"
  echo "=== release: reference-development policy ==="
  rm -rf "$IVP_PARITY_DIR/out/ref_release" \
         "$IVP_PARITY_DIR/out/lib_reference_release" \
         "$IVP_PARITY_DIR/out/lib_mainline_release" \
         "$IVP_PARITY_DIR/out/lib_locality_release"
  "$HERE/run_scenarios.sh" ref "$REF_RUNNER" "$IVP_PARITY_DIR/out/ref_release"
  "$HERE/run_scenarios.sh" lib \
    "$IVP_PARITY_DIR/lib_reference_release/test_scenarios" \
    "$IVP_PARITY_DIR/out/lib_reference_release"
  "$HERE/compare.sh" --text --stderr \
    "$IVP_PARITY_DIR/out/ref_release" \
    "$IVP_PARITY_DIR/out/lib_reference_release" \
    > "$IVP_PARITY_DIR/out/release_reference.txt"; r=$?
  report_comparison "$IVP_PARITY_DIR/out/release_reference.txt" "$r"

  echo "=== release: mainline policy ==="
  run_policy release mainline "$EXPECTED_MAINLINE" --text --stderr
  echo "=== release: edit-locality policy ==="
  run_policy release locality "$EXPECTED_LOCALITY" --text --stderr

  for spec in $SWEEP; do
    dt="${spec%%:*}"; steps="${spec##*:}"
    echo "=== release: dt=$dt steps=$steps ==="
    o="$IVP_PARITY_DIR/out/sweep_${dt}_${steps}"; rm -rf "$o"
    "$HERE/run_scenarios.sh" ref "$REF_RUNNER" "$o/ref" "$dt" "$steps"
    "$HERE/run_scenarios.sh" lib \
      "$IVP_PARITY_DIR/lib_reference_release/test_scenarios" \
      "$o/reference" "$dt" "$steps"
    "$HERE/run_scenarios.sh" lib \
      "$IVP_PARITY_DIR/lib_mainline_release/test_scenarios" \
      "$o/mainline" "$dt" "$steps"
    "$HERE/compare.sh" --steps "$steps" "$o/ref" "$o/reference" > "$o/reference.txt"; r=$?
    report_comparison "$o/reference.txt" "$r"
    "$HERE/compare.sh" --steps "$steps" --allow-differences "$EXPECTED_MAINLINE" \
      "$o/ref" "$o/mainline" > "$o/mainline.txt"; r=$?
    report_comparison "$o/mainline.txt" "$r"
  done
fi

if [ $DO_DBG = 1 ]; then
  "$HERE/build_reference.sh" debug > /dev/null || parity_die "reference debug build failed"
  build_lib "$IVP_PARITY_DIR/lib_reference_debug" Debug OFF
  build_lib "$IVP_PARITY_DIR/lib_mainline_debug" Debug ON
  build_lib "$IVP_PARITY_DIR/lib_locality_debug" Debug ON ON
  echo "=== debug: reference-development policy ==="
  rm -rf "$IVP_PARITY_DIR/out/ref_debug" \
         "$IVP_PARITY_DIR/out/lib_reference_debug" \
         "$IVP_PARITY_DIR/out/lib_mainline_debug" \
         "$IVP_PARITY_DIR/out/lib_locality_debug"
  "$HERE/run_scenarios.sh" ref "$(parity_ref_dir debug)/runner/legacy_runner" "$IVP_PARITY_DIR/out/ref_debug"
  "$HERE/run_scenarios.sh" lib \
    "$IVP_PARITY_DIR/lib_reference_debug/test_scenarios" \
    "$IVP_PARITY_DIR/out/lib_reference_debug"
  "$HERE/compare.sh" --text --asserts --assert-policy reference \
    "$IVP_PARITY_DIR/out/ref_debug" \
    "$IVP_PARITY_DIR/out/lib_reference_debug" \
    > "$IVP_PARITY_DIR/out/debug_reference.txt"; r=$?
  report_comparison "$IVP_PARITY_DIR/out/debug_reference.txt" "$r"

  echo "=== debug: mainline policy ==="
  run_policy debug mainline "$EXPECTED_MAINLINE" --text --asserts --assert-policy mainline \
    --expect-text-differences "$EXPECTED_MAINLINE_DEBUG_TEXT"
  echo "=== debug: edit-locality policy ==="
  run_policy debug locality "$EXPECTED_LOCALITY" --text --asserts --assert-policy locality
fi

[ $FAIL = 0 ] && echo "PARITY OK" || echo "PARITY FAILED (details in $IVP_PARITY_DIR/out/*.txt)"
exit $FAIL

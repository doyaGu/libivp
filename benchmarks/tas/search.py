"""Timed single-worker Ballance DFS with an overlay or two native libnmo builds."""
import argparse
import contextlib
import hashlib
import itertools
import json
import os
from pathlib import Path
import statistics
import sys
import tempfile
from time import perf_counter_ns

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('libnmo', type=Path)
parser.add_argument('build', type=Path)
parser.add_argument('game', type=Path)
parser.add_argument('--baseline-build', type=Path,
                    help='compare a second native build against build, without the overlay')
parser.add_argument('--levels', type=int, nargs='+', default=[1, 6])
parser.add_argument('--frames', type=int, nargs='+', default=[1, 8, 30])
parser.add_argument('--rounds', type=int, default=12)
parser.add_argument('--depth', type=int, default=4)
parser.add_argument('--tree-levels', type=int, choices=range(1, 5),
                    help='evaluate this many trailing levels per native probe_tree request')
parser.add_argument('--replay-last', action='store_true',
                    help='repeat the penultimate input between leaves instead of saving it')
parser.add_argument('--verify', action='store_true')
parser.add_argument('--allow-no-survivor', action='store_true',
                    help='if all leaves fail, report no winner and replay the last leaf')
parser.add_argument('--samples', action='store_true', help='include individual timings in ns')
workload = parser.add_mutually_exclusive_group()
workload.add_argument('--dfs-only', action='store_true', help='start DFS without root-probe warmup')
workload.add_argument('--root-only', action='store_true', help='probe the root for each frame length')
args = parser.parse_args()
if args.tree_levels and (not args.baseline_build or not args.dfs_only or args.tree_levels > args.depth):
    parser.error('--tree-levels requires --baseline-build, --dfs-only and enough depth')
if args.replay_last and (args.tree_levels or 0) < 2:
    parser.error('--replay-last requires at least two native tree levels')
if not 2 <= args.depth <= 33 or args.rounds < 0 or min(args.frames) < 1:
    parser.error('use depth 2..33, nonnegative rounds and positive frame lengths')
sys.path.insert(0, str(args.libnmo.resolve() / 'apps/ballance/scripts'))
from ballance_benchmark_engine import COUNTERS
from ballance.core.nmo import Nmo
from ballance.verify.checkpoint_pool import Client, launch_control

build = args.build.resolve()
os.environ['NMO_DATA_DIR'] = str(build / 'data')
modes = ['before', 'after'] if args.baseline_build else ['baseline', 'undo', 'dense']
orders = list(itertools.permutations(modes))
keys = (1, 4, 5, 9)


@contextlib.contextmanager
def launch(mode, level):
    with tempfile.TemporaryDirectory() as tmp:
        launcher = Path(tmp) / 'search'
        launcher.write_text(
            '#!/bin/sh\ncase " $* " in *" --pool "*) set -- "$@" --headless-search ;; esac\n'
            'DYLD_LIBRARY_PATH="$IVP_TAS_LIB" exec "$IVP_TAS_CLI" "$@"\n')
        launcher.chmod(0o700)
        directory = args.baseline_build.resolve() if mode == 'before' else build
        os.environ['IVP_TAS_CLI'] = str(directory / 'cli/nmo')
        # Set dyld's path inside the shell. macOS clears it when launching /bin/sh.
        os.environ['IVP_TAS_LIB'] = str(directory)
        if not args.baseline_build:
            os.environ['IVP_TAS_MODE'] = mode
        p = launch_control(Nmo(str(launcher)), args.game.resolve(), level, Path(tmp) / 'run',
                           1, region=True, pool=1)
        c = Client(p)
        try:
            c.request('setup', command='bodies 2' if args.verify else 'bodies 0', observe=False)
            if args.verify:
                c.request('setup', command='ivp-state 1', observe=False)
            c.request('setup', command='step 360 0', observe=False)
            root = c.request('root')
            if root['state']['frame'] != 360 or not root['state']['ball']:
                raise ValueError('opening failed')
            yield c, root, mode
            c.close()
        finally:
            if p.poll() is None:
                p.kill()
                p.wait()


def run(worker, frames, depth):
    client, root, mode = worker
    states, captures, rollbacks, workspaces, restores = [], [], [], [], []
    best = float('-inf')
    winner = None

    actions = [f'step {frames} {key}' for key in keys]
    replay_last = mode == 'after' and args.replay_last

    def visit(node, path, batch=None):
        nonlocal best, winner
        if mode == 'after' and batch is None and depth - len(path) == args.tree_levels:
            tree = client.request('probe_tree', node=node, levels=[actions] * args.tree_levels,
                                  replay_last=replay_last)
            restores.append(tree['restore_ns'])
            results = iter(tree['results'])
            visit(node, path, results)
            if next(results, None) is not None:
                raise ValueError('extra tree results')
            return
        leaf = len(path) + 1 == depth
        for action in actions:
            branch = path + [action]
            if batch is None:
                reply = client.request('probe' if leaf else 'advance', node=node, commands=[action])
                restores.append(reply['restore_ns'])
            else:
                reply = next(batch)
            state = reply['state']
            states.append(state)
            if leaf:
                rollbacks.append(reply['rollback_ns'])
                if state.get('ball') and not state['gameplay']['deaths']:
                    score = state['ball']['position'][0]
                    if score > best:
                        best, winner = score, (branch, state)
            else:
                if 'capture_ns' in reply:
                    captures.append(reply['capture_ns'])
                    workspaces.append(reply['workspace'])
                if batch is None:
                    visit(reply['node'], branch)
                    client.request('release', node=reply['node'])
                else:
                    visit(None, branch, batch)

    before = COUNTERS.read(client.process.pid)
    sequence = client.sequence
    start = perf_counter_ns()
    for _ in range(64 if depth == 1 else 1):
        visit(root['node'], [])
    restored = client.request('restore', node=root['node'])
    elapsed = perf_counter_ns() - start
    requests = client.sequence - sequence
    after = COUNTERS.read(client.process.pid)
    counters = {k: after[k] - before[k] for k in before} if before and after else {}
    if restored['state'] != root['state']:
        raise ValueError('root changed')
    if not winner and not args.allow_no_survivor:
        raise ValueError('no surviving branch')
    route, endpoint = winner or ([actions[-1]] * depth, states[-1])
    replay = client.request('probe', node=root['node'], commands=route)
    if replay['state'] != endpoint:
        raise ValueError('independent replay diverged')
    digest = hashlib.sha256(json.dumps(states, sort_keys=True).encode()).hexdigest()
    samples = dict(rollback_ns=rollbacks, restore_ns=restores, capture_ns=captures,
                   root_capture_ns=root['capture_ns']) if args.samples else {}
    return dict(hash=digest, leaves=len(rollbacks), edges=len(states), best=winner and winner[0],
                replay=route,
                requests=requests, tree_levels=args.tree_levels if mode == 'after' else None,
                replay_last=replay_last, captures=len(captures),
                ms=elapsed / 1e6, leaves_s=len(rollbacks) * 1e9 / elapsed,
                capture_us=statistics.median(captures) / 1e3 if captures else 0,
                restore_us=statistics.median(restores) / 1e3,
                rollback_us=statistics.median(rollbacks) / 1e3,
                workspace=max(workspaces, default=0), **samples, **counters)


for level in args.levels:
    with contextlib.ExitStack() as stack:
        workers = {m: stack.enter_context(launch(m, level)) for m in modes}
        scenarios = [(1 if args.root_only else args.depth, n) for n in args.frames]
        if not args.dfs_only and not args.root_only:
            scenarios.insert(0, (1, 1))
        for depth, frames in scenarios:
            expected = None
            for rnd in range(-1, args.rounds):
                for mode in orders[rnd % len(orders)]:
                    result = run(workers[mode], frames, depth)
                    if expected is None:
                        expected = result['hash']
                    if result['hash'] != expected:
                        raise ValueError((level, frames, rnd, mode, expected, result))
                    print(json.dumps(dict(level=level, frames=frames, depth=depth,
                                          mode=mode, rnd=rnd, **result)), flush=True)

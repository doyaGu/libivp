"""A/B the actual single-worker BallanceToolkit sector search.

Run with BallanceToolkit on PYTHONPATH and a checkpoint-enabled NMO.
The independent verification runs collect all candidates, not just the winners.
"""
import argparse
import collections
from contextlib import closing
import gzip
import hashlib
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace

from ballance.autoplay.seek import commands, labels
from ballance.autoplay.sim import Sim
from ballance.autoplay.solve import Solver
from ballance.core.nmo import Nmo
from ballance.runtime.run_input import resolve_run_input
from ballance.verify.pool_search import SearchJournal, compare_searches, observation_digest, replay


def run(args, nmo, inp, sector, folder, batch, verify):
    start = time.perf_counter_ns()
    solver = Solver(nmo, args.game, inp.level_nmo, folder, log=lambda _: None, run_input=inp)
    with closing(Sim.start(nmo, args.game, inp.level_nmo, folder / 'game', sector,
                           inp.ball, backend='pool', workers=1, run_input=inp)) as root:
        pool = root.pool
        pool.advance_tree = batch
        if verify:
            root.run('ivp-state 1')
        seeker = solver.prepare_sector_seeker(sector, root, args.seed - 1)
        try:
            ops = collections.Counter()
            original = pool.exchange

            def exchange(op, **kwargs):
                ops[op] += 1
                return original(op, **kwargs)

            pool.exchange = exchange
            journal = SearchJournal(seeker.root)

            def merged(decisions, holders):
                # SearchJournal's verification backend calls the raw reply
                # snapshot. Production PoolSim calls the same field latest.
                journal.merged([
                    (SimpleNamespace(parent=a.parent, label=a.label, commands=a.commands,
                                     sim=SimpleNamespace(state=a.sim.state, snapshot=a.sim.latest)), n)
                    for a, n in decisions
                ], holders)

            before = time.perf_counter_ns()
            goal = seeker.seek(args.tries, on_round=merged if verify else None)
            end = time.perf_counter_ns()
            if goal is None:
                raise RuntimeError(f'no goal for {inp.level_nmo} S{sector} within {args.tries} tries')
            if batch and (not ops['advance_tree'] or not pool.advance_tree):
                raise RuntimeError('native advance_tree unavailable')
            route = commands(goal)
            metrics = dict(batch=batch, search_ms=(end-before)/1e6, to_goal_ms=(end-start)/1e6,
                           rpc=dict(ops), tries=seeker.tries, frames=seeker.frames,
                           goal=goal.state.frame, depth=goal.depth,
                           route_sha256=hashlib.sha256(json.dumps(route).encode()).hexdigest())
            outcome = None
            if verify:
                path = []
                node = goal
                while node.parent is not None:
                    path.append(journal.ids[node])
                    node = node.parent
                outcome = dict(root_digest=observation_digest(root.latest), rounds=journal.rounds,
                               route=route, labels=labels(goal), edges=path[::-1], frame=goal.state.frame)
                if len(journal.rounds) < 2 or not any(r['pruned'] for r in journal.rounds):
                    raise ValueError('no dynamic pruning')
        finally:
            seeker.close()
        if pool.branches != 1:
            raise ValueError(f'leaked {pool.branches - 1} branches')
    return metrics, outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--game', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--cases', nargs='+', default=['1.1', '6.2', '6.3', '2.1'])
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--tries', type=int, default=3500)
    parser.add_argument('--rounds', type=int, default=6)
    parser.add_argument('--timing-only', action='store_true')
    args = parser.parse_args()
    args.game = args.game.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    nmo = Nmo()
    for case in args.cases:
        level, sector = map(int, case.split('.'))
        inp = resolve_run_input(level, nmo, args.game, sector=sector)
        expected = None
        for rnd in range(0 if args.timing_only else -1, args.rounds):
            verify = rnd == -1
            pair = {}
            ref = None
            for batch in ((False, True) if rnd % 2 == 0 else (True, False)):
                with tempfile.TemporaryDirectory() as temp:
                    metrics, outcome = run(args, nmo, inp, sector, Path(temp), batch, verify)
                key = {k: metrics[k] for k in ('tries', 'frames', 'goal', 'depth', 'route_sha256')}
                if expected is None:
                    expected = key
                if key != expected:
                    raise ValueError(f'{case} round {rnd} diverged: {key} vs {expected}')
                pair['after' if batch else 'before'] = metrics
                if verify:
                    if ref is None:
                        ref = outcome
                    else:
                        compare_searches(ref, outcome)
            if verify:
                with tempfile.TemporaryDirectory() as temp:
                    pair['replay'] = replay(nmo, args.game, Path(temp), inp, sector, ref)
                with gzip.open(args.out / f'{case}.json.gz', 'wt') as f:
                    json.dump(ref, f, separators=(',', ':'))
                pair.update(rounds=len(ref['rounds']),
                            pruned=sum(len(r['pruned']) for r in ref['rounds']))
            print(json.dumps(dict(case=case, rnd=rnd, **pair)), flush=True)


if __name__ == '__main__':
    main()

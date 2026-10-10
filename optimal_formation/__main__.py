"""Command line interface: ``python -m optimal_formation`` (or the ``optimal-formation`` script).

Subcommands::

    maps                                    list the built-in scenarios of the original demos
    run --map ID [--stage K] [--seed S]     plan + schedule one stage of a built-in map
    run --random ROWSxCOLS --agents N [--holes PCT] [--seed S]
                                            a seeded random grid instance, generated exactly as
                                            the original GUI's "Launch simulation" does
    viewer ...                              the matplotlib viewer (optimal_formation.viewer), if
                                            installed

Common ``run`` options: ``--method`` (ordered_move | schedule5 | algorithm2 | distributed |
legacy_greedy), ``--compat`` (fixed | original), ``--order`` (java | sorted), ``--tiebreak``
(hungarian | lexmin), ``--json`` (machine-readable output; ``--positions`` adds the schedule).

Exit status: 0 on success, 2 on invalid input (``ValueError``), 3 when ``--compat original``
reproduces an exception of the original code (``OriginalCodeError``).
"""
from __future__ import annotations

import argparse
import importlib
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence

from . import (
    METHODS,
    OriginalCodeError,
    Result,
    list_maps,
    load_map,
    random_grid_instance,
    solve,
)

__all__ = ["main", "build_parser"]


def _rows_cols(text: str) -> List[int]:
    parts = text.lower().replace("*", "x").split("x")
    if len(parts) != 2 or not all(p.strip().isdigit() for p in parts):
        raise argparse.ArgumentTypeError("expected ROWSxCOLS, e.g. 21x21, got %r" % text)
    rows, cols = int(parts[0]), int(parts[1])
    if rows <= 0 or cols <= 0:
        raise argparse.ArgumentTypeError("rows and cols must be positive")
    return [rows, cols]


def _stage(text: str) -> Any:
    return int(text) if text.lstrip("-").isdigit() else text


def build_parser() -> argparse.ArgumentParser:
    # "optimal-formation" when run through the console script, else the module form.
    script = os.path.basename(sys.argv[0])
    prog = "optimal-formation" if script == "optimal-formation" else "python -m optimal_formation"
    p = argparse.ArgumentParser(prog=prog,
                                description="Distance-optimal formation planning and scheduling on graphs "
                                            "(Yu & LaValle, CDC 2012 / CDC 2013).")
    sub = p.add_subparsers(dest="command")

    sub.add_parser("maps", help="list the built-in maps")

    r = sub.add_parser("run", help="plan and schedule one instance")
    src = r.add_mutually_exclusive_group(required=True)
    src.add_argument("--map", metavar="ID", help="built-in map id (see 'maps')")
    src.add_argument("--random", metavar="ROWSxCOLS", type=_rows_cols, help="random grid instance")
    r.add_argument("--stage", type=_stage, default=0, help="map stage: index or original method name (default 0)")
    r.add_argument("--agents", type=int, help="number of agents (--random)")
    r.add_argument("--holes", type=float, default=0.0, metavar="PCT",
                   help="percentage of vertices removed at random (--random; the original GUI uses 20)")
    r.add_argument("--seed", type=int, default=None,
                   help="Math.random() seed: random instance (default 1) or the random hole band of a city map")
    r.add_argument("--method", choices=METHODS, default="ordered_move")
    r.add_argument("--compat", choices=("fixed", "original"), default="fixed")
    r.add_argument("--order", choices=("java", "sorted"), default="java")
    r.add_argument("--tiebreak", choices=("hungarian", "lexmin"), default="hungarian")
    r.add_argument("--max-steps", type=int, default=None,
                   help="step cap (ordered_move, distributed, legacy_greedy; schedule5 and algorithm2 have none "
                        "and reject it)")
    r.add_argument("--json", action="store_true", help="print a JSON object instead of text")
    r.add_argument("--positions", action="store_true", help="with --json: include positions[t][i] as (x, y)")

    v = sub.add_parser("viewer", help="open the matplotlib viewer (needs optimal_formation.viewer)")
    v.add_argument("args", nargs=argparse.REMAINDER, help="arguments for the viewer")
    return p


# ---------------------------------------------------------------------------
# maps
# ---------------------------------------------------------------------------


def _cmd_maps(out: Any) -> int:
    rows = []
    for mid in list_maps():
        m = load_map(mid)
        stages = ", ".join("%s (%d)" % (s.name, s.n) for s in m.stages) or "graph only"
        rows.append((mid, "%dx%d" % (m.rows, m.cols), m.holes.kind, stages, m.title))
    w = [max(len(r[k]) for r in rows) for k in range(3)]
    for r in rows:
        out.write("%-*s  %-*s  %-*s  %s\n    %s\n" % (w[0], r[0], w[1], r[1], w[2], r[2], r[4], r[3]))
    return 0


# ---------------------------------------------------------------------------
# run
# ---------------------------------------------------------------------------


def _solve(args: argparse.Namespace) -> Result:
    opts: Dict[str, Any] = {}
    if args.max_steps is not None:
        opts["max_steps"] = args.max_steps
    common = dict(method=args.method, compat=args.compat, order=args.order, tiebreak=args.tiebreak)
    if args.map is not None:
        return solve(args.map, stage=args.stage, seed=args.seed, **common, **opts)
    if args.agents is None:
        raise ValueError("--random needs --agents N")
    if not 0.0 <= args.holes < 100.0:
        raise ValueError("--holes must be in [0, 100)")
    rows, cols = args.random
    variant = "distributed" if args.method == "distributed" else "central"
    g, sets = random_grid_instance(rows, cols, args.agents, holes=args.holes > 0,
                                   seed=1 if args.seed is None else args.seed, variant=variant,
                                   compat=args.compat, order=args.order, hole_fraction=args.holes / 100.0)
    return solve(g, sets, **common, **opts)


def _describe(res: Result, args: argparse.Namespace) -> str:
    g = res.graph
    holes = len(g.removed_cells())
    if res.map_id is not None:
        head = "map %s, stage %s" % (res.map_id, res.stage)
        if args.seed is not None:
            head += ", seed %d" % args.seed
    else:
        head = "random %dx%d, %d agents, seed %d" % (g.rows, g.cols, res.n, 1 if args.seed is None else args.seed)
    head += " (%dx%d grid, %d holes)" % (g.rows, g.cols, holes)
    s = res.summary()
    lines = [
        head,
        "method %s, compat %s, order %s" % (res.method, res.compat, res.order),
        "%-22s %d" % ("n", s["n"]),
        "%-22s %d (optimal %d)" % ("total distance", s["total_distance"], s["optimal_total_distance"]),
        "%-22s %d" % ("makespan", s["makespan"]),
        "%-22s %d (l = %d)%s" % ("n + l - 1", s["n_plus_ell_minus_1"], s["ell"],
                                 "" if s["within_bound"] else "  EXCEEDED"),
        "%-22s %d (meets %d, head-ons %d)" % ("collisions", s["meets"] + s["head_ons"], s["meets"], s["head_ons"]),
        "%-22s %s" % ("terminated", s["terminated"]),
    ]
    if s["rejected_attempts"] and res.map_id is not None:
        lines.append("%-22s %d (addStartAndEnd rules of the %s code)"
                     % ("rejected pairs", s["rejected_attempts"],
                        "CDC'13" if res.method == "distributed" else "CDC'12"))
    return "\n".join(lines) + "\n"


def _cmd_run(args: argparse.Namespace, out: Any, err: Any) -> int:
    try:
        res = _solve(args)
    except OriginalCodeError as e:
        sched = getattr(e, "schedule", None)
        where = "" if sched is None else " after %d steps" % sched.steps_executed
        if args.json:
            json.dump({"exception": e.java_name, "message": str(e)}, out)
            out.write("\n")
        else:
            out.write("the original code throws %s%s: %s\n" % (e.java_name, where, e))
        return 3
    except (ValueError, KeyError) as e:
        err.write("error: %s\n" % (e.args[0] if e.args else e))
        return 2
    if args.json:
        json.dump(res.to_dict(positions=args.positions), out)
        out.write("\n")
    else:
        out.write(_describe(res, args))
    return 0


def _cmd_viewer(argv: Sequence[str], err: Any) -> int:
    try:
        viewer = importlib.import_module("optimal_formation.viewer")
    except ImportError as e:
        err.write("the viewer is not available (%s); install the 'viewer' extra (matplotlib)\n" % e)
        return 2
    return int(viewer.main(list(argv)) or 0)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "viewer":  # the viewer parses its own options (incl. --help)
        return _cmd_viewer(argv[1:], sys.stderr)
    args = parser.parse_args(argv)
    if args.command == "maps":
        return _cmd_maps(sys.stdout)
    if args.command == "run":
        return _cmd_run(args, sys.stdout, sys.stderr)
    parser.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())

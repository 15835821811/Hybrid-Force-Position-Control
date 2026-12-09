"""Run and verify the closed-chain research trials from the frozen initial state."""

import argparse
import os

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[variable] = "1"

from . import benchmark


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    trial = commands.add_parser("trial")
    trial.add_argument("id")
    trial.add_argument("--method", choices=benchmark.METHOD_NAMES, required=True)
    trial.add_argument("--case", default="nominal")
    trial.add_argument("--horizon", choices=("short", "post20", "post60"), default="post20")
    replay = commands.add_parser("replay")
    replay.add_argument("id")
    replay.add_argument("--check-frozen", action="store_true")
    replay.add_argument("--attempt", type=int, default=1)
    replay.add_argument("--phase-audit", action="store_true",
                        help="Localize independent dynamics residuals by capture phase")
    prefix = commands.add_parser("prefix")
    prefix.add_argument("id")
    prefix.add_argument("reference")
    args = parser.parse_args()
    if args.command == "trial":
        result = benchmark.evaluate(benchmark.OUTPUT, args.id, args.method, args.case, args.horizon)
        print(f"{args.id}: {result['status']}; {result['steps']} steps", flush=True)
        if result.get("error"):
            print(result["error"], flush=True)
            return 2
    elif args.command == "replay":
        result = benchmark.replay(benchmark.OUTPUT, args.id, check_frozen=args.check_frozen,
                                  attempt=args.attempt, phase_audit=args.phase_audit)
        print(f"{args.id}: replay {result['status']}; {result['steps']} steps", flush=True)
    else:
        result = benchmark.compare_trials(benchmark.OUTPUT, args.id, args.reference)
        print(f"{args.id}: {result['compared_samples']} matching samples", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

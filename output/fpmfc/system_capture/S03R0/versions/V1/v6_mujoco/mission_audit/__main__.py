"""CLI limited to G0 read-only audit and registered zero-control diagnostics."""
import argparse
from .common import OUT, RUNS, prepare, freeze, read_json, verify_implementation


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['prepare','test','source-preflight','freeze','execute','report'])
    p.add_argument('--label',default='final_preflight')
    args=p.parse_args()
    if args.mode=='prepare':prepare()
    elif args.mode=='test':
        from .testing import run_tests
        run_tests(args.label)
    elif args.mode=='source-preflight':
        from .pipeline import source_preflight
        source_preflight()
    elif args.mode=='freeze':freeze()
    elif args.mode=='execute':
        verify_implementation()
        if read_json(OUT/'entry_acceptance.json')['status']!='PASS_WITH_RETAINED_HISTORICAL_GAPS':
            raise RuntimeError('Source preflight required')
        from .pipeline import audit_history,calibrate,replay_calibration,CALIBRATION
        for name in RUNS:audit_history(name)
        for name in CALIBRATION:
            calibrate(name)
            replay_calibration(name)
    elif args.mode=='report':
        from .report import report
        report()


if __name__=='__main__':main()

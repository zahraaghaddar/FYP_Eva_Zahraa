"""Audit the current timestamped native-motion trace against its input XML.

Usage: python3 audit_motion_trace.py scenario.xml autonomous_trace.log
Add --require-mission / --require-restored for an acceptance run.
"""
import argparse
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
from test_adaptive import evaluate


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config',type=Path)
    parser.add_argument('trace',type=Path)
    parser.add_argument('--require-mission',action='store_true')
    parser.add_argument('--require-restored',action='store_true')
    parser.add_argument('--runtime-log',type=Path)
    args=parser.parse_args()
    text=args.trace.read_text()
    report=evaluate(ET.parse(args.config),text)
    if args.require_mission:
        assert 'MISSION all_task_sites_observed_and_externally_completed' in text, 'mission not completed'
    if args.require_restored:
        assert ' MISSION_RESTORED ' in text, 'full mission restoration not verified'
        assert report['exact_original_cells'] and report['exact_original_orientations']
    if args.runtime_log:
        runtime=re.sub(r'\x1b\[[0-9;]*m','',args.runtime_log.read_text())
        motions=re.search(r'Number of motions processed:\s*(\d+)',runtime)
        assert motions and int(motions[1])==report['native_pivots'], 'native statistics disagree with trace'
    report['limitation']='Reconstructs positions, orientations, approvals and inverse order; does not independently simulate swept geometry or mechanical stability.'
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()

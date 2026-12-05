"""Recover a completed session's best lap from recorded control/lap telemetry.

No driving, replanning, or alteration of original telemetry. The same selector is
used as live recording, including all controller samples between lap packets.
"""
import argparse
import json
from pathlib import Path
from autodrive_roboracer.race_records import CleanLapBest


def recover(run):
    run=Path(run)
    session=[json.loads(s) for s in (run/'session.jsonl').read_text().splitlines()]
    if session[-1]['phase']!='finished':
        raise ValueError('Session did not finish normally; do not promote it.')
    control=[json.loads(s) for s in next((run/'racing').glob('nmpc_*.jsonl')).read_text().splitlines()]
    evaluation=[json.loads(s) for s in (run/'evaluation.jsonl').read_text().splitlines()]
    events=[(r['stamp_s'],0,r) for r in control]
    events.extend((r['lap_state']['stamp_s'],1,r['lap_state']) for r in evaluation
                  if r.get('lap_state'))
    events.sort(key=lambda item:(item[0],item[1]))
    selector=CleanLapBest()
    status,telemetry={},None
    for _,kind,value in events:
        if kind==0:
            status=value
        else:
            telemetry=value
        selector.observe(telemetry,status)
    if selector.best is None:
        raise ValueError('No eligible complete lap in recorded telemetry.')
    target=run/'best_candidate.json'
    if target.exists() and json.loads(target.read_text())!=selector.best:
        raise ValueError('Preserve existing best candidate; conflicting recovery.')
    target.write_text(json.dumps(selector.best,indent=2)+'\n',encoding='utf-8')
    report=dict(candidate=selector.best,source='all recorded controller samples and lap-state packets',
                controller_samples=len(control),evaluation_packets=len(evaluation),
                original_telemetry_unchanged=True,simulator_driven=False)
    (run/'lap_recovery.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    print(json.dumps(recover(parser.parse_args().run),indent=2))

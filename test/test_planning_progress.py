"""Periodic best-path reporting while the optimizer is busy."""
import json
import time

from autodrive_roboracer.planning_progress import PlanningProgress
from test_lap_time_planning import synthetic_corridor


def test_progress_repeats_best_validated_candidate_and_saves_preview(tmp_path, capsys):
    _, corridor = synthetic_corridor()
    validation = dict(valid=True, tracking_angle_valid=True, minimum_footprint_clearance_m=.21)
    with PlanningProgress(tmp_path, .015) as progress:
        progress.update(corridor.reference, 10., validation, 'searching')
        progress.update(corridor.reference, 12., validation, 'worse candidate')
        time.sleep(.075)
    messages = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    reports = [m for m in messages if m.get('estimated_lap_s') == 10.]
    assert len(reports) >= 3
    assert reports[-1]['search_stage'] == 'optimization complete'
    checkpoint = json.loads((tmp_path/'best_path_so_far.json').read_text())
    assert checkpoint['estimated_lap_s'] == 10.
    assert checkpoint['diagnostic_only'] and not checkpoint['simulator_validated']
    assert len(checkpoint['xy']) > 20
    assert not progress.thread.is_alive()


def test_unvalidated_or_tracking_invalid_candidates_are_never_previews(tmp_path):
    _, corridor = synthetic_corridor()
    progress = PlanningProgress(tmp_path)
    for validation in (dict(valid=False, tracking_angle_valid=True),
                       dict(valid=True, tracking_angle_valid=False)):
        progress.update(corridor.reference, 8., validation, 'unsafe')
    assert progress.best is None
    assert not (tmp_path/'best_path_so_far.json').exists()

"""Generate and retain a route from a saved map without starting any ROS driver."""
import argparse
import json
from pathlib import Path
import sys
import yaml

from autodrive_roboracer.map_library import save_map
from autodrive_roboracer.planning_settings import validate_tuning, planning_vehicle, tune_controller
from autodrive_roboracer.planning_diagnostics import run_planner_logged, announce
from autodrive_roboracer.track_planning import generate
from autodrive_roboracer.lap_time_sqp import controller_seed_scorer


def generate_saved_map(base, source, output, generator, tuning=None,
                       planning_timeout=900., search_seconds=600., progress_interval=10.):
    base, output = Path(base), Path(output)
    if generator not in ('original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'):
        raise ValueError('unknown path generator')
    tuning = validate_tuning(tuning)
    item = save_map(base, source)
    output.mkdir(parents=True, exist_ok=False)
    controller = tune_controller(yaml.safe_load((base/'config/racing_combined.yaml').read_text()), tuning)
    controller['nmpc_tracker']['ros__parameters']['speed_profile_strategy'] = generator
    config_file = output/'selected_controller.yaml'
    config_file.write_text(yaml.safe_dump(controller))
    baseline = output/'minimum_curvature'
    generate(item['map_file'], baseline, planning_vehicle(tuning), clockwise=item['clockwise'],
             start=item['planning_start'][:2], max_seconds=max(1., .25*planning_timeout),
             candidate_score=controller_seed_scorer(config_file, generator))
    route = base/'generated_paths'/item['map_id']/(output.name+'_'+generator)
    with (output/'planning.log').open('x') as log:
        run_planner_logged([sys.executable, '-m', 'autodrive_roboracer.lap_time_planning',
                            '--map', item['map_file'], '--baseline-directory', str(baseline),
                            '--controller-config', str(config_file), '--output', str(route),
                            '--generator', generator, '--iterations', '30', '--search-seconds',
                            str(min(search_seconds, .75*planning_timeout)), '--progress-interval',
                            str(progress_interval)], log, timeout=planning_timeout)
    report = json.loads((route/'report.json').read_text())
    record = dict(map_id=item['map_id'], map_source=item['source'], track_id=item['track_id'],
                  generator=generator, tuning=tuning, estimated_lap_s=report['estimated_lap_s'],
                  planning_settings=dict(planning_timeout=planning_timeout,
                                         search_seconds=min(search_seconds, .75*planning_timeout),
                                         progress_interval=progress_interval),
                  simulator_validated=False, diagnostic_source=str(output))
    temporary = route/'generation.tmp'
    temporary.write_text(json.dumps(record, indent=2)+'\n')
    temporary.replace(route/'generation.json')
    announce('saved_map_generation', 'completed', directory=str(route), **record)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', required=True)
    parser.add_argument('--source', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--generator', default='original')
    parser.add_argument('--tuning-json', default='{}')
    parser.add_argument('--planning-timeout', type=float, default=900.)
    parser.add_argument('--search-seconds', type=float, default=600.)
    parser.add_argument('--progress-interval', type=float, default=10.)
    args = parser.parse_args()
    generate_saved_map(args.base, args.source, args.output, args.generator,
                       json.loads(args.tuning_json), args.planning_timeout,
                       args.search_seconds, args.progress_interval)


if __name__ == '__main__':
    main()

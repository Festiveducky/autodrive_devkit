"""Recorded bounded pace experiment, run alongside validate_mapping.py.

Never arms the car. Changes only the existing tracker's pace parameter, preserving
its path and actuator ownership. Stops the experiment on faults or prolonged pauses.
"""

import argparse
import json
from pathlib import Path
import time

import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import String, Int32
from std_srvs.srv import SetBool

from autodrive_roboracer.pace_schedule import PaceSchedule


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output')
    parser.add_argument('--maximum', type=float, default=6.)
    parser.add_argument('--laps-per-stage', type=int, default=2)
    parser.add_argument('--seconds', type=float, default=360.)
    parser.add_argument('--arm-timeout', type=float, default=60.)
    args = parser.parse_args()
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=True)
    log = (root/'pace_changes.jsonl').open('x')
    rclpy.init()
    node = rclpy.create_node('bounded_pace_experiment')
    client = node.create_client(SetParameters, '/nmpc_tracker/set_parameters')
    enable = node.create_client(SetBool, '/nmpc/enable')
    state, schedule, pending = {}, None, None
    kept = [node.create_subscription(String, '/nmpc/status',
            lambda m: state.update(status=json.loads(m.data), receipt=time.monotonic()), 1),
            node.create_subscription(Int32, '/autodrive/roboracer_1/lap_count',
            lambda m: state.update(lap=m.data), 1)]
    created = time.monotonic()
    started, last_healthy, seen_enabled, result = None, None, False, 'duration'

    def record(event):
        origin = created if started is None else started
        log.write(json.dumps(dict(elapsed_s=time.monotonic()-origin, **event))+'\n')
        log.flush()
        print(json.dumps(event), flush=True)

    try:
        while True:
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if started is None and now-created > args.arm_timeout:
                result = 'not armed within startup window'
                break
            if started is not None and now-started >= args.seconds:
                break
            status = state.get('status')
            if not status or 'lap' not in state:
                continue
            if not seen_enabled:
                if not status.get('enabled'):
                    continue
                seen_enabled, last_healthy = True, now
                started = now
                schedule = PaceSchedule(status['route_length_m'], status['pace_m_s'],
                                        args.maximum, laps_per_stage=args.laps_per_stage)
                record({'event': 'started', 'pace_m_s': schedule.pace})
            if not status.get('enabled') or status.get('fault'):
                result = status.get('fault') or 'driver disabled'
                break
            if status.get('healthy'):
                last_healthy = now
            recovering = status.get('localization_recovery') and status.get('reason') == 'tracking'
            if (now-last_healthy > 1. and not recovering) or now-state['receipt'] > .4:
                result = 'persistent tracking pause or stale status'
                break
            if pending is not None:
                future, requested = pending
                if not future.done():
                    continue
                responses = future.result().results
                if responses and responses[0].successful:
                    schedule.accepted(requested, status['progress_m'], state['lap'])
                    record({'event': 'increased', 'pace_m_s': requested, 'lap': state['lap'],
                            'progress_m': status['progress_m']})
                else:
                    result = 'parameter change rejected'
                    break
                pending = None
            proposal = schedule.observe(status, state['lap'], now)
            if proposal == 'complete':
                result = 'maximum tested pace completed'
                break
            if proposal is not None and client.service_is_ready():
                request = SetParameters.Request(parameters=[
                    Parameter('pace', value=float(proposal)).to_parameter_msg()])
                pending = (client.call_async(request), proposal)
    finally:
        if seen_enabled and enable.wait_for_service(timeout_sec=2.):
            future = enable.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
        record({'event': 'finished', 'result': result,
                'highest_requested_pace_m_s': None if schedule is None else schedule.pace})
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    assert kept


if __name__ == '__main__':
    main()

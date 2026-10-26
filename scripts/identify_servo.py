"""Fit command-to-steering delay/servo time in physical simulator seconds, held out."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
from sensor_msgs.msg import JointState
from scipy.signal import lfilter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()
    series = []
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as database:
        ids = dict(database.execute('select name,id from topics'))
        for name, gain in [('steering_command', .48), ('steering', .97)]:
            stamped = name == 'steering' and '/autodrive/roboracer_1/steering_state' in ids
            topic = 'steering_state' if stamped else name
            rows = []
            for stamp, blob in database.execute(
                    'select timestamp,data from messages where topic_id=? order by timestamp',
                    (ids['/autodrive/roboracer_1/'+topic],)):
                m = deserialize_message(blob, JointState if stamped else Float32)
                if stamped:
                    stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                    value = m.position[0]
                else:
                    stamp, value = stamp/1e9, m.data
                rows.append([stamp, value*gain])
            series.append(np.asarray(rows))
    command, feedback = series
    dt = .005
    t = np.arange(max(command[0, 0], feedback[0, 0])+.2,
                  min(command[-1, 0], feedback[-1, 0])-.2, dt)
    y = np.interp(t, feedback[:, 0], feedback[:, 1])
    split = int(.6*len(t))

    def score(delay, tau):
        indices = np.clip(np.searchsorted(command[:, 0], t-delay, side='right')-1,
                          0, len(command)-1)
        u = command[indices, 1]
        a = np.exp(-dt/tau)
        prediction, _ = lfilter([1-a], [1., -a], u, zi=[a*y[0]])
        gain = float(np.clip(prediction[:split]@y[:split]
                             / max(prediction[:split]@prediction[:split], 1e-9), .8, 1.2))
        error = gain*prediction-y
        return dict(delay_s=float(delay), time_constant_s=float(tau), gain_multiplier=gain,
                    train_rms_rad=float(np.sqrt(np.mean(error[:split]**2))),
                    heldout_rms_rad=float(np.sqrt(np.mean(error[split:]**2))))

    rows = [score(delay, tau) for delay in np.arange(0., .2001, .005)
            for tau in (.005, .01, .015, .02, .03, .05, .075, .1)]
    best = min(rows, key=lambda row: row['train_rms_rad'])
    prior = score(.15, .02)
    deployed = score(.065, .03)
    report = dict(best=best, prior=prior, ground_truth_used=False,
                  previous_receipt_time_candidate=deployed,
                  feedback_header_stamped=stamped,
                  accepted=bool(stamped and best['heldout_rms_rad']
                                < .8*deployed['heldout_rms_rad']),
                  evidence='simulation-time command/feedback fit; not a tire-grip estimate')
    Path(args.output).write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()

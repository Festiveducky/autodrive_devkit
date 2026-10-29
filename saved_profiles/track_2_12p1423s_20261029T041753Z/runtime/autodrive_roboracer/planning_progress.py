"""Periodic progress and an atomic preview of the best validated candidate."""
import json
import math
from pathlib import Path
import threading
import time

from autodrive_roboracer.track_planning import arc_samples


class PlanningProgress:
    def __init__(self, root, interval=10., generator='original'):
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError('progress interval must be positive and finite')
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.interval, self.generator = interval, generator
        self.started = time.monotonic()
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.best = None
        self.search_stage = 'validating initial path'
        self.thread = None

    def set_stage(self, stage):
        with self.lock:
            self.search_stage = stage

    def update(self, path, seconds, validation, stage):
        if (not validation.get('valid') or not validation.get('tracking_angle_valid')
                or not math.isfinite(seconds) or seconds <= 0):
            return
        with self.lock:
            if self.best is not None and seconds >= self.best['estimated_lap_s']-1e-9:
                return
        _, xy, _, _, length = arc_samples(path, .15)
        data = dict(estimated_lap_s=float(seconds), length_m=length,
                    clearance_m=validation['minimum_footprint_clearance_m'],
                    validation=validation, xy=xy.tolist(), generator=self.generator,
                    diagnostic_only=True, simulator_validated=False)
        checkpoint = self.root/'best_path_so_far.json'
        temporary = self.root/'best_path_so_far.tmp'
        temporary.write_text(json.dumps(data, allow_nan=False)+'\n')
        temporary.replace(checkpoint)
        with self.lock:
            self.best = {key: data[key] for key in ('estimated_lap_s', 'length_m', 'clearance_m')}
            self.best['checkpoint'] = str(checkpoint)
            self.search_stage = stage

    def emit(self):
        with self.lock:
            data = dict(stage='best_path_progress', generator=self.generator,
                        search_stage=self.search_stage, elapsed_s=time.monotonic()-self.started,
                        **(self.best or dict(estimated_lap_s=None)))
        print(json.dumps(data, allow_nan=False), flush=True)

    def _run(self):
        while not self.stop.wait(self.interval):
            self.emit()

    def __enter__(self):
        self.emit()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *args):
        self.stop.set()
        self.thread.join(timeout=2.)
        self.set_stage('optimization complete' if args[0] is None else 'planning failed')
        self.emit()

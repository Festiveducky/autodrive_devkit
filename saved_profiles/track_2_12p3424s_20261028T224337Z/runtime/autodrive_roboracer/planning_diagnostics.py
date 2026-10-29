"""Structured, flushed diagnostics for offline planning stages."""
import json
import math
import time
import threading
import subprocess
from contextlib import contextmanager


def announce(stage, event, **details):
    def clean(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        if isinstance(value, dict):
            return {key: clean(item) for key, item in value.items()}
        if isinstance(value, (tuple, list)):
            return [clean(item) for item in value]
        return value
    print(json.dumps(clean(dict(stage=stage, event=event, **details)), allow_nan=False), flush=True)


def validation_details(result):
    if 'minimum_footprint_clearance_m' not in result:
        return dict(valid=result['valid'], reasons=[result.get('reason', 'invalid candidate')])
    reasons = []
    if result['minimum_footprint_clearance_m'] < result['required_clearance_m']:
        reasons.append('footprint clearance')
    if not result['steering_valid']:
        reasons.append('steering limit')
    if result.get('tracking_angle_valid') is False:
        reasons.append('tracking steering angle')
    if result['self_intersection']:
        reasons.append('self-intersection')
    if result['seam_error'] >= 1e-7:
        reasons.append('seam discontinuity')
    return dict(valid=result['valid'], reasons=reasons,
                clearance_m=result['minimum_footprint_clearance_m'],
                required_clearance_m=result['required_clearance_m'],
                clearance_margin_m=result['minimum_footprint_clearance_m']-result['required_clearance_m'],
                peak_curvature_per_m=result['peak_curvature_per_m'],
                curvature_limit_per_m=result['curvature_limit_per_m'],
                seam_error=result['seam_error'], self_intersection=result['self_intersection'])


def qp_completed(stage, result, **details):
    """Report both solved and limited proposals before nonlinear checking."""
    announce(stage, 'completed', status=getattr(result.info, 'status', str(result.info.status_val)),
             solve_s=getattr(result.info, 'run_time', None),
             solver_iterations=getattr(result.info, 'iter', None),
             primal_residual=getattr(result.info, 'prim_res', None),
             dual_residual=getattr(result.info, 'dual_res', None),
             limited=result.info.status_val in (7, 8), **details)


def run_planner_logged(command, log, timeout, emit=None):
    """Stream the planner through a pipe; never tail the Docker shared filesystem."""
    if emit is None:
        emit = lambda line: print(line, end='', flush=True)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, encoding='utf-8', errors='replace', bufsize=1)

    def pump():
        for line in process.stdout:
            log.write(line)
            log.flush()
            emit(line)

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()
    try:
        code = process.wait(timeout=timeout)
    except BaseException:
        process.kill()
        process.wait()
        raise
    finally:
        reader.join()
        process.stdout.close()
    if code:
        raise subprocess.CalledProcessError(code, command)


@contextmanager
def checking(stage):
    started = time.monotonic()
    announce(stage, 'started')
    try:
        yield
    except Exception as exc:
        announce(stage, 'failed', elapsed_s=time.monotonic()-started, reason=str(exc))
        raise
    else:
        announce(stage, 'completed', elapsed_s=time.monotonic()-started)

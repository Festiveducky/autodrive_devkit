"""Process-isolated optimizer with bounded result age and termination on a hang."""

from dataclasses import asdict
import multiprocessing as mp
import time


def _run(connection, map_file, path_file, vehicle_values, config_values):
    from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, load_validated_path
    from autodrive_roboracer.nonlinear_mpc import MPCConfig
    from autodrive_roboracer.realtime_mpc import RealtimeMPC
    try:
        grid, vehicle = TrackMap.load(map_file), PlanningConfig(**vehicle_values)
        load_validated_path(path_file, grid, vehicle)
        model = RealtimeMPC(grid, vehicle, MPCConfig(**config_values))
        connection.send({'ready': True})
        while True:
            request = connection.recv()
            result = model.solve(request['state'], request['previous'], request['references'],
                                 queued_controls=request.get('queued_controls'))
            result.update(generation=request['generation'], sent=request['sent'])
            if not result['valid']:
                result.update(initial_state=request['state'].tolist(),
                              previous_command=request['previous'].tolist(),
                              references=request['references'].tolist())
                if request.get('queued_controls') is not None:
                    result['queued_controls'] = request['queued_controls'].tolist()
            connection.send(result)
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        connection.send({'ready': False, 'error': str(exc)})
    finally:
        connection.close()


class SolverWorker:
    def __init__(self, map_file, path_file, vehicle, config):
        context = mp.get_context('spawn')
        self.connection, child = context.Pipe()
        self.process = context.Process(target=_run, args=(child, map_file, path_file,
                                       asdict(vehicle), asdict(config)), daemon=True)
        self.process.start()
        child.close()
        self.ready = self.busy = False
        self.sent = None
        self.timeout = config.solve_deadline+.08
        self.error = None

    def submit(self, state, previous, references, generation, queued_controls=None):
        if not self.ready or self.busy:
            return
        self.sent = time.monotonic()
        self.connection.send({'state': state, 'previous': previous, 'references': references,
                              'generation': generation, 'sent': self.sent,
                              'queued_controls': queued_controls})
        self.busy = True

    def poll(self):
        if self.error:
            return None
        if self.connection.poll():
            try:
                result = self.connection.recv()
            except EOFError:
                self.error = 'solver worker exited'
                return None
            if 'ready' in result:
                self.ready = result['ready']
                self.error = result.get('error')
                return None
            self.busy = False
            return result
        if self.busy and time.monotonic()-self.sent > self.timeout:
            self.error = 'optimizer hard deadline exceeded'
            self.ready = False
            self.process.terminate()
        elif not self.process.is_alive():
            self.error = self.error or 'solver process unavailable'
        return None

    def close(self):
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(timeout=.5)
        self.connection.close()

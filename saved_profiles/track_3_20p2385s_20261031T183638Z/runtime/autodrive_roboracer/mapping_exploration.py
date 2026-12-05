"""Search observed SLAM free space for new track, then follow it with safe arcs."""

import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from autodrive_roboracer.mapping_gap import MappingCommand, arc_clearance
from autodrive_roboracer.lidar_observations import bounded_ranges


class MapExplorer:
    """Frontier search with a traveled-corridor exclusion; unknown stays blocked.

    Poses and history must share the occupancy grid's world frame. The ROS driver
    stores history in odometry and transforms it with the latest SLAM correction.
    LiDAR footprint checks remain the final authority before issuing any motion.
    """

    def __init__(self, clearance=.25):
        self.clearance = clearance
        self.grid = None
        self.reset()

    def reset(self):
        self.path = np.empty((0, 2))
        self.goal = None
        self.reason = 'waiting for SLAM exploration route'
        self.mode = 'waiting'

    def update_grid(self, data, resolution, origin, yaw=0., *, scan=None, pose=None):
        data = np.asarray(data)
        if data.ndim != 2 or not data.size or resolution <= 0:
            raise ValueError('invalid exploration occupancy grid')
        if not np.isfinite([resolution, *origin, yaw]).all():
            raise ValueError('invalid exploration grid geometry')
        if scan is not None and pose is not None:
            data = self.observed_free_space(data, resolution, origin, yaw, scan, pose)
        # Conservative pooling bounds graph size while retaining every obstacle
        # and unknown cell. It never fills gaps between SLAM's observed rays.
        factor = max(1, int(math.ceil(.10/resolution)))
        height, width = (math.ceil(n/factor) for n in data.shape)
        padded = np.full((height*factor, width*factor), -1, dtype=np.int16)
        padded[:data.shape[0], :data.shape[1]] = data
        blocks = padded.reshape(height, factor, width, factor)
        free = np.all((blocks >= 0) & (blocks < 35), axis=(1, 3))
        unknown = np.any(blocks < 0, axis=(1, 3))
        self.occupied = np.any(blocks >= 35, axis=(1, 3))
        self.resolution = resolution*factor
        self.origin = np.asarray(origin, dtype=float)
        self.rotation = np.array([[math.cos(yaw), -math.sin(yaw)],
                                  [math.sin(yaw), math.cos(yaw)]])
        self.grid = free
        self.field = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*self.resolution
        self.safe = self.field >= self.clearance+self.resolution/math.sqrt(2)
        # A frontier is observed free space directly adjoining unknown space.
        # Unknown behind an occupied wall is not an exploration opening.
        edge_unknown = np.pad(unknown, 1, constant_values=True)
        frontier = free & ndimage.binary_dilation(edge_unknown)[1:-1, 1:-1]
        labels, count = ndimage.label(frontier)
        sizes = np.bincount(labels.ravel())
        keep = sizes >= max(3, math.ceil(.4/self.resolution))
        keep[0] = False
        frontier = keep[labels] if count else np.zeros_like(free)
        self.frontier_band = (ndimage.distance_transform_edt(~frontier)*self.resolution < .8
                              if np.any(frontier) else np.zeros_like(free))

    @staticmethod
    def observed_free_space(data, resolution, origin, yaw, scan, pose):
        """Add fresh measured free rays without altering SLAM occupied cells.

        Karto ignores +inf when building its occupancy raster. Trace these
        censored observations only through sensor range, without creating an
        occupied endpoint, interpolating unseen space, or clearing known walls.
        """
        if not np.isfinite([*pose, scan.angle_min, scan.angle_increment]).all():
            raise ValueError('invalid scan pose or angles')
        if scan.angle_increment <= 0:
            raise ValueError('invalid scan angle increment')
        observations = bounded_ranges(scan.ranges, scan.range_min, scan.range_max)
        angles = scan.angle_min+np.arange(len(scan.ranges))*scan.angle_increment+pose[2]
        sensor = np.asarray(pose[:2])+.2733*np.array([math.cos(pose[2]), math.sin(pose[2])])
        travel = np.arange(0., scan.range_max, resolution*.45)
        points = sensor+travel[:, None, None]*np.column_stack((np.cos(angles), np.sin(angles)))
        rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        cells = np.floor((points-origin) @ rotation/resolution).astype(int)
        height, width = data.shape
        inside = ((cells[..., 0] >= 0) & (cells[..., 0] < width)
                  & (cells[..., 1] >= 0) & (cells[..., 1] < height))
        x, y = np.clip(cells[..., 0], 0, width-1), np.clip(cells[..., 1], 0, height-1)
        # Stop each ray at the first SLAM wall, even if that ray disagrees.
        stopped = np.maximum.accumulate((data[y, x] >= 35) | ~inside, axis=0)
        limit = observations.distance_m-np.where(observations.beyond_range, 0., resolution)
        clear = (inside & ~stopped & observations.valid[None, :]
                 & (travel[:, None] < limit[None, :]))
        result = data.copy()
        result[y[clear], x[clear]] = 0
        return result

    def cells(self, points):
        return np.floor((np.asarray(points)-self.origin) @ self.rotation
                        / self.resolution).astype(int)

    def world(self, cells):
        return (np.asarray(cells)+.5)*self.resolution @ self.rotation.T+self.origin

    def plan(self, pose, history=()):
        """Route to an unvisited frontier, or finish a circuit through its start."""
        self.path = np.empty((0, 2))
        if self.grid is None:
            self.reason = 'waiting for SLAM occupancy grid'
            return
        pose = np.asarray(pose, dtype=float)
        if pose.shape != (3,) or not np.isfinite(pose).all():
            self.reason = 'invalid SLAM exploration pose'
            return
        height, width = self.grid.shape
        yy, xx = np.indices(self.grid.shape)
        centers = self.world(np.column_stack((xx.ravel(), yy.ravel()))).reshape(height, width, 2)
        relative = centers-pose[:2]
        distance = np.linalg.norm(relative, axis=2)
        forward = relative[..., 0]*math.cos(pose[2])+relative[..., 1]*math.sin(pose[2])
        safe = self.safe.copy()
        # A graph cannot drive a car backwards or pivot in place at its source.
        safe[(distance < .8) & (forward < -.15)] = False
        history = np.asarray(history, dtype=float).reshape(-1, 2)
        visited = np.zeros_like(safe)
        traveled = 0.
        closure = False
        closure_goal = None
        if len(history) > 1:
            segments = np.linalg.norm(np.diff(history, axis=0), axis=1)
            traveled = float(segments.sum())
            age = np.r_[np.cumsum(segments[::-1])[::-1], 0.]
            old = history[age > 1.2]
            indices = self.cells(old)
            inside = ((indices[:, 0] >= 0) & (indices[:, 0] < width)
                      & (indices[:, 1] >= 0) & (indices[:, 1] < height))
            visited[indices[inside, 1], indices[inside, 0]] = True
            if np.any(visited):
                visited = ndimage.distance_transform_edt(~visited)*self.resolution < .75
            # The first few meters may be crossed to close a genuinely new lap.
            # This exception is local to the start, never a general backtrack.
            initial = history[min(len(history)-1, max(1, int(np.searchsorted(
                np.r_[0., np.cumsum(segments)], 1.))))]-history[0]
            closure = (traveled > 15 and np.linalg.norm(pose[:2]-history[0]) < 4.
                       and initial @ [math.cos(pose[2]), math.sin(pose[2])] > 0)
            if closure:
                visited[np.linalg.norm(centers-history[0], axis=2) < 1.5] = False
                closure_goal = history[0]+initial
            safe[visited & (distance > .8)] = False
        start = self.cells(pose[:2])
        inside_start = 0 <= start[0] < width and 0 <= start[1] < height
        if inside_start and not self.grid[start[1], start[0]] and not self.occupied[start[1], start[0]]:
            # At rest SLAM has not observed the blind patch behind its forward
            # mounted LiDAR, including the car's own center. Seed just ahead in
            # observed free space; do not paint that blind patch free. The live
            # LiDAR footprint check must still approve the approach to the seed.
            lateral = -relative[..., 0]*math.sin(pose[2])+relative[..., 1]*math.cos(pose[2])
            seeds = safe & (distance < .8) & (forward > .15) & (abs(lateral) < .5)
            seed_score = np.where(seeds, distance+2*abs(lateral), math.inf)
            if np.isfinite(seed_score).any():
                seed_id = int(np.argmin(seed_score))
                start = np.array([seed_id % width, seed_id // width])
        if not (inside_start and safe[start[1], start[0]]):
            self.reason = 'SLAM pose is outside clearance-safe free space'
            return
        # Eight-connected weighted search; diagonal edges cannot cut corners.
        ids = np.arange(height*width).reshape(height, width)
        rows, columns, weights = [], [], []
        for dx, dy in ((1, 0), (0, 1), (1, 1), (-1, 1)):
            x0, x1 = max(0, -dx), min(width, width-dx)
            y0, y1 = 0, height-dy
            a = (slice(y0, y1), slice(x0, x1))
            b = (slice(y0+dy, y1+dy), slice(x0+dx, x1+dx))
            valid = safe[a] & safe[b]
            if dx and dy:
                valid &= safe[y0:y1, x0+dx:x1+dx] & safe[y0+dy:y1+dy, x0:x1]
            source, target = ids[a][valid], ids[b][valid]
            room = np.minimum(self.field[a][valid], self.field[b][valid])
            cost = math.hypot(dx, dy)*self.resolution*(1.+.3/np.maximum(room, .05))
            rows.extend((source, target)); columns.extend((target, source)); weights.extend((cost, cost))
        graph = coo_matrix((np.concatenate(weights), (np.concatenate(rows), np.concatenate(columns))),
                           shape=(height*width, height*width)).tocsr()
        costs, predecessors = dijkstra(graph, indices=int(ids[start[1], start[0]]),
                                       return_predecessors=True)
        candidates = safe & self.frontier_band & ~visited & (distance > 1.2)
        short_frontier = False
        if not np.any(candidates & np.isfinite(costs.reshape(height, width))):
            # A partial map may expose less than 1.2 m of reachable road. Make
            # a shorter measured advance rather than rejecting every frontier.
            candidates = safe & self.frontier_band & ~visited & (distance > .55)
            short_frontier = True
        self.mode = 'frontier'
        if closure:
            # Once the road connects back to the start, finish that circuit.
            candidates = safe & (np.linalg.norm(centers-closure_goal, axis=2) < .25)
            self.mode = 'close circuit'
        scores = costs.reshape(height, width)-1.5*np.minimum(self.field, 1.)
        if short_frontier and not closure:
            scores = np.where(np.isfinite(scores), -distance-.2*self.field, math.inf)
        scores[~candidates] = math.inf
        if not np.isfinite(scores).any():
            self.reason = 'no unvisited reachable SLAM frontier; holding position'
            self.goal = None
            return
        goal_id = int(np.argmin(scores))
        route = [goal_id]
        source_id = int(ids[start[1], start[0]])
        while route[-1] != source_id:
            parent = int(predecessors[route[-1]])
            if parent < 0 or len(route) > height*width:
                self.reason = 'SLAM frontier route unavailable'
                return
            route.append(parent)
        route = np.asarray(route[::-1])
        self.path = self.world(np.column_stack((route % width, route // width)))
        self.goal = self.path[-1].copy()
        self.reason = 'following SLAM '+self.mode

    def command(self, scan, config, pose, previous_steering=0.):
        """Track the searched route using forward arcs with fresh LiDAR checks."""
        if len(self.path) < 2:
            return MappingCommand(reason=self.reason)
        pose = np.asarray(pose)
        nearest = int(np.argmin(np.linalg.norm(self.path-pose[:2], axis=1)))
        path = self.path[nearest:]
        along = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        if along[-1] < .2:
            return MappingCommand(reason='SLAM frontier reached; waiting for updated route')
        limit = min(len(path), int(np.searchsorted(along, 2.5))+1)
        path, along = path[:limit], along[:limit]
        target = path[min(len(path)-1, int(np.searchsorted(along, 1.)))]-pose[:2]
        angle = math.atan2(target[1], target[0])-pose[2]
        angle = math.atan2(math.sin(angle), math.cos(angle))
        candidates = []
        for steering in np.linspace(-1., 1., 13):
            clearance = arc_clearance(scan, float(steering), config,
                                      lidar_to_rear=.2733+.5*config.wheelbase)
            if clearance <= .55:
                continue
            travel = min(1., clearance-.2)
            curvature = math.tan(steering*config.max_steering_angle)/config.wheelbase
            yaw = curvature*travel
            local = (np.array([travel, 0.]) if abs(curvature) < 1e-8 else
                     np.array([math.sin(yaw)/curvature, (1.-math.cos(yaw))/curvature]))
            # Routes use the odometry base center; bicycle arcs rotate about
            # the rear axle, half a wheelbase behind that center.
            local += .5*config.wheelbase*np.array([math.cos(yaw)-1., math.sin(yaw)])
            rotation = np.array([[math.cos(pose[2]), -math.sin(pose[2])],
                                 [math.sin(pose[2]), math.cos(pose[2])]])
            endpoint = pose[:2]+rotation @ local
            errors = np.linalg.norm(path-endpoint, axis=1)
            index = int(np.argmin(errors))
            if along[index] < .15:
                continue
            tangent = path[min(index+2, len(path)-1)]-path[max(0, index-2)]
            heading_error = math.atan2(tangent[1], tangent[0])-pose[2]-yaw
            score = errors[index]+.3*(1-math.cos(heading_error))-.2*along[index]
            score += .03*abs(steering-previous_steering)
            candidates.append((score, float(steering), clearance))
        if not candidates:
            return MappingCommand(reason='no safe forward arc along SLAM route')
        _, steering, clearance = min(candidates)
        return MappingCommand(steering=steering, target_angle=angle,
                              target_distance=float(along[-1]), path_clearance=clearance,
                              reason='driving', turn_strength=abs(steering))

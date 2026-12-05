track3_minimum_curvature_world.csv
Columns: x_m,y_m (metres in simulator world coordinates).
The first line is a # comment; numpy.loadtxt(..., delimiter=",") reads it directly.
654 evenly spaced points, approximately 0.1 m apart, in driving order.
Closed loop: connect the last point to the first; the first point is not repeated.
The seam is near spawn (0.8021,3.1583), heading toward negative world y.
Basic geometric objective: integral of curvature squared, with track/vehicle constraints.
No lap-time optimization or target-speed column. This is a local optimized solution.
Source: recorded Track 3 SLAM occupancy map. Frame alignment uses its original
stationary map/world pose pair. Residual SLAM mapping drift is not corrected;
the recipient icra map/centerline was not available for independent comparison.
CSV geometry passed dense source-map footprint, steering and loop checks.
No new simulator driving test was performed.

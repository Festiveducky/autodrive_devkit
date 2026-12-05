"""Track-independent diagnostics for straight-line racing candidates."""

import numpy as np


def straight_metrics(s, curvature, velocity, length, threshold=.1):
    """Measure near-straights at <= 0.1/m curvature, joining across the seam."""
    ds = np.diff(np.r_[s, length])
    straight = np.maximum(abs(curvature), abs(np.roll(curvature, -1))) <= threshold
    longest = run = 0.
    if straight.all():
        longest = float(length)
    else:
        # Start immediately after a non-straight sample so a seam-crossing run
        # remains one run and no segment can be counted twice.
        start = int(np.flatnonzero(~straight)[0])+1
        for i in (start+np.arange(len(s))) % len(s):
            run = run+ds[i] if straight[i] else 0.
            longest = max(longest, run)
    return dict(straight_curvature_threshold_per_m=threshold,
                total_straight_m=float(ds[straight].sum()),
                longest_straight_m=float(longest), peak_speed_m_s=float(max(velocity)),
                straight_peak_speed_m_s=float(max(velocity[straight])) if straight.any() else 0.)

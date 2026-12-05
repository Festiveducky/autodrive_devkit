"""Track-independent alternative apex positions and tangent-aligned exit seeds.

These are search proposals, never accepted routes. Minimum-time scoring and the
normal footprint / grip / steering checks decide whether any proposal is useful.
"""
import numpy as np
from scipy.signal import find_peaks
from scipy.ndimage import gaussian_filter1d

from autodrive_roboracer.minimum_curvature import path_from_offsets


def corner_exit_seeds(corridor, alpha, lower, upper):
    path = path_from_offsets(corridor, alpha)
    points, heading, curvature, _ = path.evaluate(path.knots[:-1])
    ds = np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1)
    s, length = np.r_[0., np.cumsum(ds[:-1])], float(ds.sum())
    proposals = []
    def smooth_bounded_step(value):
        # Raster corridor bounds vary knot to knot. Clipping individual offsets
        # creates steering spikes; scale a smooth displacement as a whole instead.
        step = gaussian_filter1d(value-alpha, max(1., .5/np.mean(ds)), mode='wrap')
        ratios = np.ones(len(alpha))
        positive, negative = step > 1e-10, step < -1e-10
        ratios[positive] = (upper[positive]-alpha[positive])/step[positive]
        ratios[negative] = (lower[negative]-alpha[negative])/step[negative]
        return alpha+max(0., min(1., float(min(ratios))))*step
    # Shift the lateral-offset pattern along distance rather than knot index.
    # This explicitly explores both later and earlier apex basins.
    for shift in (.15, .35, .7, -.35):
        value = np.interp((s-shift) % length, np.r_[s, length], np.r_[alpha, alpha[0]])
        proposals.append((f'apex_shift_{shift:+.2f}m', smooth_bounded_step(value)))
    n = len(alpha)
    peaks, _ = find_peaks(np.tile(abs(curvature), 3), height=.35, prominence=.2)
    for peak in peaks[(peaks >= n) & (peaks < 2*n)]-n:
        distance = (s-s[peak]) % length
        forward = np.argsort(distance)
        # Find a downstream straight within 8 m, before a reversing bend.
        exit_index = None
        for i in forward[1:]:
            if distance[i] > min(8., length/3):
                break
            if curvature[i]*curvature[peak] < -.1:
                break
            if abs(curvature[i]) < .15:
                exit_index = i
                break
        if exit_index is None:
            continue
        normal = np.array([-np.sin(heading[exit_index]), np.cos(heading[exit_index])])
        denominator = corridor.normals@normal
        usable = abs(denominator) > .35
        tangent_offsets = alpha.copy()
        tangent_offsets[usable] = -((corridor.reference.points[usable]-points[exit_index])@normal)/denominator[usable]
        # Blend toward the exit tangent through the apex and following straight;
        # the alternative may travel farther to finish turning earlier.
        distance = (s-s[peak]+length/2) % length-length/2
        end = ((s[exit_index]-s[peak]) % length)+2.
        weight = np.where((distance > -1.) & (distance < end),
                          np.sin(np.pi*np.clip((distance+1.)/(end+1.), 0., 1.))**2, 0.)
        for amount in (.2, .5):
            value = alpha+amount*weight*(np.clip(tangent_offsets, lower, upper)-alpha)
            proposals.append((f'exit_tangent_{peak}_{amount}', smooth_bounded_step(value)))
    return proposals

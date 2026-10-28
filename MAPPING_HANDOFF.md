# Mapping-to-racing stopping position

Mapping completion remains the first new relative lap crossing or an odometry
return. It is followed by a local positioning phase, not another mapping lap.

The exploration driver reduces its target to 0.35 m/s. At low speed the supervisor
compares short forward arcs against the observed map and proposes steering toward
better full-body clearance. Each proposal is independently checked against the
current LiDAR sweep by the driver; missing, stale, out-of-range or blocked proposals
produce zero throttle. Unknown/occupied map footprints are rejected. A marginal
starting pose may improve its clearance without moving deeper toward the wall.
The recovery LiDAR sweep uses the racing controller's configured hard body margin
(0.080 m in the current configuration); its stopping target retains the full
0.195 m planning margin. Ordinary exploration's steering settings are unchanged.

The positioning phase is limited to 3 m of integrated measured travel or 15 seconds.
When the full predicted coast passes the existing 0.195 m planning clearance,
the driver cuts throttle and holds the checked steering through the coast. If
positioning fails or times out, the supervisor still cuts throttle and stops the
session. It does not attempt another circuit.

Map poses refer to the vehicle center. Handoff footprints now convert these to
the rear-axle reference, matching the racing controller's footprint convention.

Planning still requires measured standstill and zero throttle. Route validation,
localization checks, and the racing controller's initial-body arming check remain
unchanged. In particular, this change does not bypass the reported 0.080 m arming
threshold. Successful parking in the live SLAM frame does not guarantee that a
later localization correction will preserve sufficient clearance; arming remains
conditional on the localized footprint.

On the saved map from `launcher_map_20261028T031916_508064Z`, an ideal kinematic
rollout of the positioning policy reaches a valid full-clearance coast after
0.77 m of forward travel. This is offline geometric evidence, not a live simulator
trial. The runtime additionally requires live LiDAR clearance. Reproduce the audit
with `diagnostics/handoff_positioning_audit/audit.py` inside the prepared container.

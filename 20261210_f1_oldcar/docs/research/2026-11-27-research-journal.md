# Master-Map Relocalization and Field Validation

**Author:** Yiming Lu

**Report date:** November 27, 2026

The [original Research Journal](2026-11-27-research-journal.pdf) records a frozen-map
restart, offline initialization, synthetic trials, and the November 26 static field record.

## Frozen map and offline initialization

- Cartographer loaded frozen trajectory 0 with 1,011 historical nodes and no active trajectory.
  The saved occupancy grid was 239 × 240 cells at 0.05 m/cell.
- The first historical tracking pose had `x = 0.079296 m` and `y = 0.086504 m`. The conversion
  used its full quaternion and the measured `base_link -> imu` transform. In transform notation,
  the seed is `inverse(T_map_reference) × T_map_base × T_base_imu`.
- The repository adds `frozen_map.launch.py`, with the saved state frozen and automatic starting
  of a live trajectory disabled, and `hokuyo_2d_localization.lua`, which shares the mapping
  configuration and limits live submaps. The `compute_initial_pose` command prepares the
  relative pose offline. The supplied materials contain the report and figure, so these files
  are a repository implementation of the documented approach. See the [code diff](2026-11-27-code-diff.patch)
  and [operating procedure](../OPERATIONS.md#load-and-check-a-frozen-map).

## Synthetic evidence

Six conditions were each repeated twice. The journal records first-pose and final five-second
window statistics separately. The apparent error of about 0.11 m was largely due to a 0.10 m
offset between the synthetic world origin and the map origin at the initial IMU. After converting
the ground truth to the map frame, the three original runs ended at 8.2, 7.5, and 15.0 mm planar
error. These are synthetic results. The 0.12 m height change was traced to the 2D pose graph's
`map -> odom` update, and the validated comparison covers planar position and yaw.

The report records 12 archived synthetic reports and 25,354 TF records, plus four passing
initialization tests and six passing sensor-diagnostic tests. It also records four skips and
11 lint failures in workspace-wide checks. Those experiment inputs and reports were not
included with the supplied journal.

## Field evidence and map choice

| Check | Result |
| --- | --- |
| Static LiDAR | 143 scans over 14.26 s at 9.961 Hz, plus two static TF messages. The median range standard deviation was 3.53 mm. |
| Comparison to the older map | 232 of 546 persistent endpoints (42.49%) fell in regions unknown to the map. Two candidate poses were 2.85 m apart and their costs differed by 7.36 mm. |
| Field readiness | Live Hokuyo and IMU streams reached approximately 9.96 and 49.998 Hz. Cartographer created submap `(0, 0)`. |
| Interrupted field run | The remote-control application could not access its input event device from the SSH session. Full coverage and the final map save remain pending. |

The fitted LiDAR origin in the journal's overlay is an estimate. An independent pose reference
and synchronized IMU data were unavailable for that static record. When the layout changes,
build a fresh master map and assign a version. Both vehicles must use the same map identity
and origin within a field session.

## Next validation

Collect a complete map for the current layout, then record synchronized LiDAR, IMU, TF, and
an independent position and heading reference for at least three trials. Report planar XY
and absolute yaw P95 over the final five seconds. The proposed limits are 0.10 m and 5°.
Those limits, real-data relocalization, and shared-frame consistency across two vehicles
remain to be demonstrated.

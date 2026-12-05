# Perception analysis of the drive of 2026-12-04 (16:38, 531 s, night)

Offline analysis of `route_drive_2026-12-04_16-38-49`. The bag has detections, tracked/predicted objects, the
low-height cluster cloud, `rois6` and camera 6 at about 2 Hz. It has **no raw lidar**. Map: copy of
`maps/campus_ost` taken on 2026-12-05 (before the map rework).

Data outside git (camera images are not committed, the repo is public), under `~/work/autoware_bags/analysis_2026-12-04/`:
`camera6_detections.mp4` (projected detections and ROIs, 531 s, frames held), `work/*.jpg` (image montages),
`scripts/` (all analysis scripts; `scripts/run.sh <script>.py` runs one in the `aw-perc` container).

## Summary

| # | Question | Result | Action |
|---|---|---|---|
| 0 | (found on the way) | The recorded cloud and all lidar detections only cover **about +-49 deg to the front**. Nothing beside or behind the car is detected | check the Ouster driver settings on Monday |
| 1 | Jumping parked-car boxes | Mainly a **timing offset of about 0.1 s** between detection stamp and pose, visible while turning. Tracker params help only a little | 2 tracker params changed (PR); root cause needs Monday |
| 2 | Grass clusters at the building | Grass edge lies on the road bound; the avoidance reacts in 45 % of the approach frames | user decision; recommended: map polygon crop |
| 3 | Pedestrians at (40, -20..-35) | Static, at construction fence / beacons, no person visible: very likely false positives | no change; check in daylight |
| 4 | Camera validation at night | Drops 57 % of TRUCK and 44 % of TRAILER detections; many are real | user decision; recommended: let large vehicles pass |
| 5 | Detection quality while driving | Recall and latency do not depend on speed; position error while turning does (timing offset) | see 1 |

## 0. Lidar field of view

All 5308 low-height clouds and all CenterPoint and cluster detections lie within about +-49 deg of the sensor's
forward direction (symmetric about the `ouster_top` origin).

![detections and cloud in base_link](img/perception-2026-12-04/azimuth.png)

The preprocessing in `ioniq5_sensor_kit_launch` has no such crop (self, mirror and above-vehicle boxes only, ring
filter 0-360 deg). The likely cause is an azimuth window in the nominal system's Ouster driver. **Not verified**
(no raw lidar, no driver config). Consequence if it is the same on every drive: no side or rear obstacles for
avoidance, safety checks, the MRM obstacle check or a later pull-over. A parked car leaves the view while the car
passes it.

## 1. Jumping parked-car boxes

**Feasibility:** yes. In `camera_lidar_fusion` mode there is no object merger in front of the tracker: it takes
`centerpoint/roi_fusion/objects` and `clustering/camera_lidar_fusion/objects` directly, and both are recorded. The
replayed tracker with the fork's params matches the recorded output (position std 0.336 vs 0.341 m, speed > 1 m/s
5.7 % vs 5.3 % of samples).

26 static vehicle references were built from CenterPoint detections. Per visit (median), recorded drive:
position std 0.34 m, yaw std 1.9 deg, false "moving" (> 1 m/s) 5.3 % of samples. 1 m/s is the avoidance threshold
`th_moving_speed`, so such an object can drop out of the avoidance.

![one parked car per row](img/perception-2026-12-04/jitter.png)

**Cause: timing.** Placing the detections with the pose at `stamp + tau` instead of `stamp`:

![error against tau](img/perception-2026-12-04/timing.png)

While turning (> 0.2 rad/s, n=226) the median error falls from 0.79 m (tau = 0) to 0.11 m (tau = 120 ms). Straight
driving hardly changes (best 60 ms). Two regressions of the error against yaw rate give 87 +- 24 and
93 +- 21 ms. The pose heading rate lags the twist yaw rate by 40 ms; the rest (about 50-80 ms) fits points measured
after the cloud stamp without effective motion correction. The split between these two is **an interpretation, not
verified**.

Tracker replays (parked cars, length < 6 m; "shifted" = pose taken 90 ms later, an experiment, not a setting):

| variant | offset p90 straight / turning [m] | speed > 1 m/s straight / turning |
|---|---|---|
| current params | 0.46 / 1.27 | 1.5 % / 3.9 % |
| proposed params | 0.45 / 1.30 | 1.4 % / 2.1 % |
| current params, shifted | 0.21 / 0.46 | 0.5 % / 0.2 % |
| proposed params, shifted | 0.20 / 0.46 | 0.5 % / 0.0 % |

Long objects (containers, trailers, length >= 6 m):

| variant | frame-to-frame jumps > 0.5 m | speed > 1 m/s |
|---|---|---|
| current | 3.16 % | 5.0 % |
| proposed | 1.80 % | 1.8 % |

**Changed in the PR** (`autoware_perception_config`, tracking):
`general_vehicle_tracker` bounding-box `max_dist` car 5.0 -> 2.5, truck 5.0 -> 3.0, unknown 4.0 -> 2.5 (helps long
objects); `consider_odometry_uncertainty: true` (halves false speeds of parked cars while turning).

Tried and not taken: not trusting CenterPoint extension (freezes a possibly wrong size, median length error of long
objects 1.5 m), static tracker for cars (duplicates in 13 % of frames, and moving cars would not be tracked),
`delay_compensation: none` (more false speeds while turning), channel trust flags and dropping the cluster channel
(no clear gain).

**Not verified:** the drive has no moving vehicle, so the tighter gate is untested on moving traffic. A new track of
a car faster than about 25 m/s (about 12 m/s with one missed frame) would not associate at 2.5 m.

## 2. Grass clusters along the building

Place: right road bound (lanelet -1979690) of the south-west bound lane, from (-181, 12) to (-134, 38). Camera 6
shows grass and tall dry plants right at the pavement edge. The map bound runs along that edge. The lanelet filter
keeps an UNKNOWN object as soon as its hull touches a lanelet, and the avoidance (soft 0.5 + hard 0.2 + envelope
0.3 m, half width 0.945 m, lane 3.11 m) already reacts to an object up to 0.39 m **outside** the bound. On the
drive the car moved about 0.9 m to the left here.

**Method:** the real euclidean cluster node on the recorded low-height cloud, with and without a polygon crop
(emulating `vector_map_inside_area_filter`), then a re-implementation of the lanelet overlap test. "Would react" is
a geometric criterion, the planner was not run. 346 frames approaching the strip.

| option | frames the avoidance would react | where the code stands |
|---|---|---|
| current | 45.1 % | |
| (a) crop from the road bound outward | 19.7 % | node exists upstream; needs map polygon + launch change |
| (a) crop from 0.3 m inside the bound | 12.7 % | same |
| (b) ignore unknowns reaching <= 0.3 m into the road | 18.8 % | **no param**, needs code |
| (b) <= 0.5 m | 15.6 % | same |
| (b) <= 0.8 m | 9.8 % | same |

![crop options](img/perception-2026-12-04/grass_eval.png)

"Side margin" (b) is read here as a perception margin inside the road edge. `lanelet_extra_margin` can only widen
the lanelets. A different reading, the avoidance module's lateral margins for unknown objects, is a planner change
and was not evaluated.

**Recommendation (your decision, nothing changed): (a)**, a polygon of type `no_obstacle_segmentation_area` for
this strip only, about 0.3 m inside the bound. A margin applies everywhere and would also hide real low obstacles at
the road edge (barriers, pallets seen on this drive). The crop in turn hides anything standing in that polygon,
including a person. Corners at the bound: (-180.6, 11.3), (-134.0, 37.6), (-135.5, 40.2), (-182.1, 14.0); move the
first two 0.3 m towards the road. To do: polygon in the map, `vector_map_inside_area_filter` node before the
clustering.

Neither removes everything. The rest reaches further into the road with distance (p90 of the deepest hull point:
0.05 m below 10 m, 0.87 m at 30-45 m); the cause was not isolated. Re-evaluate after the timing and lidar checks.

**"U-turn crop":** not found in any local or pushed branch of `autoware`, `autoware_launch` or `autoware_custom`,
and the map has no such polygon. Please check the toaster or say what it was.

## 3. Pedestrian boxes at (40, -20..-35)

505 CenterPoint PEDESTRIAN detections at 7 spots, seen on all three laps at the same positions (std 0.2-0.7 m),
score median 0.39-0.51, tracked speed median 0.12 m/s. Camera crops show a construction fence with red-white
beacons or dark background; no person is recognisable. Very likely false positives. Night images cannot rule a
person out entirely.

Of the 505: 192 have score > 0.5, 170 passed the validation only because they were farther than its 50 m trust
distance, none was confirmed by a ROI, 143 were dropped. The spots are 3.3-8 m from the driven path, outside the
avoidance's reach for pedestrians. No change.

## 4. Camera validation: on at night, or a lower vehicle score cut-off?

The 3D boxes project well onto the image (see the video), but YOLOX sees little at night: 0.68 ROIs per message,
55 TRUCK ROIs in 10615 messages.

| class | CenterPoint detections | kept | need a ROI (score <= 0.5, in range, in view) | of those matched |
|---|---|---|---|---|
| CAR | 6907 | 81 % | 1585 | 27 % |
| TRUCK | 1128 | 43 % | 638 | 1 % |
| TRAILER | 267 | 56 % | 111 | 3 % |
| BICYCLE | 325 | 43 % | 178 | 0 % |
| PEDESTRIAN | 5914 | 63 % | 2152 | 0 % |

By eye, about 10 of the 16 places with the most dropped TRUCK/TRAILER boxes are real large objects (trailers,
containers). Dropped CAR boxes include real cars right beside the ego, cut off by the image edge, and also a grass
mound and background. Most dropped pedestrians show nothing in the image.

| option | effect |
|---|---|
| A: validation as now | grass/background cars and weak pedestrians removed; large vehicles at score <= 0.5 lost |
| B: validation off | all trucks kept; the grass false positives of 2026-12-04 come back |
| C: validation on, TRUCK/BUS/TRAILER threshold 0.35 (CenterPoint's own cut-off in this data) | all large vehicles kept; CAR/PEDESTRIAN filtering unchanged |
| D: one lower cut-off for vehicles, e.g. 0.45, no ROI | keeps 82 % CAR, 56 % TRUCK, 65 % TRAILER by score alone; worse than C for trucks |

**Recommendation (your decision, nothing changed): C**, in `roi_detected_object_fusion.param.yaml`:
`passthrough_lower_bound_probability_thresholds: [0.35, 0.50, 0.35, 0.35, 0.35, 0.50, 0.50, 0.50, 0.35, 0.35]`.
Be aware that at night the validation is in effect a score cut-off of 0.5 for pedestrians and bicycles within 50 m:
a real, weakly detected pedestrian is dropped. Whether that happens could not be tested (no confirmed pedestrian in
the drive). Also not tested: whether the grass false positives are ever labelled TRUCK.

## 5. Detection quality while driving

CenterPoint against the static vehicle references. The references are built from detections, so objects that are
rarely detected are missing from this measure.

- **Recall inside the sector** (|azimuth| < 40 deg, < 30 m): 0.99-1.00 at every speed (0-9 m/s) and yaw rate. The
  low overall recall (0.40 within 40 m) is the field of view (45-90 deg: 0.08, beyond 90 deg: 0.00).
- **Position error** (< 25 m), median / p90: 0.17 / 0.41 m at < 0.05 rad/s, 0.27 / 0.49 m at 0.15-0.3, 0.93 / 1.19 m
  at 0.3-0.7. No growth with speed.
- **Latency** (receive - stamp): median 0.159 s, p95 0.167 s, independent of speed. Cloud stamps every 0.100 s, no
  gaps; `map -> base_link` TF at 98 Hz, largest gap 30 ms.
- **Tracker:** compensates the latency; it cannot know about the stamp offset.

**Likely cause:** timestamp / motion correction (section 1), not detector load or the tracker. **Proposed fix, to
verify on Monday:** check that the distortion corrector gets twist and IMU and actually corrects; check the Ouster
`timestamp_mode` and what the stamp means; check the age of the ANavS pose stamps against the twist.

## What Monday's recording must contain

- `/ouster/points` (raw), `/ouster/imu`, `/ouster/metadata`, and a dump of the nominal Ouster driver's params
  (azimuth window, lidar mode, timestamp mode)
- `/sensing/lidar/ouster_converted`, `/sensing/lidar/concatenated/pointcloud` (after distortion correction)
- inputs of the distortion corrector: `/sensing/vehicle_velocity_converter/twist_with_covariance`,
  `/sensing/imu/imu_data`; also `/hi5/anavs/imu`, `/fzi/twist_with_covariance_stamped`, `/geo`,
  `/hi5/tf/center_rear_axle_ned`, `/steering_angle`
- `/perception/obstacle_segmentation/pointcloud`, `.../detection/pointcloud_map_filtered/pointcloud`,
  `.../detection/clustering/clusters`, `.../clustering/low_height/pointcloud`,
  `.../clustering/camera_lidar_fusion/objects`, `.../centerpoint/objects`, `.../centerpoint/roi_fusion/objects`,
  `.../tracking/objects`, `/perception/object_recognition/objects`, `.../detection/rois6`
- camera_f image at **full rate** (compressed) with `camera_info`
- `/tf`, `/tf_static`, `/localization/kinematic_state`, `/planning/planning_factors/*`, `/planning/trajectory`,
  `/diagnostics`

Situations to include: daylight and night; turns with parked cars in view; a person walking at a known place; a
moving car (for the tracker gate); the grass strip; the beacons at (40, -30); a truck or trailer.

Postponed to that recording: field of view, timing split and motion correction, ground segmentation and CenterPoint
settings, camera validation in daylight, moving-object tracking.

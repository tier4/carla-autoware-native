# Object ground truth and simulated detection for Autoware

`sensor.other.autoware_objects` publishes the objects around the Autoware ego on Autoware's
perception topics, in the Autoware `map` frame:

| Topic (default) | Type | Default | Content |
|---|---|---|---|
| `/perception/object_recognition/ground_truth/objects` | `autoware_perception_msgs/TrackedObjects` | on | Every vehicle and walker in range: annotation-style box, class, stable UUID, velocity |
| `/perception/object_recognition/ground_truth/object_visibility` | `carla_autoware_msgs/ObjectLidarVisibilityArray` | on | The LiDAR returns each ground-truth object got, one element per `TrackedObject` |
| `/perception/object_recognition/detection/objects` | `autoware_perception_msgs/DetectedObjects` | **off** | Simulated detections: a detection model applied to the ground truth, with noise, misses and delay |

All three use RELIABLE / VOLATILE / KEEP_LAST 1, as Autoware's perception topics. The ground truth
never goes through the detection model, its noise or its misses. Each output is built and queued
only when enabled. Visibility includes a detection decision, so enabling it also evaluates the
model. Ground truth alone skips model loading and evaluation.

- [Spawning](#spawning)
- [Attributes](#attributes)
- [Ground truth](#ground-truth)
- [LiDAR visibility](#lidar-visibility)
- [Simulated detection](#simulated-detection)
- [Timing](#timing)
- [Operating with and without simulated LiDARs](#operating-with-and-without-simulated-lidars)
- [Limitations](#limitations)

---

## Spawning

Attach the sensor to the Autoware ego **at `base_link`** (the rear-axle centre); distances and the
ego exclusion are measured from the sensor. The ego is the vehicle the sensor is attached to (through
any number of actors), not a `role_name`.

```py
bp = world.get_blueprint_library().find('sensor.other.autoware_objects')
bp.set_attribute('reference_map_x', '92008.5')   # CARLA world origin in the map frame (Odaiba)
bp.set_attribute('reference_map_y', '45335.1')
objects = world.spawn_actor(bp, base_link_transform, attach_to=ego)
```

The sensor publishes as soon as the server runs with `--ros2`. It does not depend on
`enable_for_ros()` and sends nothing to CARLA clients (`listen()` receives no data).

`ss2_carla_bridge` spawns it from an ego profile entry of `kind: autoware_objects` and fills
`reference_map_x/y/z` from the map's origin (`map_configs.yaml`).

## Attributes

| Attribute | Default | Meaning |
|---|---|---|
| `sample_period` | `0.1` | Seconds of simulation time between samples (10 Hz). `sensor_tick` is not used: the sensor looks at every frame. |
| `publish_ground_truth_objects`, `publish_object_visibility`, `publish_detected_objects` | `true`, `true`, `false` | Turn each output on or off. |
| `ground_truth_objects_topic`, `object_visibility_topic`, `detected_objects_topic` | see the table above | Topic names (absolute). The outputs have different types, so each needs a topic of its own: an output whose topic an earlier one uses (order: ground truth, visibility, detections) is turned off with an error. |
| `range` | `300.0` | Objects whose box centre is within this 3D distance [m] of the sensor. |
| `ground_truth_filter` | `range` | `range`: every object in range. `visible`: only objects with at least one LiDAR return (the scenario_simulator_v2 behaviour). |
| `visibility_source` | `auto` | `auto`: count returns on the RGL lidars attached to the same ego. `none`: no LiDAR visibility (clairvoyant). |
| `request_scene_sync` | `true` | Ask the RGL scene to scan for new actors at once when an object in range is missing from it. |
| `uuid_source` | `actor_id` | `actor_id`: UUID from the episode and the CARLA actor id. `role_name`: UUID from the actor's `role_name` when it is not a blueprint default, so a scenario entity keeps its UUID across runs. |
| `classification_overrides` | `""` | `blueprint=LABEL;...`, with `*` as a suffix wildcard, e.g. `vehicle.byd.j6gen2=BUS`. |
| `velocity_source` | `auto` | `auto`: the engine velocity for physics-driven vehicles, a finite difference of the poses otherwise. `finite_difference`, `simulation`: always that one. |
| `velocity_window` | `-1` | Seconds of history a finite difference spans (negative: `sample_period`). |
| `detection_model` | `passthrough` | `passthrough`, `lut` or `logistic` (see [Simulated detection](#simulated-detection)). |
| `detection_model_file` | `""` | JSON tables for `lut` / `logistic` (schema `carla_autoware_detection_model/v1`). |
| `detection_min_points` | `1.0` | `passthrough`: the full-resolution points an object needs to be detected. |
| `detection_points_scale` | `1.0` | Multiplies the counted (or estimated) returns before the model sees them. A model fitted on a real vehicle's point clouds counts the returns its sensing pipeline keeps; when the simulated lidars emit every return (no driver downsampling or filtering), set this to the kept share. A single factor is an approximation where that share depends on direction or channel. |
| `detection_persistence` | `model` | `model`: detections persist in time with the model file's per-class correlation time (`persistence.tau_s`); `none`: an independent draw per sample. |
| `detection_unknown_visibility` | `assume_visible` | Objects whose visibility is unknown (missing from the RGL scene, no capture): `assume_visible` or `drop`. |
| `detection_position_stddev` | `0.0` | Gaussian noise [m] on the detected x and y (map frame), as scenario_simulator_v2's `detectedObjectPositionStandardDeviation`. |
| `detection_missing_probability` | `0.0` | Probability that a detected object is dropped in a sample (`detectedObjectMissingProbability`). |
| `detection_publishing_delay`, `ground_truth_publishing_delay` | `0.0` | Seconds (simulation time) between a sample and its publication. The stamp stays the sample's. |
| `noise_seed` | `0` | Seed of the detection draws. |
| `reference_map_*`, `reference_carla_base_*`, `map_to_carla_*` | neutral | CARLA world -> Autoware map, with the same names and meaning as `sensor.other.vehicle_status` (sensorless localization). With only `reference_map_x/y/z` set this is `map = (x + rx, -y + ry, z + rz)`, `yaw_map = -yaw`. |

## Ground truth

Each `TrackedObject`:

- **Objects**: CARLA vehicles and walkers registered in the episode, in range, the ego excluded.
  Dormant actors (streamed out of a large map) are not published.
- **Box** (`Shape.BOUNDING_BOX`): full length, width and height in metres. The same geometry is
  used for ground truth and detections. LiDAR returns affect detection decisions, not box fitting.
  - **Vehicles**: the sensor caches one actor-local box per vehicle, combining `VehicleBounds`
    with visible static mesh components, including mirrors, glazing and factory lights. Door parts
    use the closed pose even if the sensor is attached after a door opens. Pitch and roll move the
    box centre but never enlarge the box. On slopes some points can therefore fall outside the
    level box. The sensor does not change the actor's collision box or Python `bounding_box`.
  - **Walkers**: the sensor fits the posed skeletal mesh in actor axes, with a minimum length and
    width of 0.4 m. The velocity estimate follows a stable reference on the actor so limb motion
    does not create a false walking speed.
- **Pose**: the box centre in the map frame; orientation is the actor's heading (yaw only).
  `orientation_availability` is `AVAILABLE`.
- **Class** (`ObjectClassification`, probability 1): walker -> `PEDESTRIAN`; then
  `classification_overrides`; then the vehicle `base_type` (`car`, `van` -> `CAR`, `truck` -> `TRUCK`,
  `bus` -> `BUS`, `trailer` -> `TRAILER`, `motorcycle` -> `MOTORCYCLE`, `bicycle` -> `BICYCLE`); then the
  actor's semantic tags (`Rider` and `Pedestrians` are ignored: a rider belongs to its two-wheeler);
  then two wheels -> `MOTORCYCLE`; else `UNKNOWN`.
- **Identity** (`object_id`): an RFC 4122 version 5 UUID that stays the same for the actor's whole life.
  With `uuid_source=role_name`, a `role_name` already used by another live actor falls back to the actor
  id (counted in the log as `uuid_role_duplicates`).
- **Kinematics**: twist in the object frame (`linear.x` along the heading), as Autoware expects.
  Physics-driven vehicles use the engine's velocity. Actors moved by teleport (`set_transform`, e.g.
  scenario_simulator_v2 NPCs through ss2_carla_bridge, which have no physics) and walkers use a finite
  difference of their poses over `velocity_window`; a jump faster than 120 m/s or a gap longer than 1 s
  restarts it (zero velocity for that sample). Acceleration is the difference of the velocities over the
  same span. `existence_probability` is 1 and `is_stationary` false.

## LiDAR visibility

With `visibility_source=auto` the sensor uses the `sensor.lidar.rgl` lidars attached to its ego and
publishes, per ground-truth object, a `carla_autoware_msgs/ObjectLidarVisibility`
(`Util/ROS2/carla_autoware_msgs`, build it in your ROS 2 workspace to read the topic):

| Field | Meaning |
|---|---|
| `status` | `VISIBLE` (at least one return), `NO_RETURNS` (fully in the RGL scene, no return), `NOT_IN_SCENE` (missing, wholly or partly, from the RGL scene: unknown, never reported as occluded), `NO_CAPTURE` (no LiDAR capture matched the sample), `NOT_EVALUATED` (no LiDAR source). |
| `source` | `FULL_RESOLUTION`: the returns of the lidars' own rays (exact). `LIGHTWEIGHT`: returns on a subset of the rays (`rgl_visibility_only` lidars). |
| `observed_points` | Returns counted on the rays that were traced, summed over the lidars. |
| `ray_sampling_ratio` | Traced rays / full-pattern rays (1 for full resolution). |
| `estimated_full_points` | Full resolution: `observed_points`. Lightweight: the sum over lidars of observed / ratio, an **estimate**. |
| `detection_probability`, `detected` | What the detection model decided for this object. |

Counts are the returns the simulated lidar emits (after its range limits and noise). They are not
filtered by the Autoware LiDAR driver (crop box, min/max range).

## Simulated detection

`DetectedObjects` hold, for each sample, the objects the detection model detected:

- `passthrough`: detected if the (estimated full-resolution) point count is at least
  `detection_min_points`; without a LiDAR source every object in range is detected. With the default
  `detection_min_points=1` this is scenario_simulator_v2's "hit by the LiDAR" rule.
- `lut`: per-class tables of P(detected | distance, points) from real-world evaluations
  (`detection_model_file`, `interpolation` `nearest` or `bilinear`, `class_fallbacks`).
- `logistic`: per-class `sigmoid(b0 + b1 log1p(points) + b2 distance + b3 log1p(points) distance)`.

Without a point count (no LiDAR source, or `detection_unknown_visibility=assume_visible` for an object
whose visibility is unknown) `lut` reads the top points bin, so only distance, class and output range
matter. A class listed in `class_fallbacks` uses the table of the class it names, even when the file
carries one of its own.

A real detector's misses are not independent from one sample to the next: an object it missed is
likely missed again shortly after. With `persistence.tau_s` in the model file, each object's detection
follows a two-state Markov chain whose stationary probability is the model's p:
`P(detected | state dt ago) = p + (state - p) exp(-dt / tau)`. Objects whose centre, in the ego's
`base_link` frame, lies outside `output_range_base_link_m` (`[x_min, y_min, z_min, x_max, y_max, z_max]`)
are never detected.

Then, as scenario_simulator_v2's noise model v1, each detected object is dropped with
`detection_missing_probability` and its x and y get Gaussian noise of `detection_position_stddev`.
Each object's draws come from a stream seeded by (`noise_seed`, its UUID, the sample index), so a run
with the same seed, identities and timing reproduces every decision and offset, independently of the
other objects. Detected objects have `orientation_availability` `SIGN_UNKNOWN` (`UNAVAILABLE` for
`UNKNOWN`), no covariance flags, and `has_twist` true once a velocity is known.

## Timing

- `header.stamp` is the simulation time of the frame the sample was taken in (the same stamp as
  `/clock` and every other output of that frame, also in `-ros2-stamp-clock=wall` mode). A publishing
  delay postpones the publication, not the stamp, so Autoware's delay compensation sees the true
  sample time.
- With LiDAR visibility, a sample takes each lidar's newest capture once every lidar has delivered one
  since the previous sample, and uses the poses of the frame of the latest of them (lidars may capture
  in different frames; each counts the same actors). The counts therefore belong to the poses of the
  sample's frame, or of a frame up to one lidar period earlier. A lidar that ticks after this sensor
  delivers its capture in the next frame, so the sample can be published one frame late, with its own
  stamp. A lidar that delivers nothing for 1.5 sample periods is left out of that sample
  (`lidars_counted` < `lidars_expected`; with no lidar at all the objects are `NO_CAPTURE`).
- The ground truth does not stop when the lidars do: samples then come 1.5 periods apart, and at the
  normal rate once no lidar has delivered for 1 s (or 3 periods, if longer), until one delivers again.
- Sample times follow a fixed grid from the first sample. With a simulation step that does not divide
  `sample_period`, the interval varies by up to a step but the mean rate is kept (step 0.04 s: 0.12 s
  and 0.08 s, 10 Hz on average).

## Operating with and without simulated LiDARs

| Configuration | Lidars | Visibility source |
|---|---|---|
| Sensor simulation (LiDAR perception in Autoware) | the vehicle's `sensor.lidar.rgl` lidars, normal output | `FULL_RESOLUTION`: the lidars count the returns of their own rays (no extra raycasting) |
| Sensorless (planning simulation: Autoware takes `detection/objects`) | the same lidars with `rgl_visibility_only=true` | `LIGHTWEIGHT`: a subset (`rgl_visibility_ray_ratio`, default 0.1) of the same ray pattern, no point cloud |
| Clairvoyant | none, or `visibility_source=none` | `NOT_EVALUATED` |

In the sensorless configuration publish `detection/objects` (`publish_detected_objects=true`) and run
Autoware without its own detection on that topic.

## Limitations

- Vehicle fittings must be present in the asset. Extra geometry attached as independent actors is
  not merged. Open doors and loads do not get separate boxes.
- Walkers require a refreshed pose and CPU-readable skin weights and vertices for pose fitting.
  When those are unavailable, or for a wheelchair user whose chair is outside the skeletal mesh,
  the sensor uses the box recorded at registration.
- Level-placed vehicles and walkers that are not registered actors (static meshes) are not published.
- Lidar visibility needs the RGL scene to hold the object: see the RGL scene notes in
  `Docs/rgl/object_hits.md` (skeletal mesh budget, scene sync).

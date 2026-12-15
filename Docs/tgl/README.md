# Taiga GPU LiDAR (TGL)

The Linux x86-64 editor and packaged server support an in-process UDP
backend. Supply a separate profile directory at startup.

| Server flags | Behavior of `sensor.lidar.rgl` |
| --- | --- |
| none | Existing RGL session, settings and data paths |
| `-tgl -tgl-config=/absolute/path` | External profile with zero reflectivity |
| Add `-tgl-reflectivity` | Load the profile's optional calibration |

TGL requires a compatible NVIDIA GPU and OptiX driver, glibc, libstdc++
and libcrypto.so.3. The included Release SDK was built for Linux x86-64
with CUDA architecture 89. The library is loaded only when TGL is selected.
The existing RGL setup and build instructions still apply.

## Running a rig

Start the server with the desired flags. Use a dedicated synchronous world.
Before spawning the sensor, configure the physics rate and attach **one**
actor to a physics-enabled vehicle. For example, given a CARLA Python
`world` and a `vehicle`:

```python
settings = world.get_settings()
settings.synchronous_mode = True
settings.fixed_delta_seconds = 0.025
settings.substepping = True
settings.max_substeps = 100
settings.max_substep_delta_time = 0.00025001
world.apply_settings(settings)

bp = world.get_blueprint_library().find("sensor.lidar.rgl")
bp.set_attribute("sensor_tick", "0.0")
rig = world.spawn_actor(bp, carla.Transform(), attach_to=vehicle)
```

Tick the world at 40 Hz wall time for live UDP. Destroy the rig before
destroying its parent. The actor selects the vehicle. Mounts are relative to
the physics body and independent of the actor transform. The first rig owns
the process-wide ports. Additional LiDAR actors do not produce separate rigs.
No IMU actor is required. TGL sends UDP directly and does not publish the RGL
Python point-cloud callback or RGL ROS topics.

The upstream Python client may warn when the substep count exceeds 16.
Check the server log for `TGL 4000 Hz: 100 poses per tick`. The post-solve
callback samples the body every 250 microseconds. TGL checks the actual
sample count and interval and stops on mismatch. Each millisecond uses eight
pose knots. The final slice waits for the next tick to supply lookahead.
Other actors update at the world tick rate, with motion between scene updates.

## Configuration

Create a profile outside the source tree. Keep it available on the server
for the whole simulation. A profile must contain:

- `cfg/` with one SDK YAML file per sensor, using the lowercase `.yaml` extension.
- `mounts.txt` with one line per YAML file in lexical filename order.
  Each line contains space-separated `x y z roll pitch yaw name`. Use body-relative
  metres, radians and a single-word name. Axes are forward, left and up.

An empty profile or a mismatch between the mount and YAML counts prevents
startup. Configure UDP destinations for an isolated network. For a smoke
test, receive packets on the configured endpoints while ticking the world,
then destroy and recreate the actor and verify that streaming resumes.

Static geometry is collected at startup from components intersecting a box
extending 800 m from the initial vehicle position on each axis. Recreate the
rig after a map change or moving outside coverage. Movable and skeletal
components within 265 m are refreshed each tick, including the ego vehicle.
Skeletal geometry needs CPU-readable vertices and skin weights.

## Reflectivity

When enabling reflectivity, supply two additional files in the profile root:

- `calibration.txt` contains `dx dy dz ego_class` separated by spaces.
  The translation in metres is added to each mount position to express it
  in the model frame. The final field is a zero-based integer class index.
- `reflectivity.bin` contains little-endian float32 values in this order:

1. 12 classes × 7 horizontal range bins × 101 quantiles, from 0 to 100%.
2. One spatial correlation weight per class.
3. 1,048,576 normal samples.

Classes in order are car, drivable surface, manmade, noise, other flat,
other stuff, pedestrian, sidewalk, traffic cone, truck/bus, two-wheeler,
vegetation. Range boundaries in metres are 0, 5, 10, 20, 30, 50 and 80.
The adapter maps CARLA tags and
material names to the closest available classes. Imported assets can require
additional mappings. The table is an empirical model, not ground truth for
every material.

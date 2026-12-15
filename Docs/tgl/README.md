# Taiga GPU LiDAR (TGL)

The Linux x86-64 editor and packaged server can use a single, in-process J6
rig with eight Hesai UDP outputs. Choose the backend at server startup.

| Server flags | Behavior of `sensor.lidar.rgl` |
| --- | --- |
| none | Existing [RGL](../../README_RGL.md) session, settings and data paths |
| `-tgl` | One eight-head TGL rig with zero reflectivity |
| `-tgl -tgl-reflectivity` | Same rig with J6 class and range calibration |

TGL requires a compatible NVIDIA GPU and OptiX driver, glibc, libstdc++
and libcrypto.so.3. The included Release SDK was built for Linux x86-64
with CUDA architecture 89. The library is loaded only when TGL is selected.
The existing RGL setup and build instructions still apply.

## Running a rig

Start the server with the desired flags. Use a dedicated synchronous world.
Before spawning the sensor, configure the physics rate and attach **one**
actor to a physics-enabled vehicle. For example, given a CARLA Python
`world` and a J6 `vehicle`:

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

The bundled [configuration](../../Unreal/CarlaUnreal/Plugins/Carla/ThirdParty/TGL)
uses loopback only. Copy `cfg/` and `mounts.txt` together and pass
`-tgl-config=/absolute/path/to/copy` for custom endpoints. Keep the eight
YAML files in lexical order matching the rows of the mount file (metres,
roll/pitch/yaw in radians, sensor name). Use a dedicated network for testing.

| Head | Model | UDP destination port |
| --- | --- | ---: |
| Left upper | OT128 high resolution | 22322 |
| Left lower | QT128C2X | 22377 |
| Right upper | OT128 high resolution | 22324 |
| Right lower | QT128C2X | 22379 |
| Front upper | OT128 high resolution | 22323 |
| Front lower | QT128C2X | 22378 |
| Rear upper | OT128 | 22321 |
| Rear lower | QT128C2X | 22376 |

Static geometry is collected at startup from components intersecting a box
extending 800 m from the initial vehicle position on each axis. Recreate the
rig after a map change or moving outside coverage. Movable and skeletal
components within 265 m are refreshed each tick, including the ego vehicle.
Skeletal geometry needs CPU-readable vertices and skin weights.

## Reflectivity

The bundled `j6.bin` contains J6 aggregate quantiles and a deterministic
noise lattice. It contains no recorded scans. The SDK reads little-endian
float32 values in this order:

1. 12 classes × 7 horizontal range bins × 101 quantiles, from 0 to 100%.
2. One spatial correlation weight per class.
3. 1,048,576 normal samples.

Classes in order are car, drivable surface, manmade, noise, other flat,
other stuff, pedestrian, sidewalk, traffic cone, truck/bus, two-wheeler,
vegetation. Range boundaries in metres are 0, 5, 10, 20, 30, 50 and 80.
The calibration uses the J6 base frame. The adapter maps CARLA tags and
material names to the closest available classes. Imported assets can require
additional mappings. The table is an empirical model, not ground truth for
every material.

## Loopback smoke test

Use a dedicated local world containing a physics-enabled vehicle with nearby
geometry. Stop any other tick producer and UDP receivers first. The test
temporarily changes world settings, spawns a rig and checks packet sizes,
sequence numbers and first-block reflectivity on all eight ports.

```sh
python3 PythonAPI/tgl/tests/check_rig.py --vehicle-id 42 --reflectivity
```

Replace 42 with the vehicle ID. Omit `--reflectivity` when testing the zero
mode. The test destroys its sensor and restores the previous settings.

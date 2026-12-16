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

See [Choosing between RGL and TGL](#choosing-between-rgl-and-tgl) for
return modes, noise, motion and packet timing.

## Running a rig

Paced motion defaults to Linux software ETF. The sending process needs
`CAP_NET_ADMIN` in its network namespace for `SO_TXTIME` with `CLOCK_TAI`.
The first motion step checks the initial IPv4 routes and expects a root
`prio` qdisc with a dedicated priority 6 band for strict software ETF.
The server does not change system queues. Restart after routing changes.
Use `TGL_TXTIME=off` explicitly for the userspace compatibility path.

For a fresh disposable container with `--network none --cap-add NET_ADMIN`
and no existing loopback qdisc, configure the isolated interface before launch.

```sh
tc qdisc add dev lo root handle 1: prio bands 2 priomap 0 0 0 0 0 0 1 0 0 0 0 0 0 0 0 0
tc qdisc add dev lo parent 1:2 handle 20: etf clockid CLOCK_TAI delta 300000
```

The ETF threads share the last CPU in the calling thread's affinity mask.
UDP delivery may still be reordered. Check per-port sequence numbers when
recording. These commands cover local loopback only. Keep shared NIC traffic
separate from strict ETF.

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

Use the Python wheel built with the server. Older clients may warn when
the substep count exceeds the UE editor slider limit of 16.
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
Skeletal geometry needs CPU-readable LOD 0 vertices and skin weights at
registration. The SDK keeps the bind positions, weights and indices on the
GPU. A changed skeleton supplies its local bone matrices. A CUDA kernel
writes the next OptiX vertex key without reading the result back to the CPU.
The previous key stays resident for motion interpolation. Spawn, replacement
and teleport reset the keys. The game thread gathers scene state. One
outstanding scan can overlap the next physics frame. Session teardown waits
for its completion before releasing scene data or draining UDP.

Live mode paces packets on the wall clock. For offline throughput tests add
`-tgl-unpaced` to `-tgl`. Simulation timestamps, per-channel firing times,
motion samples and sensor profiles stay unchanged. UDP arrives in bursts
and may overflow slow receivers. Measure packet loss separately.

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

## Choosing between RGL and TGL

Use **RGL** for CARLA point-cloud consumers, Velodyne presets, or tests
that need distinct echoes at object edges. Use **TGL** to exercise a Hesai
UDP receiver with model-specific firing times, packet pacing and sensor
control requests. Both run inside CARLA and use GPU ray tracing with OptiX.

This comparison covers the CARLA adapters on this branch. RGL packet
output requires the [optional UDP extension](../rgl/udp_raw_packets.md).
Its behavior depends on the extension revision and applied patches.

| Feature | RGL with UDP extension | TGL |
| --- | --- | --- |
| UDP models | Velodyne VLP16, VLP32C and VLS128, plus supported Hesai presets | Hesai OT128, QT128C2X and PandarXT-32 |
| Sensor setup | Separate actors with blueprint attributes and presets | One actor drives the sensors in an external profile |
| Outputs | CARLA point clouds, native ROS 2 where supported, and optional UDP | Direct UDP. Use a driver such as Nebula for ROS 2 points |
| Scene updates | CARLA scene and actor transforms | Static geometry cached at startup. Movable, skeletal and ego geometry updated per world tick |
| Scan motion | The adapter supplies one sensor transform per capture | The adapter samples the physics body at 4 kHz and the SDK evaluates motion at firing time |
| Firing pattern | Preset ray layouts, periodic ranges and masks, including a high-resolution preset | Model firing schedules, per-channel timing, high-resolution mode and model-specific field-of-view controls |
| Beam divergence | Configurable horizontal and vertical spread, off by default in the Python preset helper | One ray per firing |
| Intensity | RGL intensity and return selection depend on the scene and beam settings | Zero by default. Optional class and range calibration supplies reflectivity for the hit |
| Range noise | Configurable Gaussian base deviation and distance slope | Model-specific range, incidence and channel factors, plus reflectivity when calibrated |
| Direction noise | Configurable rotation axis, applied to rays or hit points | Model-specific elevation noise applied before tracing |
| UDP delivery | Packets emitted in batches per capture in the compared extension | Sender threads schedule individual packets against a clock |
| Driver control | The UDP extension alone does not serve sensor control requests | PTC calibration queries over TCP and a simulated QT128C2X HTTP power response |

### What Dual returns mean

Consider a sign at 10 m in front of a wall at 30 m. The central ray hits
the sign. Some rays in a divergent beam pass its edge and reach the wall.
For a model supporting First and Last, the possible results are:

| Requested return | RGL with divergence and hits on both surfaces | TGL |
| --- | --- | --- |
| First | 10 m | 10 m |
| Last | 30 m | 10 m |
| First and Last | 10 m and 30 m | 10 m and 10 m |

This example ignores noise. RGL can trace 58 rays per firing with
divergence enabled. With divergence disabled, this adapter falls back from
a dual mode to a single return. Check the [model-specific return modes](../rgl/udp_raw_packets.md#return-mode-whitelist-important)
before choosing a preset.

TGL traces the nearest opaque surface. Dual mode repeats that echo in both
slots. Enabling reflectivity changes the reported value, but cannot reveal
the wall or select a stronger echo behind the sign.
RGL can select Strongest by intensity across hits. In TGL,
Last and Strongest refer to the same nearest hit. A dual packet decoding
test alone cannot establish that a simulator produced distinct returns.

### Noise settings

With noise enabled, the RGL Python presets use a 20 mm base range standard
deviation, zero distance slope and a 0.05730° angular standard deviation
about the Y axis. TGL perturbs sensor-frame elevation before ray tracing.
Its elevation standard deviations are 0.0025° for OT128, 0.010° for
QT128C2X and 0° for PandarXT-32. The axes differ, so these values alone
cannot rank point accuracy. TGL also applies range noise to PandarXT-32.

With `-tgl-reflectivity`, TGL samples the return intensity once per hit.
The same 8-bit value appears in the UDP packet and selects a model-specific
multiplier for the range noise standard deviation before 4 mm quantization.
Both Dual slots share that measurement. A sampled intensity of zero selects
the lowest intensity bin. With no calibration table the multiplier is 1.

### Packet and timing checks

Both backends can generate UDP payloads on the GPU. The host sends the
datagrams. These TGL capabilities depend on the selected model.
All three TGL models encode range in 4 mm units. Payload sizes exclude
IP and UDP headers.

| TGL model | UDP payload | Notable behavior |
| --- | ---: | --- |
| OT128 | 861 bytes | Firing table, channel-specific ranges and optional high resolution |
| QT128C2X | 1,127 bytes | Alternating firing groups, group field-of-view limits and HTTP power query |
| PandarXT-32 | 1,080 bytes | Per-channel firing offsets and configured rotation speed in the packet |

TGL computes body, functional safety and tail CRCs for OT128 and QT128C2X.
The RGL UDP implementation used for comparison leaves the functional
safety CRC at zero. Check your extension revision before enabling strict
CRC validation. TGL can omit packets when the field of view excludes all their
firings. Compare sequence numbers and expected packet counts using the same
model, rotation speed, resolution, field of view and return mode.

Distinguish three times when diagnosing a scan:

1. **Firing time** determines which pose a ray sees. Simulated motion
   distortion still needs downstream deskewing to align all points to one reference time.
2. **Packet time** is the timestamp encoded for the driver. The RGL adapter
   can apply a capture time offset in wall stamp mode. TGL uses CARLA
   episode time for motion submissions and bypasses that RGL offset path.
3. **Arrival time** depends on packet scheduling, OS load and buffering.
   Increasing packet timestamps can coexist with a burst at the receiver.
   TGL schedules individual sends, but cannot guarantee uniform arrival.

Use [the Nebula integration checks](../rgl/phase2_nebula_e2e.md) for RGL.
For TGL, configure the corresponding driver model and calibration, then
compare decoded point times and receiver inter-arrival times separately.
This feature comparison does not establish a GPU throughput, latency or
packet-loss advantage for either backend.

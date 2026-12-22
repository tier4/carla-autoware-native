# Object-level returns of RGL lidars (tier4)

An RGL lidar can count, for each capture, how many of its returns hit each CARLA actor. A ground-truth sensor uses
these counts to decide which objects the lidars see. Two sources exist:

* **Full resolution**: a normal `sensor.lidar.rgl` counts the points it emits. The counts are exact.
* **Lightweight**: a lidar spawned with `rgl_visibility_only=true` traces a fixed subset of its rays, emits no point
  cloud and only counts. Its counts are observed on the subset, not exact (see [Calibration](#calibration)).

The C++ interface is `IRGLBackend` (`Plugins/Carla/Source/Carla/RGL/IRGLBackend.h`): `SetObjectHitCounting`,
`GetObjectHits`, `GetActorCoverage`, `GetSceneDiagnostics` and `RequestSceneSync`. A sensor gets the backend session of
a lidar with `ARGLLidar::GetRGLSessionHandle()`.

## Entity ids

Each RGL entity of a CARLA actor carries that actor's **object id** (`rgl_entity_set_id`). The id is set once, when
the entity is created. The creation sites are:

* static mesh components
* ISM/HISM instances, at registration, at the ISM re-evaluation and at the World Partition adds
* skeletal entities, again each time one is created after a lost pose
* self-cutout skeletal entities

A component belongs to the first actor of its owner's attachment and ownership ancestors (owner first, breadth first)
that is registered in the episode's actor registry. A door mesh belongs to its vehicle. A prop attached to a vehicle
belongs to the prop if the prop is a CARLA actor, otherwise to the vehicle.

Object ids are dense, one per CARLA actor, and never reused while the scene exists. The scene manager keeps the table
from object id to CARLA actor id, so counting uses a flat array. Map geometry and actors that are not registered
keep RGL's default id and count as *unattributed*. When an actor is registered after its entities were created, the
next scene sync tags its entities, once per entity.

`rgl_entity_set_id` is an optional symbol. Without it, nothing is tagged,
`rgl_object_hits_unavailable reason=missing_rgl_entity_set_id` is printed, and visibility-only lidars are rejected.
Setting an id synchronizes every graph and invalidates the acceleration structure, just as the transform update that
follows a creation already does. Ids are never set per frame.

## Full-resolution counting

`SetObjectHitCounting(Handle, Subscriber, true)` attaches a `Yield(ENTITY_ID_I32)` node to the session's existing
`Compact(IS_HIT)` node. Its points are the ones the sensor emits, after its noise nodes, and the same as those the
UDP and ROS 2 outputs carry. The branch does not change the rays, the output branches or their timing, except for a
one-time re-validation of the graph when it is attached, which RGL triggers for any new node.

**The scene can change, though, for every lidar.** Counting raises the skeletal budget of the RGL scene, which all
lidars share (see [Scene coverage](#scene-coverage-and-limits)). With more vehicles and walkers around than
`rgl.SkeletalMesh.MaxEntities` (64), objects that were left out of the scene appear in it, so the point clouds, UDP
packets and ROS 2 messages of all lidars, counting or not, can contain returns they did not have before, and every
lidar frame costs more (see [Cost](#cost)). Up to 64 skeletal components nothing changes. Set
`rgl.SkeletalMesh.MaxEntitiesWhenCounting` to 0 to keep the budget as it is without counting; objects over the budget
are then reported as not in the scene.

`Subscriber` identifies the caller. The session counts while at least one subscriber has it enabled, so two objects
sensors on one ego do not switch each other off. If enabling fails, the objects sensor retries on its next lidar
refresh. When the last subscriber leaves, the branch is removed; if it cannot be (an RGL library without
`rgl_graph_node_remove_child`, or an RGL error), the call returns false and prints
`rgl_object_hits_branch_kept sensor= reason=`: the branch still runs, unread. Visibility-only sessions always count and
cannot be disabled.

After each graph run the entity ids are read back (4 bytes per hit) and counted on the CPU. The readback is lazy: it
happens at the session's next `Tick`, or in `GetObjectHits` if that is called first; `GetObjectHits` waits for the
lidar's graph if that graph is still running. In wall stamp mode a UDP capture in flight is settled first, before the
readback and before the branch is attached or removed, so that an error of the UDP node is recorded with its capture.

The readback is independent of whether a client listens (`bNeedResults`). With counting off, the graph is the
original one (checked byte for byte, see [Validation](#validation)).

`FRGLObjectHits` holds:

| Field | Meaning |
|---|---|
| `Source` | `FullResolution` or `Lightweight` |
| `Frame` | `GFrameCounter` of the frame the capture ran in; every lidar ticking in that frame reports the same value |
| `SceneTimeSeconds` | simulation time of that frame (`UCarlaEpisode::GetElapsedGameTime`), i.e. the object poses the rays hit. |
| `RaysCast`, `RaysFullPattern` | rays traced for this capture, and rays of the lidar's full pattern (equal for full resolution) |
| `TotalHits` | returns of the capture |
| `UnattributedHits` | returns on entities without an object id (map, unregistered actors) |
| `HitsByActorId` | CARLA actor id -> returns |

What is counted:

* **Count = emitted returns.** Rays below the minimum range or beyond the maximum range are non-hits in RGL and are
  not counted. They are also absent from the point cloud and are 0 in the UDP packets.
* **Noise** (angular ray, angular hitpoint, distance) is applied before the compaction, so the counts follow the noisy
  points. Distance noise never turns a hit into a non-hit: a hit pushed past the maximum range is still emitted and
  counted.
* **Dual return** modes (which need beam divergence; without it CARLA falls back to single return) yield two points
  per beam that hits. Both are counted, even when they are the same surface.
* A lidar can hit its own vehicle outside the self-cutout radius; those hits are counted under the ego's id.
* Counts are taken before any Autoware-side filtering (crop box, nebula ranges).

Multi-lidar: each session counts its own captures. `GetObjectHits` returns the session's latest counted capture.
Callers aggregate across lidars by `Frame` and `SceneTimeSeconds`.

## Visibility-only lidars

`sensor.lidar.rgl` attributes:

| Attribute | Default | Meaning |
|---|---|---|
| `rgl_visibility_only` | `false` | trace a subset of the rays and only count (always on) |
| `rgl_visibility_ray_ratio` | `0.1` | fraction of the full pattern in (0, 1]; K = round(1 / ratio) |
| `rgl_visibility_sampling` | `lattice` | `lattice`, `azimuth` or `channel` |

A visibility-only lidar keeps everything a normal one does: the full ray pattern generation (computed once at the
first tick, from which the subset is taken once), pose, mount, per-ray ranges, ray mask and self
cutout. It also keeps the scene updated like a normal RGL lidar, which
matters when it is the only RGL sensor.

Its graph is minimal: `rays -> range -> rays transform -> raytrace -> compact(IS_HIT) ->
yield(ENTITY_ID)`. It has no noise, no ring ids, no point cloud, no UDP or ROS 2 output, sends nothing to clients and
draws nothing. Return mode and beam divergence are mirrored, so beam divergence costs as much as on a normal lidar.

The subset (`RGLVisibilitySampling.h`, pure functions) uses each ray's azimuth step s and its channel's rank r by
elevation:

* `lattice`: keep (s, r) if (s * a + r) mod K == 0. Every step keeps every K-th ring, and every ring keeps every K-th
  step. The shift a is the value coprime with K whose lattice has the longest shortest vector in angle space (azimuth
  step x median ring gap). For the Pandar128E4X (0.2 deg steps), K = 10 gives a = 3, K = 20 gives a = 7 and K = 5
  gives a = 2.
* `azimuth`: every K-th step.
* `channel`: every K-th ring by elevation. The realized ratio differs from 1/K (13 of 128 rings at K = 10).

The realized ratio is `RaysCast / RaysFullPattern`. Estimate a full-resolution count as
`hits * RaysFullPattern / RaysCast`.

## Scene coverage and limits

* **Spawn delay**: new actors enter the RGL scene at the next scene sync (at most `rgl.Scene.SyncIntervalSeconds`, 1 s
  by default). `RequestSceneSync(World)` makes the next scene Update scan the world at once (`trigger=request`,
  at most one scan per Update).
* **Skeletal budget**: `rgl.SkeletalMesh.MaxEntities` (64) keeps only the skeletal components nearest to a sensor.
  While a sensor counts (full-resolution counting or a visibility-only lidar), the budget grows so that every
  skeletal component of a CARLA actor within a counting sensor's range is included, up to
  `rgl.SkeletalMesh.MaxEntitiesWhenCounting` (256; Shipping: `-rgl-skeletal-mesh-max-entities-when-counting=`).
  The raise applies to the scene of all lidars, and a value up to `rgl.SkeletalMesh.MaxEntities` turns it off.
  When even that is not enough, `rgl_skeletal_budget_capped needed= cap=` is printed once.
* `GetActorCoverage` returns, per CARLA actor id, its entity count, whether it has skeletal components that belong in
  the scene (in scope and in some sensor's sphere, including those over budget, not readable yet or failed), and
  whether all of them have a posed entity. An actor that is missing from the map, or whose skeletal coverage is
  incomplete, is not (fully) in the scene. Its zero count means "not simulated", not "occluded".
* `GetSceneDiagnostics`: skeletal budget, candidates and registered entities of the last sync, and the simulation
  time of the last full sync.

## Validation

Validated on `OdaibaPerception` with a vehicle carrying 8 RGL lidars (Hesai models, UDP output), 20 NPCs and noise
off. Two runs, counting off and on, gave:

* the same UDP data blocks for 120/120 captures,
* the same point clouds (the hit dump) for 280/280 captures,
* a counted total equal to the emitted points for 272/272 captures,
* a counted total equal to the non-zero UDP returns for 112/112 captures.

Per actor, the counts match the points inside each actor's box. The box count is 0-20 % higher, from ground points
under the vehicle.

## Cost

Measured on `OdaibaPerception` with the same 8 lidars, 40 NPCs and sync at 20 Hz, on an RTX PRO 6000 shared with other
GPU loads (indicative only):

* Full-resolution counting on the 8 lidars costs about 1.6 ms per lidar frame (44.6 to 46.2 ms) and 310 MiB of
  GPU memory.
* 8 visibility-only lidars at ratio 0.1 take 13.2 ms per lidar frame, against 34.0 ms for 8 full-resolution lidars
  with their outputs off and 3.8 ms without any lidar.
* A requested sync costs one full scan, 3.5-4.7 ms on Odaiba.
* The skeletal budget raise with 150 NPCs in range took the lidar frame from 52 to 84 ms and used 1.8 GB more
  (87 more skeletal entities).

## Calibration

Visibility-only counts were compared with full-resolution counts of the same frames (12,739 object samples with at least
one full-resolution return, 8 lidars, ratio 0.1). With `lattice`, the estimator `hits * RaysFullPattern / RaysCast` had
a median absolute error of 2.2 % over these samples. The ray subset is fixed, so the estimate is not unbiased for a
given object: one that falls between the selected channels and azimuth steps is underestimated, as far as to zero, in
every capture while it stays there. An object with 1-4, 5-9, 10-19 or 20-49 full-resolution returns gets no
lightweight return in 73 %, 44 %, 26 % and 4 % of the samples. `lattice` was better than `azimuth` and `channel` at
every ratio. Use 0.2 when small or distant objects (pedestrians beyond about 40 m) matter.

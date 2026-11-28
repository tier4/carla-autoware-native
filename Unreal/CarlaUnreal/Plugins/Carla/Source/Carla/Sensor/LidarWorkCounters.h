// Copyright (c) 2026 RGL Integration for CARLA.
// Lidar work counters (-lidar-work-counters=1, default off): per sensor, cumulative scan / ray counts printed as
// grep-friendly `lidar_work` key=value lines every N CARLA frames (-lidar-work-counters-every=N), plus one
// `registered` line (the zero baseline) and one `final` line. The server does not know any phase: the analysis takes
// the difference of the cumulative values at its boundary frames.
//
// Thread rule: everything here runs on the game thread. The sensors decide whether they count (IsEnabled) on the game
// thread before any worker runs; the workers only read that cached bool.
//
// Also the frame / episode time the CarlaRGL telemetry lines stamp themselves with (CarlaFrame, EpisodeSimTime): the
// CARLA frame counter lives in a class this module does not export.

#pragma once

#include "CoreMinimal.h"
#include "Carla/RGL/IRGLBackend.h"

class AActor;
class UObject;

/// Which lidar implementation a counter set belongs to (backend= on the line).
enum class ELidarWorkBackend : uint8
{
  Rgl,
  RayCast,
  RayCastSemantic,
};

/// What the line can say about the CARLA actor id of the sensor (actor_id= / actor_id_reason=).
enum class ELidarWorkActorId : uint8
{
  Known,
  NotRegisteredYet,  // the registered line: BeginPlay runs before the actor registry knows the sensor
  NotRegistered,     // the episode's registry does not know the actor (yet)
  NoEpisode,
};

namespace LidarWorkCounters
{
  /// The CARLA frame counter (the frame world.tick() returns).
  CARLA_API uint64 CarlaFrame();

  /// Seconds since the start of the current episode (what the /clock topic uses). False = no episode.
  CARLA_API bool EpisodeSimTime(const UObject *WorldContext, double &OutSimTime);

  /// The CARLA actor id of Actor in the current episode's registry; the return value says why there is none.
  CARLA_API ELidarWorkActorId FindActorId(const AActor *Actor, uint32 &OutId);
}

/// One sensor's counters (one `inst`). Plain data plus the line logic; the sensors own one each and touch it only
/// while the switch was on when they started (bool cached on the game thread).
struct CARLA_API FLidarWorkCounters
{
  // ---- The switch (game thread only; the first call reads the command line into the CVars) ----

  /// carla.Lidar.WorkCounters (-lidar-work-counters=). Tests switch the CVar.
  static bool IsEnabled();
  /// carla.Lidar.WorkCountersEvery (-lidar-work-counters-every=), at least 1.
  static int32 EveryFrames();

  // ---- Identity ----
  ELidarWorkBackend Backend = ELidarWorkBackend::RayCast;
  uint64 Inst = 0;        // process-wide serial, given by Begin: the zero baseline and the sums belong to it
  uint64 SensorKey = 0;   // RGL: the session handle (as rgl_scene_sensor / rgl_hit_dump print it); ray_cast: the actor
  int32 Every = 40;
  bool bStarted = false;

  // ---- Cumulative counts since Begin ----
  uint64 ScansOk = 0;
  uint64 ScansFailed = 0;
  uint64 ScansSkipped = 0;
  ELidarWorkSkip SkipLastReason = ELidarWorkSkip::None;
  uint64 RaysAttempted = 0;
  uint64 RaysMasked = 0;
  uint64 RaysDropped = 0;
  uint64 RaysPerScanLast = 0;
  uint64 ScansOkRaysUnknown = 0;
  ERGLSetupState RaySetup = ERGLSetupState::NotRun;
  ERGLSetupState MaskSetup = ERGLSetupState::NotRun;
  uint32 RaySetupFailures = 0;
  uint32 MaskSetupFailures = 0;
  uint64 ReadbackOk = 0;
  uint64 ReadbackFailed = 0;
  /// Sticky: once the rays of an accepted RGL scan were unknown (ray or mask setup failed), the rays columns of this
  /// inst stay unavailable (an undercount is never printed as a valid value).
  bool bRaysUnknownSticky = false;
  bool bMaskUnknownSticky = false;
  /// RGL: ticks without a session (counted by the sensor), and the backend's skip count at the previous fold.
  uint64 NoSessionSkips = 0;
  uint64 BackendSkipsSeen = 0;

  // ---- First / last scan (a scan = an attempted run / trace; skipped ticks are not scans) ----
  bool bHaveScan = false;
  uint64 FrameFirst = 0;
  uint64 FrameLast = 0;
  bool bSimTFirst = false;
  bool bSimTLast = false;
  double SimTFirst = 0.0;
  double SimTLast = 0.0;

  // ---- The stamp of the last fold: the frame / sim_t / actor_id of the next line ----
  uint64 Frame = 0;
  bool bSimT = false;
  double SimT = 0.0;
  ELidarWorkActorId ActorIdState = ELidarWorkActorId::NotRegisteredYet;
  uint32 ActorId = 0;

  // ---- Emission ----
  uint64 NextDue = 0;
  bool bFinalEmitted = false;

  /// Starts counting: a new inst, the interval, the first due frame (the next multiple of InEvery after InFrame), and
  /// the `registered` line (every count 0, actor_id=unavailable actor_id_reason=not_registered_yet).
  void Begin(ELidarWorkBackend InBackend, uint64 InSensorKey, int32 InEvery, uint64 InFrame, bool bInSimT, double InSimT);

  /// The frame and episode time of this fold (decided on the game thread at the fold).
  void Stamp(uint64 InFrame, bool bInSimT, double InSimT);
  /// The actor id: the first known id binds the inst; until then every fold may look again.
  void SetActorId(ELidarWorkActorId State, uint32 Id);
  bool NeedsActorId() const { return ActorIdState != ELidarWorkActorId::Known; }

  /// RGL: the session's cumulative counters after this tick (GetWorkCounters).
  void FoldRgl(const FRGLWorkCounters &Session);
  /// RGL: a tick without a session.
  void FoldRglNoSession();
  /// ray_cast: one tick. Traced = rays traced after the drop-off, Dropped = rays the drop-off removed.
  void FoldRayCast(bool bSkipped, uint64 Traced, uint64 Dropped);

  /// A `periodic` line when the stamp's frame reached the due frame; the next due frame is the next multiple of
  /// Every after it. True = printed.
  bool MaybeEmit();
  /// The `final` line, once (later calls do nothing).
  void EmitFinal();

  /// rays_known=: RGL: the ray setup succeeded (not_run = no session or no scan yet: unavailable, not 0), no ray or mask
  /// setup failure and no accepted scan with unknown rays since Begin (the failures are sticky). ray_cast: always.
  bool RaysKnown() const;

  /// The line for this state (pure: no clock, no world).
  static FString FormatLine(const TCHAR *Kind, const FLidarWorkCounters &C);
  /// stderr in every configuration; outside Shipping also LastLines_ForTest.
  static void EmitLine(const FString &Line);

#if !UE_BUILD_SHIPPING
  /// The lines printed by this process (newest last; capped).
  static TArray<FString> &LastLines_ForTest();
#endif

private:
  void NoteScan();
};

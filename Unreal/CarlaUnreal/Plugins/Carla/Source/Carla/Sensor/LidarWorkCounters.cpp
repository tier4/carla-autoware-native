// Copyright (c) 2026 RGL Integration for CARLA.
// Lidar work counters: see LidarWorkCounters.h.

#include "Carla/Sensor/LidarWorkCounters.h"
#include "Carla/Game/CarlaEngine.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaStatics.h"

#include <util/ue-header-guard-begin.h>
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include <util/ue-header-guard-end.h>

#include <cstdio>

static TAutoConsoleVariable<int32> CVarLidarWorkCounters(
  TEXT("carla.Lidar.WorkCounters"),
  0,
  TEXT("Lidar work counters: 1 = every RGL and ray_cast lidar that starts afterwards prints lidar_work key=value lines ")
  TEXT("(cumulative scan and ray counts) to stderr. 0 = off (default). Shipping: -lidar-work-counters=1."),
  ECVF_Default);

static TAutoConsoleVariable<int32> CVarLidarWorkCountersEvery(
  TEXT("carla.Lidar.WorkCountersEvery"),
  40,
  TEXT("Lidar work counters: a periodic lidar_work line at the first scan on or after each multiple of N CARLA frames ")
  TEXT("(N >= 1). Shipping: -lidar-work-counters-every=N."),
  ECVF_Default);

// Shipping-safe switches (FParse::Value is compiled in every configuration; -ExecCmds= and -ini: are not). They only
// set the CVars, which stay the single source of truth; ECVF_SetByCommandline ranks below code and console.
static void ApplyLidarWorkCommandLineOnce()
{
  static bool bApplied = false;
  if (bApplied)
  {
    return;
  }
  bApplied = true;
  int32 V = 0;
  if (FParse::Value(FCommandLine::Get(), TEXT("-lidar-work-counters="), V))
  {
    CVarLidarWorkCounters->Set(V, ECVF_SetByCommandline);
  }
  if (FParse::Value(FCommandLine::Get(), TEXT("-lidar-work-counters-every="), V))
  {
    CVarLidarWorkCountersEvery->Set(V, ECVF_SetByCommandline);
  }
}

// Process-wide serial of the counter sets (game thread only).
static uint64 GLidarWorkNextInst = 0;

// ============================================================================
// Frame, episode time, actor id
// ============================================================================

uint64 LidarWorkCounters::CarlaFrame()
{
  return static_cast<uint64>(FCarlaEngine::GetFrameCounter());
}

bool LidarWorkCounters::EpisodeSimTime(const UObject *WorldContext, double &OutSimTime)
{
  const UCarlaEpisode *Episode = WorldContext ? UCarlaStatics::GetCurrentEpisode(WorldContext) : nullptr;
  if (Episode == nullptr)
  {
    return false;
  }
  OutSimTime = Episode->GetElapsedGameTime();
  return true;
}

ELidarWorkActorId LidarWorkCounters::FindActorId(const AActor *Actor, uint32 &OutId)
{
  UCarlaEpisode *Episode = Actor ? UCarlaStatics::GetCurrentEpisode(Actor) : nullptr;
  if (Episode == nullptr)
  {
    return ELidarWorkActorId::NoEpisode;
  }
  const FCarlaActor *View = Episode->FindCarlaActor(const_cast<AActor *>(Actor));
  if (View == nullptr)
  {
    return ELidarWorkActorId::NotRegistered;
  }
  OutId = static_cast<uint32>(View->GetActorId());
  return ELidarWorkActorId::Known;
}

// ============================================================================
// The switch
// ============================================================================

bool FLidarWorkCounters::IsEnabled()
{
  check(IsInGameThread());
  ApplyLidarWorkCommandLineOnce();
  return CVarLidarWorkCounters.GetValueOnGameThread() != 0;
}

int32 FLidarWorkCounters::EveryFrames()
{
  check(IsInGameThread());
  ApplyLidarWorkCommandLineOnce();
  return FMath::Max(1, CVarLidarWorkCountersEvery.GetValueOnGameThread());
}

// ============================================================================
// Folding
// ============================================================================

void FLidarWorkCounters::Begin(ELidarWorkBackend InBackend, uint64 InSensorKey, int32 InEvery, uint64 InFrame,
                               bool bInSimT, double InSimT)
{
  *this = FLidarWorkCounters();
  Backend = InBackend;
  SensorKey = InSensorKey;
  Every = FMath::Max(1, InEvery);
  Inst = ++GLidarWorkNextInst;
  bStarted = true;
  Frame = InFrame;
  bSimT = bInSimT;
  SimT = InSimT;
  ActorIdState = ELidarWorkActorId::NotRegisteredYet;
  NextDue = (InFrame / static_cast<uint64>(Every) + 1) * static_cast<uint64>(Every);
  EmitLine(FormatLine(TEXT("registered"), *this));
}

void FLidarWorkCounters::Stamp(uint64 InFrame, bool bInSimT, double InSimT)
{
  Frame = InFrame;
  bSimT = bInSimT;
  SimT = InSimT;
}

void FLidarWorkCounters::SetActorId(ELidarWorkActorId State, uint32 Id)
{
  if (ActorIdState == ELidarWorkActorId::Known)
  {
    return;   // the first id binds the inst
  }
  ActorIdState = State;
  ActorId = (State == ELidarWorkActorId::Known) ? Id : 0;
}

void FLidarWorkCounters::NoteScan()
{
  if (!bHaveScan)
  {
    bHaveScan = true;
    FrameFirst = Frame;
    bSimTFirst = bSimT;
    SimTFirst = SimT;
  }
  FrameLast = Frame;
  bSimTLast = bSimT;
  SimTLast = SimT;
}

void FLidarWorkCounters::FoldRgl(const FRGLWorkCounters &S)
{
  const uint64 ScansBefore = ScansOk + ScansFailed;
  ScansOk = S.ScansOk;
  ScansFailed = S.ScansFailed;
  if (S.ScansSkipped != BackendSkipsSeen)
  {
    SkipLastReason = S.SkipLastReason;
    BackendSkipsSeen = S.ScansSkipped;
  }
  ScansSkipped = S.ScansSkipped + NoSessionSkips;
  RaysAttempted = S.RaysAttempted;
  RaysMasked = S.RaysMasked;
  ScansOkRaysUnknown = S.ScansOkRaysUnknown;
  RaySetup = S.RaySetup;
  MaskSetup = S.MaskSetup;
  RaySetupFailures = S.RaySetupFailures;
  MaskSetupFailures = S.MaskSetupFailures;
  ReadbackOk = S.ReadbackOk;
  ReadbackFailed = S.ReadbackFailed;
  RaysPerScanLast = static_cast<uint64>(FMath::Max(0, S.RaysPerScan));
  if (RaySetupFailures > 0 || ScansOkRaysUnknown > 0 || RaySetup == ERGLSetupState::Failed)
  {
    bRaysUnknownSticky = true;
  }
  if (MaskSetupFailures > 0 || MaskSetup == ERGLSetupState::Failed)
  {
    bMaskUnknownSticky = true;
  }
  if (ScansOk + ScansFailed != ScansBefore)
  {
    NoteScan();
  }
}

void FLidarWorkCounters::FoldRglNoSession()
{
  ++NoSessionSkips;
  ++ScansSkipped;
  SkipLastReason = ELidarWorkSkip::NoSession;
}

void FLidarWorkCounters::FoldRayCast(bool bSkipped, uint64 Traced, uint64 Dropped)
{
  if (bSkipped)
  {
    ++ScansSkipped;
    SkipLastReason = ELidarWorkSkip::ZeroPoints;
    return;
  }
  ++ScansOk;
  RaysAttempted += Traced;
  RaysDropped += Dropped;
  RaysPerScanLast = Traced;
  NoteScan();
}

bool FLidarWorkCounters::RaysKnown() const
{
  if (Backend != ELidarWorkBackend::Rgl)
  {
    return true;
  }
  // Rays are printed only after a successful ray setup (§A.2): a session that never ran its setup (none was created,
  // or no scan yet) has no rays to count, and a 0 there would read as "no work" (rays_reason=ray_setup_not_run).
  return RaySetup == ERGLSetupState::Ok && !bRaysUnknownSticky && !bMaskUnknownSticky && RaySetupFailures == 0 &&
         MaskSetupFailures == 0 && ScansOkRaysUnknown == 0;
}

// ============================================================================
// Lines
// ============================================================================

bool FLidarWorkCounters::MaybeEmit()
{
  if (!bStarted || Frame < NextDue)
  {
    return false;
  }
  EmitLine(FormatLine(TEXT("periodic"), *this));
  NextDue = (Frame / static_cast<uint64>(Every) + 1) * static_cast<uint64>(Every);
  return true;
}

void FLidarWorkCounters::EmitFinal()
{
  if (!bStarted || bFinalEmitted)
  {
    return;
  }
  bFinalEmitted = true;
  EmitLine(FormatLine(TEXT("final"), *this));
}

static const TCHAR *LidarWorkBackendName(ELidarWorkBackend B)
{
  switch (B)
  {
    case ELidarWorkBackend::Rgl:             return TEXT("rgl");
    case ELidarWorkBackend::RayCast:         return TEXT("ray_cast");
    case ELidarWorkBackend::RayCastSemantic: return TEXT("ray_cast_semantic");
  }
  return TEXT("unknown");
}

static const TCHAR *LidarWorkSkipName(ELidarWorkSkip S)
{
  switch (S)
  {
    case ELidarWorkSkip::None:         return TEXT("none");
    case ELidarWorkSkip::NoSession:    return TEXT("no_session");
    case ELidarWorkSkip::InvalidNodes: return TEXT("invalid_nodes");
    case ELidarWorkSkip::NoRays:       return TEXT("no_rays");
    case ELidarWorkSkip::ZeroScale:    return TEXT("zero_scale");
    case ELidarWorkSkip::ZeroPoints:   return TEXT("zero_points");
  }
  return TEXT("none");
}

static const TCHAR *LidarWorkSetupName(ERGLSetupState S)
{
  switch (S)
  {
    case ERGLSetupState::NotRun: return TEXT("not_run");
    case ERGLSetupState::Ok:     return TEXT("ok");
    case ERGLSetupState::Failed: return TEXT("failed");
    case ERGLSetupState::None:   return TEXT("none");
  }
  return TEXT("not_run");
}

static FString LidarWorkU64(uint64 V)
{
  return FString::Printf(TEXT("%llu"), static_cast<unsigned long long>(V));
}

static FString LidarWorkSeconds(bool bValid, double V)
{
  return bValid ? FString::Printf(TEXT("%.4f"), V) : FString(TEXT("unavailable"));
}

FString FLidarWorkCounters::FormatLine(const TCHAR *Kind, const FLidarWorkCounters &C)
{
  const bool bRgl = (C.Backend == ELidarWorkBackend::Rgl);
  const bool bRaysKnown = C.RaysKnown();
  const FString Unavailable(TEXT("unavailable"));
  FString Reasons;

  // Identity and stamp.
  FString ActorIdStr = Unavailable;
  switch (C.ActorIdState)
  {
    case ELidarWorkActorId::Known:            ActorIdStr = FString::Printf(TEXT("%u"), C.ActorId); break;
    case ELidarWorkActorId::NotRegisteredYet: Reasons += TEXT(" actor_id_reason=not_registered_yet"); break;
    case ELidarWorkActorId::NotRegistered:    Reasons += TEXT(" actor_id_reason=not_registered"); break;
    case ELidarWorkActorId::NoEpisode:        Reasons += TEXT(" actor_id_reason=no_episode"); break;
  }
  if (!C.bSimT)
  {
    Reasons += TEXT(" sim_t_reason=no_episode");
  }

  // Rays.
  FString RaysAttempted = LidarWorkU64(C.RaysAttempted);
  FString RaysPerScanLast = C.bHaveScan ? LidarWorkU64(C.RaysPerScanLast) : Unavailable;
  FString RaysMasked = LidarWorkU64(C.RaysMasked);
  FString RaysDropped = LidarWorkU64(C.RaysDropped);
  FString RaySetup = TEXT("not_applicable");
  FString MaskSetup = TEXT("not_applicable");
  FString ScansFailed = LidarWorkU64(C.ScansFailed);
  FString ScansOkRaysUnknown = LidarWorkU64(C.ScansOkRaysUnknown);
  FString ReadbackOk = Unavailable;
  FString ReadbackFailed = Unavailable;
  if (bRgl)
  {
    RaySetup = LidarWorkSetupName(C.RaySetup);
    MaskSetup = LidarWorkSetupName(C.MaskSetup);
    RaysDropped = Unavailable;
    if (!bRaysKnown)
    {
      RaysAttempted = Unavailable;
      RaysPerScanLast = Unavailable;
      RaysMasked = Unavailable;
      const bool bRayFailed = C.bRaysUnknownSticky || C.RaySetupFailures > 0 || C.ScansOkRaysUnknown > 0 ||
                              C.RaySetup == ERGLSetupState::Failed;
      const bool bMaskFailed = C.bMaskUnknownSticky || C.MaskSetupFailures > 0;
      Reasons += bRayFailed ? TEXT(" rays_reason=ray_setup_failed")
               : (bMaskFailed ? TEXT(" rays_reason=mask_setup_failed") : TEXT(" rays_reason=ray_setup_not_run"));
    }
    else if (C.MaskSetup == ERGLSetupState::None)
    {
      RaysMasked = Unavailable;
      Reasons += TEXT(" rays_masked_reason=no_mask");
    }
    Reasons += TEXT(" rays_dropped_reason=not_applicable_rgl");
    if (C.ReadbackOk + C.ReadbackFailed > 0)
    {
      ReadbackOk = LidarWorkU64(C.ReadbackOk);
      ReadbackFailed = LidarWorkU64(C.ReadbackFailed);
    }
    else
    {
      Reasons += TEXT(" readback_reason=not_requested");
    }
  }
  else
  {
    ScansFailed = Unavailable;
    RaysMasked = Unavailable;
    Reasons += TEXT(" scans_failed_reason=not_applicable_ray_cast rays_masked_reason=not_applicable_ray_cast");
    Reasons += TEXT(" readback_reason=not_applicable_ray_cast");
  }

  // First / last scan.
  FString FrameFirst = Unavailable, FrameLast = Unavailable, SimTFirst = Unavailable, SimTLast = Unavailable;
  if (C.bHaveScan)
  {
    FrameFirst = LidarWorkU64(C.FrameFirst);
    FrameLast = LidarWorkU64(C.FrameLast);
    SimTFirst = LidarWorkSeconds(C.bSimTFirst, C.SimTFirst);
    SimTLast = LidarWorkSeconds(C.bSimTLast, C.SimTLast);
    if (!C.bSimTFirst)
    {
      Reasons += TEXT(" sim_t_first_reason=no_episode");
    }
    if (!C.bSimTLast)
    {
      Reasons += TEXT(" sim_t_last_reason=no_episode");
    }
  }
  else
  {
    Reasons += TEXT(" frame_first_reason=no_scan_yet");
  }

  return FString::Printf(
    TEXT("lidar_work kind=%s backend=%s inst=%llu actor_id=%s sensor=0x%llx frame=%llu sim_t=%s every=%d ")
    TEXT("frame_first=%s frame_last=%s sim_t_first=%s sim_t_last=%s ")
    TEXT("scans_ok=%llu scans_failed=%s scans_skipped=%llu skip_last_reason=%s ")
    TEXT("rays_known=%d rays_attempted=%s rays_per_scan_last=%s rays_masked=%s rays_dropped=%s ")
    TEXT("ray_setup=%s mask_setup=%s scans_ok_rays_unknown=%s readback_ok=%s readback_failed=%s%s"),
    Kind, LidarWorkBackendName(C.Backend), static_cast<unsigned long long>(C.Inst), *ActorIdStr,
    static_cast<unsigned long long>(C.SensorKey), static_cast<unsigned long long>(C.Frame),
    *LidarWorkSeconds(C.bSimT, C.SimT), C.Every,
    *FrameFirst, *FrameLast, *SimTFirst, *SimTLast,
    static_cast<unsigned long long>(C.ScansOk), *ScansFailed, static_cast<unsigned long long>(C.ScansSkipped),
    LidarWorkSkipName(C.SkipLastReason),
    bRaysKnown ? 1 : 0, *RaysAttempted, *RaysPerScanLast, *RaysMasked, *RaysDropped,
    *RaySetup, *MaskSetup, *ScansOkRaysUnknown, *ReadbackOk, *ReadbackFailed, *Reasons);
}

#if !UE_BUILD_SHIPPING
TArray<FString> &FLidarWorkCounters::LastLines_ForTest()
{
  static TArray<FString> Lines;
  return Lines;
}
#endif

void FLidarWorkCounters::EmitLine(const FString &Line)
{
  // Shipping compiles UE_LOG out; the packaged server is what the measurements run, so every configuration prints
  // the same line to stderr (precedent: the rgl_scene_* lines).
  fprintf(stderr, "%s\n", TCHAR_TO_UTF8(*Line));
#if !UE_BUILD_SHIPPING
  TArray<FString> &Lines = LastLines_ForTest();
  if (Lines.Num() >= 4096)
  {
    Lines.RemoveAt(0, 2048);
  }
  Lines.Add(Line);
#endif
}

// Copyright (c) 2026 RGL Integration for CARLA.
// Implementation of FRGLBackendImpl: all rgl_* API calls for LiDAR simulation.
// Ported from ARGLLidar::CreateRGLGraph / SimulateLidar / CollectResults.

#ifdef WITH_RGL

#include "RGLBackendImpl.h"
#include "RGLSceneManager.h"
#include "RGLCoordinateUtils.h"
#include "RGLUdpExtensionShim.h"
#include "RGLDynLoader.h"
#include "RGLObjectHits.h"
#include "RGLVisibilitySampling.h"

#include <util/disable-ue4-macros.h>
#include <rgl/api/core.h>
#include <rgl/api/extensions/ros2.h>
#include "RGLUdpStamp.h"
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Math/UnrealMathUtility.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <util/ue-header-guard-end.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unistd.h>   // getpid (object hits dump file name)

// ============================================================================
// Helper macros
// ============================================================================

// RGL_CHECK is defined in RGLCoordinateUtils.h

// Check RGL call and return a value on failure.
#ifndef RGL_CHECK_RETURN
#define RGL_CHECK_RETURN(call, retval)                                        \
    do {                                                                      \
        rgl_status_t _s = (call);                                             \
        if (_s != RGL_SUCCESS) {                                              \
            const char* _err = nullptr;                                       \
            rgl_get_last_error_string(&_err);                                 \
            UE_LOG(LogTemp, Error,                                            \
                   TEXT("RGL error [RGLBackendImpl] %s: %s"),                 \
                   TEXT(#call),                                               \
                   _err ? *FString(UTF8_TO_TCHAR(_err)) : TEXT("unknown"));   \
            return retval;                                                    \
        }                                                                     \
    } while (0)
#endif

// ============================================================================
// Point cloud format definitions
// ============================================================================

// Minimal: xyz + distance + intensity (20 bytes)
static const rgl_field_t GFormatMinimal[] = {
    RGL_FIELD_XYZ_VEC3_F32, RGL_FIELD_DISTANCE_F32, RGL_FIELD_INTENSITY_F32
};

// Pcl24: Autoware 24-byte format
static const rgl_field_t GFormatPcl24[] = {
    RGL_FIELD_XYZ_VEC3_F32, RGL_FIELD_PADDING_32,
    RGL_FIELD_INTENSITY_F32, RGL_FIELD_RING_ID_U16, RGL_FIELD_PADDING_16
};

// Pcl48: Autoware 48-byte format
static const rgl_field_t GFormatPcl48[] = {
    RGL_FIELD_XYZ_VEC3_F32, RGL_FIELD_PADDING_32,
    RGL_FIELD_INTENSITY_F32, RGL_FIELD_RING_ID_U16, RGL_FIELD_PADDING_16,
    RGL_FIELD_AZIMUTH_F32, RGL_FIELD_DISTANCE_F32,
    RGL_FIELD_RETURN_TYPE_U8, RGL_FIELD_PADDING_8, RGL_FIELD_PADDING_16, RGL_FIELD_PADDING_32,
    RGL_FIELD_TIME_STAMP_F64
};

// PointXYZIRCAEDT: Autoware 32-byte format (matches CARLA's pointcloud_raw_ex)
static const rgl_field_t GFormatXYZIRCAEDT[] = {
    RGL_FIELD_XYZ_VEC3_F32,
    RGL_FIELD_INTENSITY_U8, RGL_FIELD_RETURN_TYPE_U8, RGL_FIELD_RING_ID_U16,
    RGL_FIELD_AZIMUTH_F32, RGL_FIELD_ELEVATION_F32, RGL_FIELD_DISTANCE_F32,
    RGL_FIELD_TIME_STAMP_U32
};

// ============================================================================
// UDP Raw Packet support: model name -> RGL enum mapping + return mode whitelist.
// Mirrors AWSIM's UnityToRGLLidarModelsMapping and SupportedLidarsAndReturnModes
// from Assets/RGLUnityPlugin/Scripts/LidarUdpPublisher.cs.
// ============================================================================

static const TMap<FString, rgl_lidar_model_t> GLidarModelMap = {
    {TEXT("VelodyneVLP16"),     RGL_VELODYNE_VLP16},
    {TEXT("VelodyneVLP32C"),    RGL_VELODYNE_VLP32C},
    {TEXT("VelodyneVLS128"),    RGL_VELODYNE_VLS128},
    {TEXT("HesaiPandar40P"),    RGL_HESAI_PANDAR_40P},
    {TEXT("HesaiPandarQT"),     RGL_HESAI_PANDAR_QT64},
    {TEXT("HesaiPandarXT32"),   RGL_HESAI_PANDAR_XT32},
    {TEXT("HesaiQT128C2X"),     RGL_HESAI_QT128C2X},
    {TEXT("HesaiPandar128E4X"), RGL_HESAI_PANDAR_128E4X},
    {TEXT("HesaiPandar128E4XHighRes"), RGL_HESAI_PANDAR_128E4X},
};

// Return mode whitelist per LiDAR model. Names match the strings accepted
// by FLidarDescription::ReturnMode (lower-case).
static bool IsReturnModeSupportedForModel(const FString& Model, const FString& Mode)
{
    static const TMap<FString, TSet<FString>> Whitelist = {
        {TEXT("VelodyneVLP16"),
         {TEXT("strongest"), TEXT("last"), TEXT("last_strongest")}},
        {TEXT("VelodyneVLP32C"),
         {TEXT("strongest"), TEXT("last"), TEXT("last_strongest")}},
        {TEXT("VelodyneVLS128"),
         {TEXT("strongest"), TEXT("last"), TEXT("last_strongest")}},
        {TEXT("HesaiPandar40P"),
         {TEXT("strongest"), TEXT("last"), TEXT("last_strongest")}},
        {TEXT("HesaiPandarQT"),
         {TEXT("first"), TEXT("last"), TEXT("first_last")}},
        {TEXT("HesaiQT128C2X"),
         {TEXT("first"), TEXT("second"), TEXT("strongest"), TEXT("last"),
          TEXT("last_strongest"), TEXT("first_last"), TEXT("first_strongest"),
          TEXT("strongest_second_strongest"), TEXT("first_second")}},
        {TEXT("HesaiPandar128E4X"),
         {TEXT("first"), TEXT("strongest"), TEXT("last"),
          TEXT("last_strongest"), TEXT("first_last"), TEXT("first_strongest")}},
        {TEXT("HesaiPandar128E4XHighRes"),
         {TEXT("first"), TEXT("strongest"), TEXT("last"),
          TEXT("last_strongest"), TEXT("first_last"), TEXT("first_strongest")}},
        {TEXT("HesaiPandarXT32"),
         {TEXT("strongest"), TEXT("last"), TEXT("last_strongest")}},
    };
    // Empty ReturnMode means "first" by historical default — also acceptable
    // when whitelist contains "first".
    const FString Effective = Mode.IsEmpty() ? TEXT("first") : Mode.ToLower();
    const TSet<FString>* Set = Whitelist.Find(Model);
    return Set && Set->Contains(Effective);
}

// Return modes accepted by FLidarDescription::ReturnMode (lower-case).
static const TMap<FString, rgl_return_mode_t> GReturnModeMap = {
    {TEXT("first"), RGL_RETURN_FIRST},
    {TEXT("second"), RGL_RETURN_SECOND},
    {TEXT("last"), RGL_RETURN_LAST},
    {TEXT("strongest"), RGL_RETURN_STRONGEST},
    {TEXT("first_last"), RGL_RETURN_FIRST_LAST},
    {TEXT("first_strongest"), RGL_RETURN_FIRST_STRONGEST},
    {TEXT("first_second"), RGL_RETURN_FIRST_SECOND},
    {TEXT("last_strongest"), RGL_RETURN_LAST_STRONGEST},
    {TEXT("strongest_second_strongest"), RGL_RETURN_STRONGEST_SECOND_STRONGEST},
};

static bool RglHasBeamDivergence(const FLidarDescription& Desc)
{
    return FMath::DegreesToRadians(Desc.BeamDivergenceH) > 0.0f && FMath::DegreesToRadians(Desc.BeamDivergenceV) > 0.0f;
}

/// The return mode the raytrace node runs with: the one CreateSession configures (an empty or unknown name leaves
/// RGL's default, first; a dual mode without beam divergence falls back to single with its first return type).
/// bOutConfigure: whether CreateSession configures it; bOutFellBack: whether the dual mode fell back.
static rgl_return_mode_t RglEffectiveReturnMode(const FLidarDescription& Desc, bool* bOutConfigure = nullptr,
                                                bool* bOutFellBack = nullptr)
{
    if (bOutConfigure) *bOutConfigure = false;
    if (bOutFellBack) *bOutFellBack = false;
    const rgl_return_mode_t* Found = Desc.ReturnMode.IsEmpty() ? nullptr : GReturnModeMap.Find(Desc.ReturnMode.ToLower());
    if (!Found)
    {
        return RGL_RETURN_FIRST;
    }
    if (bOutConfigure) *bOutConfigure = true;
    rgl_return_mode_t Mode = *Found;
    const bool bIsDual = (static_cast<int32>(Mode) >> 24) == 2;
    if (bIsDual && !RglHasBeamDivergence(Desc))
    {
        // Extract first return type and fall back to single
        const rgl_return_type_t FirstType = static_cast<rgl_return_type_t>(static_cast<int32>(Mode) & 0xFF);
        Mode = static_cast<rgl_return_mode_t>((1 << 24) | static_cast<int32>(FirstType));
        if (bOutFellBack) *bOutFellBack = true;
    }
    return Mode;
}

static bool RglIsDualReturn(rgl_return_mode_t Mode) { return (static_cast<int32>(Mode) >> 24) == 2; }

static bool IsVelodyneModel(rgl_lidar_model_t M)
{
    return M == RGL_VELODYNE_VLP16
        || M == RGL_VELODYNE_VLP32C
        || M == RGL_VELODYNE_VLS128;
}

static const FRGLPointCloudFormat GPointCloudFormats[] = {
    {"minimal",         GFormatMinimal,     3},
    {"pcl24",           GFormatPcl24,       5},
    {"pcl48",           GFormatPcl48,      12},
    {"PointXYZIRCAEDT", GFormatXYZIRCAEDT,  8},
};

static const FRGLPointCloudFormat* FindFormat(const char* Name)
{
    for (const auto& Fmt : GPointCloudFormats)
    {
        if (FCStringAnsi::Stricmp(Fmt.Name, Name) == 0)
        {
            return &Fmt;
        }
    }
    return nullptr;
}

// ============================================================================
// Debug hit dump (rgl.Debug.HitDumpDir / -rgl-debug-hit-dump=)
// ============================================================================

/// One grep-friendly line; Shipping compiles RGLLog::Info out, hence stderr there (as SetSelfCutout does).
static void RglBackendEmitLine(const FString& Line)
{
#if UE_BUILD_SHIPPING
    fprintf(stderr, "%s\n", TCHAR_TO_UTF8(*Line));
#else
    RGLLog::Info(TCHAR_TO_UTF8(*Line));
#endif
}

/// Writes <Dir>/0x<sensor-id>_<frame>.bin, little-endian:
///   uint32 magic = 0x52474c48, uint32 count, double sim_t,
///   float sensor_pose[6] = x, y, z [m], roll, pitch, yaw [deg]   (carla.Transform of the sensor)
///   count x float[3]   = hit points in CARLA world coordinates [m] (carla.Location: UE axes, left-handed).
/// The RGL scene here is UE's world axes in metres (RGLCoord::ToRGL transposes and scales, it does not mirror),
/// and the yield node holds sensor-frame points (ToSensorNode = inverse sensor pose); they go back to the world
/// with the sensor pose and RGLCoord's m -> cm, then cm -> CARLA m. No Y flip: that is only the ROS 2 branch's.
static bool RglWriteHitDump(const FRGLSession* Session, const FTransform& SensorWorldTransform, double SimTime,
                            const FString& Dir, uint64 Frame, FString& OutPath)
{
    int32_t Count = 0;
    int32_t PointSize = 0;
    if (rgl_graph_get_result_size(Session->YieldNode, RGL_FIELD_XYZ_VEC3_F32, &Count, &PointSize) != RGL_SUCCESS)
    {
        return false;
    }
    // rgl_graph_get_result_data writes every point it has, so a clamped buffer would overflow: refuse instead.
    if (Count < 0 || Count > 10000000)
    {
        return false;
    }
    TArray<rgl_vec3f> LocalPoints;
    LocalPoints.SetNumUninitialized(Count);
    if (Count > 0 &&
        rgl_graph_get_result_data(Session->YieldNode, RGL_FIELD_XYZ_VEC3_F32, LocalPoints.GetData()) != RGL_SUCCESS)
    {
        return false;
    }

    TArray<uint8> Bytes;
    Bytes.Reserve(40 + Count * 12);
    auto Put = [&Bytes](const void* Data, SIZE_T NumBytes)
    {
        Bytes.Append(static_cast<const uint8*>(Data), static_cast<int32>(NumBytes));
    };

    const uint32 Magic = 0x52474c48u;
    const uint32 NumPoints = static_cast<uint32>(Count);
    Put(&Magic, sizeof(Magic));
    Put(&NumPoints, sizeof(NumPoints));
    Put(&SimTime, sizeof(SimTime));

    const FVector SensorCm = SensorWorldTransform.GetLocation();
    const FRotator SensorRot = SensorWorldTransform.Rotator();
    const float Pose[6] = {
        static_cast<float>(SensorCm.X * RGLCoord::UE_TO_RGL),
        static_cast<float>(SensorCm.Y * RGLCoord::UE_TO_RGL),
        static_cast<float>(SensorCm.Z * RGLCoord::UE_TO_RGL),
        static_cast<float>(SensorRot.Roll),
        static_cast<float>(SensorRot.Pitch),
        static_cast<float>(SensorRot.Yaw)
    };
    Put(Pose, sizeof(Pose));

    for (const rgl_vec3f& Local : LocalPoints)
    {
        const FVector WorldCm = SensorWorldTransform.TransformPosition(RGLCoord::ToUEVec(Local));
        const float Xyz[3] = {
            static_cast<float>(WorldCm.X * RGLCoord::UE_TO_RGL),
            static_cast<float>(WorldCm.Y * RGLCoord::UE_TO_RGL),
            static_cast<float>(WorldCm.Z * RGLCoord::UE_TO_RGL)
        };
        Put(Xyz, sizeof(Xyz));
    }

    IFileManager::Get().MakeDirectory(*Dir, /*Tree=*/true);
    // Zero-padded frame so that a lexical sort of the file names is the time order.
    OutPath = FPaths::Combine(Dir, FString::Printf(TEXT("0x%llx_%020llu.bin"),
        static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)), static_cast<unsigned long long>(Frame)));
    return FFileHelper::SaveArrayToFile(Bytes, *OutPath);
}

// ============================================================================
// Wall stamp mode of the UDP packets (-ros2-stamp-clock=wall; see RGLUdpStamp.h)
// ============================================================================

FRGLBackendImpl::~FRGLBackendImpl()
{
    // Record the captures still in flight (the library is still loaded: the module unregisters the backend before
    // unloading it); then the run's StampClock must not call back into a destroyed backend.
    if (StampClock)
    {
        FlushUdpCaptures();
        StampClock->SetFinishHook(nullptr);
    }
    RGLDynLoader::RemoveBeforeSyncAll(this);
}

void FRGLBackendImpl::SetStampClock(carla::ros2::StampClockRuntime* InClock, uint32 InEpisode)
{
    StampClockEpisode = InEpisode;
    if (InClock == StampClock)
    {
        return;
    }
    if (StampClock)
    {
        FlushUdpCaptures();
        StampClock->SetFinishHook(nullptr);
        RGLDynLoader::RemoveBeforeSyncAll(this);
    }
    StampClock = InClock;
    if (StampClock)
    {
        // At the run's end (final), or when the StampClock goes away: settle the captures still in flight (the
        // last graph runs of the run), then stop using it.
        StampClock->SetFinishHook([this]() {
            FlushUdpCaptures();
            StampClock = nullptr;
            RGLDynLoader::RemoveBeforeSyncAll(this);
        });
        // Before any call that synchronizes all graphs (it would report a UDP node's error there and clear it, in
        // whatever world it is made): settle every capture in flight first. The one place for all of them.
        RGLDynLoader::AddBeforeSyncAll(this, [this]() { FlushUdpCaptures(); });
    }
}

bool FRGLBackendImpl::RefuseWallUdp(const FLidarDescription& Desc)
{
    RGLUdpStamp::FWallUdpRequest Q;
    int32_t UdpAvailable = 0;
    Q.bExtensionAvailable = rgl_get_extension_info(RGL_EXTENSION_UDP, &UdpAvailable) == RGL_SUCCESS && UdpAvailable;
    Q.bOffsetApiAvailable = RGLDynLoader::IsUdpTimeOffsetAvailable();
    Q.bSequenceApiAvailable = RGLDynLoader::IsUdpSequenceRangeAvailable();
    Q.Model = std::string(TCHAR_TO_UTF8(*Desc.RglLidarModelName));
    Q.ReturnModeLower = std::string(TCHAR_TO_UTF8(*Desc.ReturnMode.ToLower()));
    Q.bDualEffective = RglIsDualReturn(RglEffectiveReturnMode(Desc));
    Q.Port = Desc.UdpDestPort;
    Q.bFov360 = FMath::Abs(Desc.HorizontalFov - 360.0f) <= 0.01f;
    Q.bReturnModeSupported = GLidarModelMap.Contains(Desc.RglLidarModelName) &&
                             IsReturnModeSupportedForModel(Desc.RglLidarModelName, Desc.ReturnMode);
    Q.bDestinationInUse = UdpWallNames.count(
        RGLUdpStamp::LidarName(std::string(TCHAR_TO_UTF8(*Desc.UdpDestIp)), Desc.UdpDestPort)) != 0;
    const std::string Why = RGLUdpStamp::CheckWallSupport(Q);
    if (Why.empty())
    {
        return false;
    }
    UE_LOG(LogTemp, Error, TEXT("RGLBackendImpl: UDP output %s:%d refused in wall stamp mode: %s"),
        *Desc.UdpDestIp, Desc.UdpDestPort, *FString(UTF8_TO_TCHAR(Why.c_str())));
    StampClock->RaiseFatal(Why);
    return true;
}

void FRGLBackendImpl::SetUpWallUdp(FRGLSession* Session, const FLidarDescription& Desc)
{
    // The return count of the mode the raytrace node actually runs with (a dual mode may fall back to single).
    const bool bDual = RglIsDualReturn(RglEffectiveReturnMode(Desc));
    const std::string Mode = bDual ? "dual" : "single";
    const std::optional<RGLUdpStamp::FPacketTiming> Timing = RGLUdpStamp::FindTiming(
        std::string(TCHAR_TO_UTF8(*Desc.RglLidarModelName)), bDual);
    if (!Timing)
    {
        return;   // RefuseWallUdp refused it before the node was created
    }
    Session->bUdpWallStamp = true;
    Session->UdpStampLidar = RGLUdpStamp::LidarName(std::string(TCHAR_TO_UTF8(*Desc.UdpDestIp)), Desc.UdpDestPort);
    Session->UdpTiming = *Timing;
    UdpWallNames[Session->UdpStampLidar] = Session;
    RglBackendEmitLine(FString::Printf(
        TEXT("rgl_udp_stamp mode=wall lidar=%s model=%s returns=%s points_per_packet=%lld first_d_ns=%lld "
             "step_ns=%lld min_f_ns=%lld max_f_ns=%lld"),
        *FString(UTF8_TO_TCHAR(Session->UdpStampLidar.c_str())), *Desc.RglLidarModelName,
        *FString(UTF8_TO_TCHAR(Mode.c_str())),
        static_cast<long long>(Timing->PointsPerPacket), static_cast<long long>(Timing->FirstD),
        static_cast<long long>(Timing->Step), static_cast<long long>(Timing->MinF),
        static_cast<long long>(Timing->MaxF)));
}

void FRGLBackendImpl::SettleUdpCapture(FRGLSession* Session)
{
    if (!Session->bUdpPending)
    {
        return;
    }
    Session->bUdpPending = false;
    RGLUdpStamp::FCapture Capture = Session->UdpPending;
    if (!StampClock)
    {
        return;   // the run's records are closed
    }
    // Waits for this session's UDP node (it sends every packet inside its execution) and reports its error, if
    // any. Asked before anything else synchronizes the graphs of the next frame (rgl_scene_set_time), which would
    // report the error elsewhere.
    int32_t Count = 0;
    const rgl_status_t Status = Session->UdpPublishNode
        ? rgl_graph_get_result_size(Session->UdpPublishNode, RGL_FIELD_DISTANCE_F32, &Count, nullptr)
        : RGL_INVALID_STATE;
    // Once the UDP node finished, its packets are out: RGLUdpStamp::Settle marks the capture sent (the next episode
    // starts after its latest point) before it tries to name the packets. The sequence range query waits for the
    // rest of this session's graph, which the next frame's calls would wait for anyway; an error of another node of
    // the graph surfaces there, and the capture then gets no line (counted failed) but stays marked sent.
    std::string RglError;
    auto LastError = [&RglError]() {
        const char* Err = nullptr;
        rgl_get_last_error_string(&Err);
        RglError = Err ? Err : "unknown";
    };
    std::optional<RGLUdpStamp::FSequenceReport> Report;
    const bool bSent = Status == RGL_SUCCESS;
    if (bSent)
    {
        RGLUdpStamp::FSequenceReport R;
        if (rgl_node_points_udp_publish_get_sequence_range(Session->UdpPublishNode, &R.CaptureId, &R.First, &R.Count) ==
            RGL_SUCCESS)
        {
            Report = R;
        }
        else
        {
            LastError();
        }
    }
    else
    {
        LastError();
    }
    const std::string Why = RGLUdpStamp::Settle(*StampClock, Capture, bSent, Report);
    if (Why.empty())
    {
        TraceUdp("commit", static_cast<int64_t>(Capture.Record.capture_id), 0);
        return;
    }
    UE_LOG(LogTemp, Error, TEXT("RGLBackendImpl: UDP capture %llu of %s failed: %s%s%s"),
        static_cast<unsigned long long>(Capture.Record.capture_id),
        *FString(UTF8_TO_TCHAR(Capture.Record.lidar.c_str())), *FString(UTF8_TO_TCHAR(Why.c_str())),
        RglError.empty() ? TEXT("") : TEXT(": "), *FString(UTF8_TO_TCHAR(RglError.c_str())));
    TraceUdp("fail", static_cast<int64_t>(Capture.Record.capture_id), 0);
}

void FRGLBackendImpl::FlushUdpCaptures()
{
    const std::vector<FRGLSession*> Pending = std::move(UdpPendingSessions);
    UdpPendingSessions.clear();
    for (FRGLSession* Session : Pending)
    {
        SettleUdpCapture(Session);
    }
}

// ============================================================================
// CreateSession
// ============================================================================

FRGLSessionHandle FRGLBackendImpl::CreateSession(const FRGLSessionConfig& Config, UWorld* World)
{
    FRGLSession* Session = new FRGLSession();
    Session->Config = Config;

    const FLidarDescription& Desc = Config.LidarDesc;

    // tier4: a visibility-only session ("rgl_visibility_only") traces a subset of this lidar's rays and only counts the
    // returns per object. It needs entity ids, a ratio in (0, 1] and a known sampling.
    const bool bVisibility = Config.bVisibilityOnly;
    if (bVisibility)
    {
        Session->bVisibilityOnly = true;
        const char* Reason = nullptr;
        RGLVisibilitySampling::Strategy Strategy = RGLVisibilitySampling::Strategy::Lattice;
        const int32 Stride = RGLVisibilitySampling::StrideForRatio(Config.VisibilityRayRatio);
        if (!RGLDynLoader::IsEntityIdApiAvailable()) Reason = "missing_rgl_entity_set_id";
        else if (Stride <= 0) Reason = "invalid_ray_ratio";
        else if (!RGLVisibilitySampling::ParseStrategy(TCHAR_TO_UTF8(*Config.VisibilitySampling), Strategy))
            Reason = "unknown_sampling";
        RglBackendEmitLine(FString::Printf(
            TEXT("rgl_visibility_session sensor=%s session=0x%llx %s=%s ratio=%.6f stride=%d sampling=%s"),
            *Config.SensorName, static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)),
            Reason ? TEXT("rejected") : TEXT("accepted"), Reason ? UTF8_TO_TCHAR(Reason) : TEXT("1"),
            Config.VisibilityRayRatio, Stride, *Config.VisibilitySampling));
        if (Reason)
        {
            UE_LOG(LogTemp, Error, TEXT("RGL: visibility-only session rejected: %s"), UTF8_TO_TCHAR(Reason));
            delete Session;
            return nullptr;
        }
        Session->VisibilityStrategy = Strategy;
        Session->VisibilityStride = Stride;
        Session->bCountObjectHits = true;
    }

    if (!World)
    {
        UE_LOG(LogTemp, Error, TEXT("RGLBackendImpl: No world available during session creation"));
        delete Session;
        return nullptr;
    }

    // Do not scan the world here: sensor position is not available yet, and
    // uploading every static mesh at once can exhaust OptiX GPU memory.
    FRGLSceneManager& SceneMgr = FRGLSceneManager::GetInstance(World);
    rgl_scene_t Scene = SceneMgr.GetScene();

    // 1. UseRays node
    rgl_mat3x4f DummyRay = RGLCoord::Identity();
    RGL_CHECK_RETURN(rgl_node_rays_from_mat3x4f(&Session->UseRaysNode, &DummyRay, 1), nullptr);

    // 1.5. Set ray range (min/max in meters)
    const float MinRangeM = Desc.MinRange * RGLCoord::UE_TO_RGL;
    const float MaxRangeM = Desc.Range * RGLCoord::UE_TO_RGL;
    rgl_vec2f RayRange = {{ MinRangeM, MaxRangeM }};
    RGL_CHECK_RETURN(rgl_node_rays_set_range(&Session->SetRangeNode, &RayRange, 1), nullptr);

    // 1.6. Set ring IDs (channel assignment for each ray); a visibility-only session outputs no ring ids
    if (!bVisibility)
    {
        int32_t DummyRingId = 0;
        RGL_CHECK_RETURN(rgl_node_rays_set_ring_ids(&Session->SetRingIdsNode, &DummyRingId, 1), nullptr);
    }

    // 2. RaysTransform node
    rgl_mat3x4f SensorTf = RGLCoord::Identity();
    RGL_CHECK_RETURN(rgl_node_rays_transform(&Session->RaysTransformNode, &SensorTf), nullptr);

    // 3. Raytrace node
    RGL_CHECK_RETURN(rgl_node_raytrace(&Session->RaytraceNode, Scene), nullptr);
    RGL_CHECK(rgl_node_raytrace_configure_non_hits(Session->RaytraceNode, 0.0f, MaxRangeM));

    // 4. Compact node
    RGL_CHECK_RETURN(rgl_node_points_compact_by_field(&Session->CompactNode, RGL_FIELD_IS_HIT_I32), nullptr);

    if (bVisibility)
    {
        // tier4: 5'. the entity ids of the hits only (no point cloud)
        const rgl_field_t CountField = RGL_FIELD_ENTITY_ID_I32;
        RGL_CHECK_RETURN(rgl_node_points_yield(&Session->CountYieldNode, &CountField, 1), nullptr);
    }
    else
    {
        // 5. ToSensor node
        rgl_mat3x4f InvTf = RGLCoord::Identity();
        RGL_CHECK_RETURN(rgl_node_points_transform(&Session->ToSensorNode, &InvTf), nullptr);

        // 6. Yield node
        std::array<rgl_field_t, 3> OutputFields = {
            RGL_FIELD_XYZ_VEC3_F32,
            RGL_FIELD_DISTANCE_F32,
            RGL_FIELD_INTENSITY_F32
        };
        RGL_CHECK_RETURN(rgl_node_points_yield(
            &Session->YieldNode,
            OutputFields.data(),
            static_cast<int32_t>(OutputFields.size())), nullptr);
    }

    // Validate all nodes were created
    if (!Session->AllNodesValid())
    {
        UE_LOG(LogTemp, Error,
               TEXT("RGLBackendImpl: RGL graph creation failed - some nodes are null."));
        // Destroy partially created graph
        if (Session->UseRaysNode)
        {
            rgl_graph_destroy(Session->UseRaysNode);
        }
        delete Session;
        return nullptr;
    }

    // 7. (Optional) RGL-native ROS2 publish: FormatNode -> Ros2PublishNode (never for a visibility-only session)
    const bool bEnableRglRos2 = !Config.Ros2Topic.IsEmpty() && !bVisibility;

    if (bEnableRglRos2)
    {
        std::string TopicName = TCHAR_TO_UTF8(*Config.Ros2Topic);
        std::string FrameId = Config.Ros2FrameId.IsEmpty()
            ? "lidar"
            : TCHAR_TO_UTF8(*Config.Ros2FrameId);

        // Parse QoS settings from config strings
        rgl_qos_policy_reliability_t Reliability = QOS_POLICY_RELIABILITY_BEST_EFFORT;
        if (Config.Ros2Reliability == TEXT("reliable"))
        {
            Reliability = QOS_POLICY_RELIABILITY_RELIABLE;
        }

        rgl_qos_policy_durability_t Durability = QOS_POLICY_DURABILITY_VOLATILE;
        if (Config.Ros2Durability == TEXT("transient_local"))
        {
            Durability = QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
        }

        rgl_qos_policy_history_t History = QOS_POLICY_HISTORY_KEEP_LAST;
        if (Config.Ros2History == TEXT("keep_all"))
        {
            History = QOS_POLICY_HISTORY_KEEP_ALL;
        }
        else if (Config.Ros2History == TEXT("system_default"))
        {
            History = QOS_POLICY_HISTORY_SYSTEM_DEFAULT;
        }

        int32 HistoryDepth = Config.Ros2HistoryDepth;
        if (HistoryDepth <= 0)
        {
            HistoryDepth = 5;
        }

        // FormatNode: select binary layout from config
        std::string FormatName = Config.Ros2Format.IsEmpty()
            ? "PointXYZIRCAEDT"
            : TCHAR_TO_UTF8(*Config.Ros2Format);
        const FRGLPointCloudFormat* Format = FindFormat(FormatName.c_str());
        if (!Format)
        {
            RGLLog::Info("RGLBackendImpl: Unknown format '", FormatName.c_str(),
                         "', falling back to PointXYZIRCAEDT");
            Format = FindFormat("PointXYZIRCAEDT");
        }
        RGL_CHECK(rgl_node_points_format(
            &Session->FormatNode,
            Format->Fields,
            Format->FieldCount));
        RGLLog::Info("RGLBackendImpl: ROS2 format:", Format->Name, "(", Format->FieldCount, "fields)");

        // Ros2PublishNode: publish PointCloud2 with specified QoS
        RGL_CHECK(rgl_node_points_ros2_publish_with_qos(
            &Session->Ros2PublishNode,
            TopicName.c_str(),
            FrameId.c_str(),
            Reliability,
            Durability,
            History,
            HistoryDepth));

        const char* HistoryStr = (History == QOS_POLICY_HISTORY_KEEP_ALL) ? "keep_all" :
                                 (History == QOS_POLICY_HISTORY_SYSTEM_DEFAULT) ? "system_default" : "keep_last";
        RGLLog::Info("RGLBackendImpl: RGL ROS2 publish enabled, topic:", TopicName.c_str(),
                     "frame:", FrameId.c_str(),
                     "reliability:", Reliability == QOS_POLICY_RELIABILITY_RELIABLE ? "reliable" : "best_effort",
                     "durability:", Durability == QOS_POLICY_DURABILITY_VOLATILE ? "volatile" : "transient_local",
                     "history:", HistoryStr, "depth:", HistoryDepth);
    }

    // ============================================================================
    // (Optional) UDP Raw Packet publishing branch — AWSIM LidarUdpPublisher port
    // ============================================================================
    const bool bUdpRequested = Desc.UdpEnabled && !Desc.UdpDestIp.IsEmpty() && !bVisibility;
    // Wall stamp mode: everything the packets need is checked first; anything missing is fatal for the run
    // (instead of the warnings below that disable the UDP output).
    const bool bUdpWall = bUdpRequested && StampClock != nullptr;

    if (bUdpWall && RefuseWallUdp(Desc))
    {
        // Logged and fatal; no UDP node.
    }
    else if (bUdpRequested)
    {
        // 1. Extension availability (graceful fallback when missing in .so).
        int32_t UdpAvailable = 0;
        rgl_get_extension_info(RGL_EXTENSION_UDP, &UdpAvailable);
        if (!UdpAvailable)
        {
            UE_LOG(LogTemp, Warning,
                TEXT("RGLBackendImpl: UDP publishing requested but RGL_EXTENSION_UDP "
                     "not present in libRobotecGPULidar.so. Rebuild RGL with "
                     "RGL_BUILD_UDP_EXTENSION=ON. Skipping UDP node."));
        }
        else if (Desc.RglLidarModelName.IsEmpty())
        {
            UE_LOG(LogTemp, Warning,
                TEXT("RGLBackendImpl: UDP publishing requested but "
                     "rgl_lidar_model_name is empty. Skipping UDP node."));
        }
        else
        {
            const rgl_lidar_model_t* FoundModel = GLidarModelMap.Find(Desc.RglLidarModelName);
            if (!FoundModel)
            {
                UE_LOG(LogTemp, Warning,
                    TEXT("RGLBackendImpl: Unknown rgl_lidar_model_name '%s'. "
                         "UDP disabled."), *Desc.RglLidarModelName);
            }
            else if (FMath::Abs(Desc.HorizontalFov - 360.0f) > 0.01f)
            {
                UE_LOG(LogTemp, Warning,
                    TEXT("RGLBackendImpl: UDP requires HorizontalFov=360.0 but "
                         "is %.2f. UDP disabled."), Desc.HorizontalFov);
            }
            else if (!IsReturnModeSupportedForModel(Desc.RglLidarModelName, Desc.ReturnMode))
            {
                UE_LOG(LogTemp, Warning,
                    TEXT("RGLBackendImpl: Return mode '%s' not supported by "
                         "model '%s' for UDP. UDP disabled."),
                    *Desc.ReturnMode, *Desc.RglLidarModelName);
            }
            else
            {
                // Velodyne legacy packet format saturates at 262.14 m. Continue with warning.
                if (IsVelodyneModel(*FoundModel)
                    && Desc.Range * RGLCoord::UE_TO_RGL > 262.14f)
                {
                    UE_LOG(LogTemp, Warning,
                        TEXT("RGLBackendImpl: Range %.2fm exceeds Velodyne Legacy "
                             "Format limit 262.14m. Encoded distance may saturate."),
                        Desc.Range * RGLCoord::UE_TO_RGL);
                }

                // Compute udp_options bitmask with AWSIM-style model-specific forcing.
                uint32_t UdpOptions = RGL_UDP_NO_ADDITIONAL_OPTIONS;
                bool EffEnableSeq = Desc.UdpHesaiEnableUdpSequence;
                bool EffBlockage  = Desc.UdpHesaiBlockageDetection;
                bool EffPandarDrv = Desc.UdpHesaiPandarDriverCompat;

                const FString& M = Desc.RglLidarModelName;
                if (M == TEXT("HesaiQT128C2X")
                    || M == TEXT("HesaiPandar128E4X")
                    || M == TEXT("HesaiPandar128E4XHighRes")
                    || M == TEXT("HesaiPandarXT32"))
                {
                    if (!EffEnableSeq)
                    {
                        UE_LOG(LogTemp, Log,
                            TEXT("RGLBackendImpl: enable_hesai_udp_sequence forced ON for '%s'"),
                            *M);
                        EffEnableSeq = true;
                    }
                }
                if (M != TEXT("HesaiQT128C2X") && EffBlockage)
                {
                    UE_LOG(LogTemp, Warning,
                        TEXT("RGLBackendImpl: blockage_detection valid only for "
                             "HesaiQT128C2X. Disabled for '%s'."), *M);
                    EffBlockage = false;
                }
                const bool EffPandarDrvActive = (M == TEXT("HesaiPandarQT")) && EffPandarDrv;

                if (EffEnableSeq)      UdpOptions |= RGL_UDP_ENABLE_HESAI_UDP_SEQUENCE;
                if (EffBlockage)       UdpOptions |= RGL_UDP_UP_CLOSE_BLOCKAGE_DETECTION;
                if (EffPandarDrvActive) UdpOptions |= RGL_UDP_FIT_QT64_TO_HESAI_PANDAR_DRIVER;

                // HesaiPandar128E4XHighRes is the same physical sensor as
                // HesaiPandar128E4X but emits a two-firing-sequence packet that
                // doubles azimuth density (0.2 -> 0.1 deg). AWSIM's
                // LidarUdpPublisher sets this flag purely from the model, so we
                // mirror that — no user-facing attribute is involved.
                if (M == TEXT("HesaiPandar128E4XHighRes"))
                {
                    UdpOptions |= RGL_UDP_HIGH_RESOLUTION_MODE;
                    UE_LOG(LogTemp, Log,
                        TEXT("RGLBackendImpl: high-resolution mode enabled for '%s'"),
                        *M);
                }

                const FString EffSrcIp = Desc.UdpSourceIp.IsEmpty()
                    ? TEXT("0.0.0.0") : Desc.UdpSourceIp;

                rgl_status_t S = rgl_node_points_udp_publish(
                    &Session->UdpPublishNode,
                    *FoundModel,
                    static_cast<rgl_udp_options_t>(UdpOptions),
                    TCHAR_TO_UTF8(*EffSrcIp),
                    TCHAR_TO_UTF8(*Desc.UdpDestIp),
                    Desc.UdpDestPort);

                if (S != RGL_SUCCESS)
                {
                    const char* Err = nullptr;
                    rgl_get_last_error_string(&Err);
                    UE_LOG(LogTemp, Warning,
                        TEXT("RGLBackendImpl: rgl_node_points_udp_publish failed: %s"),
                        Err ? *FString(UTF8_TO_TCHAR(Err)) : TEXT("unknown"));
                    Session->UdpPublishNode = nullptr;
                    if (bUdpWall)
                    {
                        StampClock->RaiseFatal("rgl_node_points_udp_publish failed in -ros2-stamp-clock=wall: " +
                                               std::string(Err ? Err : "unknown"));
                    }
                }
                else
                {
                    Session->bUdpActive = true;
                    UE_LOG(LogTemp, Log,
                        TEXT("RGLBackendImpl: UDP publish enabled: model=%s dest=%s:%d opts=0x%08X"),
                        *M, *Desc.UdpDestIp, Desc.UdpDestPort, UdpOptions);
                    if (bUdpWall)
                    {
                        SetUpWallUdp(Session, Desc);
                    }
                }
            }
        }
    }

    // --- Noise nodes (conditional; none for a visibility-only session) ---
    const FString& AngularType = bVisibility ? FString() : Desc.NoiseAngularType;
    const float AngStdDevRad = FMath::DegreesToRadians(Desc.NoiseAngularStdDev);
    const float AngMeanRad = FMath::DegreesToRadians(Desc.NoiseAngularMean);

    // Parse rotation axis
    rgl_axis_t RotAxis = RGL_AXIS_Y;  // default
    if (Desc.NoiseAngularAxis.Equals(TEXT("X"), ESearchCase::IgnoreCase))
        RotAxis = RGL_AXIS_X;
    else if (Desc.NoiseAngularAxis.Equals(TEXT("Z"), ESearchCase::IgnoreCase))
        RotAxis = RGL_AXIS_Z;

    if (AngularType.Equals(TEXT("ray"), ESearchCase::IgnoreCase) && AngStdDevRad > 0.0f)
    {
        RGL_CHECK(rgl_node_gaussian_noise_angular_ray(
            &Session->AngularNoiseRayNode, AngMeanRad, AngStdDevRad, RotAxis));
    }

    if (AngularType.Equals(TEXT("hitpoint"), ESearchCase::IgnoreCase) && AngStdDevRad > 0.0f)
    {
        RGL_CHECK(rgl_node_gaussian_noise_angular_hitpoint(
            &Session->AngularNoiseHitpointNode, AngMeanRad, AngStdDevRad, RotAxis));
    }

    if (!bVisibility && (Desc.NoiseDistanceStdDevBase > 0.0f || Desc.NoiseDistanceStdDevRise > 0.0f))
    {
        RGL_CHECK(rgl_node_gaussian_noise_distance(
            &Session->DistanceNoiseNode,
            Desc.NoiseDistanceMean,
            Desc.NoiseDistanceStdDevBase,
            Desc.NoiseDistanceStdDevRise));
    }

    // --- Beam divergence (configure existing RaytraceNode) ---
    const float HDiv = FMath::DegreesToRadians(Desc.BeamDivergenceH);
    const float VDiv = FMath::DegreesToRadians(Desc.BeamDivergenceV);
    if (HDiv > 0.0f && VDiv > 0.0f)
    {
        RGL_CHECK(rgl_node_raytrace_configure_beam_divergence(
            Session->RaytraceNode, HDiv, VDiv));
        RGLLog::Info("RGLBackendImpl: Beam divergence enabled: H=",
            Desc.BeamDivergenceH, "deg V=", Desc.BeamDivergenceV, "deg");
    }
    else if (!(HDiv == 0.0f && VDiv == 0.0f))
    {
        UE_LOG(LogTemp, Warning,
            TEXT("RGL: beam_divergence_h and beam_divergence_v must both be >0 or both be 0. Ignoring beam divergence."));
    }

    // --- Return mode (configure existing RaytraceNode; the wall stamp mode's packet count uses the same decision) ---
    if (!Desc.ReturnMode.IsEmpty())
    {
        bool bConfigure = false;
        bool bFellBack = false;
        const rgl_return_mode_t Mode = RglEffectiveReturnMode(Desc, &bConfigure, &bFellBack);
        if (bConfigure)
        {
            if (bFellBack)
            {
                UE_LOG(LogTemp, Warning,
                    TEXT("RGL: Dual return mode '%s' requires beam_divergence > 0. "
                         "Falling back to single return."), *Desc.ReturnMode);
            }
            RGL_CHECK(rgl_node_raytrace_configure_return_mode(
                Session->RaytraceNode, Mode));
            if (Mode != RGL_RETURN_FIRST)
            {
                RGLLog::Info("RGLBackendImpl: Return mode set to:", TCHAR_TO_ANSI(*Desc.ReturnMode));
            }
        }
        else
        {
            UE_LOG(LogTemp, Warning,
                TEXT("RGL: Unknown return_mode '%s'. Using default 'first'."), *Desc.ReturnMode);
        }
    }

    // Connect graph with optional noise nodes:
    // UseRays -> SetRange -> SetRingIds -> RaysTransform
    //   -> [AngularNoiseRay] -> Raytrace -> [AngularNoiseHitpoint] -> [DistanceNoise]
    //   -> Compact -> ToSensor -> Yield
    RGL_CHECK(rgl_graph_node_add_child(Session->UseRaysNode, Session->SetRangeNode));
    // tier4: a visibility-only session has no ring ids: SetRange takes their place in the chain.
    if (bVisibility)
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->SetRangeNode, Session->RaysTransformNode));
    }
    else
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->SetRangeNode, Session->SetRingIdsNode));
        RGL_CHECK(rgl_graph_node_add_child(Session->SetRingIdsNode, Session->RaysTransformNode));
    }

    // RaysTransform -> [AngularNoiseRay] -> Raytrace
    if (Session->AngularNoiseRayNode)
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->RaysTransformNode, Session->AngularNoiseRayNode));
        RGL_CHECK(rgl_graph_node_add_child(Session->AngularNoiseRayNode, Session->RaytraceNode));
    }
    else
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->RaysTransformNode, Session->RaytraceNode));
    }

    // Raytrace -> [AngularNoiseHitpoint] -> [DistanceNoise] -> Compact
    rgl_node_t PostRaytraceNode = Session->RaytraceNode;
    if (Session->AngularNoiseHitpointNode)
    {
        RGL_CHECK(rgl_graph_node_add_child(PostRaytraceNode, Session->AngularNoiseHitpointNode));
        PostRaytraceNode = Session->AngularNoiseHitpointNode;
    }
    if (Session->DistanceNoiseNode)
    {
        RGL_CHECK(rgl_graph_node_add_child(PostRaytraceNode, Session->DistanceNoiseNode));
        PostRaytraceNode = Session->DistanceNoiseNode;
    }
    // UDP branch consumes the non-compacted, ray-ordered output (slot order
    // matches firing sequence). DISTANCE is computed at Raytrace and is
    // invariant under transforms, so frame choice doesn't matter for payload.
    if (Session->bUdpActive && Session->UdpPublishNode)
    {
        RGL_CHECK(rgl_graph_node_add_child(PostRaytraceNode, Session->UdpPublishNode));
    }
    RGL_CHECK(rgl_graph_node_add_child(PostRaytraceNode, Session->CompactNode));

    if (bVisibility)
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->CompactNode, Session->CountYieldNode));
    }
    else
    {
        RGL_CHECK(rgl_graph_node_add_child(Session->CompactNode, Session->ToSensorNode));
        RGL_CHECK(rgl_graph_node_add_child(Session->ToSensorNode, Session->YieldNode));
    }

    // Additional branch: ToSensor -> Ue5ToRos2 -> FormatNode -> Ros2PublishNode (parallel to Yield)
    // UE5 uses left-handed coords (Y=right), ROS2 uses right-handed (Y=left).
    if (bEnableRglRos2 && Session->FormatNode && Session->Ros2PublishNode)
    {
        // Y-axis flip matrix: scale Y by -1
        rgl_mat3x4f Ue5ToRos2Tf = RGLCoord::Identity();
        Ue5ToRos2Tf.value[1][1] = -1.0f;
        RGL_CHECK(rgl_node_points_transform(&Session->Ue5ToRos2Node, &Ue5ToRos2Tf));

        RGL_CHECK(rgl_graph_node_add_child(Session->ToSensorNode, Session->Ue5ToRos2Node));
        RGL_CHECK(rgl_graph_node_add_child(Session->Ue5ToRos2Node, Session->FormatNode));
        RGL_CHECK(rgl_graph_node_add_child(Session->FormatNode, Session->Ros2PublishNode));
        Session->bRos2Active = true;
    }

    // Store world reference for scene manager updates during Tick
    Session->World = World;

    RGLLog::Info("RGLBackendImpl: RGL computation graph created successfully");
    return static_cast<FRGLSessionHandle>(Session);
}

// ============================================================================
// DestroySession
// ============================================================================

void FRGLBackendImpl::DestroySession(FRGLSessionHandle Handle)
{
    if (!Handle)
    {
        return;
    }

    FRGLSession* Session = static_cast<FRGLSession*>(Handle);

    // Wall stamp mode: settle this session's capture in flight before its graph goes, and free its UDP name.
    SettleUdpCapture(Session);
    UdpPendingSessions.erase(std::remove(UdpPendingSessions.begin(), UdpPendingSessions.end(), Session),
                             UdpPendingSessions.end());
    if (Session->bUdpWallStamp)
    {
        const auto It = UdpWallNames.find(Session->UdpStampLidar);
        if (It != UdpWallNames.end() && It->second == Session)
        {
            UdpWallNames.erase(It);
        }
    }

    // Remove this sensor from distance-culling registration so its surrounding
    // geometry can be released. World may already be gone (instance auto-cleaned).
    if (UWorld* World = Session->World.Get())
    {
        FRGLSceneManager::GetInstance(World).UnregisterSensor(static_cast<const void*>(Session));
    }

    // Destroy the entire connected graph via the root node.
    // rgl_graph_destroy destroys all connected nodes in the graph.
    if (Session->UseRaysNode)
    {
        rgl_graph_destroy(Session->UseRaysNode);
    }

    // Clear all handles (they're invalid after graph_destroy)
    Session->UseRaysNode = nullptr;
    Session->RaysTransformNode = nullptr;
    Session->RaytraceNode = nullptr;
    Session->CompactNode = nullptr;
    Session->ToSensorNode = nullptr;
    Session->YieldNode = nullptr;
    Session->UdpPublishNode = nullptr;
    Session->CountYieldNode = nullptr;   // tier4: part of the same graph (attached to CompactNode)
    Session->bCountPending = false;
    Session->bUdpActive = false;

    delete Session;
}

// ============================================================================
// SetSelfCutout
// ============================================================================

void FRGLBackendImpl::SetSelfCutout(FRGLSessionHandle Handle, AActor* Vehicle, float RadiusCm)
{
    if (!Handle)
    {
        return;
    }
    FRGLSession* Session = static_cast<FRGLSession*>(Handle);
    Session->SelfCutoutVehicle = Vehicle;
    Session->SelfCutoutRadiusCm = FMath::Max(0.0f, RadiusCm);
    if (Session->SelfCutoutRadiusCm <= 0.0f)
    {
        return;
    }

    // Vertical field of view of the ray pattern (see GenerateRayPattern): the per-channel angles when
    // given (channels beyond that list fire at 0 degrees), else the uniform [lower_fov, upper_fov].
    const FLidarDescription& Desc = Session->Config.LidarDesc;
    float MinElevation = FMath::Min(Desc.LowerFovLimit, Desc.UpperFovLimit);
    float MaxElevation = FMath::Max(Desc.LowerFovLimit, Desc.UpperFovLimit);
    if (Desc.VerticalAngles.Num() > 0)
    {
        MinElevation = MaxElevation = Desc.VerticalAngles[0];
        for (const float Angle : Desc.VerticalAngles)
        {
            MinElevation = FMath::Min(MinElevation, Angle);
            MaxElevation = FMath::Max(MaxElevation, Angle);
        }
        if (Desc.Channels > static_cast<uint32>(Desc.VerticalAngles.Num()))
        {
            MinElevation = FMath::Min(MinElevation, 0.0f);
            MaxElevation = FMath::Max(MaxElevation, 0.0f);
        }
    }
    Session->SelfCutoutMinElevationDeg = MinElevation;
    Session->SelfCutoutMaxElevationDeg = MaxElevation;

    // One grep-friendly line per change (Shipping compiles RGLLog::Info out, hence stderr there). The
    // sensor key is the session handle, as in the scene manager's rgl_self_cutout line.
    const FString Line = FString::Printf(
        TEXT("rgl_self_cutout_sensor sensor=0x%llx vehicle=%s radius_m=%.3f elevation_deg=%.2f..%.2f"),
        static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)), *GetNameSafe(Vehicle),
        Session->SelfCutoutRadiusCm * RGLCoord::UE_TO_RGL, MinElevation, MaxElevation);
#if UE_BUILD_SHIPPING
    fprintf(stderr, "%s\n", TCHAR_TO_UTF8(*Line));
#else
    RGLLog::Info(TCHAR_TO_UTF8(*Line));
#endif
}

// ============================================================================
// SetAuditParent
// ============================================================================

void FRGLBackendImpl::SetAuditParent(FRGLSessionHandle Handle, AActor* RootParent)
{
    if (!Handle)
    {
        return;
    }
    static_cast<FRGLSession*>(Handle)->AuditParent = RootParent;
}

// ============================================================================
// GenerateRayPattern
// ============================================================================

int32 FRGLBackendImpl::GenerateRayPattern(FRGLSession* Session, float DeltaSeconds,
                                           float& InOutHorizontalAngle)
{
    if (!Session)
    {
        return 0;
    }

    const FLidarDescription& Desc = Session->Config.LidarDesc;
    const uint32 ChannelCount = Desc.Channels;
    if (ChannelCount == 0)
    {
        return 0;
    }

    // Calculate the total angle swept in this tick.
    // Cap at one full rotation (HorizontalFov) to avoid redundant multi-rotation scans.
    float AngleDistanceOfTick = Desc.RotationFrequency
        * Desc.HorizontalFov * DeltaSeconds;
    AngleDistanceOfTick = FMath::Min(AngleDistanceOfTick, Desc.HorizontalFov);

    // Calculate points per channel proportional to the (capped) angle coverage.
    const float UnclampedAngle = Desc.RotationFrequency
        * Desc.HorizontalFov * DeltaSeconds;
    const float AngleRatio = (UnclampedAngle > 0.0f)
        ? (AngleDistanceOfTick / UnclampedAngle) : 1.0f;
    const uint32 PointsToScanWithOneLaser = FMath::RoundHalfFromZero(
        Desc.PointsPerSecond * DeltaSeconds / static_cast<float>(ChannelCount) * AngleRatio);

    if (PointsToScanWithOneLaser <= 0)
    {
        return 0;
    }

    const float AngleDistanceOfLaserMeasure = AngleDistanceOfTick / PointsToScanWithOneLaser;

    // Pre-compute vertical angles and horizontal offsets per channel
    TArray<float> VerticalAngles;
    TArray<float> HorizOffsets;

    if (Desc.VerticalAngles.Num() > 0)
    {
        // Per-channel preset mode: use explicit angles
        VerticalAngles = Desc.VerticalAngles;
        HorizOffsets = Desc.HorizontalAngleOffsets;
    }
    else
    {
        // Legacy uniform mode: distribute evenly between upper/lower FOV
        VerticalAngles.SetNum(ChannelCount);
        if (ChannelCount == 1)
        {
            VerticalAngles[0] = (Desc.UpperFovLimit + Desc.LowerFovLimit) / 2.0f;
        }
        else
        {
            for (uint32 ch = 0; ch < ChannelCount; ++ch)
            {
                VerticalAngles[ch] = Desc.UpperFovLimit -
                    static_cast<float>(ch) * (Desc.UpperFovLimit - Desc.LowerFovLimit)
                    / static_cast<float>(ChannelCount - 1);
            }
        }
    }

    const int32 TotalRays = static_cast<int32>(ChannelCount * PointsToScanWithOneLaser);
    Session->RayTransforms.SetNum(TotalRays);
    Session->RingIds.SetNum(TotalRays);

    // ================================================================
    // Parse ray mask conditions (all ANDed together)
    // ================================================================
    const bool bHasAzMask = !Desc.RayMaskAzimuth.IsEmpty();
    const bool bHasRingMask = !Desc.RayMaskRings.IsEmpty();
    const bool bHasRectMask = !Desc.RayMaskRects.IsEmpty();
    const bool bHasRawMask = Desc.RayMaskRaw.Num() > 0;
    const bool bHasAnyMask = bHasAzMask || bHasRingMask || bHasRectMask || bHasRawMask;

    // Azimuth sections (whitelist)
    struct FAzSec { float S; float E; };
    TArray<FAzSec> AzSections;
    if (bHasAzMask)
    {
        TArray<FString> SecStrs;
        Desc.RayMaskAzimuth.ParseIntoArray(SecStrs, TEXT(";"), true);
        for (const FString& Str : SecStrs)
        {
            TArray<FString> P;
            Str.ParseIntoArray(P, TEXT(","), true);
            if (P.Num() == 2 && AzSections.Num() < 5)
            {
                float S = FCString::Atof(*P[0]), E = FCString::Atof(*P[1]);
                if (S >= 0.f && S <= 360.f && E >= 0.f && E <= 360.f)
                    AzSections.Add({S, E});
                else
                    UE_LOG(LogTemp, Warning, TEXT("RGL mask: invalid azimuth range: %s"), *Str);
            }
            else
            {
                UE_LOG(LogTemp, Warning, TEXT("RGL mask: malformed azimuth section: %s"), *Str);
            }
        }
    }

    // Disabled rings (blacklist)
    TSet<int32> DisabledRings;
    if (bHasRingMask)
    {
        TArray<FString> RStrs;
        Desc.RayMaskRings.ParseIntoArray(RStrs, TEXT(","), true);
        for (const FString& R : RStrs)
        {
            int32 Id = FCString::Atoi(*R.TrimStartAndEnd());
            if (Id >= 0) DisabledRings.Add(Id);
            else UE_LOG(LogTemp, Warning, TEXT("RGL mask: invalid ring ID: %s"), *R);
        }
    }

    // Rectangular masks (blacklist)
    struct FMaskRect { float AzS; float AzE; float ElS; float ElE; };
    TArray<FMaskRect> MaskRects;
    if (bHasRectMask)
    {
        TArray<FString> RStrs;
        Desc.RayMaskRects.ParseIntoArray(RStrs, TEXT(";"), true);
        for (const FString& Str : RStrs)
        {
            TArray<FString> P;
            Str.ParseIntoArray(P, TEXT(","), true);
            if (P.Num() == 4)
                MaskRects.Add({FCString::Atof(*P[0]), FCString::Atof(*P[1]),
                               FCString::Atof(*P[2]), FCString::Atof(*P[3])});
            else
                UE_LOG(LogTemp, Warning, TEXT("RGL mask: malformed rect (need 4 values): %s"), *Str);
        }
    }

    if (bHasAnyMask)
    {
        Session->RayMask.SetNum(TotalRays);
        FMemory::Memset(Session->RayMask.GetData(), 1, TotalRays);
    }

    // Compute sweep window offset. When HorizontalStartAngle is non-zero,
    // shift the centred [-HFOV/2, +HFOV/2] sweep so that it spans
    // [HorizontalStartAngle, HorizontalStartAngle + HFOV] instead.
    const float SweepCenterOffset =
        (Desc.HorizontalStartAngle != 0.0f)
            ? (Desc.HorizontalStartAngle + Desc.HorizontalFov / 2.0f)
            : 0.0f;

    // Ray array layout MUST be azimuth-major: all channels of one horizontal
    // step are contiguous, then the step advances. This matches AWSIM
    // RGLUnityPlugin (LidarConfiguration.GetRayPoses: idx = laser + hStep*numLasers)
    // and the RGL UDP extension, which derives each packet point's azimuth+channel
    // purely from the array index (firing sequence). The loop nests channel-inside
    // but writes to RayIndex = pt*ChannelCount + ch so the stored layout is
    // azimuth-major. The ROS2-direct path carries per-point azimuth and ring_id, so
    // it is order-independent and unaffected by this layout.
    for (uint32 ch = 0; ch < ChannelCount; ++ch)
    {
        const float ChVertAngle = (ch < static_cast<uint32>(VerticalAngles.Num()))
            ? VerticalAngles[ch] : 0.0f;
        const float ChHorizOffset = (ch < static_cast<uint32>(HorizOffsets.Num()))
            ? HorizOffsets[ch] : 0.0f;
        const float ChStepOffset = (ch < static_cast<uint32>(Desc.HorizontalStepOffsets.Num()))
            ? Desc.HorizontalStepOffsets[ch] : 0.0f;
        const int32 ChRingId = (ch < static_cast<uint32>(Desc.RingIds.Num()))
            ? Desc.RingIds[ch] : static_cast<int32>(ch);

        for (uint32 pt = 0; pt < PointsToScanWithOneLaser; ++pt)
        {
            // Azimuth-major position: horizontal step pt holds all channels contiguously.
            const int32 RayIndex = static_cast<int32>(pt) * static_cast<int32>(ChannelCount)
                                 + static_cast<int32>(ch);

            const float HorizAngle =
                std::fmod(
                    InOutHorizontalAngle + static_cast<float>(pt) * AngleDistanceOfLaserMeasure,
                    Desc.HorizontalFov)
                - Desc.HorizontalFov / 2.0f
                + SweepCenterOffset
                + ChHorizOffset + ChStepOffset;

            Session->RayTransforms[RayIndex] = RGLCoord::FromPitchYaw(
                ChVertAngle,
                HorizAngle
            );
            Session->RingIds[RayIndex] = ChRingId;

            // Apply ray mask conditions (AND logic)
            if (bHasAnyMask)
            {
                int8& Mask = Session->RayMask[RayIndex];
                const float NormAz = FMath::Fmod(HorizAngle + 360.0f, 360.0f);

                // 1. Azimuth whitelist
                if (Mask && AzSections.Num() > 0)
                {
                    bool bIn = false;
                    for (const auto& Sec : AzSections)
                    {
                        if (Sec.S <= Sec.E ? (NormAz >= Sec.S && NormAz <= Sec.E)
                                           : (NormAz >= Sec.S || NormAz <= Sec.E))
                        { bIn = true; break; }
                    }
                    if (!bIn) Mask = 0;
                }
                // 2. Ring blacklist
                if (Mask && DisabledRings.Num() > 0 && DisabledRings.Contains(ChRingId))
                    Mask = 0;
                // 3. Rectangular blacklist
                if (Mask && MaskRects.Num() > 0)
                {
                    for (const auto& R : MaskRects)
                    {
                        bool bAz = R.AzS <= R.AzE
                            ? (NormAz >= R.AzS && NormAz <= R.AzE)
                            : (NormAz >= R.AzS || NormAz <= R.AzE);
                        if (bAz && ChVertAngle >= R.ElS && ChVertAngle <= R.ElE)
                        { Mask = 0; break; }
                    }
                }
                // 4. Raw per-channel mask
                if (Mask && bHasRawMask && ch < static_cast<uint32>(Desc.RayMaskRaw.Num())
                    && Desc.RayMaskRaw[ch] == 0)
                    Mask = 0;
            }
        }
    }

    // Clear mask if no mask conditions were active
    if (!bHasAnyMask)
    {
        Session->RayMask.Empty();
    }

    // Generate per-ray range array if periodic range pattern is defined.
    // Each channel cycles through (RangePatternPeriod) range pairs across horizontal steps.
    // This is data-driven: model-specific knowledge lives in Python presets, not here.
    if (Desc.PerChannelMinRanges.Num() > 0 && Desc.RangePatternPeriod > 0)
    {
        Session->RayRanges.SetNum(TotalRays);
        const int32 Period = Desc.RangePatternPeriod;
        const int32 MaxPatIdx = Desc.PerChannelMinRanges.Num() - 1;
        for (uint32 ch = 0; ch < ChannelCount; ++ch)
        {
            for (uint32 pt = 0; pt < PointsToScanWithOneLaser; ++pt)
            {
                // Azimuth-major layout — must match the ray-pattern loop above.
                const int32 Idx = static_cast<int32>(pt) * static_cast<int32>(ChannelCount)
                                + static_cast<int32>(ch);
                const int32 PatIdx = FMath::Min(
                    static_cast<int32>(ch) * Period + static_cast<int32>(pt % Period),
                    MaxPatIdx);
                Session->RayRanges[Idx] = {{
                    Desc.PerChannelMinRanges[PatIdx],
                    Desc.PerChannelMaxRanges[PatIdx]
                }};
            }
        }
    }
    else
    {
        Session->RayRanges.Empty();
    }

    // tier4: the pattern's grid, for the visibility subset (RGLVisibilitySampling)
    Session->PatternSteps = static_cast<int32>(PointsToScanWithOneLaser);
    Session->PatternStepDeg = AngleDistanceOfLaserMeasure;
    Session->FullPatternRays = TotalRays;

    // Advance starting angle. With capped angle, this properly wraps around.
    InOutHorizontalAngle = std::fmod(
        InOutHorizontalAngle + AngleDistanceOfTick,
        Desc.HorizontalFov);

    return TotalRays;
}

// ============================================================================
// Tick
// ============================================================================

FRGLTickResult FRGLBackendImpl::Tick(
    FRGLSessionHandle Handle,
    const FTransform& SensorWorldTransform,
    float EffectiveDelta,
    float& InOutHorizontalAngle,
    bool bNeedResults,
    bool bNeedWorldPoints)
{
    FRGLTickResult Result;

    if (!Handle)
    {
        return Result;
    }

    FRGLSession* Session = static_cast<FRGLSession*>(Handle);
    if (!Session->AllNodesValid())
    {
        return Result;
    }

    // 0. Wall stamp mode: settle this session's capture of an earlier run before its node updates below
    // synchronize its graph (the other sessions' captures are settled before any call that synchronizes all
    // graphs, e.g. the scene update; see SetStampClock).
    if (Session->bUdpPending)
    {
        SettleUdpCapture(Session);
        UdpPendingSessions.erase(std::remove(UdpPendingSessions.begin(), UdpPendingSessions.end(), Session),
                                 UdpPendingSessions.end());
    }

    // 0b. tier4: object-level returns. The previous counted capture is read back before this run overwrites it; the
    // debug switch rgl.Debug.ObjectHitsCountAll turns the counting of full-resolution sessions on and off.
    SettleObjectHits(Session);
    if (!Session->bVisibilityOnly)
    {
        const bool bCountAll = FRGLSceneManager::GetObjectHitsCountAll();
        if (bCountAll && !Session->bCountObjectHits)
        {
            SetObjectHitCounting(Handle, true);
            Session->bCountingByCVar = Session->bCountObjectHits;
        }
        else if (!bCountAll && Session->bCountingByCVar)
        {
            SetObjectHitCounting(Handle, false);
            Session->bCountingByCVar = false;
        }
    }

    // 1. Update scene geometry (only dynamic entities, frame-cached)
    UWorld* World = Session->World.Get();
    if (World)
    {
        FRGLSceneManager& SceneMgr = FRGLSceneManager::GetInstance(World);
        const FLidarDescription& Desc = Session->Config.LidarDesc;
        // Keep the static scene registration close to the actual LiDAR range.
        // Large city maps contain thousands of static meshes; forcing a 300 m minimum
        // can exhaust OptiX memory before the first scan.
        const float RegistrationDistanceCm = FMath::Max(5000.0f, Desc.Range + 2000.0f);
        // SensorId = session handle (stable for the sensor's lifetime). Per-sensor
        // registration lets spatially separated sensors share one scene via union.
        SceneMgr.RegisterSensor(
            static_cast<const void*>(Session),
            SensorWorldTransform.GetLocation(),
            RegistrationDistanceCm,
            SimulationTime);
        // The range the rays reach and the actor the sensor rides on: the scene audit reads them, and so does the sync
        // (the distance trigger's cap, the in-range creates, the World Partition culling and the stream warning).
        SceneMgr.SetSensorAuditRange(static_cast<const void*>(Session), Desc.Range);
        SceneMgr.SetSensorAuditParent(static_cast<const void*>(Session), Session->AuditParent.Get());
        // tier4: a counting sensor raises the skeletal budget to the CARLA actors within its range.
        SceneMgr.SetSensorCountsObjects(static_cast<const void*>(Session), Session->bCountObjectHits);
        if (Session->SelfCutoutRadiusCm > 0.0f)
        {
            SceneMgr.SetSensorSelfCutout(
                static_cast<const void*>(Session),
                Session->SelfCutoutVehicle.Get(),
                Session->SelfCutoutRadiusCm,
                SensorWorldTransform,
                Session->SelfCutoutMinElevationDeg,
                Session->SelfCutoutMaxElevationDeg);
        }
        SceneMgr.Update(World, SimulationTime);
        // The scene this scan will see: after Update, before the raytrace; one line per frame at most.
        SceneMgr.MaybeEmitAudit(World, SimulationTime, GFrameCounter);
    }

    // 2. Ray pattern: generate once, then cache (same DeltaSeconds = same pattern)
    if (!Session->bRayPatternCached)
    {
        const int32 TotalRays = GenerateRayPattern(Session, EffectiveDelta, InOutHorizontalAngle);
        if (TotalRays <= 0)
        {
            return Result;
        }

        if (Session->bVisibilityOnly)
        {
            // tier4: the subset of the full pattern (rays, ranges, mask); no ring ids.
            const int32 SubsetRays = UploadVisibilityPattern(Session, TotalRays, EffectiveDelta);
            if (SubsetRays <= 0)
            {
                return Result;
            }
            Session->CachedTotalRays = SubsetRays;
        }
        else
        {
            RGL_CHECK(rgl_node_rays_from_mat3x4f(
                &Session->UseRaysNode,
                Session->RayTransforms.GetData(),
                TotalRays));

            RGL_CHECK(rgl_node_rays_set_ring_ids(
                &Session->SetRingIdsNode,
                Session->RingIds.GetData(),
                TotalRays));

            // Update per-ray ranges if periodic range pattern is active
            if (Session->RayRanges.Num() == TotalRays)
            {
                RGL_CHECK(rgl_node_rays_set_range(
                    &Session->SetRangeNode,
                    Session->RayRanges.GetData(),
                    TotalRays));
            }

            // Apply ray mask
            if (Session->RayMask.Num() == TotalRays)
            {
                RGL_CHECK(rgl_node_raytrace_configure_mask(
                    Session->RaytraceNode,
                    Session->RayMask.GetData(),
                    TotalRays));
            }

            Session->CachedTotalRays = TotalRays;
        }
        Session->bRayPatternCached = true;
    }

    if (Session->CachedTotalRays <= 0)
    {
        return Result;
    }

    // 3. Update sensor world transform (changes every tick)
    const FVector Scale = SensorWorldTransform.GetScale3D();
    if (FMath::IsNearlyZero(Scale.X) || FMath::IsNearlyZero(Scale.Y) || FMath::IsNearlyZero(Scale.Z))
    {
        return Result;
    }

    rgl_mat3x4f SensorTf = RGLCoord::ToRGL(SensorWorldTransform);
    RGL_CHECK(rgl_node_rays_transform(&Session->RaysTransformNode, &SensorTf));

    // 4. Update inverse transform for world->sensor conversion (no point cloud in a visibility-only session)
    if (Session->ToSensorNode)
    {
        rgl_mat3x4f InvTf = RGLCoord::InverseTransform(SensorWorldTransform);
        RGL_CHECK(rgl_node_points_transform(&Session->ToSensorNode, &InvTf));
    }

    // 4b. Wall stamp mode: the time offset of this capture's UDP packets (RGLUdpStamp.h). Set after the frame's
    // rgl_scene_set_time (SceneMgr.Update above), before the graph runs; the graph uses only this value.
    RGLUdpStamp::FCapture UdpCapture;
    if (Session->bUdpActive && Session->UdpPublishNode && Session->bUdpWallStamp)
    {
        uint64 SceneTimeNs = 0;
        uint64 SceneTimeFrame = 0;
        const bool bSceneTime = World &&
            FRGLSceneManager::GetInstance(World).GetSceneTimeNs(SceneTimeNs, SceneTimeFrame) &&
            SceneTimeFrame == GFrameCounter;
        // The span and the packet count from the rays this graph actually casts (those of the UDP node).
        const std::optional<RGLUdpStamp::FSpan> Span =
            RGLUdpStamp::SpanFor(Session->UdpTiming, static_cast<int64_t>(Session->CachedTotalRays));
        const int64_t Packets = RGLUdpStamp::PacketsFor(Session->UdpTiming, static_cast<int64_t>(Session->CachedTotalRays));
        if (!StampClock || !bSceneTime || !Span || Packets <= 0 || Packets > int64_t{0x7fffffff})
        {
            return Result;   // no base time of this frame: send nothing rather than unmapped packets
        }
        TraceUdp("scene_time", static_cast<int64_t>(SceneTimeNs), static_cast<int64_t>(SceneTimeFrame));
        UdpCapture = RGLUdpStamp::Prepare(*StampClock, StampClockEpisode, Session->UdpStampLidar,
                                          static_cast<int64_t>(SceneTimeNs), *Span, static_cast<uint32_t>(Packets));
        if (!UdpCapture.bSend)
        {
            return Result;   // before the lower bound of a new episode (episode_drop): the capture is not sent
        }
        const rgl_status_t OffsetStatus = rgl_node_points_udp_publish_set_time_offset(
            Session->UdpPublishNode, UdpCapture.Record.capture_id, UdpCapture.OffsetNs);
        if (OffsetStatus != RGL_SUCCESS)
        {
            const char* Err = nullptr;
            rgl_get_last_error_string(&Err);
            RGLUdpStamp::Fail(*StampClock, UdpCapture);
            StampClock->RaiseFatal(std::string("rgl_node_points_udp_publish_set_time_offset failed (status ") +
                                   std::to_string(static_cast<int>(OffsetStatus)) + "): " + (Err ? Err : "unknown"));
            return Result;
        }
        // The capture's UDP sequence numbers are the run's for this destination: set on the node every capture, so
        // that a revalidated node or a sensor spawned again to the same destination continues the numbering.
        const rgl_status_t SeqStatus =
            rgl_node_points_udp_publish_set_next_sequence(Session->UdpPublishNode, UdpCapture.SeqFirst);
        if (SeqStatus != RGL_SUCCESS)
        {
            const char* Err = nullptr;
            rgl_get_last_error_string(&Err);
            RGLUdpStamp::Fail(*StampClock, UdpCapture);
            StampClock->RaiseFatal(std::string("rgl_node_points_udp_publish_set_next_sequence failed (status ") +
                                   std::to_string(static_cast<int>(SeqStatus)) + "): " + (Err ? Err : "unknown"));
            return Result;
        }
        TraceUdp("offset", static_cast<int64_t>(UdpCapture.Record.k), UdpCapture.OffsetNs);
    }

    // 5. Run RGL graph (GPU raytrace + optional ROS2 publish)
    const double T0 = FPlatformTime::Seconds();
    rgl_status_t RunStatus = rgl_graph_run(Session->RaytraceNode);
    const double T1 = FPlatformTime::Seconds();
    if (RunStatus != RGL_SUCCESS)
    {
        const char* _err = nullptr;
        rgl_get_last_error_string(&_err);
        RGLLog::Info("[RGL] rgl_graph_run failed:",
                     _err ? _err : "unknown");
        if (UdpCapture.bSend && StampClock)
        {
            RGLUdpStamp::Fail(*StampClock, UdpCapture);   // the id stays a gap in captures.log
            TraceUdp("fail", static_cast<int64_t>(UdpCapture.Record.capture_id), 0);
        }
        return Result;
    }
    if (UdpCapture.bSend)
    {
        // Started, not yet sent (the run is asynchronous): settled at the next frame, at the session's destruction
        // or at the run's end.
        TraceUdp("run", static_cast<int64_t>(UdpCapture.Record.capture_id), 0);
        Session->UdpPending = UdpCapture;
        Session->bUdpPending = true;
        UdpPendingSessions.push_back(Session);
    }
    // tier4: the capture whose entity ids SettleObjectHits reads back (lazily: at the next Tick or GetObjectHits).
    if (Session->bCountObjectHits && Session->CountYieldNode)
    {
        Session->bCountPending = true;
        Session->PendingFrame = GFrameCounter;
        Session->PendingSceneTime = (SimulationTime >= 0.0) ? SimulationTime : (World ? World->GetTimeSeconds() : -1.0);
        Session->PendingRaysCast = Session->CachedTotalRays;
        Session->PendingSensorCm = SensorWorldTransform.GetLocation();
    }

    // 6. Collect results only if caller needs them
    double T2 = T1;
    if (bNeedResults)
    {
        CollectResults(Session, SensorWorldTransform, bNeedWorldPoints, Result);
        T2 = FPlatformTime::Seconds();
    }

    // 6b. Debug hit dump: the first scan and every N-th after it, read back even when no client listens.
    const FString HitDumpDir = FRGLSceneManager::GetHitDumpDir();
    if (!HitDumpDir.IsEmpty() && Session->YieldNode &&
        (Session->HitDumpScans++ % static_cast<uint64>(FRGLSceneManager::GetHitDumpEvery())) == 0)
    {
        const double DumpSimTime = (SimulationTime >= 0.0) ? SimulationTime : (World ? World->GetTimeSeconds() : -1.0);
        FString DumpPath;
        const bool bDumped = RglWriteHitDump(Session, SensorWorldTransform, DumpSimTime, HitDumpDir, GFrameCounter, DumpPath);
        bool& bReported = bDumped ? Session->bHitDumpReported : Session->bHitDumpFailureReported;
        if (!bReported)   // the first written file and the first failure of each sensor
        {
            bReported = true;
            RglBackendEmitLine(FString::Printf(TEXT("rgl_hit_dump sensor=0x%llx ok=%d every=%d path=%s"),
                static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)), bDumped ? 1 : 0,
                FRGLSceneManager::GetHitDumpEvery(), DumpPath.IsEmpty() ? *HitDumpDir : *DumpPath));
        }
    }

    // [DEBUG] Log first 10 ticks with timing breakdown
    {
        static int32 sTickLog = 0;
        if (sTickLog < 10)
        {
            const double GraphRunMs = (T1 - T0) * 1000.0;
            const double CollectMs = (T2 - T1) * 1000.0;
            RGLLog::Info("[DEBUG] RGLBackendImpl tick", sTickLog,
                         "graphRun:", GraphRunMs, "ms",
                         "collect:", CollectMs, "ms",
                         "NeedResults:", bNeedResults ? "yes" : "no");
            ++sTickLog;
        }
    }

    return Result;
}

// ============================================================================
// tier4: object-level returns (SetObjectHitCounting / GetObjectHits / coverage / RequestSceneSync)
// ============================================================================

namespace
{
/// rgl.Debug.ObjectHitsDumpDir: <dir>/object_hits_<pid>.jsonl, opened at the first line (and again when the directory
/// changes), one line per counted capture, flushed per line.
void RglWriteObjectHitsLine(const FString& Dir, const std::string& Line)
{
    static FString OpenDir;
    static FString OpenPath;
    static std::FILE* File = nullptr;
    // Reopened when the directory changes or the file was removed (a test or a script cleaning the directory).
    if (Dir != OpenDir || !File || !IFileManager::Get().FileExists(*OpenPath))
    {
        if (File) { std::fclose(File); File = nullptr; }
        OpenDir = Dir;
        IFileManager::Get().MakeDirectory(*Dir, /*Tree=*/true);
        OpenPath = FPaths::Combine(Dir, FString::Printf(TEXT("object_hits_%d.jsonl"), static_cast<int>(getpid())));
        File = std::fopen(TCHAR_TO_UTF8(*OpenPath), "a");
        RglBackendEmitLine(FString::Printf(TEXT("rgl_object_hits_dump ok=%d path=%s"), File ? 1 : 0, *OpenPath));
    }
    if (File)
    {
        std::fputs(Line.c_str(), File);
        std::fputc('\n', File);
        std::fflush(File);
    }
}
}

void FRGLBackendImpl::SettleObjectHits(FRGLSession* Session) const
{
    if (!Session || !Session->bCountPending)
    {
        return;
    }
    Session->bCountPending = false;
    if (!Session->CountYieldNode)
    {
        return;
    }
    // Waits for the session's graph (when it is still running) and copies the hits' entity ids (4 B per hit).
    int32_t Count = 0;
    int32_t Size = 0;
    rgl_status_t Status = rgl_graph_get_result_size(Session->CountYieldNode, RGL_FIELD_ENTITY_ID_I32, &Count, &Size);
    if (Status == RGL_SUCCESS && (Count < 0 || Count > 50000000))
    {
        Status = RGL_INVALID_STATE;   // get_result_data writes every point it has: refuse rather than overflow
    }
    if (Status == RGL_SUCCESS)
    {
        Session->EntityIdScratch.SetNumUninitialized(Count, EAllowShrinking::No);
        if (Count > 0)
        {
            Status = rgl_graph_get_result_data(Session->CountYieldNode, RGL_FIELD_ENTITY_ID_I32,
                                               Session->EntityIdScratch.GetData());
        }
    }
    if (Status != RGL_SUCCESS)
    {
        if (!Session->bCountFailureReported)
        {
            Session->bCountFailureReported = true;
            const char* Err = nullptr;
            rgl_get_last_error_string(&Err);
            RglBackendEmitLine(FString::Printf(TEXT("rgl_object_hits_failed sensor=%s error=%s"),
                *Session->Config.SensorName, Err ? *FString(UTF8_TO_TCHAR(Err)) : TEXT("unknown")));
        }
        return;
    }

    // Object id -> CARLA actor id: the scene manager's table (ids are never reused, so the ids of this capture still
    // name their actors). Without a scene, every hit is unattributed.
    static const TArray<uint32> EmptyTable;
    const FRGLSceneManager* SceneMgr = FRGLSceneManager::FindInstance(Session->World.Get());
    const TArray<uint32>& Table = SceneMgr ? SceneMgr->GetObjectIdTable() : EmptyTable;
    RGLObjectHits::Counts Counts;
    RGLObjectHits::Count(Session->EntityIdScratch.GetData(), static_cast<std::size_t>(Count), Table.GetData(),
                         static_cast<std::size_t>(Table.Num()), Session->CountScratch, Counts);

    FRGLObjectHits& Hits = Session->LatestHits;
    Hits.bValid = true;
    Hits.Source = Session->bVisibilityOnly ? ERGLObjectHitSource::Lightweight : ERGLObjectHitSource::FullResolution;
    Hits.Frame = Session->PendingFrame;
    Hits.SceneTimeSeconds = Session->PendingSceneTime;
    Hits.RaysCast = Session->PendingRaysCast;
    Hits.RaysFullPattern = Session->FullPatternRays;
    Hits.TotalHits = Counts.Total;
    Hits.UnattributedHits = Counts.Unattributed;
    Hits.HitsByActorId.Reset();
    for (const auto& Pair : Counts.ByActor)
    {
        Hits.HitsByActorId.Add(Pair.first, Pair.second);
    }

    const FString DumpDir = FRGLSceneManager::GetObjectHitsDumpDir();
    if (!DumpDir.IsEmpty())
    {
        // emitted = the points of the sensor's own point cloud (the compacted cloud its yield and ROS 2 branch get):
        // the counted total must equal it. -1 for a visibility-only session (no point cloud).
        int64 Emitted = -1;
        int32_t PointCount = 0;
        if (Session->YieldNode &&
            rgl_graph_get_result_size(Session->YieldNode, RGL_FIELD_XYZ_VEC3_F32, &PointCount, nullptr) == RGL_SUCCESS)
        {
            Emitted = PointCount;
        }
        // role (role_name), session (as in the hit dump's file names), sensor location in CARLA m (y keeps its sign).
        char Pose[160];
        std::snprintf(Pose, sizeof(Pose), ",\"session\":\"0x%llx\",\"pose\":[%.4f,%.4f,%.4f]",
            static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)),
            Session->PendingSensorCm.X * RGLCoord::UE_TO_RGL, Session->PendingSensorCm.Y * RGLCoord::UE_TO_RGL,
            Session->PendingSensorCm.Z * RGLCoord::UE_TO_RGL);
        const std::string Extra = "\"role\":" + RGLObjectHits::JsonString(TCHAR_TO_UTF8(*Session->Config.SensorRole)) + Pose;
        RglWriteObjectHitsLine(DumpDir, RGLObjectHits::JsonLine(TCHAR_TO_UTF8(*Session->Config.SensorName),
            Session->bVisibilityOnly ? "lightweight" : "full_resolution", Hits.Frame, Hits.SceneTimeSeconds,
            Hits.RaysCast, Hits.RaysFullPattern, Counts, Emitted, Extra));
    }
}

int32 FRGLBackendImpl::UploadVisibilityPattern(FRGLSession* Session, int32 TotalRays, float DeltaSeconds)
{
    const FLidarDescription& Desc = Session->Config.LidarDesc;
    const int32 Channels = static_cast<int32>(Desc.Channels);
    const int32 Steps = Session->PatternSteps;
    if (Channels <= 0 || Steps <= 0 || Steps * Channels != TotalRays)
    {
        return 0;
    }
    // Elevation per channel as GenerateRayPattern uses it (per-channel list, else the uniform spread).
    std::vector<float> Elevations(Channels, 0.0f);
    std::vector<float> Offsets(Channels, 0.0f);
    for (int32 Ch = 0; Ch < Channels; ++Ch)
    {
        if (Desc.VerticalAngles.Num() > 0)
        {
            Elevations[Ch] = Ch < Desc.VerticalAngles.Num() ? Desc.VerticalAngles[Ch] : 0.0f;
            Offsets[Ch] = Ch < Desc.HorizontalAngleOffsets.Num() ? Desc.HorizontalAngleOffsets[Ch] : 0.0f;
        }
        else
        {
            Elevations[Ch] = Channels == 1 ? (Desc.UpperFovLimit + Desc.LowerFovLimit) / 2.0f
                : Desc.UpperFovLimit - static_cast<float>(Ch) * (Desc.UpperFovLimit - Desc.LowerFovLimit) / (Channels - 1);
        }
    }
    const std::vector<int32_t> Ranks = RGLVisibilitySampling::ElevationRanks(Elevations, Offsets);
    const int32 K = Session->VisibilityStride;
    Session->VisibilityShift = Session->VisibilityStrategy == RGLVisibilitySampling::Strategy::Lattice
        ? RGLVisibilitySampling::ChooseLatticeShift(K, Session->PatternStepDeg,
                                                    RGLVisibilitySampling::MedianElevationGap(Elevations))
        : 0;
    const std::vector<int32_t> Indices = RGLVisibilitySampling::SelectRays(
        Steps, Channels, Ranks, Session->VisibilityStrategy, K, Session->VisibilityShift);
    const int32 Subset = static_cast<int32>(Indices.size());
    if (Subset <= 0)
    {
        return 0;
    }

    // The subset of every per-ray array the full session would upload (ring ids excepted: no point cloud).
    TArray<rgl_mat3x4f> Rays;
    Rays.SetNumUninitialized(Subset);
    for (int32 I = 0; I < Subset; ++I) Rays[I] = Session->RayTransforms[Indices[I]];
    RGL_CHECK_RETURN(rgl_node_rays_from_mat3x4f(&Session->UseRaysNode, Rays.GetData(), Subset), 0);
    if (Session->RayRanges.Num() == TotalRays)
    {
        TArray<rgl_vec2f> Ranges;
        Ranges.SetNumUninitialized(Subset);
        for (int32 I = 0; I < Subset; ++I) Ranges[I] = Session->RayRanges[Indices[I]];
        RGL_CHECK_RETURN(rgl_node_rays_set_range(&Session->SetRangeNode, Ranges.GetData(), Subset), 0);
    }
    if (Session->RayMask.Num() == TotalRays)
    {
        TArray<int8> Mask;
        Mask.SetNumUninitialized(Subset);
        for (int32 I = 0; I < Subset; ++I) Mask[I] = Session->RayMask[Indices[I]];
        RGL_CHECK_RETURN(rgl_node_raytrace_configure_mask(Session->RaytraceNode, Mask.GetData(), Subset), 0);
    }
    // The full arrays are no longer needed (the pattern is generated once).
    Session->RayTransforms.Empty();
    Session->RingIds.Empty();
    Session->RayRanges.Empty();
    Session->RayMask.Empty();

    RglBackendEmitLine(FString::Printf(
        TEXT("rgl_visibility_pattern sensor=%s session=0x%llx sampling=%s stride=%d shift=%d steps=%d channels=%d "
             "rays_cast=%d rays_full=%d realized_ratio=%.6f step_deg=%.4f dt=%.4f"),
        *Session->Config.SensorName, static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)),
        UTF8_TO_TCHAR(RGLVisibilitySampling::StrategyName(Session->VisibilityStrategy)), K, Session->VisibilityShift,
        Steps, Channels, Subset, TotalRays, static_cast<double>(Subset) / TotalRays, Session->PatternStepDeg, DeltaSeconds));
    return Subset;
}

void FRGLBackendImpl::SetObjectHitCounting(FRGLSessionHandle Handle, bool bEnable)
{
    if (!Handle)
    {
        return;
    }
    FRGLSession* Session = static_cast<FRGLSession*>(Handle);
    if (Session->bVisibilityOnly || bEnable == Session->bCountObjectHits)
    {
        return;   // a visibility-only session always counts
    }
    if (bEnable)
    {
        if (!RGLDynLoader::IsEntityIdApiAvailable())
        {
            static bool bReported = false;
            if (!bReported)
            {
                bReported = true;
                RglBackendEmitLine(TEXT("rgl_object_hits_unavailable reason=missing_rgl_entity_set_id"));
                UE_LOG(LogTemp, Error, TEXT("RGL: object hit counting unavailable: the RGL library does not export rgl_entity_set_id."));
            }
            return;
        }
        if (!Session->CompactNode)
        {
            return;
        }
        if (!Session->CountYieldNode)
        {
            // A branch of its own after the existing compaction: the same points the sensor emits (after its noise),
            // nothing else of the graph changes.
            const rgl_field_t CountField = RGL_FIELD_ENTITY_ID_I32;
            rgl_node_t Node = nullptr;
            RGL_CHECK_RETURN(rgl_node_points_yield(&Node, &CountField, 1), );
            if (rgl_graph_node_add_child(Session->CompactNode, Node) != RGL_SUCCESS)
            {
                const char* Err = nullptr;
                rgl_get_last_error_string(&Err);
                UE_LOG(LogTemp, Error, TEXT("RGL: object hit counting: add_child failed: %s"),
                    Err ? *FString(UTF8_TO_TCHAR(Err)) : TEXT("unknown"));
                rgl_graph_destroy(Node);
                return;
            }
            Session->CountYieldNode = Node;
        }
        Session->bCountObjectHits = true;
    }
    else
    {
        SettleObjectHits(Session);   // the last capture counted stays the latest
        if (Session->CountYieldNode && RGLDynLoader::HasRemoveChild() &&
            rgl_graph_node_remove_child(Session->CompactNode, Session->CountYieldNode) == RGL_SUCCESS)
        {
            rgl_graph_destroy(Session->CountYieldNode);
            Session->CountYieldNode = nullptr;
        }
        // Without rgl_graph_node_remove_child the branch stays attached, unread.
        Session->bCountObjectHits = false;
        Session->bCountPending = false;
    }
    RglBackendEmitLine(FString::Printf(TEXT("rgl_object_hits sensor=%s session=0x%llx counting=%d"),
        *Session->Config.SensorName, static_cast<unsigned long long>(reinterpret_cast<UPTRINT>(Session)),
        Session->bCountObjectHits ? 1 : 0));
}

bool FRGLBackendImpl::GetObjectHits(FRGLSessionHandle Handle, FRGLObjectHits& Out) const
{
    if (!Handle)
    {
        return false;
    }
    FRGLSession* Session = static_cast<FRGLSession*>(Handle);
    SettleObjectHits(Session);   // a capture of this frame is read back now (waits for its graph if still running)
    if (!Session->LatestHits.bValid)
    {
        return false;
    }
    Out = Session->LatestHits;
    return true;
}

void FRGLBackendImpl::GetActorCoverage(UWorld* World, TMap<uint32, FRGLActorCoverage>& Out) const
{
    Out.Reset();
    if (const FRGLSceneManager* SceneMgr = FRGLSceneManager::FindInstance(World))
    {
        SceneMgr->GetActorCoverage(Out);
    }
}

bool FRGLBackendImpl::GetSceneDiagnostics(UWorld* World, FRGLSceneDiagnostics& Out) const
{
    Out = FRGLSceneDiagnostics();
    const FRGLSceneManager* SceneMgr = FRGLSceneManager::FindInstance(World);
    if (!SceneMgr)
    {
        return false;
    }
    SceneMgr->GetSceneDiagnostics(Out);
    return Out.bValid;
}

void FRGLBackendImpl::RequestSceneSync(UWorld* World)
{
    if (FRGLSceneManager* SceneMgr = FRGLSceneManager::FindInstance(World))
    {
        SceneMgr->RequestSync();
    }
}

// ============================================================================
// CollectResults
// ============================================================================

void FRGLBackendImpl::CollectResults(FRGLSession* Session, const FTransform& SensorWorldTransform,
                                      bool bNeedWorldPoints, FRGLTickResult& OutResult)
{
    if (!Session || !Session->YieldNode)
    {
        return;
    }

    int32_t PointCount = 0;
    int32_t PointSize = 0;
    rgl_status_t Status = rgl_graph_get_result_size(
        Session->YieldNode, RGL_FIELD_XYZ_VEC3_F32, &PointCount, &PointSize);

    if (Status != RGL_SUCCESS || PointCount <= 0)
    {
        OutResult.TotalHits = 0;
        return;
    }

    // Sanity check: cap at 10M points to prevent allocation bombs
    if (PointCount > 10000000)
    {
        UE_LOG(LogTemp, Error,
               TEXT("RGLBackendImpl: Unreasonable point count %d from RGL, capping"),
               PointCount);
        PointCount = 10000000;
    }

    TArray<rgl_vec3f> RglHitPoints;
    RglHitPoints.SetNum(PointCount);
    TArray<float> Distances;
    Distances.SetNum(PointCount);
    TArray<float> Intensities;
    Intensities.SetNum(PointCount);

    rgl_status_t S1 = rgl_graph_get_result_data(
        Session->YieldNode, RGL_FIELD_XYZ_VEC3_F32, RglHitPoints.GetData());
    rgl_status_t S2 = rgl_graph_get_result_data(
        Session->YieldNode, RGL_FIELD_DISTANCE_F32, Distances.GetData());
    rgl_status_t S3 = rgl_graph_get_result_data(
        Session->YieldNode, RGL_FIELD_INTENSITY_F32, Intensities.GetData());

    if (S1 != RGL_SUCCESS || S2 != RGL_SUCCESS || S3 != RGL_SUCCESS)
    {
        UE_LOG(LogTemp, Warning, TEXT("RGLBackendImpl: Failed to read RGL results"));
        OutResult.TotalHits = 0;
        return;
    }

    // [DEBUG] Print first 5 collects
    {
        static int32 sHitLog = 0;
        if (sHitLog < 5)
        {
            float minDist = 1e9f, maxDist = 0.0f;
            for (int32_t d = 0; d < PointCount; ++d)
            {
                minDist = FMath::Min(minDist, Distances[d]);
                maxDist = FMath::Max(maxDist, Distances[d]);
            }
            RGLLog::Info("[DEBUG] RGLBackendImpl collect", sHitLog, "PointCount:", PointCount,
                         "minDist(m):", minDist, "maxDist(m):", maxDist);
            if (PointCount > 0)
            {
                RGLLog::Info("[DEBUG] Hit0 XYZ(m):", RglHitPoints[0].value[0],
                             RglHitPoints[0].value[1], RglHitPoints[0].value[2]);
            }
            ++sHitLog;
        }
    }

    // Populate the result struct
    OutResult.TotalHits = PointCount;
    OutResult.HitPoints.SetNum(PointCount);
    OutResult.Distances = MoveTemp(Distances);
    OutResult.Intensities = MoveTemp(Intensities);

    if (bNeedWorldPoints)
    {
        OutResult.WorldPoints.SetNum(PointCount);
        OutResult.WorldIntensities.SetNum(PointCount);
    }

    for (int32_t i = 0; i < PointCount; ++i)
    {
        // HitPoints: sensor-local, in meters (as RGL outputs)
        const float X = RglHitPoints[i].value[0];
        const float Y = RglHitPoints[i].value[1];
        const float Z = RglHitPoints[i].value[2];
        OutResult.HitPoints[i] = FVector(X, Y, Z);

        if (bNeedWorldPoints)
        {
            // Convert m -> cm for UE5 world space, then transform to world
            OutResult.WorldPoints[i] = SensorWorldTransform.TransformPosition(
                FVector(X * RGLCoord::RGL_TO_UE, Y * RGLCoord::RGL_TO_UE, Z * RGLCoord::RGL_TO_UE));
            OutResult.WorldIntensities[i] = OutResult.Intensities[i];
        }
    }
}

#endif // WITH_RGL

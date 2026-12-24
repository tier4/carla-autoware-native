// Copyright (c) 2026 RGL Integration for CARLA.
//
// Wall stamp mode (-ros2-stamp-clock=wall) for the LiDAR UDP packets.
//
// The packets of one capture (one graph run of a sensor) get one time offset
// o_c = P(t_base) - t_base, where t_base is the scene time RGL times the
// packets from (rgl_scene_set_time) and P the stamp map of the run's
// StampClock. Only the packet times move; the scene time and everything
// derived from it are unchanged. The offset reaches the UDP node through
// rgl_node_points_udp_publish_set_time_offset, after rgl_scene_set_time and
// before the graph run. The graph runs asynchronously: a capture is recorded
// (captures.log) only once its UDP node finished without error, with the UDP
// sequence numbers of the packets it sent (rgl_node_points_udp_publish_get_
// sequence_range), so that a receiver can tell which capture a packet came
// from; a capture that failed after taking its capture_id, or whose packets
// cannot be named, leaves a gap and is counted. The UDP sequence numbers of a
// destination are the run's (StampClockRuntime::TakeUdpSequence): each
// capture sets its first number on the node, so that a node rebuilt or a
// sensor spawned again to the same destination continues the numbering.
//
// Plain C++ on top of LibCarla (no engine, no RGL calls), so that the logic is
// testable on its own. Include it between disable-ue4-macros and
// enable-ue4-macros. Not thread safe: call from the game thread.

#pragma once

#include <carla/ros2/StampClockLog.h>
#include <carla/ros2/StampClockRuntime.h>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>

namespace RGLUdpStamp
{

/// Time span of one capture relative to its base time t_base, in ns:
/// d = the per-packet correction the UDP node adds to t_base + o_c, f = the
/// per-point firing offset the receiving driver adds to the packet time.
struct FSpan
{
    int64_t MinD = 0;   ///< min(d): the earliest packet time
    int64_t MinDF = 0;  ///< min(d + f): the earliest point time
    int64_t MaxDF = 0;  ///< max(d + f): the latest point time
};

/// The packet timing of a model and return count in the firing-time mode
/// (one packet time per packet), the UDP extension's PacketTimeLayout:
/// packet k is timed d_k = floor((FirstNum + k * SpacingNum) / Den) ns after
/// t_base + o_c (floor toward minus infinity; Den > 0, 1 unless the packet
/// spacing is not a whole number of nanoseconds). The receiving driver adds
/// f in [MinF, MaxF] to each point of a packet. The same-timestamp mode of the
/// extension (every packet at t_base + o_c) is not used by the wall mode.
struct FPacketTiming
{
    int64_t PointsPerPacket = 0;  ///< points of the (non-compacted) cloud per packet
    int64_t Returns = 1;          ///< points per ray
    int64_t FirstNum = 0;
    int64_t SpacingNum = 0;
    int64_t Den = 1;
    int64_t MinF = 0;
    int64_t MaxF = 0;
};

/// floor(Num / Den) for Den > 0, also for a negative Num (the extension's floorDiv).
inline int64_t FloorDiv(int64_t Num, int64_t Den)
{
    int64_t Q = Num / Den;
    if (Num % Den != 0 && Num < 0) --Q;
    return Q;
}

/// d_k of packet k (k >= 0), in ns.
inline int64_t PacketD(const FPacketTiming& T, int64_t K)
{
    // The numerator stays well inside int64 for any packet count PacketsFor accepts in practice
    // (SpacingNum <= 2e8 ns, K < 2^31).
    return FloorDiv(T.FirstNum + K * T.SpacingNum, T.Den);
}

/// The packet timing of the models the wall mode supports (nullopt
/// otherwise). Packet sizes and the numerators follow the UDP extension's
/// packet formats (HesaiPandar128e4xPacketFormat.hpp, HesaiQt128c2xPacketFormat.hpp
/// getPacketTimeLayout); f follows the receiving driver's firing tables (still to
/// be measured on a running system).
inline std::optional<FPacketTiming> FindTiming(const std::string& Model, bool bDualReturn)
{
    const int64_t R = bDualReturn ? 2 : 1;
    if (Model == "HesaiPandar128E4X")
    {
        // 2 data blocks of 128 points per packet; fpp = 2 / R firings per packet; the packet time is the start
        // of its last firing: floor(((k + 1) * fpp - 1) * 100 ms / 1800).
        // f: [45,724, 94,882] (dual), [-9,832, 94,882] (single).
        constexpr int64_t kRevolutionNs = 100'000'000;
        const int64_t Fpp = 2 / R;
        return FPacketTiming{256, R, (Fpp - 1) * kRevolutionNs, Fpp * kRevolutionNs, 1800,
                             bDualReturn ? 45'724 : -9'832, 94'882};
    }
    if (Model == "HesaiPandar128E4XHighRes" && bDualReturn)
    {
        // 2 data blocks of 96 points per packet, fpp = 1: floor(k * 100 ms / 3600).
        return FPacketTiming{192, R, 0, 100'000'000, 3600, 43'346, 67'104};
    }
    if (Model == "HesaiQT128C2X")
    {
        // 2 data blocks of 96 fired points per packet, data block time 111,110 ns: spacing 111,110 * 2 / R.
        // f: [9,600, 165,075] (dual), [9,600, 220,630] (single).
        return FPacketTiming{192, R, 0, 111'110 * 2 / R, 1, 9'600, bDualReturn ? 165'075 : 220'630};
    }
    return std::nullopt;
}

/// The packet count of a capture of `Rays` rays: the UDP node's
/// (ceil(Rays * Returns / PointsPerPacket), integer arithmetic). 0 without rays.
inline int64_t PacketsFor(const FPacketTiming& T, int64_t Rays)
{
    if (Rays <= 0 || T.PointsPerPacket <= 0) return 0;
    const int64_t Points = Rays * T.Returns;
    return (Points + T.PointsPerPacket - 1) / T.PointsPerPacket;
}

/// The span of a capture of `Rays` rays (PacketsFor packets). nullopt without
/// rays. d_k is not decreasing in k (SpacingNum >= 0), so MinD is packet 0 and
/// MaxD the last packet.
inline std::optional<FSpan> SpanFor(const FPacketTiming& T, int64_t Rays)
{
    const int64_t Packets = PacketsFor(T, Rays);
    if (Packets <= 0) return std::nullopt;
    const int64_t MinD = PacketD(T, 0);
    const int64_t MaxD = PacketD(T, Packets - 1);
    FSpan S;
    S.MinD = MinD;
    S.MinDF = MinD + T.MinF;
    S.MaxDF = MaxD + T.MaxF;
    return S;
}

/// What the wall mode needs to know about a requested UDP output.
struct FWallUdpRequest
{
    bool bExtensionAvailable = false;   ///< the library has the UDP extension
    bool bOffsetApiAvailable = false;   ///< ... and rgl_node_points_udp_publish_set_time_offset
    bool bSequenceApiAvailable = false; ///< ... and rgl_node_points_udp_publish_get_sequence_range / _set_next_sequence
    std::string Model;                  ///< rgl_lidar_model_name
    std::string ReturnModeLower;        ///< as configured ("" = first); for the messages and the model's whitelist
    bool bDualEffective = false;        ///< the mode the raytrace node runs with is dual (a dual mode without beam
                                        ///< divergence falls back to single)
    int32_t Port = 0;                   ///< destination port as configured
    bool bFov360 = false;               ///< the UDP node needs a 360 deg horizontal field of view
    bool bReturnModeSupported = false;  ///< by the model's packet format
    bool bDestinationInUse = false;     ///< another output of the run sends to the same address and port
};

/// Why the wall mode cannot stamp this UDP output ("" = it can). Checked when
/// the output is requested; any reason is fatal for the run (no packets with
/// simulation-time stamps, no output the receiver cannot tell apart).
inline std::string CheckWallSupport(const FWallUdpRequest& Q)
{
    if (!Q.bExtensionAvailable)
        return "the RGL library has no UDP extension; UDP output cannot follow -ros2-stamp-clock=wall";
    if (!Q.bOffsetApiAvailable)
        return "the RGL UDP extension has no rgl_node_points_udp_publish_set_time_offset (an older library); "
               "UDP packets cannot follow -ros2-stamp-clock=wall";
    if (!Q.bSequenceApiAvailable)
        return "the RGL UDP extension has no rgl_node_points_udp_publish_get_sequence_range / "
               "rgl_node_points_udp_publish_set_next_sequence (an older library); "
               "captures cannot name their UDP packets in -ros2-stamp-clock=wall";
    if (Q.Model.empty())
        return "UDP output without rgl_lidar_model_name in -ros2-stamp-clock=wall";
    const std::string Mode = Q.ReturnModeLower.empty() ? std::string("first") : Q.ReturnModeLower;
    if (!Q.bFov360)
        return "UDP output of " + Q.Model + " needs a 360 deg horizontal field of view";
    if (!Q.bReturnModeSupported)
        return "return mode " + Mode + " is not supported by UDP model " + Q.Model;
    if (!FindTiming(Q.Model, Q.bDualEffective))
        return "no packet timing for UDP model " + Q.Model + " with return mode " + Mode +
               (Q.bDualEffective ? " (dual)" : " (single)") + " in -ros2-stamp-clock=wall";
    // The sender keeps only the low 16 bits of the port: outside 1..65535 the packets go to another port than the
    // one named, and two outputs could meet there unnoticed.
    if (Q.Port < 1 || Q.Port > 65535)
        return "UDP destination port " + std::to_string(Q.Port) + " is outside 1..65535 in -ros2-stamp-clock=wall";
    if (Q.bDestinationInUse)
        return "two UDP outputs send to the same address and port; their captures cannot be told apart "
               "in -ros2-stamp-clock=wall";
    return std::string();
}

/// The name of a UDP output in captures.log and final (captures_<name>):
/// "udp-<dest ip>-<dest port>", unique per receiver (the wall mode refuses a
/// second output to the same destination); characters outside
/// [A-Za-z0-9_.-] become '_'.
inline std::string LidarName(const std::string& DestIp, int32_t DestPort)
{
    std::string Name = "udp-" + DestIp + "-" + std::to_string(DestPort);
    for (char& C : Name)
    {
        const bool bOk = (C >= 'a' && C <= 'z') || (C >= 'A' && C <= 'Z') ||
                         (C >= '0' && C <= '9') || C == '_' || C == '.' || C == '-';
        if (!bOk) C = '_';
    }
    return Name;
}

/// One capture between Prepare and its outcome (Commit or Fail).
struct FCapture
{
    bool bSend = false;     ///< false: drop the capture (before the episode lower bound)
    int64_t OffsetNs = 0;   ///< o_c
    uint32_t SeqFirst = 0;  ///< UDP sequence number of the first packet (set on the node before the run)
    uint32_t SeqCount = 0;  ///< packets the capture sends (PacketsFor)
    carla::ros2::CaptureRecord Record;
};

/// Decides the offset of a capture at base time TBaseNs (the integer scene
/// time given to RGL) with the span of this capture's rays. Call after the
/// scene time of the frame was set and before the graph runs. bSend is false
/// when any packet or point would lie before the lower bound of a new episode
/// (episode_drop is recorded; no capture_id is taken); nothing may be sent
/// then. Otherwise the capture takes its capture_id from the run, and the
/// next `Packets` UDP sequence numbers of its destination (SeqFirst, SeqCount).
inline FCapture Prepare(carla::ros2::StampClockRuntime& Rt, uint32_t Episode, const std::string& Lidar,
                        int64_t TBaseNs, const FSpan& Span, uint32_t Packets)
{
    using carla::ros2::stamp_clock_detail::Sat;
    FCapture C;
    // Earliest of t_base, the first packet and the first point.
    const int64_t Earliest = std::min<int64_t>({0, Span.MinD, Span.MinDF});
    bool bAdmitted = false;
    carla::ros2::StampLookup L{0, 0};
    Rt.WithClock([&](carla::ros2::StampClock& Clock) {
        bAdmitted = Clock.Admit(Sat(static_cast<__int128>(TBaseNs) + Earliest));
        if (bAdmitted) L = Clock.Lookup(TBaseNs);  // once: Lookup may raise an event
    });
    if (!bAdmitted) return C;
    C.bSend = true;
    C.OffsetNs = Sat(static_cast<__int128>(L.stamp_ns) - TBaseNs);
    C.SeqFirst = Rt.TakeUdpSequence(Lidar, Packets);
    C.SeqCount = Packets;
    carla::ros2::CaptureRecord& R = C.Record;
    R.episode = Episode;
    R.lidar = Lidar;
    R.capture_id = Rt.NextCaptureId(Lidar);
    R.frame = Rt.FrameNumber();
    R.t_base_ns = TBaseNs;
    R.r_lo_ns = Sat(static_cast<__int128>(TBaseNs) + std::min<int64_t>(0, Span.MinDF));
    R.r_hi_ns = Sat(static_cast<__int128>(TBaseNs) + std::max<int64_t>(0, Span.MaxDF));
    R.o_c_ns = C.OffsetNs;
    R.k = L.k;
    return C;
}

/// Names the packets of a settled capture in its record: the UDP sequence
/// range reported for the node's last execution (ReportedCaptureId, First,
/// Count). "" when it belongs to this capture, names at least one packet and
/// is the range the capture took (SeqFirst, SeqCount); otherwise why not (the
/// capture must then Fail: no line without its packets).
inline std::string AttachUdpSequence(FCapture& C, uint64_t ReportedCaptureId, uint32_t First, uint32_t Count)
{
    if (ReportedCaptureId != C.Record.capture_id)
        return "the UDP node reported capture " + std::to_string(ReportedCaptureId) + ", not " +
               std::to_string(C.Record.capture_id);
    if (Count == 0)
        return "the UDP node reported no packets sent for capture " + std::to_string(C.Record.capture_id);
    if (First != C.SeqFirst || Count != C.SeqCount)
        return "the UDP node reported sequence numbers " + std::to_string(First) + " +" + std::to_string(Count) +
               " for capture " + std::to_string(C.Record.capture_id) + ", which took " + std::to_string(C.SeqFirst) +
               " +" + std::to_string(C.SeqCount);
    C.Record.udp_seq_first = First;
    C.Record.udp_seq_count = Count;
    return std::string();
}

/// Once the capture's UDP node finished without error (its packets are
/// sent): records its latest point time as sent, so that a later episode
/// starts strictly after it, whether or not the capture gets a line.
inline void MarkSent(carla::ros2::StampClockRuntime& Rt, const FCapture& C)
{
    using carla::ros2::stamp_clock_detail::Sat;
    if (!C.bSend) return;
    Rt.NotePublished(Sat(static_cast<__int128>(C.Record.r_hi_ns) + C.OffsetNs));
}

/// MarkSent, then the captures.log line (the record must name its packets:
/// AttachUdpSequence).
inline void Commit(carla::ros2::StampClockRuntime& Rt, const FCapture& C)
{
    if (!C.bSend) return;
    MarkSent(Rt, C);
    Rt.WriteCapture(C.Record);
}

/// The capture took its capture_id but has no line: not (or not surely)
/// sent, or its packets cannot be named. A gap in the ids, counted as
/// capture_failed.
inline void Fail(carla::ros2::StampClockRuntime& Rt, const FCapture& C)
{
    if (!C.bSend) return;
    Rt.CountCaptureFailed();
}

/// What the UDP node reported for its last execution
/// (rgl_node_points_udp_publish_get_sequence_range).
struct FSequenceReport
{
    uint64_t CaptureId = 0;
    uint32_t First = 0;
    uint32_t Count = 0;
};

/// Settles a capture whose graph run was started. bSent: its UDP node
/// finished without error (every packet sent). Report: the node's sequence
/// range, nullopt if it could not be read. A sent capture is marked sent
/// first (MarkSent), then recorded if the report names its packets; any
/// other outcome is a Fail. "" when recorded, otherwise why not.
inline std::string Settle(carla::ros2::StampClockRuntime& Rt, FCapture C, bool bSent,
                          const std::optional<FSequenceReport>& Report)
{
    if (!C.bSend) return std::string();
    if (!bSent)
    {
        Fail(Rt, C);
        return "the UDP node did not finish";
    }
    MarkSent(Rt, C);
    const std::string Why = Report ? AttachUdpSequence(C, Report->CaptureId, Report->First, Report->Count)
                                   : std::string("the sequence range could not be read");
    if (!Why.empty())
    {
        Fail(Rt, C);
        return Why;
    }
    Rt.WriteCapture(C.Record);
    return std::string();
}

}  // namespace RGLUdpStamp

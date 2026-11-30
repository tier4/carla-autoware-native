#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include <util/ue-header-guard-end.h>

#include "RGLUdpExtensionShim.h"

// Values of the rgl_scan_timing attribute of sensor.lidar.rgl.
// firing (default) captures at frame time, with packet times advancing from it.
// velocity_distortion applies sensor motion over the preceding rotation;
// packet times advance from frame time minus one rotation. Both use firing times.
// instant: every UDP packet carries the capture time, so the stamps match the points.
// With rgl_udp_start_step the published scan can start at the azimuth where the
// driver cuts its scans, so that each driver scan holds one capture.
namespace RGLScanTiming
{
    inline const TCHAR* Firing() { return TEXT("firing"); }
    inline const TCHAR* VelocityDistortion() { return TEXT("velocity_distortion"); }
    inline const TCHAR* Instant() { return TEXT("instant"); }

    inline bool IsValid(const FString& Timing)
    {
        return Timing == Firing() || Timing == VelocityDistortion() || Timing == Instant();
    }

    /// The UDP option bits a scan timing adds. firing and velocity_distortion add none: both keep
    /// the model's advancing packet times (velocity_distortion moves the packet epoch through the
    /// scene time instead). instant gives every packet the capture time.
    inline uint32 UdpOptions(const FString& Timing)
    {
        return Timing == Instant()
            ? static_cast<uint32>(RGL_UDP_SAME_TIMESTAMP_FOR_PACKETS)
            : static_cast<uint32>(RGL_UDP_NO_ADDITIONAL_OPTIONS);
    }

    /// Whether rgl_udp_start_step may rotate the scan: only instant packets share one time,
    /// a rotated scan with advancing times would send them out of order.
    inline bool AllowsStartStep(const FString& Timing)
    {
        return Timing == Instant();
    }
}

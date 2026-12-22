// tier4: ray subset of a visibility-only RGL lidar (rgl_visibility_only, rgl_visibility_ray_ratio,
// rgl_visibility_sampling). Pure functions, no engine or RGL dependency, so that the automation tests can
// check them without a world or a GPU.
//
// A lidar's full ray pattern is azimuth-major: ray index = step * Channels + channel (GenerateRayPattern in
// RGLBackendImpl.cpp). A visibility-only session traces the rays these functions select from that pattern, once,
// after the first tick generated it. The selection is deterministic: the same pattern, ratio and strategy always
// give the same rays.
//
// K = round(1 / ratio) (at least 1). The channel coordinate r of a ray is its channel's elevation rank (channels
// sorted by vertical angle, then horizontal offset, then index), so that "every K-th channel" means every K-th
// ring by elevation, whatever order the preset lists its lasers in.
//   lattice: keep (step s, rank r) iff (s * a + r) mod K == 0, with a shift a coprime with K. Every step keeps
//            every K-th rank and every rank keeps every K-th step (phase depending on the other coordinate): a
//            sheared lattice over azimuth x elevation. a is the value in [1, K-1] coprime with K whose lattice has
//            the longest shortest vector in angle space (azimuth step x median elevation gap), i.e. the kept rays
//            are spread as evenly as the lattice allows; ties go to the smallest a. K = 1 keeps every ray.
//   azimuth: keep every K-th step (all channels of it): s mod K == 0.
//   channel: keep every K-th ring by elevation (all steps of it): r mod K == 0.
// The realized ratio is |kept| / (Steps * Channels); callers report both counts (FRGLObjectHits::RaysCast and
// RaysFullPattern), which define it exactly.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <vector>

namespace RGLVisibilitySampling
{
    enum class Strategy : std::uint8_t
    {
        Lattice,
        Azimuth,
        Channel,
    };

    /// "lattice", "azimuth" or "channel" (exact, lower case). False for anything else.
    inline bool ParseStrategy(const char* Name, Strategy& Out)
    {
        if (!Name) return false;
        if (std::strcmp(Name, "lattice") == 0) { Out = Strategy::Lattice; return true; }
        if (std::strcmp(Name, "azimuth") == 0) { Out = Strategy::Azimuth; return true; }
        if (std::strcmp(Name, "channel") == 0) { Out = Strategy::Channel; return true; }
        return false;
    }

    inline const char* StrategyName(Strategy S)
    {
        switch (S)
        {
        case Strategy::Lattice: return "lattice";
        case Strategy::Azimuth: return "azimuth";
        case Strategy::Channel: return "channel";
        }
        return "unknown";
    }

    /// The ratio is valid when finite and in (0, 1].
    inline bool IsValidRatio(double Ratio)
    {
        return std::isfinite(Ratio) && Ratio > 0.0 && Ratio <= 1.0;
    }

    /// K = round(1 / Ratio), at least 1; 0 for an invalid ratio.
    inline std::int32_t StrideForRatio(double Ratio)
    {
        if (!IsValidRatio(Ratio)) return 0;
        const double K = std::round(1.0 / Ratio);
        if (!(K >= 1.0)) return 1;
        if (K > 1e6) return 1000000;
        return static_cast<std::int32_t>(K);
    }

    inline std::int32_t Gcd(std::int32_t A, std::int32_t B)
    {
        A = A < 0 ? -A : A;
        B = B < 0 ? -B : B;
        while (B != 0) { const std::int32_t T = A % B; A = B; B = T; }
        return A;
    }

    /// Elevation rank of each channel: the channels sorted by (elevation, horizontal offset, index).
    /// Missing offsets count as 0.
    inline std::vector<std::int32_t> ElevationRanks(const std::vector<float>& Elevations,
                                                    const std::vector<float>& HorizontalOffsets)
    {
        const std::size_t N = Elevations.size();
        std::vector<std::int32_t> Order(N);
        std::iota(Order.begin(), Order.end(), 0);
        auto Offset = [&HorizontalOffsets](std::int32_t I) {
            return static_cast<std::size_t>(I) < HorizontalOffsets.size() ? HorizontalOffsets[I] : 0.0f;
        };
        std::stable_sort(Order.begin(), Order.end(), [&](std::int32_t A, std::int32_t B) {
            if (Elevations[A] != Elevations[B]) return Elevations[A] < Elevations[B];
            if (Offset(A) != Offset(B)) return Offset(A) < Offset(B);
            return A < B;
        });
        std::vector<std::int32_t> Rank(N);
        for (std::size_t R = 0; R < N; ++R) Rank[Order[R]] = static_cast<std::int32_t>(R);
        return Rank;
    }

    /// The median gap (degrees) between successive distinct elevations; 0 with fewer than two distinct ones.
    inline double MedianElevationGap(std::vector<float> Elevations)
    {
        std::sort(Elevations.begin(), Elevations.end());
        std::vector<double> Gaps;
        for (std::size_t I = 1; I < Elevations.size(); ++I)
        {
            const double G = static_cast<double>(Elevations[I]) - Elevations[I - 1];
            if (G > 1e-6) Gaps.push_back(G);
        }
        if (Gaps.empty()) return 0.0;
        std::nth_element(Gaps.begin(), Gaps.begin() + Gaps.size() / 2, Gaps.end());
        return Gaps[Gaps.size() / 2];
    }

    /// Squared length (degrees^2) of the shortest non-zero vector of the lattice {(s, r) : s * A + r = 0 mod K}
    /// with s scaled by AzStepDeg and r by ElStepDeg (Lagrange-Gauss reduction of the basis (1, -A), (0, K)).
    inline double ShortestLatticeVectorSq(std::int32_t K, std::int32_t A, double AzStepDeg, double ElStepDeg)
    {
        double U[2] = {AzStepDeg, -static_cast<double>(A) * ElStepDeg};
        double V[2] = {0.0, static_cast<double>(K) * ElStepDeg};
        auto Dot = [](const double* X, const double* Y) { return X[0] * Y[0] + X[1] * Y[1]; };
        if (Dot(U, U) > Dot(V, V)) std::swap(U, V);
        for (int Iteration = 0; Iteration < 64; ++Iteration)
        {
            const double UU = Dot(U, U);
            if (UU <= 0.0) break;
            const double Mu = std::round(Dot(U, V) / UU);
            V[0] -= Mu * U[0];
            V[1] -= Mu * U[1];
            if (Dot(V, V) >= UU) break;
            std::swap(U, V);
        }
        return Dot(U, U);
    }

    /// The lattice shift for K: the value in [1, K-1] coprime with K with the longest shortest lattice vector
    /// (ties: the smallest). K <= 1 gives 0 (every ray is kept), K == 2 gives 1. Non-positive steps count as 1.
    inline std::int32_t ChooseLatticeShift(std::int32_t K, double AzStepDeg, double ElStepDeg)
    {
        if (K <= 1) return 0;
        if (!(AzStepDeg > 0.0) || !std::isfinite(AzStepDeg)) AzStepDeg = 1.0;
        if (!(ElStepDeg > 0.0) || !std::isfinite(ElStepDeg)) ElStepDeg = 1.0;
        std::int32_t Best = 1;
        double BestLen = -1.0;
        for (std::int32_t A = 1; A < K; ++A)
        {
            if (Gcd(A, K) != 1) continue;
            const double Len = ShortestLatticeVectorSq(K, A, AzStepDeg, ElStepDeg);
            if (Len > BestLen * (1.0 + 1e-9))
            {
                Best = A;
                BestLen = Len;
            }
        }
        return Best;
    }

    /// Whether the ray at (Step, Rank) is kept.
    inline bool Keeps(Strategy S, std::int32_t K, std::int32_t Shift, std::int64_t Step, std::int32_t Rank)
    {
        if (K <= 1) return true;
        switch (S)
        {
        case Strategy::Lattice: return ((Step * Shift + Rank) % K) == 0;
        case Strategy::Azimuth: return (Step % K) == 0;
        case Strategy::Channel: return (Rank % K) == 0;
        }
        return false;
    }

    /// Indices into the azimuth-major full pattern (index = step * Channels + channel) of the rays kept, ascending.
    /// ChannelRank[channel] = the channel's elevation rank (ElevationRanks); a shorter array ranks the missing channels
    /// by their index.
    inline std::vector<std::int32_t> SelectRays(std::int32_t Steps, std::int32_t Channels,
                                                const std::vector<std::int32_t>& ChannelRank, Strategy S,
                                                std::int32_t K, std::int32_t Shift)
    {
        std::vector<std::int32_t> Out;
        if (Steps <= 0 || Channels <= 0 || K <= 0) return Out;
        Out.reserve(static_cast<std::size_t>(Steps) * Channels / K + Channels + 1);
        for (std::int32_t Step = 0; Step < Steps; ++Step)
        {
            for (std::int32_t Ch = 0; Ch < Channels; ++Ch)
            {
                const std::int32_t Rank = static_cast<std::size_t>(Ch) < ChannelRank.size() ? ChannelRank[Ch] : Ch;
                if (Keeps(S, K, Shift, Step, Rank)) Out.push_back(Step * Channels + Ch);
            }
        }
        return Out;
    }

    /// Copies the selected entries of a per-ray array (Full.size() must cover every index).
    template <typename T, typename TArrayLike>
    void Gather(const TArrayLike& Full, const std::vector<std::int32_t>& Indices, std::vector<T>& Out)
    {
        Out.resize(Indices.size());
        for (std::size_t I = 0; I < Indices.size(); ++I) Out[I] = Full[Indices[I]];
    }
}

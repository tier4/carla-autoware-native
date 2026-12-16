// tier4: object-level returns of an RGL capture (IRGLBackend::GetObjectHits). Pure functions, no engine or RGL
// dependency (the automation tests check them without a world or a GPU).
//
// The scene manager tags every RGL entity of a CARLA actor with a dense object id (1, 2, ...; one per CARLA actor,
// shared by all of its components and instances) and keeps the table object id -> CARLA actor id. A counting
// branch yields RGL_FIELD_ENTITY_ID_I32 of the compacted hits; Count() turns those ids into returns per actor.
// Entities without an object id carry RGL's default id (268435455) and count as unattributed; so does any id
// outside the table. 0 (RGL's id of a non-hit) cannot occur in a compacted cloud and counts as unattributed too.

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace RGLObjectHits
{
    /// RGL's id range: 1 .. 2^28 - 2 can be set; 2^28 - 1 is the default (unset) id, 0 marks a non-hit.
    constexpr std::int32_t MaxObjectId = (1 << 28) - 2;

    struct Counts
    {
        std::uint32_t Total = 0;
        std::uint32_t Unattributed = 0;
        /// (CARLA actor id, returns), ascending actor id, no zero counts.
        std::vector<std::pair<std::uint32_t, std::uint32_t>> ByActor;
    };

    /// Counts N entity ids. ObjectToActor[object id] = CARLA actor id for 1 <= id < TableSize (entry 0 unused; an entry
    /// of 0 marks an id with no actor). Scratch is resized to TableSize and left zeroed (reusable across calls).
    inline void Count(const std::int32_t* Ids, std::size_t N, const std::uint32_t* ObjectToActor, std::size_t TableSize,
                      std::vector<std::uint32_t>& Scratch, Counts& Out)
    {
        Out.Total = static_cast<std::uint32_t>(N);
        Out.Unattributed = 0;
        Out.ByActor.clear();
        if (Scratch.size() < TableSize) Scratch.resize(TableSize, 0u);
        for (std::size_t I = 0; I < N; ++I)
        {
            const std::int32_t Id = Ids[I];
            if (Id > 0 && static_cast<std::size_t>(Id) < TableSize && ObjectToActor[Id] != 0)
            {
                ++Scratch[Id];
            }
            else
            {
                ++Out.Unattributed;
            }
        }
        for (std::size_t Id = 1; Id < TableSize; ++Id)
        {
            if (Scratch[Id] == 0) continue;
            Out.ByActor.emplace_back(ObjectToActor[Id], Scratch[Id]);
            Scratch[Id] = 0;
        }
        // One object id per actor; merge anyway in case a table maps two ids to one actor.
        std::sort(Out.ByActor.begin(), Out.ByActor.end());
        std::size_t W = 0;
        for (std::size_t R = 0; R < Out.ByActor.size(); ++R)
        {
            if (W > 0 && Out.ByActor[W - 1].first == Out.ByActor[R].first)
                Out.ByActor[W - 1].second += Out.ByActor[R].second;
            else
                Out.ByActor[W++] = Out.ByActor[R];
        }
        Out.ByActor.resize(W);
    }

    /// A JSON string literal (quotes included) of S: quotes, backslashes and control characters escaped.
    inline std::string JsonString(const char* S)
    {
        std::string Out("\"");
        for (const char* P = S ? S : ""; *P; ++P)
        {
            if (*P == '"' || *P == '\\') { Out.push_back('\\'); Out.push_back(*P); }
            else if (static_cast<unsigned char>(*P) < 0x20) Out.push_back(' ');
            else Out.push_back(*P);
        }
        Out.push_back('"');
        return Out;
    }

    /// One JSON line of the debug dump (rgl.Debug.ObjectHitsDumpDir), without the newline. Extra: further members,
    /// already formatted (e.g. "\"role\":\"x\","), inserted after "source"; may be empty.
    inline std::string JsonLine(const char* Sensor, const char* Source, std::uint64_t Frame, double SceneTime,
                                std::int32_t RaysCast, std::int32_t RaysFull, const Counts& C, std::int64_t Emitted,
                                const std::string& Extra = std::string())
    {
        char Head[512];
        std::snprintf(Head, sizeof(Head),
            ",\"frame\":%llu,\"scene_time\":%.6f,\"rays_cast\":%d,"
            "\"rays_full\":%d,\"total\":%u,\"unattributed\":%u,\"emitted\":%lld,\"hits\":{",
            static_cast<unsigned long long>(Frame), SceneTime, RaysCast, RaysFull,
            C.Total, C.Unattributed, static_cast<long long>(Emitted));
        std::string Line = "{\"sensor\":" + JsonString(Sensor) + ",\"source\":" + JsonString(Source);
        if (!Extra.empty()) Line += "," + Extra;
        Line += Head;
        char Item[48];
        for (std::size_t I = 0; I < C.ByActor.size(); ++I)
        {
            std::snprintf(Item, sizeof(Item), "%s\"%u\":%u", I ? "," : "", C.ByActor[I].first, C.ByActor[I].second);
            Line += Item;
        }
        Line += "}}";
        return Line;
    }
}

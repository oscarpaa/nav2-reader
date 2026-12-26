// TLaneInformation.hpp - lane guidance information decoded from line records.
#pragma once

#include <cstddef>
#include <cstdint>

namespace nav2 {

/// One arrow inside a lane entry.
struct TLaneArrow {
    std::uint8_t type = 0;        ///< arrow type code (2-bit value, 3 means extended)
    bool highlighted = false;     ///< highlighted flag
};

/// One sub-entry inside a lane information entry (one lane group).
struct TLaneSubEntry {
    static constexpr std::size_t kMaxArrows = 16;

    std::uint32_t arrowTypeMask = 0; ///< 0x28: arrow type flags
    std::uint8_t arrowCount = 0;     ///< 0x20: number of arrows
    std::uint8_t arrows[kMaxArrows] = {}; ///< 0x10: arrow type codes
    bool highlighted = false;         ///< 0x24: highlight bit
};

/// One lane information entry as stored in the line record.
struct TLaneInfoEntry {
    static constexpr std::size_t kMaxSubEntries = 16;

    std::int32_t primaryId = -1;   ///< 0x00
    std::int32_t secondaryId = -1; ///< 0x04
    std::uint32_t combinedFlags = 0; ///< 0x08: OR of sub-entry arrow type masks
    std::uint32_t field0c = 0;     ///< 0x0c
    TLaneSubEntry subEntries[kMaxSubEntries];
    std::uint8_t subEntryCount = 0; ///< 0x1d4
    std::int16_t signPostId = -1;   ///< 0x1d0
    std::int16_t signPostId2 = -1;  ///< 0x1d2
};

/// Lane information block for one line.
struct TLaneInformation {
    static constexpr std::size_t kMaxEntries = 64;

    TLaneInfoEntry entries[kMaxEntries];
    std::uint32_t entryCount = 0;
    bool valid = false;
};

} // namespace nav2

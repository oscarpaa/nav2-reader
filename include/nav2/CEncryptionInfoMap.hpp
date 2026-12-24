// CEncryptionInfoMap.hpp - C++ implementation of the CEncryptionInfoMap class.
#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace nav2 {

/// Entry exchanged with CEncryptionInfoMap.  Field names are unknown; the
/// comments keep the original byte offsets.
struct TEncryptionInfoItem {
    char const* name = nullptr;         ///< 0x00
    unsigned char data[16] = {};        ///< 0x04
    std::uint32_t field14 = 0;          ///< 0x14
    std::uint32_t field18 = 0;          ///< 0x18
    std::uint32_t field1c = 0;          ///< 0x1c
    std::uint32_t field20 = 0;          ///< 0x20
    std::uint32_t field24 = 0;          ///< 0x24
    std::uint32_t field28 = 0;          ///< 0x28
};

/// Fixed-size, LRU-evicting map from a name to encryption metadata.
///
/// The map stores 24 entries of 0x30 bytes inline.  The first two words
/// of the object are the entry count and a monotonically increasing access
/// counter used to pick the eviction victim.
class CEncryptionInfoMap {
public:
    static constexpr unsigned int kCapacity = 24;

    CEncryptionInfoMap();
    ~CEncryptionInfoMap();

    CEncryptionInfoMap(CEncryptionInfoMap const&) = delete;
    CEncryptionInfoMap& operator=(CEncryptionInfoMap const&) = delete;

    /// Releases every stored entry and resets the counters.
    void Empty();

    /// Looks `name` up, copies its metadata into `item` and marks it recent.
    bool GetItem(unsigned char const* name, TEncryptionInfoItem& item);

    /// Returns whether `name` is present (and marks it recent).
    bool CheckItem(unsigned char const* name);

    /// Inserts `item`, evicting the least recently used entry when full.
    void AddItem(TEncryptionInfoItem const& item);

private:
    struct TEntry {
        std::string name;
        std::array<unsigned char, 16> data{};
        std::uint32_t field14 = 0;
        std::uint32_t field18 = 0;
        std::uint32_t field1c = 0;
        std::uint32_t field20 = 0;
        std::uint32_t field24 = 0;
        std::uint32_t field28 = 0;
        std::uint32_t access = 0;
    };

    std::array<TEntry, kCapacity> entries_{};
    std::uint32_t count_ = 0;
    std::uint32_t accessCounter_ = 0;
};

} // namespace nav2

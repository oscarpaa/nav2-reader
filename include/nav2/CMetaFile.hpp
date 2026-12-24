// CMetaFile.hpp - decode a Nav2 .meta file with its meta code.
#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// The .meta payload is encrypted with CBlowfish in CFB-64 mode, keyed with
/// the 16-byte meta code distributed in the map's meta file line.
class CMetaFile {
public:
    using TCode = std::array<unsigned char, 16>;

    static constexpr unsigned int kCodeSize = 16;

    /// Parses 32 hexadecimal characters. Throws std::invalid_argument.
    static TCode ParseCode(std::string_view hex);

    /// Returns a decrypted copy of `encrypted`.
    static TBytes Decode(TBytes const& encrypted, TCode const& code);
};

} // namespace nav2

// TBytes.hpp - byte buffers and little-endian helpers used by the Nav2 reader.
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace nav2 {

using TBytes = std::vector<std::uint8_t>;

/// Read a whole file into memory. Throws std::runtime_error on failure.
TBytes ReadFile(std::filesystem::path const& path);

inline std::uint16_t U16Le(std::uint8_t const* p)
{
    return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

inline std::uint32_t U32Le(std::uint8_t const* p)
{
    return static_cast<std::uint32_t>(p[0])
           | (static_cast<std::uint32_t>(p[1]) << 8)
           | (static_cast<std::uint32_t>(p[2]) << 16)
           | (static_cast<std::uint32_t>(p[3]) << 24);
}

inline std::int32_t S32Le(std::uint8_t const* p)
{
    return static_cast<std::int32_t>(U32Le(p));
}

std::string HexPreview(std::uint8_t const* data, std::size_t size,
                       std::size_t maxBytes = 16);
std::string HexPreview(TBytes const& data, std::size_t maxBytes = 16);

} // namespace nav2

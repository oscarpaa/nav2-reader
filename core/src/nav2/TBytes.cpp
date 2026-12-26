// TBytes.cpp - byte buffers and little-endian helpers used by the Nav2 reader.
#include "nav2/TBytes.hpp"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace nav2 {

TBytes ReadFile(std::filesystem::path const& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("cannot open " + path.string());

    in.seekg(0, std::ios::end);
    std::streamoff const size = in.tellg();
    if (size < 0)
        throw std::runtime_error("cannot size " + path.string());
    in.seekg(0, std::ios::beg);

    TBytes data(static_cast<std::size_t>(size));
    if (!data.empty()
        && !in.read(reinterpret_cast<char*>(data.data()),
                    static_cast<std::streamsize>(data.size()))) {
        throw std::runtime_error("short read on " + path.string());
    }
    return data;
}

std::string HexPreview(std::uint8_t const* data, std::size_t size,
                       std::size_t maxBytes)
{
    std::ostringstream out;
    out << std::hex << std::setfill('0');
    std::size_t const count = size < maxBytes ? size : maxBytes;
    for (std::size_t i = 0; i < count; ++i)
        out << std::setw(2) << static_cast<unsigned>(data[i]);
    return out.str();
}

std::string HexPreview(TBytes const& data, std::size_t maxBytes)
{
    return HexPreview(data.data(), data.size(), maxBytes);
}

} // namespace nav2

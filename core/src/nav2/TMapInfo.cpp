// TMapInfo.cpp - parsed header of mapinfo.dat.
#include "nav2/TMapInfo.hpp"

#include <cstring>
#include <stdexcept>

namespace nav2 {

namespace {

struct TCounterGroupSpec {
    char const* name;
    std::uint32_t fieldBase;
    std::size_t count;
};

constexpr TCounterGroupSpec kCounterGroups[] = {
    {"node", 0x365C, 9},
    {"map", 0x3680, 12},
};

std::string HexField(std::uint32_t value)
{
    static constexpr char digits[] = "0123456789abcdef";
    std::string out = "0x";
    bool started = false;
    for (int shift = 28; shift >= 0; shift -= 4) {
        unsigned const nibble = (value >> shift) & 0xF;
        if (nibble || started || shift == 0) {
            out.push_back(digits[nibble]);
            started = true;
        }
    }
    return out;
}

} // namespace

TMapInfo ParseMapInfo(TBytes const& data)
{
    if (data.size() < kMapInfoHeaderSize)
        throw std::runtime_error("mapinfo.dat is too short");

    TMapInfo info;
    info.magic.assign(reinterpret_cast<char const*>(data.data()), 6);
    info.version = U32Le(data.data() + 6);

    if (info.magic != kMapInfoMagic)
        throw std::runtime_error("mapinfo.dat has bad magic");
    if (info.version < kMapInfoVersionMin || info.version > kMapInfoVersionMax)
        throw std::runtime_error("mapinfo.dat has an unsupported version");

    std::size_t position = kMapInfoHeaderSize;
    if (info.version >= kMapInfoFlagsVersion) {
        if (data.size() < position + 4)
            throw std::runtime_error("truncated mapinfo flags word");
        info.flags = U32Le(data.data() + position);
        position += 4;
        if (info.version >= kMapInfoNewFormatVersion
            && (info.flags & kMapInfoExtendedFlags)) {
            if (data.size() < position + 20)
                throw std::runtime_error("truncated extended flags block");
            position += 20;
        }
    }

    info.newFormat = info.version >= kMapInfoNewFormatVersion;
    info.product = static_cast<std::uint8_t>(info.flags & 0xFF);

    if (data.size() < position + kMapInfoFieldBlockSize) {
        // Version >= 700 maps can keep only the header here; the payload is
        // read from the protected .meta through CDRMManager.
        info.truncated = true;
        return info;
    }
    info.fieldBlockOffset = position;
    info.fieldBlock.assign(data.begin() + static_cast<std::ptrdiff_t>(position),
                           data.begin() + static_cast<std::ptrdiff_t>(
                                              position + kMapInfoFieldBlockSize));
    position += kMapInfoFieldBlockSize;

    info.seekDelta = U32Le(info.fieldBlock.data());
    info.countersOffset = position + info.seekDelta;

    std::size_t groupOffset = 0;
    for (TCounterGroupSpec const& spec : kCounterGroups) {
        TMapInfoCounterGroup group;
        group.name = spec.name;
        for (std::size_t i = 0; i < spec.count; ++i) {
            std::size_t const offset = info.countersOffset + groupOffset + i * 4;
            if (offset + 4 > data.size())
                break;
            TMapInfoCounter counter;
            counter.offset = offset;
            counter.field = "CData+" + HexField(
                spec.fieldBase + static_cast<std::uint32_t>(i * 4));
            counter.value = U32Le(data.data() + offset);
            group.entries.push_back(std::move(counter));
        }
        groupOffset += spec.count * 4;
        info.counters.push_back(std::move(group));
    }

    return info;
}

} // namespace nav2

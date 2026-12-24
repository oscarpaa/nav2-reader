// CTimeZoneTable.cpp - Nav2 timezone/country table reader.
#include "nav2/CTimeZoneTable.hpp"

namespace nav2 {

bool CTimeZoneTable::Parse(TBytes const& meta, std::size_t offset,
                           std::vector<TTimeZoneEntry>& out,
                           std::size_t* consumed)
{
    out.clear();
    if (consumed)
        *consumed = 0;
    if (offset + 2 > meta.size())
        return false;

    std::uint16_t const count = U16Le(meta.data() + offset);
    std::size_t position = offset + 2;
    out.reserve(count);
    for (std::uint16_t i = 0; i < count; ++i) {
        if (position + 5 > meta.size())
            return false;
        TTimeZoneEntry entry;
        entry.countryCode.assign(
            reinterpret_cast<char const*>(meta.data() + position), 3);
        entry.zoneCode = U16Le(meta.data() + position + 3);
        position += 5;
        std::size_t end = position;
        while (end < meta.size() && meta[end] != 0 && end - position <= 64)
            ++end;
        if (end >= meta.size() || meta[end] != 0 || end == position)
            return false;
        entry.timeZone.assign(
            reinterpret_cast<char const*>(meta.data() + position),
            end - position);
        position = end + 1;
        out.push_back(std::move(entry));
    }
    if (consumed)
        *consumed = position - offset;
    return true;
}

} // namespace nav2

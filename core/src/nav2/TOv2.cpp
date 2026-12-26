// TOv2.cpp - TomTom OV2 POI/camera records.
#include "nav2/TOv2.hpp"

namespace nav2 {

namespace {

bool ReadI32(TBytes const& data, std::size_t& position, std::int32_t& out)
{
    if (position + 4 > data.size())
        return false;
    out = S32Le(data.data() + position);
    position += 4;
    return true;
}

bool ReadCString(TBytes const& data, std::size_t& position, std::string& out)
{
    std::size_t const start = position;
    while (position < data.size() && data[position] != 0)
        ++position;
    if (position >= data.size())
        return false;
    out.assign(reinterpret_cast<char const*>(data.data() + start), position - start);
    ++position; // skip NUL
    return true;
}

} // namespace

TOv2File ParseOv2(TBytes const& data)
{
    TOv2File file;
    std::size_t position = 0;

    while (position < data.size()) {
        std::uint8_t const type = data[position++];
        if (type == 0) {
            ++file.deleted;
            continue;
        }

        TOv2Record record;
        record.type = type;

        if (type == 1 || type == 2 || type == 3) {
            if (!ReadI32(data, position, record.lonRaw)
                || !ReadI32(data, position, record.latRaw)) {
                file.warnings.push_back("truncated coordinate pair");
                break;
            }
        }

        if (type == 1) {
            file.records.push_back(std::move(record));
            continue;
        }

        if (type == 2 || type == 3) {
            if (!ReadCString(data, position, record.name)) {
                file.warnings.push_back("truncated record name");
                break;
            }
            if (type == 3) {
                // The extended payload has no documented length prefix here.
                // Keep the record and stop decoding to avoid misreading it as
                // record headers.
                record.extra.assign(
                    data.begin() + static_cast<std::ptrdiff_t>(position), data.end());
                file.records.push_back(std::move(record));
                file.warnings.push_back(
                    "type 3 extended payload kept raw; later records not decoded");
                break;
            }
            file.records.push_back(std::move(record));
            continue;
        }

        ++file.unknown;
        file.warnings.push_back("unknown record type "
                                + std::to_string(static_cast<unsigned>(type))
                                + "; stopped");
        break;
    }

    return file;
}

} // namespace nav2

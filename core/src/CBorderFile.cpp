// CBorderFile.cpp - reader for borders.dat.
#include "nav2/CBorderFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

namespace {

std::vector<TBorderRecord> ParseRecords(TBytes const& data)
{
    std::vector<TBorderRecord> records;
    std::size_t const recordSize = 12;
    if (data.size() % recordSize != 0)
        return records;
    records.reserve(data.size() / recordSize);
    for (std::size_t offset = 0; offset + recordSize <= data.size(); offset += recordSize) {
        TBorderRecord record;
        for (std::size_t i = 0; i < record.values.size(); ++i)
            record.values[i] = U32Le(data.data() + offset + i * 4);
        records.push_back(record);
    }
    return records;
}

} // namespace

CBorderFile CBorderFile::FromBuffer(TBytes const& data)
{
    CBorderFile file;
    std::size_t offset = 0;

    while (offset + 4 <= data.size()) {
        std::uint32_t const size = U32Le(data.data() + offset);
        if (size == 0 || offset + 4 + size > data.size())
            break;
        TBorderBlock block;
        block.declaredSize = size;
        block.raw.assign(data.begin() + static_cast<std::ptrdiff_t>(offset + 4),
                         data.begin() + static_cast<std::ptrdiff_t>(offset + 4 + size));
        block.records = ParseRecords(block.raw);
        file.blocks_.push_back(std::move(block));
        offset += 4 + size;
        if (file.blocks_.size() >= 16)
            break;
    }

    if (offset < data.size()) {
        file.trailingData_.assign(data.begin() + static_cast<std::ptrdiff_t>(offset),
                                  data.end());
    }

    file.valid_ = !file.blocks_.empty();
    return file;
}

CBorderFile CBorderFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2

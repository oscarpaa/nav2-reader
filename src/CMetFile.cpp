// CMetFile.cpp - reader for .met map metadata files.
#include "nav2/CMetFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CMetFile CMetFile::FromBuffer(TBytes const& data)
{
    CMetFile file;
    if (data.size() < 4)
        return file;
    file.headerValue_ = U32Le(data.data());

    std::string current;
    for (std::size_t i = 4; i < data.size(); ++i) {
        unsigned char const c = data[i];
        if (c == 0) {
            if (current.size() >= 3)
                file.strings_.push_back(current);
            current.clear();
        } else if (c >= 32 && c < 127) {
            current.push_back(static_cast<char>(c));
        } else {
            if (current.size() >= 3)
                file.strings_.push_back(current);
            current.clear();
        }
    }
    if (current.size() >= 3)
        file.strings_.push_back(current);

    file.valid_ = true;
    return file;
}

CMetFile CMetFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2

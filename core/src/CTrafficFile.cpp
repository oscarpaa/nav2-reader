// CTrafficFile.cpp - reader for traffic.dat.
#include "nav2/CTrafficFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CTrafficFile CTrafficFile::FromBuffer(TBytes const& data)
{
    CTrafficFile file;
    std::string current;
    for (std::size_t i = 0; i < data.size(); ++i) {
        char const c = static_cast<char>(data[i]);
        if (c == '\n') {
            if (!current.empty() && current.back() == '\r')
                current.pop_back();
            if (!current.empty())
                file.lines_.push_back(current);
            current.clear();
        } else {
            current.push_back(c);
        }
    }
    if (!current.empty()) {
        if (current.back() == '\r')
            current.pop_back();
        if (!current.empty())
            file.lines_.push_back(current);
    }
    file.valid_ = !file.lines_.empty();
    return file;
}

CTrafficFile CTrafficFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2

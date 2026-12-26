#include "core/MapDecoder.hpp"

namespace core {

bool MapDecoder::Load(const std::string& /*path*/) {
    // Placeholder: real map decoding will be connected to the nav2 parser.
    polylines_.clear();
    MapPolyline line;
    line.points = {
        {-0.5f, -0.2f},
        {-0.1f, 0.3f},
        {0.2f, -0.1f},
        {0.6f, 0.4f},
    };
    polylines_.push_back(line);
    return true;
}

} // namespace core

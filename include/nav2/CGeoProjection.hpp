// CGeoProjection.hpp - conversion between map coordinates and WGS84 degrees.
#pragma once

#include <cstdint>

namespace nav2 {

/// Geographic position in decimal degrees (WGS84).
struct TGeoPoint {
    double longitude = 0.0;
    double latitude = 0.0;
};

/// Position in the map's integer coordinate grid.
struct TMapPoint {
    std::int32_t x = 0;
    std::int32_t y = 0;
};

/// Converts node coordinates to and from geographic coordinates.
///
/// Node coordinates are stored in an equirectangular grid where both axes
/// share the same scale. The constants were calibrated against two map
/// packages covering Western and Central Europe.
class CGeoProjection {
public:
    static constexpr double kUnitsPerDegree = 109500.0;
    static constexpr double kOriginX = 92700.0;   ///< map X at longitude 0
    static constexpr double kOriginY = -412350.0; ///< map Y at latitude 0

    static TGeoPoint ToGeo(TMapPoint point)
    {
        return {(point.x - kOriginX) / kUnitsPerDegree,
                (point.y - kOriginY) / kUnitsPerDegree};
    }

    static TGeoPoint ToGeo(std::int32_t x, std::int32_t y)
    {
        return ToGeo(TMapPoint{x, y});
    }

    static TMapPoint FromGeo(double longitude, double latitude)
    {
        return {static_cast<std::int32_t>(kOriginX + longitude * kUnitsPerDegree),
                static_cast<std::int32_t>(kOriginY + latitude * kUnitsPerDegree)};
    }

    static TMapPoint FromGeo(TGeoPoint point)
    {
        return FromGeo(point.longitude, point.latitude);
    }
};

} // namespace nav2

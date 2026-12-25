// CGeoProjection.cpp - conversion between map coordinates and WGS84 degrees.
#include "nav2/CGeoProjection.hpp"

namespace nav2 {

TGeoPoint CGeoProjection::ToGeo(TMapPoint point)
{
    return {(point.x - kOriginX) / kUnitsPerDegree,
            (point.y - kOriginY) / kUnitsPerDegree};
}

TGeoPoint CGeoProjection::ToGeo(std::int32_t x, std::int32_t y)
{
    return ToGeo(TMapPoint{x, y});
}

TMapPoint CGeoProjection::FromGeo(double longitude, double latitude)
{
    return {static_cast<std::int32_t>(kOriginX + longitude * kUnitsPerDegree),
            static_cast<std::int32_t>(kOriginY + latitude * kUnitsPerDegree)};
}

TMapPoint CGeoProjection::FromGeo(TGeoPoint point)
{
    return FromGeo(point.longitude, point.latitude);
}

} // namespace nav2

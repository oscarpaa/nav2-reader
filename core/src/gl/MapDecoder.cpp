#include "gl/MapDecoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "nav2/CDRM.hpp"
#include "nav2/CFaceFile.hpp"
#include "nav2/CGeoProjection.hpp"
#include "nav2/CMapGeometry.hpp"
#include "nav2/CMetaFile.hpp"
#include "nav2/CRSA.hpp"
#include "nav2/TBytes.hpp"
#include "nav2/CMapInfo.hpp"

namespace core {
namespace {

nav2::TBytes ReadBytes(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return {};
    return nav2::TBytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

class TLocalCallbacks final : public nav2::TDRMCallbacks {
public:
    int ReadFile(char const* path, char const* suffix,
                 unsigned char* buffer, int& length) override
    {
        std::string const full = std::string(path) + (suffix != nullptr ? suffix : "");
        std::ifstream in(full, std::ios::binary);
        if (!in)
            return -1;
        in.read(reinterpret_cast<char*>(buffer), length);
        length = static_cast<int>(in.gcount());
        return in.bad() ? -1 : 0;
    }

    int Open(char const* path, std::uintptr_t& handle, int& size) override
    {
        auto* stream = new std::ifstream(path, std::ios::binary);
        if (!*stream) {
            delete stream;
            return -1;
        }
        stream->seekg(0, std::ios::end);
        size = static_cast<int>(stream->tellg());
        stream->seekg(0, std::ios::beg);
        handle = reinterpret_cast<std::uintptr_t>(stream);
        return 0;
    }

    int Read(std::uintptr_t handle, int offset, void* buffer, int length) override
    {
        auto* stream = reinterpret_cast<std::ifstream*>(handle);
        if (offset >= 0)
            stream->seekg(offset);
        stream->read(static_cast<char*>(buffer), length);
        return stream->bad() ? -1 : 0;
    }

    int Close(std::uintptr_t& handle) override
    {
        delete reinterpret_cast<std::ifstream*>(handle);
        handle = 0;
        return 0;
    }
};

std::string NormalizeDeviceId(std::string value) {
    std::string out;
    out.reserve(value.size());
    for (char c : value) {
        if (c == ' ' || c == '-' || c == '.' || c == '\r' || c == '\n' || c == '\t')
            continue;
        out.push_back(c);
    }
    return out;
}

std::string ReadDeviceUniqueId(const std::filesystem::path& bifPath) {
    std::ifstream in(bifPath, std::ios::binary);
    if (!in)
        return {};

    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && static_cast<unsigned char>(line[0]) == 0xEF) {
            if (line.size() >= 3
                && static_cast<unsigned char>(line[1]) == 0xBB
                && static_cast<unsigned char>(line[2]) == 0xBF) {
                line = line.substr(3);
            }
        }
        if (!line.empty() && line.back() == '\r')
            line.pop_back();

        const std::string key = "DeviceUniqueID=";
        if (line.rfind(key, 0) == 0) {
            return NormalizeDeviceId(line.substr(key.size()));
        }
    }
    return {};
}

nav2::TDRMCode MakeDeviceCode(const std::string& deviceId) {
    nav2::TDRMCode code{};
    const std::size_t n = std::min(deviceId.size(), static_cast<std::size_t>(nav2::TDRMCode::kDataSize));
    std::memcpy(code.data.data(), deviceId.data(), n);
    code.length = static_cast<std::uint32_t>(n);
    return code;
}

struct TPnaInfo {
    std::uint32_t mapId = 0xffffffffu;
    std::int32_t version = -1;
    std::int32_t build = -1;
    bool found = false;
};

TPnaInfo ReadPnaInfo(const std::filesystem::path& dir) {
    TPnaInfo info;
    std::filesystem::path pnaPath;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (!e.is_regular_file())
            continue;
        const std::string name = e.path().filename().string();
        if (name.size() >= 4 && name.substr(name.size() - 4) == ".pna") {
            pnaPath = e.path();
            break;
        }
    }
    if (pnaPath.empty())
        return info;

    std::ifstream in(pnaPath);
    if (!in)
        return info;

    std::string line;
    if (!std::getline(in, line))
        return info;
    if (!std::getline(in, line))
        return info;
    info.mapId = static_cast<std::uint32_t>(std::stoul(line));
    if (!std::getline(in, line))
        return info;
    info.version = static_cast<std::int32_t>(std::stol(line));
    if (!std::getline(in, line))
        return info;

    if (line.rfind("build=", 0) != 0)
        return info;
    std::string buildText;
    for (std::size_t i = 6; i < line.size(); ++i) {
        const char c = line[i];
        if (c == ' ' || c == '\n' || c == '\r' || c == '\t')
            continue;
        buildText.push_back(c);
    }
    if (buildText.empty())
        return info;
    info.build = static_cast<std::int32_t>(std::stol(buildText));
    info.found = true;
    return info;
}

bool CheckClineSize(std::uint32_t mapId, std::uint64_t fileSize) {
    if (mapId == 0) {
        if (fileSize == 0xdc9c1u || fileSize == 0xcffe0u)
            return true;
        if (fileSize < 0x5b8d81u)
            return false;
        return true;
    }

    std::uint32_t value = static_cast<std::uint32_t>(static_cast<std::uint32_t>(fileSize) * 0x11u + 0xdu) ^ 0xe3c27741u;
    if (static_cast<std::int32_t>(value) < 0)
        value = static_cast<std::uint32_t>(-static_cast<std::int32_t>(value));

    return (value + 2u == mapId) || (value + 1u == mapId) || (value == mapId);
}

bool ExtractMetaKey(nav2::CDRM& drm,
                    const std::filesystem::path& metaPath,
                    const std::string& deviceId,
                    nav2::CMetaFile::TCode& outCode) {
    nav2::TCertificateData certificate;
    const std::string meta = metaPath.string();
    if (!drm.LoadCertificate(reinterpret_cast<const unsigned char*>(meta.c_str()),
                             reinterpret_cast<const unsigned char*>(".dct"),
                             certificate)) {
        std::cerr << "Could not load DCT certificate for: " << metaPath << std::endl;
        return false;
    }

    const nav2::TDRMCode code = MakeDeviceCode(deviceId);
    unsigned char keyBuf[16] = {};
    const std::string metaName = metaPath.filename().string();
    const int decoded = drm.DecodeBlowfishKey(certificate,
                                              reinterpret_cast<const unsigned char*>(metaName.c_str()),
                                              code,
                                              keyBuf);
    if (decoded == 0) {
        std::cerr << "Could not decode meta key from DCT (check DeviceUniqueID)" << std::endl;
        return false;
    }

    std::memcpy(outCode.data(), keyBuf, sizeof(keyBuf));
    return true;
}

nav2::TBytes LoadMeta(const std::filesystem::path& dir, const std::filesystem::path& ttgoBifPath) {
    std::filesystem::path metaPath;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (!e.is_regular_file())
            continue;
        const std::string name = e.path().filename().string();
        if (name.size() > 5 && name.substr(name.size() - 5) == ".meta") {
            metaPath = e.path();
            break;
        }
    }
    if (metaPath.empty())
        return {};

    const std::filesystem::path decPath = std::filesystem::path(metaPath.string() + ".dec");
    if (std::filesystem::exists(decPath)) {
        nav2::TBytes cached = ReadBytes(decPath);
        if (!cached.empty())
            return cached;
    }

    nav2::TBytes encrypted = ReadBytes(metaPath);
    if (encrypted.empty())
        return {};

    std::filesystem::path dctPath;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (!e.is_regular_file())
            continue;
        const std::string name = e.path().filename().string();
        if (name.size() >= 4 && name.substr(name.size() - 4) == ".dct") {
            dctPath = e.path();
            break;
        }
    }
    if (dctPath.empty()) {
        std::cerr << "Missing .dct file in map directory: " << dir << std::endl;
        return {};
    }

    const TPnaInfo pna = ReadPnaInfo(dir);
    if (!pna.found) {
        std::cerr << "Missing or invalid .pna file in map directory: " << dir << std::endl;
        return {};
    }

    const std::filesystem::path clinePath = dir / "cline.dat";
    if (!std::filesystem::exists(clinePath)) {
        std::cerr << "Missing cline.dat in map directory: " << dir << std::endl;
        return {};
    }
    const std::uint64_t clineSize = std::filesystem::file_size(clinePath);
    if (!CheckClineSize(pna.mapId, clineSize)) {
        std::cerr << "Invalid cline.dat size" << std::endl;
        return {};
    }

    if (ttgoBifPath.empty() || !std::filesystem::exists(ttgoBifPath)) {
        std::cerr << "Missing ttgo.bif: " << ttgoBifPath << std::endl;
        return {};
    }

    const std::string deviceId = ReadDeviceUniqueId(ttgoBifPath);
    if (deviceId.empty()) {
        std::cerr << "DeviceUniqueID not found in: " << ttgoBifPath << std::endl;
        return {};
    }

    TLocalCallbacks callbacks;
    nav2::CDRM drm(callbacks);

    nav2::TMetaFileData metaData;
    const std::string metaPathStr = metaPath.string();
    if (!drm.ReadMetaData(reinterpret_cast<const unsigned char*>(metaPathStr.c_str()), metaData)) {
        std::cerr << "Could not read meta data: " << metaPath << std::endl;
        return {};
    }
    if (!drm.CheckMetaIntegrity(metaData, reinterpret_cast<const unsigned char*>(metaPathStr.c_str()), 0xffffffffu)) {
        std::cerr << "Meta integrity check failed: " << metaPath << std::endl;
        return {};
    }

    nav2::CMetaFile::TCode code{};
    if (!ExtractMetaKey(drm, metaPath, deviceId, code))
        return {};

    nav2::TBytes dec = nav2::CMetaFile::Decode(encrypted, code);
    if (dec.empty()) {
        std::cerr << "Could not decrypt meta using DCT: " << dctPath << std::endl;
        return {};
    }

    std::ofstream out(decPath, std::ios::binary);
    if (out) {
        out.write(reinterpret_cast<const char*>(dec.data()), static_cast<std::streamsize>(dec.size()));
    }

    return dec;
}

struct TileCoord {
    int x = 0;
    int y = 0;
};

constexpr float kTileSizeDeg = 0.25f;

TileCoord TileForPoint(float lon, float lat) {
    TileCoord c;
    c.x = static_cast<int>(std::floor(lon / kTileSizeDeg));
    c.y = static_cast<int>(std::floor(lat / kTileSizeDeg));
    return c;
}

std::size_t FlatTileIndex(int tx, int ty, int minTx, int minTy, int tilesX) {
    return static_cast<std::size_t>((ty - minTy) * tilesX + (tx - minTx));
}

float Cross(const MapPoint& a, const MapPoint& b, const MapPoint& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool PointInTri(const MapPoint& p, const MapPoint& a, const MapPoint& b, const MapPoint& c) {
    const float c1 = Cross(a, b, p);
    const float c2 = Cross(b, c, p);
    const float c3 = Cross(c, a, p);
    const bool hasNeg = (c1 < 0.0f) || (c2 < 0.0f) || (c3 < 0.0f);
    const bool hasPos = (c1 > 0.0f) || (c2 > 0.0f) || (c3 > 0.0f);
    return !(hasNeg && hasPos);
}

std::vector<std::uint16_t> TriangulatePolygon(std::vector<MapPoint> points) {
    std::vector<std::uint16_t> indices;
    if (points.size() < 3)
        return indices;

    float area2 = 0.0f;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const MapPoint& p0 = points[i];
        const MapPoint& p1 = points[(i + 1) % points.size()];
        area2 += p0.x * p1.y - p1.x * p0.y;
    }
    if (std::abs(area2) < 1e-12f)
        return indices;
    if (area2 < 0.0f)
        std::reverse(points.begin(), points.end());

    std::vector<std::uint16_t> remaining;
    remaining.reserve(points.size());
    for (std::uint16_t i = 0; i < points.size(); ++i)
        remaining.push_back(i);

    std::size_t noEarCount = 0;
    std::size_t i = 0;
    while (remaining.size() > 3 && noEarCount < remaining.size()) {
        const std::size_t n = remaining.size();
        const std::size_t i0 = remaining[(i + n - 1) % n];
        const std::size_t i1 = remaining[i % n];
        const std::size_t i2 = remaining[(i + 1) % n];
        const MapPoint& a = points[i0];
        const MapPoint& b = points[i1];
        const MapPoint& c = points[i2];

        bool ear = Cross(a, b, c) > 0.0f;
        if (ear) {
            for (std::size_t j = 0; j < n; ++j) {
                const std::uint16_t vi = remaining[j];
                if (vi == i0 || vi == i1 || vi == i2)
                    continue;
                if (PointInTri(points[vi], a, b, c)) {
                    ear = false;
                    break;
                }
            }
        }

        if (ear) {
            indices.push_back(static_cast<std::uint16_t>(i0));
            indices.push_back(static_cast<std::uint16_t>(i1));
            indices.push_back(static_cast<std::uint16_t>(i2));
            remaining.erase(remaining.begin() + static_cast<long>(i % n));
            if (i >= remaining.size())
                i = 0;
            noEarCount = 0;
        } else {
            i = (i + 1) % n;
            ++noEarCount;
        }
    }

    if (remaining.size() == 3) {
        indices.push_back(remaining[0]);
        indices.push_back(remaining[1]);
        indices.push_back(remaining[2]);
    }
    return indices;
}

Color RoadColor(std::uint8_t roadClass) {
    switch (roadClass) {
    case 0: return {0.92f, 0.45f, 0.18f, 1.0f};
    case 1: return {0.96f, 0.68f, 0.22f, 1.0f};
    case 2: return {0.98f, 0.88f, 0.42f, 1.0f};
    case 3: return {0.96f, 0.96f, 0.94f, 1.0f};
    default: return {0.80f, 0.80f, 0.78f, 1.0f};
    }
}

int RoadMinZoom(std::uint8_t roadClass) {
    switch (roadClass) {
    case 0: return -10;
    case 1: return -4;
    case 2: return -1;
    case 3: return 1;
    default: return 2;
    }
}

Color FaceColor(std::uint32_t type) {
    // Palette ordered by face layer category.
    if (type == 0 || type == 1 || type == 12)
        return {0.72f, 0.84f, 0.94f, 1.0f}; // water / sea / river
    if (type == 40 || type == 50 || type == 60 || type == 70 || type == 71)
        return {0.79f, 0.88f, 0.75f, 1.0f}; // park / forest / green area
    if (type == 20)
        return {0.87f, 0.85f, 0.81f, 1.0f}; // built-up / urban
    if (type == 2 || type == 3 || type == 4 || type == 5 || type == 6 || type == 10)
        return {0.85f, 0.84f, 0.80f, 1.0f}; // landuse / facilities
    return {0.89f, 0.88f, 0.84f, 1.0f};
}

int FaceMinZoom(std::uint32_t /*type*/) {
    return -10;
}

void AddLineToTile(MapTile& tile, const MapPoint& a, const MapPoint& b, Color color, int minZoom) {
    MapLayer* layer = nullptr;
    for (MapLayer& l : tile.layers) {
        if (l.kind == LayerKind::Line && l.minZoom == minZoom
            && l.color.r == color.r && l.color.g == color.g && l.color.b == color.b && l.color.a == color.a
            && l.vertices.size() + 2 <= 65535) {
            layer = &l;
            break;
        }
    }
    if (layer == nullptr) {
        MapLayer l;
        l.kind = LayerKind::Line;
        l.color = color;
        l.minZoom = minZoom;
        tile.layers.push_back(std::move(l));
        layer = &tile.layers.back();
    }
    layer->vertices.push_back(a);
    layer->vertices.push_back(b);
}

void AddPolygonToTile(MapTile& tile, const std::vector<MapPoint>& points, Color color, int minZoom) {
    if (points.size() < 3 || points.size() > 512)
        return;

    std::vector<std::uint16_t> localIndices = TriangulatePolygon(points);
    if (localIndices.empty())
        return;

    MapLayer* layer = nullptr;
    for (MapLayer& l : tile.layers) {
        if (l.kind == LayerKind::Fill && l.minZoom == minZoom
            && l.color.r == color.r && l.color.g == color.g && l.color.b == color.b && l.color.a == color.a
            && l.vertices.size() + points.size() <= 65535) {
            layer = &l;
            break;
        }
    }
    if (layer == nullptr) {
        MapLayer l;
        l.kind = LayerKind::Fill;
        l.color = color;
        l.minZoom = minZoom;
        tile.layers.push_back(std::move(l));
        layer = &tile.layers.back();
    }

    const auto base = static_cast<std::uint16_t>(layer->vertices.size());
    for (const MapPoint& p : points) {
        layer->vertices.push_back(p);
        tile.minX = std::min(tile.minX, p.x);
        tile.minY = std::min(tile.minY, p.y);
        tile.maxX = std::max(tile.maxX, p.x);
        tile.maxY = std::max(tile.maxY, p.y);
    }
    for (std::uint16_t idx : localIndices)
        layer->indices.push_back(static_cast<std::uint16_t>(base + idx));
}

struct SegmentData {
    float x0, y0, x1, y1;
    std::uint8_t roadClass;
};
struct FaceData {
    std::vector<MapPoint> points;
    std::uint32_t type;
};

struct SegmentCacheHeader {
    char magic[8];
    std::uint32_t version;
    std::uint32_t count;
    float minX;
    float minY;
    float maxX;
    float maxY;
};

bool LoadSegmentCache(const std::filesystem::path& cachePath, std::vector<MapDecoder::SegmentData>& segments,
                      float& minX, float& minY, float& maxX, float& maxY)
{
    std::ifstream in(cachePath, std::ios::binary);
    if (!in)
        return false;
    SegmentCacheHeader h{};
    in.read(reinterpret_cast<char*>(&h), sizeof(h));
    if (!in || std::memcmp(h.magic, "N2SEGS7", 7) != 0 || h.version != 7)
        return false;
    segments.resize(h.count);
    in.read(reinterpret_cast<char*>(segments.data()), static_cast<std::streamsize>(static_cast<std::size_t>(h.count) * sizeof(MapDecoder::SegmentData)));
    if (!in)
        return false;
    minX = h.minX; minY = h.minY; maxX = h.maxX; maxY = h.maxY;
    return true;
}

void SaveSegmentCache(const std::filesystem::path& cachePath, const std::vector<MapDecoder::SegmentData>& segments,
                      float minX, float minY, float maxX, float maxY)
{
    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
    if (!out)
        return;
    SegmentCacheHeader h{};
    std::memcpy(h.magic, "N2SEGS7", 7);
    h.version = 7;
    h.count = static_cast<std::uint32_t>(segments.size());
    h.minX = minX; h.minY = minY; h.maxX = maxX; h.maxY = maxY;
    out.write(reinterpret_cast<const char*>(&h), sizeof(h));
    out.write(reinterpret_cast<const char*>(segments.data()), static_cast<std::streamsize>(segments.size() * sizeof(MapDecoder::SegmentData)));
}

} // namespace

bool MapDecoder::Load(const std::string& path, const std::string& ttgoBifPath) {
    tiles_.clear();
    minX_ = std::numeric_limits<float>::max();
    minY_ = std::numeric_limits<float>::max();
    maxX_ = std::numeric_limits<float>::lowest();
    maxY_ = std::numeric_limits<float>::lowest();

    std::filesystem::path dir(path);
    if (dir.empty() || !std::filesystem::exists(dir)) {
        std::cerr << "Map directory not found: " << dir << std::endl;
        return false;
    }

    std::vector<MapDecoder::FaceData> faces;
    const std::filesystem::path facesDatPath = dir / "faces.dat";
    const std::filesystem::path facesMetPath = dir / "faces.met";
    if (std::filesystem::exists(facesDatPath) && std::filesystem::exists(facesMetPath)) {
        const nav2::TBytes facesDat = ReadBytes(facesDatPath);
        const nav2::TFaceMetInfo facesMet = nav2::CFaceFile::ParseMet(ReadBytes(facesMetPath));
        const nav2::CFaceFile faceFile = nav2::CFaceFile::FromBuffer(facesDat);
        if (faceFile.Valid() && facesMet.valid) {
            const std::vector<nav2::TFaceRec> recs =
                faceFile.DecodeAllFaces(facesDat, facesMet, 50000);
            faces.reserve(recs.size());
            for (const nav2::TFaceRec& rec : recs) {
                if (rec.points.size() < 3 || rec.points.size() > 512)
                    continue;
                MapDecoder::FaceData fd;
                fd.type = rec.type;
                fd.points.reserve(rec.points.size());
                bool ok = true;
                for (const auto& pt : rec.points) {
                    const nav2::TGeoPoint geo = nav2::CGeoProjection::ToGeo(pt.first, pt.second);
                    if (geo.longitude < -180.0 || geo.longitude > 180.0
                        || geo.latitude < -90.0 || geo.latitude > 90.0) {
                        ok = false;
                        break;
                    }
                    fd.points.push_back(MapPoint{static_cast<float>(geo.longitude),
                                                 static_cast<float>(geo.latitude)});
                }
                if (ok && fd.points.size() >= 3)
                    faces.push_back(std::move(fd));
            }
            std::cerr << "Decoded faces: " << faces.size() << std::endl;
        }
    }

    std::vector<MapDecoder::SegmentData> segments;
    const std::filesystem::path cachePath = dir / ".nav2_segments_cache.bin";
    if (LoadSegmentCache(cachePath, segments, minX_, minY_, maxX_, maxY_)) {
        std::cerr << "Loaded segment cache: " << cachePath << " (" << segments.size() << " segments)" << std::endl;
    } else {
        nav2::TBytes cnode = ReadBytes(dir / "cnode.dat");
        nav2::TBytes cline = ReadBytes(dir / "cline.dat");
        nav2::TBytes meta = LoadMeta(dir, ttgoBifPath);
        if (cnode.empty() || cline.empty() || meta.empty()) {
            std::cerr << "Failed to load map files from: " << dir << std::endl;
            std::cerr << "cnode=" << cnode.size() << " cline=" << cline.size() << " meta=" << meta.size() << std::endl;
            return false;
        }

        std::uint32_t mapVersion = 0;
        try {
            const nav2::TMapInfoHeader mapInfo = nav2::CMapInfo::FromFile((dir / "mapinfo.dat").string());
            mapVersion = mapInfo.version;
        } catch (...) {
        }
        nav2::CMapGeometry geom(std::move(meta), std::move(cnode), std::move(cline), mapVersion);
        if (!geom.Valid()) {
            std::cerr << "Invalid map geometry" << std::endl;
            return false;
        }

        segments.reserve(200000);
        std::cerr << "Decoding road segments (nodes=" << geom.NodeCount() << ")..." << std::endl;
        const std::size_t maxSegments = 800000;
        const std::size_t maxMinorSegments = 300000;
        std::size_t count = 0;
        std::size_t minorCount = 0;
        geom.ForEachSegment([&](const nav2::TRoadSegment& seg) {
            if (seg.ferry)
                return count < maxSegments;
            if (seg.roadClass >= 3) {
                if (minorCount >= maxMinorSegments)
                    return count < maxSegments;
                ++minorCount;
            }
            auto pushEdge = [&](double ax, double ay, double bx, double by) -> bool {
                const float x0 = static_cast<float>(ax);
                const float y0 = static_cast<float>(ay);
                const float x1 = static_cast<float>(bx);
                const float y1 = static_cast<float>(by);
                if (x0 < -180.0f || x0 > 180.0f || x1 < -180.0f || x1 > 180.0f
                    || y0 < -90.0f || y0 > 90.0f || y1 < -90.0f || y1 > 90.0f) {
                    return true;
                }
                minX_ = std::min(minX_, std::min(x0, x1));
                minY_ = std::min(minY_, std::min(y0, y1));
                maxX_ = std::max(maxX_, std::max(x0, x1));
                maxY_ = std::max(maxY_, std::max(y0, y1));
                segments.push_back({x0, y0, x1, y1, static_cast<std::uint8_t>(seg.roadClass)});
                ++count;
                return count < maxSegments;
            };

            if (seg.shapePoints.empty()) {
                if (!pushEdge(seg.from.longitude, seg.from.latitude, seg.to.longitude, seg.to.latitude))
                    return false;
            } else {
                double px = seg.from.longitude;
                double py = seg.from.latitude;
                for (const auto& sp : seg.shapePoints) {
                    if (!pushEdge(px, py, sp.longitude, sp.latitude))
                        return false;
                    px = sp.longitude;
                    py = sp.latitude;
                }
                if (!pushEdge(px, py, seg.to.longitude, seg.to.latitude))
                    return false;
            }
            if ((count % 50000) == 0) {
                BuildTiles(segments, faces);
            }
            return count < maxSegments;
        });

        SaveSegmentCache(cachePath, segments, minX_, minY_, maxX_, maxY_);
        std::cerr << "Saved segment cache: " << cachePath << " (" << segments.size() << " segments)" << std::endl;
    }

    BuildTiles(segments, faces);
    return true;
}

void MapDecoder::BuildTiles(const std::vector<MapDecoder::SegmentData>& segments,
                            const std::vector<MapDecoder::FaceData>& faces) {
    std::vector<MapTile> tiles;
    if (segments.empty() || !(minX_ <= maxX_ && minY_ <= maxY_)) {
        std::lock_guard<std::mutex> lock(mutex_);
        tiles_ = std::move(tiles);
        dirty_.store(true);
        return;
    }

    const TileCoord minTile = TileForPoint(minX_, minY_);
    const TileCoord maxTile = TileForPoint(maxX_, maxY_);
    const int tilesX = maxTile.x - minTile.x + 1;
    const int tilesY = maxTile.y - minTile.y + 1;
    if (tilesX <= 0 || tilesY <= 0 || tilesX > 2000 || tilesY > 2000) {
        std::lock_guard<std::mutex> lock(mutex_);
        tiles_ = std::move(tiles);
        dirty_.store(true);
        return;
    }

    tiles.resize(static_cast<std::size_t>(tilesX) * static_cast<std::size_t>(tilesY));
    for (int ty = minTile.y; ty <= maxTile.y; ++ty) {
        for (int tx = minTile.x; tx <= maxTile.x; ++tx) {
            MapTile& tile = tiles[FlatTileIndex(tx, ty, minTile.x, minTile.y, tilesX)];
            tile.minX = tx * kTileSizeDeg;
            tile.minY = ty * kTileSizeDeg;
            tile.maxX = (tx + 1) * kTileSizeDeg;
            tile.maxY = (ty + 1) * kTileSizeDeg;
        }
    }

    for (const MapDecoder::FaceData& face : faces) {
        if (face.points.size() < 3)
            continue;
        float cx = 0.0f;
        float cy = 0.0f;
        for (const MapPoint& p : face.points) {
            cx += p.x;
            cy += p.y;
        }
        cx /= static_cast<float>(face.points.size());
        cy /= static_cast<float>(face.points.size());
        const TileCoord tc = TileForPoint(cx, cy);
        if (tc.x < minTile.x || tc.x > maxTile.x || tc.y < minTile.y || tc.y > maxTile.y)
            continue;
        MapTile& tile = tiles[FlatTileIndex(tc.x, tc.y, minTile.x, minTile.y, tilesX)];
        AddPolygonToTile(tile, face.points, FaceColor(face.type), FaceMinZoom(face.type));
    }

    for (const MapDecoder::SegmentData& seg : segments) {
        const float mx = (seg.x0 + seg.x1) * 0.5f;
        const float my = (seg.y0 + seg.y1) * 0.5f;
        const TileCoord tc = TileForPoint(mx, my);
        if (tc.x < minTile.x || tc.x > maxTile.x || tc.y < minTile.y || tc.y > maxTile.y)
            continue;
        MapTile& tile = tiles[FlatTileIndex(tc.x, tc.y, minTile.x, minTile.y, tilesX)];
        AddLineToTile(tile, MapPoint{seg.x0, seg.y0}, MapPoint{seg.x1, seg.y1},
                      RoadColor(seg.roadClass), RoadMinZoom(seg.roadClass));
    }

    std::size_t nonEmptyTiles = 0;
    for (const MapTile& t : tiles) {
        if (!t.layers.empty())
            ++nonEmptyTiles;
    }
    std::cerr << "Built tiles: " << tiles.size() << " non-empty: " << nonEmptyTiles
              << " segments: " << segments.size() << std::endl;

    std::lock_guard<std::mutex> lock(mutex_);
    tiles_ = std::move(tiles);
    dirty_.store(true);
}

std::vector<MapTile> MapDecoder::TakeTilesSnapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    dirty_.store(false);
    return tiles_;
}

void MapDecoder::GetBounds(float& minX, float& minY, float& maxX, float& maxY) const {
    std::lock_guard<std::mutex> lock(mutex_);
    minX = minX_;
    minY = minY_;
    maxX = maxX_;
    maxY = maxY_;
}

} // namespace core

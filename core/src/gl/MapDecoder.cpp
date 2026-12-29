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
#include <thread>
#include <unordered_map>
#include <vector>

#include "nav2/CDRM.hpp"
#include "nav2/CFaceFile.hpp"
#include "nav2/CGeoProjection.hpp"
#include "nav2/CMapGeometry.hpp"
#include "nav2/CMetaFile.hpp"
#include "nav2/CRSA.hpp"
#include "nav2/TBytes.hpp"
#include "nav2/CMapInfo.hpp"
#include "nav2/CQuadTree.hpp"
#include "nav2/CAreaResolver.hpp"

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
    constexpr float kEps = 1e-12f;
    return Cross(a, b, p) > kEps && Cross(b, c, p) > kEps && Cross(c, a, p) > kEps;
}

void CleanPolygon(std::vector<MapPoint>& points) {
    constexpr float kEps = 1e-12f;
    bool changed = true;
    while (changed && points.size() >= 3) {
        changed = false;
        std::vector<MapPoint> cleaned;
        cleaned.reserve(points.size());
        for (const MapPoint& p : points) {
            if (!cleaned.empty()) {
                const MapPoint& last = cleaned.back();
                if (std::abs(p.x - last.x) < 1e-7f && std::abs(p.y - last.y) < 1e-7f)
                    continue;
            }
            cleaned.push_back(p);
        }
        if (cleaned.size() > 1) {
            const MapPoint& first = cleaned.front();
            const MapPoint& last = cleaned.back();
            if (std::abs(first.x - last.x) < 1e-7f && std::abs(first.y - last.y) < 1e-7f)
                cleaned.pop_back();
        }
        std::vector<MapPoint> withoutCollinear;
        withoutCollinear.reserve(cleaned.size());
        const std::size_t n = cleaned.size();
        for (std::size_t i = 0; i < n; ++i) {
            const MapPoint& prev = cleaned[(i + n - 1) % n];
            const MapPoint& curr = cleaned[i];
            const MapPoint& next = cleaned[(i + 1) % n];
            if (std::abs(Cross(prev, curr, next)) <= kEps) {
                changed = true;
                continue;
            }
            withoutCollinear.push_back(curr);
        }
        points = std::move(withoutCollinear);
    }
}

struct TTriangulation {
    std::vector<MapPoint> points;
    std::vector<std::uint16_t> indices;
};

TTriangulation TriangulatePolygon(std::vector<MapPoint> points) {
    TTriangulation result;
    CleanPolygon(points);
    if (points.size() < 3) {
        result.points = points;
        return result;
    }
    std::vector<std::uint16_t> indices;

    float area2 = 0.0f;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const MapPoint& p0 = points[i];
        const MapPoint& p1 = points[(i + 1) % points.size()];
        area2 += p0.x * p1.y - p1.x * p0.y;
    }
    if (std::abs(area2) < 1e-12f) {
        result.points = points;
        result.indices = indices;
        return result;
    }
    if (area2 < 0.0f)
        std::reverse(points.begin(), points.end());

    std::size_t const n = points.size();
    indices.reserve((n - 2) * 3);
    std::vector<std::size_t> prev(n);
    std::vector<std::size_t> next(n);
    std::vector<std::uint8_t> reflex(n, 0);
    int reflexCount = 0;
    for (std::size_t i = 0; i < n; ++i) {
        prev[i] = (i + n - 1) % n;
        next[i] = (i + 1) % n;
    }
    std::vector<std::size_t> reflexList;
    reflexList.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const float c = Cross(points[prev[i]], points[i], points[next[i]]);
        if (c < -1e-12f) {
            reflex[i] = 1;
            ++reflexCount;
            reflexList.push_back(i);
        }
    }

    if (reflexCount == 0) {
        for (std::size_t i = 1; i + 1 < n; ++i) {
            const float c = Cross(points[0], points[i], points[i + 1]);
            if (std::abs(c) <= 1e-12f)
                continue;
            indices.push_back(0);
            indices.push_back(static_cast<std::uint16_t>(i));
            indices.push_back(static_cast<std::uint16_t>(i + 1));
        }
        result.points = points;
        result.indices = std::move(indices);
        return result;
    }

    float polyMinX = points[0].x, polyMaxX = points[0].x;
    float polyMinY = points[0].y, polyMaxY = points[0].y;
    for (const MapPoint& p : points) {
        if (p.x < polyMinX) polyMinX = p.x;
        if (p.x > polyMaxX) polyMaxX = p.x;
        if (p.y < polyMinY) polyMinY = p.y;
        if (p.y > polyMaxY) polyMaxY = p.y;
    }
    const int kGrid = (n > 1000) ? 64 : 32;
    const float gridW = std::max(polyMaxX - polyMinX, 1e-12f);
    const float gridH = std::max(polyMaxY - polyMinY, 1e-12f);
    std::vector<std::vector<std::uint32_t>> grid(static_cast<std::size_t>(kGrid * kGrid));
    auto gridCell = [&](float x, float y) -> int {
        int gx = static_cast<int>((x - polyMinX) / gridW * kGrid);
        int gy = static_cast<int>((y - polyMinY) / gridH * kGrid);
        if (gx < 0) gx = 0;
        if (gx >= kGrid) gx = kGrid - 1;
        if (gy < 0) gy = 0;
        if (gy >= kGrid) gy = kGrid - 1;
        return gy * kGrid + gx;
    };
    auto rebuildGrid = [&]() {
        for (auto& cell : grid)
            cell.clear();
        for (std::size_t u : reflexList) {
            if (!reflex[u] || prev[u] == u)
                continue;
            grid[static_cast<std::size_t>(gridCell(points[u].x, points[u].y))].push_back(static_cast<std::uint32_t>(u));
        }
    };
    rebuildGrid();

    auto isEar = [&](std::size_t i0, std::size_t v, std::size_t i2) -> bool {
        const MapPoint& a = points[i0];
        const MapPoint& b = points[v];
        const MapPoint& c = points[i2];
        if (Cross(a, b, c) <= 1e-12f)
            return false;
        if (reflexCount == 0)
            return true;
        const float minX = std::min({a.x, b.x, c.x});
        const float maxX = std::max({a.x, b.x, c.x});
        const float minY = std::min({a.y, b.y, c.y});
        const float maxY = std::max({a.y, b.y, c.y});
        int gx0 = static_cast<int>((minX - polyMinX) / gridW * kGrid);
        int gx1 = static_cast<int>((maxX - polyMinX) / gridW * kGrid);
        int gy0 = static_cast<int>((minY - polyMinY) / gridH * kGrid);
        int gy1 = static_cast<int>((maxY - polyMinY) / gridH * kGrid);
        if (gx0 < 0) gx0 = 0;
        if (gx1 >= kGrid) gx1 = kGrid - 1;
        if (gy0 < 0) gy0 = 0;
        if (gy1 >= kGrid) gy1 = kGrid - 1;
        for (int gy = gy0; gy <= gy1; ++gy) {
            for (int gx = gx0; gx <= gx1; ++gx) {
                const auto& cell = grid[static_cast<std::size_t>(gy * kGrid + gx)];
                for (std::uint32_t u32 : cell) {
                    const std::size_t u = static_cast<std::size_t>(u32);
                    if (!reflex[u] || u == i0 || u == v || u == i2)
                        continue;
                    if (prev[u] == u)
                        continue;
                    const MapPoint& p = points[u];
                    if (p.x < minX || p.x > maxX || p.y < minY || p.y > maxY)
                        continue;
                    if (PointInTri(p, a, b, c))
                        return false;
                }
            }
        }
        return true;
    };

    auto updateReflex = [&](std::size_t idx) {
        if (prev[idx] == idx) {
            if (reflex[idx]) { reflex[idx] = 0; --reflexCount; }
            return;
        }
        const float c = Cross(points[prev[idx]], points[idx], points[next[idx]]);
        const bool isReflex = c < -1e-12f;
        if (isReflex && !reflex[idx]) {
            reflex[idx] = 1;
            ++reflexCount;
            reflexList.push_back(idx);
        } else if (!isReflex && reflex[idx]) {
            reflex[idx] = 0;
            --reflexCount;
        }
    };

    std::size_t remaining = n;
    std::size_t v = 0;
    std::size_t guard = 0;
    while (remaining > 3 && guard < remaining * 2) {
        if (prev[v] == v) {
            v = next[v];
            continue;
        }
        const std::size_t i0 = prev[v];
        const std::size_t i2 = next[v];
        if (isEar(i0, v, i2)) {
            indices.push_back(static_cast<std::uint16_t>(i0));
            indices.push_back(static_cast<std::uint16_t>(v));
            indices.push_back(static_cast<std::uint16_t>(i2));
            next[i0] = i2;
            prev[i2] = i0;
            prev[v] = v;
            next[v] = v;
            --remaining;
            if (reflex[v]) {
                reflex[v] = 0;
                --reflexCount;
            }
            updateReflex(i0);
            updateReflex(i2);
            if (reflexList.size() > static_cast<std::size_t>(reflexCount) * 2 + 32) {
                std::size_t w = 0;
                for (std::size_t r : reflexList) {
                    if (reflex[r] && prev[r] != r)
                        reflexList[w++] = r;
                }
                reflexList.resize(w);
                rebuildGrid();
            }
            if (reflexCount == 0) {
                std::size_t u = next[i0];
                std::size_t w = next[u];
                while (w != i0) {
                    const float c = Cross(points[i0], points[u], points[w]);
                    if (std::abs(c) > 1e-12f) {
                        indices.push_back(static_cast<std::uint16_t>(i0));
                        indices.push_back(static_cast<std::uint16_t>(u));
                        indices.push_back(static_cast<std::uint16_t>(w));
                    }
                    u = w;
                    w = next[u];
                }
                result.points = points;
                result.indices = std::move(indices);
                return result;
            }
            v = i0;
            guard = 0;
        } else {
            v = i2;
            ++guard;
        }
    }

    if (remaining == 3) {
        std::size_t v = 0;
        while (prev[v] == v)
            ++v;
        std::size_t const v1 = next[v];
        std::size_t const v2 = next[v1];
        if (std::abs(Cross(points[v], points[v1], points[v2])) > 1e-12f) {
            indices.push_back(static_cast<std::uint16_t>(v));
            indices.push_back(static_cast<std::uint16_t>(v1));
            indices.push_back(static_cast<std::uint16_t>(v2));
        }
    }
    if (indices.size() < (n - 2) * 3) {
        std::vector<std::uint16_t> fan;
        fan.reserve((n - 2) * 3);
        for (std::size_t i = 1; i + 1 < n; ++i) {
            if (std::abs(Cross(points[0], points[i], points[i + 1])) <= 1e-12f)
                continue;
            fan.push_back(0);
            fan.push_back(static_cast<std::uint16_t>(i));
            fan.push_back(static_cast<std::uint16_t>(i + 1));
        }
        result.points = points;
        result.indices = std::move(fan);
        return result;
    }
    result.points = points;
    result.indices = std::move(indices);
    return result;
}

struct TRoadStyle {
    Color color{};
    float widthPx = 1.0f;
    int minZoom = 0;
};

TRoadStyle RoadStyle(std::uint8_t roadClass, std::uint8_t classNibble) {
    TRoadStyle s;
    switch (roadClass) {
    case 0:  s = {{0.95f, 0.47f, 0.22f, 1.0f}, 6.0f, 0}; break;  // motorway
    case 1:  s = {{0.98f, 0.66f, 0.26f, 1.0f}, 5.2f, 6}; break;  // trunk / autovia
    case 2:  s = {{0.99f, 0.84f, 0.42f, 1.0f}, 4.2f, 10}; break; // primary
    case 3:  s = {{0.99f, 0.92f, 0.68f, 1.0f}, 3.5f, 12}; break; // secondary
    case 4:  s = {{0.98f, 0.97f, 0.92f, 1.0f}, 3.0f, 14}; break; // tertiary
    case 5:
    case 6:  s = {{0.92f, 0.91f, 0.88f, 1.0f}, 2.4f, 16}; break; // local
    case 7:  s = {{0.86f, 0.85f, 0.82f, 1.0f}, 1.8f, 18}; break; // minor
    case 9:
    case 10:
    case 11: s = {{0.80f, 0.76f, 0.69f, 1.0f}, 1.4f, 20}; break; // very small
    default: s = {{0.82f, 0.80f, 0.75f, 1.0f}, 1.0f, 22}; break;
    }
    if (classNibble == 3) {
        s.widthPx += 0.8f;
        s.minZoom = std::max(0, s.minZoom - 2);
    }
    return s;
}

int FaceMinVisibleLevel(std::uint32_t type) {
    switch (type) {
    case 0:
    case 1:
    case 2:
    case 0x1e:
    case 221:
    case 223:
        return 0;
    case 0x0c:
    case 0x14:
    case 0x28:
    case 0x46:
    case 0x47:
        return 1;
    case 0x6a:
    case 0x98:
    case 200:
    case 0xd0:
    case 0xd1:
    case 0xd2:
        return 2;
    case 3:
    case 0x32:
    case 0x3c:
        return 3;
    case 4:
    case 10:
    case 100:
    case 0xc9:
    case 0xca:
    case 0xcb:
    case 0xcc:
    case 0xcd:
    case 0xce:
    case 0xcf:
    case 0xd3:
        return 4;
    case 5:
    case 6:
        return 5;
    default:
        return 6;
    }
}

int FaceSortOrder(std::uint32_t type) {
    switch (type) {
    case 12:  return 0;
    case 1:   return 1;
    case 30:  return 2;
    case 40:  return 3;
    case 20:  return 4;
    case 70:  return 5;
    case 71:  return 6;
    case 0:   return 7;
    case 60:  return 8;
    case 50:  return 9;
    case 2:   return 10;
    case 3:   return 11;
    case 106: return 12;
    case 152: return 13;
    case 4:   return 14;
    case 100: return 15;
    case 10:  return 16;
    case 5:   return 17;
    case 6:   return 18;
    case 221: return 10;
    case 223: return 10;
    default:  return 0;
    }
}

Color FaceColor(std::uint32_t type) {
    switch (type) {
    case 1:
    case 2:
    case 221:
    case 223:
        return {0.72f, 0.84f, 0.94f, 1.0f};
    case 0:
    case 12:
    case 3:
    case 4:
    case 5:
    case 6:
        return {0.87f, 0.85f, 0.81f, 1.0f};
    case 20:
    case 205:
    case 206:
    case 207:
    case 218:
        return {0.90f, 0.89f, 0.85f, 1.0f};
    case 40:
    case 70:
    case 71:
    case 216:
    case 217:
        return {0.79f, 0.88f, 0.75f, 1.0f};
    case 30:
        return {0.86f, 0.86f, 0.82f, 1.0f};
    case 50:
    case 60:
        return {0.84f, 0.87f, 0.80f, 1.0f};
    case 10:
    case 100:
    case 106:
    case 152:
        return {0.83f, 0.82f, 0.78f, 1.0f};
    default:
        return {0.89f, 0.88f, 0.84f, 1.0f};
    }
}

std::uint8_t ToByte(float v) {
    return static_cast<std::uint8_t>(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

bool SamePoint(const MapPoint& a, const MapPoint& b) {
    return std::fabs(a.x - b.x) < 1e-6f && std::fabs(a.y - b.y) < 1e-6f;
}

bool SameRoadStyle(const TRoadStyle& a, const TRoadStyle& b) {
    return a.minZoom == b.minZoom && a.widthPx == b.widthPx
        && a.color.r == b.color.r && a.color.g == b.color.g
        && a.color.b == b.color.b && a.color.a == b.color.a;
}

struct TRoadChain {
    std::vector<MapPoint> points;
    TRoadStyle style;
    std::uint32_t styleKey = 0;
    std::uint32_t headNode = 0;
    std::uint32_t tailNode = 0;
};

struct ChainKey {
    std::uint32_t node = 0;
    std::uint32_t style = 0;
    bool operator==(ChainKey const& other) const {
        return node == other.node && style == other.style;
    }
};

struct ChainKeyHash {
    std::size_t operator()(ChainKey const& k) const noexcept {
        return static_cast<std::size_t>(k.node) * 131542391u ^ static_cast<std::size_t>(k.style);
    }
};

std::uint32_t ChainStyleKey(std::uint8_t roadClass, std::uint8_t classNibble) {
    return (static_cast<std::uint32_t>(roadClass) << 8) | classNibble;
}

/// Groups segments that share endpoints and the same road style into
/// polylines. Chains are joined across cache order by matching node
/// endpoints so the rendered ribbon is continuous at junctions.
std::vector<TRoadChain> BuildRoadChains(const std::vector<MapDecoder::SegmentData>& segments) {
    std::vector<TRoadChain> chains;
    std::unordered_map<ChainKey, std::size_t, ChainKeyHash> tailMap;
    std::unordered_map<ChainKey, std::size_t, ChainKeyHash> headMap;

    auto eraseTail = [&](std::size_t idx) {
        ChainKey k{chains[idx].tailNode, chains[idx].styleKey};
        auto it = tailMap.find(k);
        if (it != tailMap.end() && it->second == idx)
            tailMap.erase(it);
    };
    auto eraseHead = [&](std::size_t idx) {
        ChainKey k{chains[idx].headNode, chains[idx].styleKey};
        auto it = headMap.find(k);
        if (it != headMap.end() && it->second == idx)
            headMap.erase(it);
    };

    for (const MapDecoder::SegmentData& seg : segments) {
        const std::uint32_t styleKey = ChainStyleKey(seg.roadClass, seg.classNibble);
        const TRoadStyle style = RoadStyle(seg.roadClass, seg.classNibble);
        const MapPoint pFrom{seg.x0, seg.y0};
        const MapPoint pTo{seg.x1, seg.y1};

        auto tailIt = tailMap.find({seg.fromNode, styleKey});
        auto headIt = headMap.find({seg.toNode, styleKey});
        auto tailRevIt = tailMap.find({seg.toNode, styleKey});
        auto headRevIt = headMap.find({seg.fromNode, styleKey});

        if (tailIt != tailMap.end()) {
            const std::size_t idx = tailIt->second;
            eraseTail(idx);
            chains[idx].points.push_back(pTo);
            chains[idx].tailNode = seg.toNode;
            // If the new tail meets another chain head, merge.
            auto mergeIt = headMap.find({seg.toNode, styleKey});
            if (mergeIt != headMap.end() && mergeIt->second != idx) {
                const std::size_t other = mergeIt->second;
                // append other chain (skipping duplicate join point)
                if (!chains[other].points.empty()) {
                    for (std::size_t i = 1; i < chains[other].points.size(); ++i)
                        chains[idx].points.push_back(chains[other].points[i]);
                }
                eraseHead(other);
                eraseTail(other); // in case also registered
                chains[idx].tailNode = chains[other].tailNode;
                chains[other].points.clear();
            }
            tailMap[{chains[idx].tailNode, styleKey}] = idx;
            continue;
        }

        if (tailRevIt != tailMap.end()) {
            const std::size_t idx = tailRevIt->second;
            eraseTail(idx);
            chains[idx].points.push_back(pFrom);
            chains[idx].tailNode = seg.fromNode;
            auto mergeIt = headMap.find({seg.fromNode, styleKey});
            if (mergeIt != headMap.end() && mergeIt->second != idx) {
                const std::size_t other = mergeIt->second;
                if (!chains[other].points.empty()) {
                    for (std::size_t i = 1; i < chains[other].points.size(); ++i)
                        chains[idx].points.push_back(chains[other].points[i]);
                }
                eraseHead(other);
                eraseTail(other);
                chains[idx].tailNode = chains[other].tailNode;
                chains[other].points.clear();
            }
            tailMap[{chains[idx].tailNode, styleKey}] = idx;
            continue;
        }

        if (headIt != headMap.end()) {
            const std::size_t idx = headIt->second;
            eraseHead(idx);
            chains[idx].points.insert(chains[idx].points.begin(), pFrom);
            chains[idx].headNode = seg.fromNode;
            auto mergeIt = tailMap.find({seg.fromNode, styleKey});
            if (mergeIt != tailMap.end() && mergeIt->second != idx) {
                const std::size_t other = mergeIt->second;
                // prepend other chain
                if (!chains[other].points.empty()) {
                    std::vector<MapPoint> merged = chains[other].points;
                    for (std::size_t i = 1; i < chains[idx].points.size(); ++i)
                        merged.push_back(chains[idx].points[i]);
                    chains[idx].points = std::move(merged);
                }
                eraseTail(other);
                eraseHead(other);
                chains[idx].headNode = chains[other].headNode;
                chains[other].points.clear();
            }
            headMap[{chains[idx].headNode, styleKey}] = idx;
            continue;
        }

        if (headRevIt != headMap.end()) {
            const std::size_t idx = headRevIt->second;
            eraseHead(idx);
            chains[idx].points.insert(chains[idx].points.begin(), pTo);
            chains[idx].headNode = seg.toNode;
            auto mergeIt = tailMap.find({seg.toNode, styleKey});
            if (mergeIt != tailMap.end() && mergeIt->second != idx) {
                const std::size_t other = mergeIt->second;
                if (!chains[other].points.empty()) {
                    std::vector<MapPoint> merged = chains[other].points;
                    for (std::size_t i = 1; i < chains[idx].points.size(); ++i)
                        merged.push_back(chains[idx].points[i]);
                    chains[idx].points = std::move(merged);
                }
                eraseTail(other);
                eraseHead(other);
                chains[idx].headNode = chains[other].headNode;
                chains[other].points.clear();
            }
            headMap[{chains[idx].headNode, styleKey}] = idx;
            continue;
        }

        TRoadChain chain;
        chain.points = {pFrom, pTo};
        chain.style = style;
        chain.styleKey = styleKey;
        chain.headNode = seg.fromNode;
        chain.tailNode = seg.toNode;
        const std::size_t idx = chains.size();
        chains.push_back(std::move(chain));
        headMap[{seg.fromNode, styleKey}] = idx;
        tailMap[{seg.toNode, styleKey}] = idx;
    }

    // Compact: drop emptied chains.
    std::vector<TRoadChain> out;
    out.reserve(chains.size());
    for (auto& c : chains) {
        if (c.points.size() >= 2)
            out.push_back(std::move(c));
    }
    return out;
}

MapLayer* FindOrCreateLineLayer(std::vector<MapLayer>& layers, const TRoadStyle& style) {
    for (MapLayer& l : layers) {
        if (l.kind == LayerKind::Line && l.minZoom == style.minZoom
            && l.widthPx == style.widthPx
            && l.color.r == style.color.r && l.color.g == style.color.g
            && l.color.b == style.color.b && l.color.a == style.color.a
            && l.lineVertices.size() + 8 <= 65535) {
            return &l;
        }
    }
    MapLayer l;
    l.kind = LayerKind::Line;
    l.color = style.color;
    l.widthPx = style.widthPx;
    l.minZoom = style.minZoom;
    layers.push_back(std::move(l));
    return &layers.back();
}

/// Appends the fill quad of one edge of a road chain.
/// `a` and `b` are centerline endpoints; `oa` and `ob` are the per-vertex
/// pixel offsets (already including half-width and any miter scaling).
void AddLineChainEdge(std::vector<MapLayer>& layers, const MapPoint& a, const MapPoint& b,
                      const MapPoint& oa, const MapPoint& ob, TRoadStyle const& style) {
    MapLayer* layer = FindOrCreateLineLayer(layers, style);
    if (layer->lineVertices.size() + 4 > 65535)
        return;
    std::uint8_t const r = ToByte(style.color.r);
    std::uint8_t const g = ToByte(style.color.g);
    std::uint8_t const bl = ToByte(style.color.b);
    std::uint8_t const al = ToByte(style.color.a);
    layer->lineVertices.push_back({a.x, a.y,  oa.x,  oa.y, r, g, bl, al});
    layer->lineVertices.push_back({a.x, a.y, -oa.x, -oa.y, r, g, bl, al});
    layer->lineVertices.push_back({b.x, b.y, -ob.x, -ob.y, r, g, bl, al});
    layer->lineVertices.push_back({b.x, b.y,  ob.x,  ob.y, r, g, bl, al});
    std::uint16_t const v = static_cast<std::uint16_t>(layer->lineVertices.size() - 4);
    layer->indices.push_back(v);
    layer->indices.push_back(static_cast<std::uint16_t>(v + 1));
    layer->indices.push_back(static_cast<std::uint16_t>(v + 2));
    layer->indices.push_back(v);
    layer->indices.push_back(static_cast<std::uint16_t>(v + 2));
    layer->indices.push_back(static_cast<std::uint16_t>(v + 3));
}

void AddPolygonToLayers(std::vector<MapLayer>& layers, const std::vector<MapPoint>& points,
                        Color color, int minZoom, int zOrder) {
    if (points.size() < 3 || points.size() > 65535)
        return;

    const TTriangulation tri = TriangulatePolygon(points);
    if (tri.indices.empty() || tri.points.empty())
        return;
    if (tri.points.size() > 65535)
        return;

    MapLayer* layer = nullptr;
    for (MapLayer& l : layers) {
        if (l.kind == LayerKind::Fill && l.minZoom == minZoom && l.zOrder == zOrder
            && l.color.r == color.r && l.color.g == color.g && l.color.b == color.b && l.color.a == color.a
            && l.vertices.size() + tri.points.size() <= 65535) {
            layer = &l;
            break;
        }
    }
    if (layer == nullptr) {
        MapLayer l;
        l.kind = LayerKind::Fill;
        l.color = color;
        l.minZoom = minZoom;
        l.zOrder = zOrder;
        layers.push_back(std::move(l));
        layer = &layers.back();
    }

    const auto base = static_cast<std::uint16_t>(layer->vertices.size());
    for (const MapPoint& p : tri.points)
        layer->vertices.push_back(p);
    for (std::uint16_t idx : tri.indices)
        layer->indices.push_back(static_cast<std::uint16_t>(base + idx));
}

struct TriFace {
    TTriangulation tri;
    Color color{};
    int minZoom = 0;
    int zOrder = 0;
    int tx0 = 0;
    int ty0 = 0;
    int tx1 = 0;
    int ty1 = 0;
};

std::unordered_map<std::pair<int, int>, std::vector<MapLayer>, TileCoordHash> BuildFaceLayers(
    const std::vector<MapDecoder::FaceData>& faces) {
    // A polygon is attached to every tile its bounding box reaches. Overlapping
    // copies have the same color and draw order, so viewport clipping resolves
    // them without cutting the outline into pinched, self-intersecting rings.
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const std::size_t threadCount = std::min<std::size_t>(hw, faces.size() == 0 ? 1 : faces.size());

    std::vector<std::vector<TriFace>> perThread(threadCount);
    std::vector<std::thread> threads;
    threads.reserve(threadCount);

    auto worker = [&](std::size_t tid, std::size_t begin, std::size_t end) {
        auto& out = perThread[tid];
        out.reserve(end > begin ? (end - begin) / 4 : 0);
        for (std::size_t i = begin; i < end; ++i) {
            const MapDecoder::FaceData& face = faces[i];
            if (face.points.size() < 3)
                continue;
            float faceMinX = std::numeric_limits<float>::max();
            float faceMinY = std::numeric_limits<float>::max();
            float faceMaxX = std::numeric_limits<float>::lowest();
            float faceMaxY = std::numeric_limits<float>::lowest();
            for (const MapPoint& p : face.points) {
                if (p.x < faceMinX) faceMinX = p.x;
                if (p.y < faceMinY) faceMinY = p.y;
                if (p.x > faceMaxX) faceMaxX = p.x;
                if (p.y > faceMaxY) faceMaxY = p.y;
            }
            TriFace tf;
            tf.tri = TriangulatePolygon(face.points);
            if (tf.tri.indices.empty() || tf.tri.points.empty() || tf.tri.points.size() > 65535)
                continue;
            tf.color = FaceColor(face.type);
            tf.minZoom = FaceMinVisibleLevel(face.type);
            tf.zOrder = FaceSortOrder(face.type);
            const TileCoord first = TileForPoint(faceMinX, faceMinY);
            const TileCoord last = TileForPoint(faceMaxX, faceMaxY);
            tf.tx0 = first.x; tf.ty0 = first.y; tf.tx1 = last.x; tf.ty1 = last.y;
            out.push_back(std::move(tf));
        }
    };

    const std::size_t chunk = (faces.size() + threadCount - 1) / threadCount;
    for (std::size_t t = 0; t < threadCount; ++t) {
        const std::size_t begin = t * chunk;
        const std::size_t end = std::min(faces.size(), begin + chunk);
        if (begin >= end)
            break;
        threads.emplace_back(worker, t, begin, end);
    }
    for (std::thread& th : threads)
        th.join();

    std::unordered_map<std::pair<int, int>, std::vector<MapLayer>, TileCoordHash> layersByTile;
    for (const auto& vec : perThread) {
        for (const TriFace& tf : vec) {
            for (int ty = tf.ty0; ty <= tf.ty1; ++ty) {
                for (int tx = tf.tx0; tx <= tf.tx1; ++tx) {
                    std::vector<MapLayer>& layers = layersByTile[{tx, ty}];
                    MapLayer* layer = nullptr;
                    for (MapLayer& l : layers) {
                        if (l.kind == LayerKind::Fill && l.minZoom == tf.minZoom && l.zOrder == tf.zOrder
                            && l.color.r == tf.color.r && l.color.g == tf.color.g && l.color.b == tf.color.b && l.color.a == tf.color.a
                            && l.vertices.size() + tf.tri.points.size() <= 65535) {
                            layer = &l;
                            break;
                        }
                    }
                    if (layer == nullptr) {
                        MapLayer l;
                        l.kind = LayerKind::Fill;
                        l.color = tf.color;
                        l.minZoom = tf.minZoom;
                        l.zOrder = tf.zOrder;
                        layers.push_back(std::move(l));
                        layer = &layers.back();
                    }
                    const auto base = static_cast<std::uint16_t>(layer->vertices.size());
                    layer->vertices.insert(layer->vertices.end(), tf.tri.points.begin(), tf.tri.points.end());
                    layer->indices.reserve(layer->indices.size() + tf.tri.indices.size());
                    for (std::uint16_t idx : tf.tri.indices)
                        layer->indices.push_back(static_cast<std::uint16_t>(base + idx));
                }
            }
        }
    }
    return layersByTile;
}

struct FaceData {
    std::vector<MapPoint> points;
    std::uint32_t type;
};

struct SegmentCacheHeader {
    char magic[8];
    std::uint32_t count;
    float minX;
    float minY;
    float maxX;
    float maxY;
};

struct TileCacheHeader {
    char magic[8];
    float minX;
    float minY;
    float maxX;
    float maxY;
    std::uint32_t tileCount;
};

bool LoadSegmentCache(const std::filesystem::path& cachePath, std::vector<MapDecoder::SegmentData>& segments,
                      float& minX, float& minY, float& maxX, float& maxY)
{
    std::ifstream in(cachePath, std::ios::binary);
    if (!in)
        return false;
    SegmentCacheHeader h{};
    in.read(reinterpret_cast<char*>(&h), sizeof(h));
    if (!in || std::memcmp(h.magic, "N2SEGS1\0", 8) != 0)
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
    std::memcpy(h.magic, "N2SEGS1\0", 8);
    h.count = static_cast<std::uint32_t>(segments.size());
    h.minX = minX; h.minY = minY; h.maxX = maxX; h.maxY = maxY;
    out.write(reinterpret_cast<const char*>(&h), sizeof(h));
    out.write(reinterpret_cast<const char*>(segments.data()), static_cast<std::streamsize>(segments.size() * sizeof(MapDecoder::SegmentData)));
}

bool LoadTileCache(const std::filesystem::path& cachePath, std::vector<MapTile>& tiles,
                   float& minX, float& minY, float& maxX, float& maxY)
{
    std::ifstream in(cachePath, std::ios::binary);
    if (!in)
        return false;
    TileCacheHeader h{};
    in.read(reinterpret_cast<char*>(&h), sizeof(h));
    if (!in || std::memcmp(h.magic, "N2TILES1", 8) != 0)
        return false;
    tiles.clear();
    tiles.resize(h.tileCount);
    for (std::uint32_t i = 0; i < h.tileCount; ++i) {
        MapTile& t = tiles[i];
        std::uint32_t layerCount = 0;
        in.read(reinterpret_cast<char*>(&t.minX), sizeof(float));
        in.read(reinterpret_cast<char*>(&t.minY), sizeof(float));
        in.read(reinterpret_cast<char*>(&t.maxX), sizeof(float));
        in.read(reinterpret_cast<char*>(&t.maxY), sizeof(float));
        in.read(reinterpret_cast<char*>(&layerCount), sizeof(layerCount));
        if (!in)
            return false;
        t.layers.resize(layerCount);
        for (std::uint32_t li = 0; li < layerCount; ++li) {
            MapLayer& l = t.layers[li];
            std::uint32_t vCount = 0;
            std::uint32_t lvCount = 0;
            std::uint32_t iCount = 0;
            std::uint8_t kind = 0;
            in.read(reinterpret_cast<char*>(&kind), sizeof(kind));
            in.read(reinterpret_cast<char*>(&l.color.r), sizeof(float));
            in.read(reinterpret_cast<char*>(&l.color.g), sizeof(float));
            in.read(reinterpret_cast<char*>(&l.color.b), sizeof(float));
            in.read(reinterpret_cast<char*>(&l.color.a), sizeof(float));
            in.read(reinterpret_cast<char*>(&l.widthPx), sizeof(float));
            in.read(reinterpret_cast<char*>(&l.minZoom), sizeof(int));
            in.read(reinterpret_cast<char*>(&l.zOrder), sizeof(int));
            in.read(reinterpret_cast<char*>(&vCount), sizeof(vCount));
            in.read(reinterpret_cast<char*>(&lvCount), sizeof(lvCount));
            in.read(reinterpret_cast<char*>(&iCount), sizeof(iCount));
            if (!in)
                return false;
            l.kind = static_cast<LayerKind>(kind);
            l.vertices.resize(vCount);
            l.lineVertices.resize(lvCount);
            l.indices.resize(iCount);
            if (vCount > 0)
                in.read(reinterpret_cast<char*>(l.vertices.data()), static_cast<std::streamsize>(vCount * sizeof(MapPoint)));
            if (lvCount > 0)
                in.read(reinterpret_cast<char*>(l.lineVertices.data()), static_cast<std::streamsize>(lvCount * sizeof(TLineVertex)));
            if (iCount > 0)
                in.read(reinterpret_cast<char*>(l.indices.data()), static_cast<std::streamsize>(iCount * sizeof(std::uint16_t)));
            if (!in)
                return false;
        }
    }
    minX = h.minX; minY = h.minY; maxX = h.maxX; maxY = h.maxY;
    return true;
}

void SaveTileCache(const std::filesystem::path& cachePath, const std::vector<MapTile>& tiles,
                   float minX, float minY, float maxX, float maxY)
{
    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
    if (!out)
        return;
    TileCacheHeader h{};
    std::memcpy(h.magic, "N2TILES1", 8);
    h.minX = minX; h.minY = minY; h.maxX = maxX; h.maxY = maxY;
    h.tileCount = static_cast<std::uint32_t>(tiles.size());
    out.write(reinterpret_cast<const char*>(&h), sizeof(h));
    for (const MapTile& t : tiles) {
        const std::uint32_t layerCount = static_cast<std::uint32_t>(t.layers.size());
        out.write(reinterpret_cast<const char*>(&t.minX), sizeof(float));
        out.write(reinterpret_cast<const char*>(&t.minY), sizeof(float));
        out.write(reinterpret_cast<const char*>(&t.maxX), sizeof(float));
        out.write(reinterpret_cast<const char*>(&t.maxY), sizeof(float));
        out.write(reinterpret_cast<const char*>(&layerCount), sizeof(layerCount));
        for (const MapLayer& l : t.layers) {
            const std::uint8_t kind = static_cast<std::uint8_t>(l.kind);
            const std::uint32_t vCount = static_cast<std::uint32_t>(l.vertices.size());
            const std::uint32_t lvCount = static_cast<std::uint32_t>(l.lineVertices.size());
            const std::uint32_t iCount = static_cast<std::uint32_t>(l.indices.size());
            out.write(reinterpret_cast<const char*>(&kind), sizeof(kind));
            out.write(reinterpret_cast<const char*>(&l.color.r), sizeof(float));
            out.write(reinterpret_cast<const char*>(&l.color.g), sizeof(float));
            out.write(reinterpret_cast<const char*>(&l.color.b), sizeof(float));
            out.write(reinterpret_cast<const char*>(&l.color.a), sizeof(float));
            out.write(reinterpret_cast<const char*>(&l.widthPx), sizeof(float));
            out.write(reinterpret_cast<const char*>(&l.minZoom), sizeof(int));
            out.write(reinterpret_cast<const char*>(&l.zOrder), sizeof(int));
            out.write(reinterpret_cast<const char*>(&vCount), sizeof(vCount));
            out.write(reinterpret_cast<const char*>(&lvCount), sizeof(lvCount));
            out.write(reinterpret_cast<const char*>(&iCount), sizeof(iCount));
            if (vCount > 0)
                out.write(reinterpret_cast<const char*>(l.vertices.data()), static_cast<std::streamsize>(vCount * sizeof(MapPoint)));
            if (lvCount > 0)
                out.write(reinterpret_cast<const char*>(l.lineVertices.data()), static_cast<std::streamsize>(lvCount * sizeof(TLineVertex)));
            if (iCount > 0)
                out.write(reinterpret_cast<const char*>(l.indices.data()), static_cast<std::streamsize>(iCount * sizeof(std::uint16_t)));
        }
    }
}

} // namespace

bool MapDecoder::Load(const std::string& path, const std::string& ttgoBifPath) {
    tiles_.clear();
    faceLayers_.clear();
    minX_ = std::numeric_limits<float>::max();
    minY_ = std::numeric_limits<float>::max();
    maxX_ = std::numeric_limits<float>::lowest();
    maxY_ = std::numeric_limits<float>::lowest();

    std::filesystem::path dir(path);
    if (dir.empty() || !std::filesystem::exists(dir)) {
        std::cerr << "Map directory not found: " << dir << std::endl;
        return false;
    }

    const std::filesystem::path tileCachePath = dir / ".nav2_tiles_cache.bin";
    {
        std::vector<MapTile> cachedTiles;
        float cMinX = 0, cMinY = 0, cMaxX = 0, cMaxY = 0;
        if (LoadTileCache(tileCachePath, cachedTiles, cMinX, cMinY, cMaxX, cMaxY)) {
            minX_ = cMinX; minY_ = cMinY; maxX_ = cMaxX; maxY_ = cMaxY;
            std::cerr << "Loaded tile cache: " << tileCachePath << " (" << cachedTiles.size() << " tiles)" << std::endl;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                tiles_ = std::move(cachedTiles);
                dirty_.store(true);
            }
            return true;
        }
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
                faceFile.DecodeAllFaces(facesDat, facesMet);
            faces.reserve(recs.size());
            for (const nav2::TFaceRec& rec : recs) {
                if (rec.points.size() < 3 || rec.points.size() > 4096)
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
        faceLayers_ = BuildFaceLayers(faces);
        std::cerr << "Built face layers" << std::endl;
        std::vector<MapDecoder::FaceData>().swap(faces);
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

        // Try to load real quad info blocks (CData+0x356c/0x35e4) from map files.
        {
            std::error_code qec;
            auto loadBuf = [&](const char* name) -> nav2::TBytes {
                auto qp = dir / name;
                if (!std::filesystem::exists(qp, qec)) return {};
                std::ifstream qf(qp, std::ios::binary);
                if (!qf) return {};
                return nav2::TBytes((std::istreambuf_iterator<char>(qf)), std::istreambuf_iterator<char>());
            };

            nav2::TBytes mapInfoBytes = loadBuf("mapinfo.dat");
            nav2::TBytes tablesBytes = loadBuf("tables.dat");
            nav2::TBytes cnodeBytes = loadBuf("cnode.dat");
            nav2::TBytes clineBytes = loadBuf("cline.dat");

            bool nodeLoaded = false;
            const char* nodeSource = "none";
            if (!mapInfoBytes.empty() && !tablesBytes.empty()) {
                nodeLoaded = geom.Nodes().LoadNodeQuadInfoFromReadMapInfo(mapInfoBytes, tablesBytes);
                if (nodeLoaded) nodeSource = "mapinfo+tables";
            }
            if (!nodeLoaded && !mapInfoBytes.empty() && !cnodeBytes.empty()) {
                nodeLoaded = geom.Nodes().LoadNodeQuadInfoFromReadMapInfo(mapInfoBytes, cnodeBytes);
                if (nodeLoaded) nodeSource = "mapinfo+cnode";
            }
            if (!nodeLoaded && !clineBytes.empty() && !cnodeBytes.empty()) {
                nodeLoaded = geom.Nodes().LoadNodeQuadInfoFromBuffer(clineBytes, cnodeBytes);
                if (nodeLoaded) nodeSource = "cline+cnode";
            }
            if (!nodeLoaded && !cnodeBytes.empty()) {
                nodeLoaded = geom.Nodes().LoadNodeQuadInfoFromBuffer(cnodeBytes, cnodeBytes);
                if (nodeLoaded) nodeSource = "cnode+cnode";
            }
            if (!nodeLoaded && !clineBytes.empty()) {
                nodeLoaded = geom.Nodes().LoadNodeQuadInfoFromBuffer(clineBytes, clineBytes);
                if (nodeLoaded) nodeSource = "cline+cline";
            }
            if (nodeLoaded)
                std::cerr << "Loaded real node quad info from " << nodeSource << std::endl;
            else
                std::cerr << "No node quad info" << std::endl;

            // Face quad info is not required for map rendering.
        }

        segments.reserve(200000);
        std::cerr << "Decoding road segments (nodes=" << geom.NodeCount() << ")..." << std::endl;

        // Iterate node ranges via CQuadTree/CAreaResolver when the real
        // node quad info (CData+0x356c) is loaded. Otherwise fall back to
        // direct node iteration.
        const std::uint32_t nodeCount = static_cast<std::uint32_t>(geom.NodeCount());

        auto processSegment = [&](const nav2::TRoadSegment& seg) {
            if (seg.ferry)
                return;
            auto pushEdge = [&](double ax, double ay, double bx, double by) {
                const float x0 = static_cast<float>(ax);
                const float y0 = static_cast<float>(ay);
                const float x1 = static_cast<float>(bx);
                const float y1 = static_cast<float>(by);
                if (x0 < -180.0f || x0 > 180.0f || x1 < -180.0f || x1 > 180.0f
                    || y0 < -90.0f || y0 > 90.0f || y1 < -90.0f || y1 > 90.0f) {
                    return;
                }
                minX_ = std::min(minX_, std::min(x0, x1));
                minY_ = std::min(minY_, std::min(y0, y1));
                maxX_ = std::max(maxX_, std::max(x0, x1));
                maxY_ = std::max(maxY_, std::max(y0, y1));
                segments.push_back({x0, y0, x1, y1,
                                    static_cast<std::uint8_t>(seg.roadClass),
                                    static_cast<std::uint8_t>((seg.rawClassCode >> 4) & 0xfu),
                                    static_cast<std::uint8_t>(seg.subClass),
                                    seg.fromNode,
                                    seg.toNode});
            };

            if (seg.shapePoints.empty()) {
                pushEdge(seg.from.longitude, seg.from.latitude, seg.to.longitude, seg.to.latitude);
            } else {
                double px = seg.from.longitude;
                double py = seg.from.latitude;
                for (const auto& sp : seg.shapePoints) {
                    pushEdge(px, py, sp.longitude, sp.latitude);
                    px = sp.longitude;
                    py = sp.latitude;
                }
                pushEdge(px, py, seg.to.longitude, seg.to.latitude);
            }
        };

        const nav2::TQuadInfo& realQi = geom.Nodes().NodeQuadInfo();
        const bool hasRealNodeQuad = realQi.bitsPerRecord != 0 && realQi.levelCount[0] != 0;
        if (hasRealNodeQuad) {
            nav2::TBytes const* qdata = &geom.Nodes().NodeQuadData();
            std::uint32_t qBaseBit = geom.Nodes().NodeQuadBaseBit();
            const int nodeBitCount = geom.Nodes().NodeQuadBitCount();
            nav2::TQuadInfo const* faceQi = (geom.Nodes().FaceQuadInfo().bitsPerRecord != 0) ? &geom.Nodes().FaceQuadInfo() : nullptr;
            nav2::TBytes const* faceData = (faceQi && !geom.Nodes().FaceQuadData().empty()) ? &geom.Nodes().FaceQuadData() : nullptr;
            if (!faceData)
                faceQi = nullptr;
            std::uint32_t faceBase = geom.Nodes().FaceQuadBaseBit();

            std::vector<nav2::TRoadSegment> segs;
            for (int level = 0; level < 6; ++level) {
                if (realQi.levelCount[level] == 0)
                    continue;
                nav2::CAreaResolver resolver;
                resolver.Init(&realQi, qdata, qBaseBit, level, nodeBitCount, faceQi, faceData, faceBase, 0, 0);
                resolver.GetFirstQuad(0, 3, realQi.rectLeft, realQi.rectTop, realQi.rectRight, realQi.rectBottom);

                std::int32_t qNodeStart = 0;
                std::int32_t qNodeCount = 0;
                std::int32_t qLeft = 0;
                std::int32_t qTop = 0;
                std::int32_t qRight = 0;
                std::int32_t qBottom = 0;
                while (resolver.GetNextQuad(qNodeStart, qNodeCount, qLeft, qTop, qRight, qBottom)) {
                    const std::uint32_t start = static_cast<std::uint32_t>(std::max(0, qNodeStart));
                    const std::uint32_t end = std::min(nodeCount, start + static_cast<std::uint32_t>(std::max(0, qNodeCount)));
                    for (std::uint32_t nodeId = start; nodeId < end; ++nodeId) {
                        if (!geom.GetNodeSegments(nodeId, segs))
                            continue;
                        for (const nav2::TRoadSegment& seg : segs) {
                            if (nodeId != std::min(seg.fromNode, seg.toNode))
                                continue;
                            processSegment(seg);
                        }
                    }
                }
            }
        }

        SaveSegmentCache(cachePath, segments, minX_, minY_, maxX_, maxY_);
        std::cerr << "Saved segment cache: " << cachePath << " (" << segments.size() << " segments)" << std::endl;
    }

    BuildTiles(std::move(segments), true);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        SaveTileCache(tileCachePath, tiles_, minX_, minY_, maxX_, maxY_);
        std::cerr << "Saved tile cache: " << tileCachePath << " (" << tiles_.size() << " tiles)" << std::endl;
    }
    return true;
}

void MapDecoder::BuildTiles(std::vector<MapDecoder::SegmentData> segments,
                            bool takeFaceLayers) {
    std::vector<MapTile> tiles;
    if (segments.empty() || !(minX_ <= maxX_ && minY_ <= maxY_)) {
        std::lock_guard<std::mutex> lock(mutex_);
        tiles_ = std::move(tiles);
        dirty_.store(true);
        return;
    }

    TileCoord minTile = TileForPoint(minX_, minY_);
    TileCoord maxTile = TileForPoint(maxX_, maxY_);
    if (takeFaceLayers) {
        for (auto const& entry : faceLayers_) {
            minTile.x = std::min(minTile.x, entry.first.first);
            minTile.y = std::min(minTile.y, entry.first.second);
            maxTile.x = std::max(maxTile.x, entry.first.first);
            maxTile.y = std::max(maxTile.y, entry.first.second);
        }
    }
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
            if (takeFaceLayers) {
                auto it = faceLayers_.find({tx, ty});
                if (it != faceLayers_.end())
                    tile.layers = std::move(it->second);
            }
        }
    }

    // Consecutive segments are merged into chains so the rendered ribbon
    // keeps a single offset at shared endpoints.
    std::vector<TRoadChain> chains = BuildRoadChains(segments);
    std::vector<MapDecoder::SegmentData>().swap(segments);
    for (const TRoadChain& chain : chains) {
        const std::size_t edgeCount = chain.points.size() - 1;
        if (edgeCount == 0)
            continue;
        float const halfWidth = chain.style.widthPx * 0.5f;
        for (std::size_t i = 0; i < edgeCount; ++i) {
            float const dx = chain.points[i + 1].x - chain.points[i].x;
            float const dy = chain.points[i + 1].y - chain.points[i].y;
            float const len = std::hypot(dx, dy);
            if (len < 1e-9f)
                continue;
            float const nx = -dy / len;
            float const ny = dx / len;
            MapPoint const off{nx * halfWidth, ny * halfWidth};
            float const mx = (chain.points[i].x + chain.points[i + 1].x) * 0.5f;
            float const my = (chain.points[i].y + chain.points[i + 1].y) * 0.5f;
            TileCoord tc = TileForPoint(mx, my);
            if (tc.x < minTile.x || tc.x > maxTile.x || tc.y < minTile.y || tc.y > maxTile.y)
                continue;
            MapTile& tile = tiles[FlatTileIndex(tc.x, tc.y, minTile.x, minTile.y, tilesX)];
            AddLineChainEdge(tile.layers, chain.points[i], chain.points[i + 1],
                             off, off, chain.style);
        }
    }
    std::vector<TRoadChain>().swap(chains);

    if (takeFaceLayers) {
        std::unordered_map<std::pair<int, int>, std::vector<MapLayer>, TileCoordHash>().swap(faceLayers_);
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

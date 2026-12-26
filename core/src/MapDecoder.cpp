#include "core/MapDecoder.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>

#include "nav2/CMapGeometry.hpp"
#include "nav2/CData.hpp"
#include "nav2/CMetaFile.hpp"
#include "nav2/TBytes.hpp"
#include "nav2/CDRMFileProvider.hpp"
#include "nav2/CDRM.hpp"
#include "nav2/CRSA.hpp"
#include <openssl/evp.h>

namespace core {
namespace {

nav2::TBytes ReadBytes(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return {};
    return nav2::TBytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

namespace {

class TNullCallbacks final : public nav2::TDRMCallbacks {
public:
    int ReadFile(char const*, char const*, unsigned char*, int&) override { return -1; }
    int Open(char const*, std::uintptr_t&, int&) override { return -1; }
    int Read(std::uintptr_t, int, void*, int) override { return -1; }
    int Close(std::uintptr_t&) override { return -1; }
};


nav2::TBytes TryExtractFromDct(const std::filesystem::path& metaPath,
                               const nav2::TBytes& encrypted,
                               const std::vector<std::uint8_t>& dctBytes)
{
    if (dctBytes.size() < 132) return {};

    TNullCallbacks cb;
    nav2::CDRM drm(cb);

    const std::string metaName = metaPath.filename().string();

    // Try RSA-decrypting the DCT block with all known public keys.
    for (int type = 0; type < 2; ++type) {
        for (unsigned int idx = 0; idx < 25; ++idx) {
            nav2::TRSAPublicKey pk;
            if (!drm.GetPublicKey(pk, type == 0 ? nav2::CDRM::TPublicKeyType::kCertificate
                                                : nav2::CDRM::TPublicKeyType::kDevice, idx))
                continue;
            nav2::CRSA rsa;
            if (!rsa.SetPublicKey(pk)) continue;

            nav2::TCertificateData cert;
            std::memcpy(&cert.header, dctBytes.data(), 4);
            // PublicDecrypt tries PKCS1 then NO_PADDING.
            if (!rsa.PublicDecrypt(const_cast<unsigned char*>(dctBytes.data() + 4),
                                   static_cast<unsigned int>(dctBytes.size() - 4),
                                   cert.decrypted.data(),
                                   static_cast<unsigned int>(cert.decrypted.size())))
                continue;

            // Try candidate codes (empty and common variants).
            std::vector<nav2::TDRMCode> codes;
            codes.push_back(nav2::TDRMCode{});
            for (const char* s : {"", "AAAAAAAAAA", "0000000000"}) {
                nav2::TDRMCode c{};
                std::size_t n = std::strlen(s);
                if (n > nav2::TDRMCode::kDataSize) n = nav2::TDRMCode::kDataSize;
                std::memcpy(c.data.data(), s, n);
                c.length = static_cast<std::uint32_t>(n);
                codes.push_back(c);
            }

            for (const auto& code : codes) {
                unsigned char keyBuf[16] = {};
                // Compute key even if digest check would fail: XOR keyMaterial with MD5(name+code).
                // We inline the derivation so we can try the key regardless of digest.
                unsigned char digest[16] = {};
                {
                    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
                    EVP_DigestInit_ex(ctx, EVP_md5(), nullptr);
                    if (!metaName.empty())
                        EVP_DigestUpdate(ctx, metaName.data(), metaName.size());
                    if (code.length > 0)
                        EVP_DigestUpdate(ctx, code.data.data(), code.length);
                    unsigned int dl = 0;
                    EVP_DigestFinal_ex(ctx, digest, &dl);
                    EVP_MD_CTX_free(ctx);
                }
                for (int i = 0; i < 16; ++i)
                    keyBuf[i] = static_cast<unsigned char>(digest[i] ^ cert.keyMaterial()[i]);

                nav2::CMetaFile::TCode metaCode{};
                std::memcpy(metaCode.data(), keyBuf, 16);
                nav2::TBytes dec = nav2::CMetaFile::Decode(encrypted, metaCode);
                if (dec.size() < 16) continue;
                // Cheap plausibility check: first fields are small integers in a valid meta.
                auto u32le = [&](size_t o) -> std::uint32_t {
                    return static_cast<std::uint32_t>(dec[o]) |
                           (static_cast<std::uint32_t>(dec[o+1]) << 8) |
                           (static_cast<std::uint32_t>(dec[o+2]) << 16) |
                           (static_cast<std::uint32_t>(dec[o+3]) << 24);
                };
                if (u32le(0) < 256 && u32le(4) < 256 && u32le(8) < 256 && u32le(12) < 256) {
                    return dec;
                }
            }
        }
    }
    return {};
}

} // namespace

nav2::TBytes LoadMeta(const std::filesystem::path& dir) {
    // Try already-decrypted files.
    for (const auto& name : {"meta.dec", "map.meta.dec"}) {
        std::filesystem::path p = dir / name;
        if (std::filesystem::exists(p)) return ReadBytes(p);
    }
    // Try external dec file.
    if (const char* env = std::getenv("NAV2_META_DEC")) {
        std::filesystem::path p(env);
        if (std::filesystem::exists(p)) return ReadBytes(p);
    }

    // Find .meta file.
    std::filesystem::path metaPath;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (!e.is_regular_file()) continue;
        std::string name = e.path().filename().string();
        if (name.size() > 5 && name.substr(name.size() - 5) == ".meta") {
            metaPath = e.path();
            break;
        }
    }
    if (metaPath.empty()) return {};

    nav2::TBytes encrypted = ReadBytes(metaPath);
    if (encrypted.empty()) return {};

    // Require DCT file to be present in the map directory.
    bool hasDct = false;
    std::filesystem::path dctPath;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (!e.is_regular_file()) continue;
        std::string name = e.path().filename().string();
        if (name.size() >= 4 && name.substr(name.size() - 4) == ".dct") {
            hasDct = true;
            dctPath = e.path();
            break;
        }
    }
    if (!hasDct) {
        std::cerr << "Missing .dct file in map directory: " << dir << std::endl;
        return {};
    }

    // Extract key from DCT and decrypt meta.
    std::vector<std::uint8_t> dctBytes = ReadBytes(dctPath);
    nav2::TBytes dec = TryExtractFromDct(metaPath, encrypted, dctBytes);
    if (!dec.empty()) return dec;
    if (!dec.empty()) return dec;

    // Try DRM provider as secondary path.
    {
        nav2::CDRMFileProvider drm;
        if (drm.Open(metaPath)) {
            if (drm.Info() != nullptr) {
                nav2::CMetaFile::TCode code{};
                std::memcpy(code.data(), drm.Info()->key, code.size());
                nav2::TBytes dec2 = nav2::CMetaFile::Decode(encrypted, code);
                if (!dec2.empty()) return dec2;
            }
        }
    }

    std::cerr << "Could not decrypt meta using DCT: " << dctPath << std::endl;
    return {};
}

} // namespace

bool MapDecoder::Load(const std::string& path) {
    polylines_.clear();
    minX_ = std::numeric_limits<float>::max();
    minY_ = std::numeric_limits<float>::max();
    maxX_ = std::numeric_limits<float>::lowest();
    maxY_ = std::numeric_limits<float>::lowest();

    std::filesystem::path dir(path);
    if (path.empty()) {
        // Default map path.
        const char* env = std::getenv("NAV2_MAP_DIR");
        if (env) dir = env;
        else dir = "/home/oscar/Development/github/tt/maps/Iberia_1170_13175";
    }

    if (!std::filesystem::exists(dir)) {
        std::cerr << "Map directory not found: " << dir << std::endl;
        // Fallback sample line.
        MapPolyline line;
        line.points.push_back(MapPoint{-0.5f, -0.2f});
        line.points.push_back(MapPoint{0.6f, 0.4f});
        polylines_.push_back(line);
        minX_ = -0.5f; minY_ = -0.2f; maxX_ = 0.6f; maxY_ = 0.4f;
        return false;
    }

    nav2::TBytes cnode = ReadBytes(dir / "cnode.dat");
    nav2::TBytes cline = ReadBytes(dir / "cline.dat");
    nav2::TBytes meta = LoadMeta(dir);
    if (cnode.empty() || cline.empty() || meta.empty()) {
        std::cerr << "Failed to load map files from: " << dir << std::endl;
        std::cerr << "cnode=" << cnode.size() << " cline=" << cline.size() << " meta=" << meta.size() << std::endl;
        return false;
    }

    nav2::CMapGeometry geom(std::move(meta), std::move(cnode), std::move(cline));
    if (!geom.Valid()) {
        std::cerr << "Invalid map geometry" << std::endl;
        return false;
    }

    const std::size_t maxSegments = 200000;
    std::size_t count = 0;
    geom.ForEachSegment([&](const nav2::TRoadSegment& seg) {
        MapPolyline line;
        line.points.push_back(MapPoint{static_cast<float>(seg.from.longitude), static_cast<float>(seg.from.latitude)});
        line.points.push_back(MapPoint{static_cast<float>(seg.to.longitude), static_cast<float>(seg.to.latitude)});
        for (const auto& p : line.points) {
            minX_ = std::min(minX_, p.x);
            minY_ = std::min(minY_, p.y);
            maxX_ = std::max(maxX_, p.x);
            maxY_ = std::max(maxY_, p.y);
        }
        polylines_.push_back(std::move(line));
        ++count;
        return count < maxSegments;
    });

    std::cerr << "Loaded segments: " << polylines_.size() << std::endl;
    std::cerr << "Bounds: lon [" << minX_ << ", " << maxX_ << "] lat [" << minY_ << ", " << maxY_ << "]" << std::endl;
    return !polylines_.empty();
}

} // namespace core

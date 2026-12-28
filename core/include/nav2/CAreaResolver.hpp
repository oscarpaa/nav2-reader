#pragma once

#include <cstdint>
#include <vector>
#include "TBytes.hpp"
#include "CQuadTree.hpp"

namespace nav2 {

/// Area/quad resolver used by the original map renderer to select quads/nodes.
class CAreaResolver {
public:
    struct TQuadEntry {
        std::int32_t left = 0;      // +0x00
        std::int32_t top = 0;       // +0x04
        std::int32_t right = 0;     // +0x08
        std::int32_t bottom = 0;    // +0x0c
        std::uint32_t nodeStart = 0; // +0x10
        std::uint8_t nodeCount = 0;  // +0x14
        std::uint8_t faceType = 0;   // +0x15
        std::uint8_t pad[2] = {};    // +0x16
    };

    CAreaResolver() = default;

    void Init(TQuadInfo const* nodeQuadInfo, TBytes const* nodeQuadData,
              std::uint32_t nodeQuadBaseBit, int nodeLevel, int nodeBitCount,
              TQuadInfo const* faceQuadInfo = nullptr, TBytes const* faceQuadData = nullptr,
              std::uint32_t faceQuadBaseBit = 0, int faceLevel = 0, int faceBitCount = 0);

    void GetFirstQuad(std::uint32_t onScreenFlags, int quadType,
                      std::int32_t left, std::int32_t top,
                      std::int32_t right, std::int32_t bottom);
    bool GetNextQuad(std::int32_t& outNodeStart, std::int32_t& outNodeCount,
                     std::int32_t& outLeft, std::int32_t& outTop,
                     std::int32_t& outRight, std::int32_t& outBottom);

    std::vector<TQuadEntry> const& Quads() const { return quads_; }
    void Reset();

private:
    void BuildNodeQuads(std::int32_t left, std::int32_t top,
                        std::int32_t right, std::int32_t bottom, int mode);
    void BuildFaceQuads(std::int32_t left, std::int32_t top,
                        std::int32_t right, std::int32_t bottom, int mode);

    CQuadTree nodeTree_;
    CQuadTree faceTree_;
    TQuadInfo const* nodeQuadInfo_ = nullptr;
    TBytes const* nodeQuadData_ = nullptr;
    std::uint32_t nodeQuadBaseBit_ = 0;
    int nodeLevel_ = 0;
    int nodeBitCount_ = 0;

    TQuadInfo const* faceQuadInfo_ = nullptr;
    TBytes const* faceQuadData_ = nullptr;
    std::uint32_t faceQuadBaseBit_ = 0;
    int faceLevel_ = 0;
    int faceBitCount_ = 0;

    std::vector<TQuadEntry> quads_;
    std::size_t quadIndex_ = 0;
    bool active_ = false;
};

} // namespace nav2

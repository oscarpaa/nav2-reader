#pragma once

#include <cstdint>
#include <vector>
#include "TBytes.hpp"

namespace nav2 {

struct TQuadRecord {
    std::int32_t index = 0;      // +0x00
    std::uint32_t nodeStart = 0;  // +0x04
    std::uint32_t nodeCount = 0;  // +0x08
    std::int32_t childFlag = 0;   // +0x0c (0=leaf, 1/2=split)
    std::int32_t splitPos = 0;    // +0x10
    std::uint32_t sortPos = 0;    // +0x14 (used as extra in some cases)
    std::int32_t left = 0;        // +0x18
    std::int32_t top = 0;         // +0x1c
    std::int32_t right = 0;       // +0x20
    std::int32_t bottom = 0;      // +0x24
};

struct TQuadInfo {
    // 0x74-byte block as stored in CData (0x356c node, 0x35e4 face).
    std::uint32_t field00 = 0;       // +0x00
    std::uint32_t levelStart[6]{};   // +0x04..+0x18
    std::uint32_t levelCount[6]{};   // +0x1c..+0x30
    std::uint32_t field34 = 0;       // +0x34
    std::int32_t rectLeft = 0;       // +0x38
    std::int32_t rectTop = 0;        // +0x3c
    std::int32_t rectRight = 0;      // +0x40
    std::int32_t rectBottom = 0;     // +0x44
    std::uint32_t baseNodeCount = 0; // +0x48
    std::uint32_t baseSortPos = 0;   // +0x4c
    std::uint32_t manyBitsB0 = 1;    // +0x50
    std::uint32_t manyBitsB1 = 0;    // +0x54
    std::uint32_t manyBitsA0 = 0;    // +0x58
    std::uint32_t manyBitsA1 = 0;    // +0x5c
    std::uint32_t bitsPerRecord = 0; // +0x60
    std::uint32_t field64 = 0;       // +0x64
    std::uint32_t field68 = 0;       // +0x68
    std::uint32_t field6c = 0;       // +0x6c
    std::uint32_t field70 = 0;       // +0x70
};

class CBitReader32;

/// Quad tree reader used by the original area/face iteration.
class CQuadTree {
public:
    CQuadTree() = default;
    ~CQuadTree();

    CQuadTree(CQuadTree const&) = delete;
    CQuadTree& operator=(CQuadTree const&) = delete;

    int Construct(TQuadInfo const* info, TBytes const* data,
                  std::uint32_t bitOffset, int level, int bitCount);
    void Reset();
    void FindStart(std::int32_t left, std::int32_t top,
                   std::int32_t right, std::int32_t bottom);
    bool FindNext(TQuadRecord& out, int mode);

private:
    struct TStackEntry {
        std::int32_t index = 0;
        std::int32_t left = 0;
        std::int32_t top = 0;
        std::int32_t right = 0;
        std::int32_t bottom = 0;
    };

    bool GetQuad(TQuadRecord& out, std::int32_t index, int mode);
    void PushSplit(TQuadRecord const& rec, std::int32_t left, std::int32_t top,
                   std::int32_t right, std::int32_t bottom);

    TQuadInfo const* info_ = nullptr; // +0x04
    TBytes const* data_ = nullptr;    // +0x08 (replaces CGameFileCache)
    std::uint32_t bitBase_ = 0;       // +0x0c
    std::uint32_t levelStart_ = 0;    // +0x10
    int bitCount_ = 0;                // +0x14
    std::vector<TStackEntry> stack_;
    std::size_t stackTop_ = 0;

    std::int32_t clipLeft_ = 0;
    std::int32_t clipTop_ = 0;
    std::int32_t clipRight_ = 0;
    std::int32_t clipBottom_ = 0;

    std::uint32_t manyBitsA_ = 0; // +0x540
    std::uint32_t manyBitsB_ = 0; // +0x544
};

} // namespace nav2

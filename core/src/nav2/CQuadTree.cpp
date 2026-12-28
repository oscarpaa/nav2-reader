#include "nav2/CQuadTree.hpp"

#include <cstdlib>
#include <cstring>
#include "nav2/CBitReader32.hpp"

namespace nav2 {

namespace {

std::uint32_t DetermineManyBitsCode(std::uint32_t const* values, int count)
{
    std::uint32_t code = 0;
    for (int i = count - 1; i >= 0; --i)
        code = (values[i] & 0x3fu) + code * 0x40u;
    return code;
}

void ManyBitsOnce(CBitReader32& reader, std::uint32_t* out, std::uint32_t code, int count)
{
    for (int i = 0; i < count; ++i) {
        std::uint32_t const width = code & 0x3fu;
        if (width == 0)
            out[i] = 0u;
        else if (width > 32)
            out[i] = 0u;
        else
            out[i] = static_cast<std::uint32_t>(reader.NextBits(width));
        code >>= 6;
    }
}

} // namespace

CQuadTree::~CQuadTree()
{
    Reset();
}

void CQuadTree::Reset()
{
    stack_.clear();
    stackTop_ = 0;
}

int CQuadTree::Construct(TQuadInfo const* info, TBytes const* data,
                         std::uint32_t bitOffset, int level, int bitCount)
{
    info_ = info;
    bitCount_ = bitCount;
    data_ = data;
    bitBase_ = bitOffset;
    stack_.clear();
    stackTop_ = 0;
    if (!info_ || !data_)
        return -1;

    levelStart_ = info_->levelStart[level];
    std::uint32_t const levelCount = info_->levelCount[level];
    stack_.assign(levelCount * 2 + 8, TStackEntry{});

    std::uint32_t aValues[2] = {info_->manyBitsA0, info_->manyBitsA1};
    manyBitsA_ = DetermineManyBitsCode(aValues, 2);

    std::uint32_t bValues[3] = {1u, info_->manyBitsB0, info_->manyBitsB1};
    manyBitsB_ = DetermineManyBitsCode(bValues, 3);
    return 0;
}

void CQuadTree::FindStart(std::int32_t left, std::int32_t top,
                          std::int32_t right, std::int32_t bottom)
{
    stackTop_ = 0;
    clipLeft_ = left;
    clipTop_ = top;
    clipRight_ = right;
    clipBottom_ = bottom;
    if (stack_.empty())
        return;
    TStackEntry& e = stack_[stackTop_++];
    e.index = static_cast<std::int32_t>(levelStart_);
    e.left = info_->rectLeft;
    e.top = info_->rectTop;
    e.right = info_->rectRight;
    e.bottom = info_->rectBottom;
}

void CQuadTree::PushSplit(TQuadRecord const& rec, std::int32_t left, std::int32_t top,
                          std::int32_t right, std::int32_t bottom)
{
    if (stackTop_ + 2 > stack_.size())
        stack_.resize(stackTop_ + 2);
    if (rec.childFlag == 1) {
        TStackEntry& a = stack_[stackTop_++];
        a.index = rec.sortPos;
        a.left = left;
        a.top = top;
        a.right = right;
        a.bottom = rec.splitPos;
        TStackEntry& b = stack_[stackTop_++];
        b.index = rec.sortPos + 1;
        b.left = left;
        b.top = rec.splitPos;
        b.right = right;
        b.bottom = bottom;
    } else {
        TStackEntry& a = stack_[stackTop_++];
        a.index = rec.sortPos;
        a.left = left;
        a.top = top;
        a.right = rec.splitPos;
        a.bottom = bottom;
        TStackEntry& b = stack_[stackTop_++];
        b.index = rec.sortPos + 1;
        b.left = rec.splitPos;
        b.top = top;
        b.right = right;
        b.bottom = bottom;
    }
}

bool CQuadTree::GetQuad(TQuadRecord& out, std::int32_t index, int mode)
{
    if (!info_ || !data_ || info_->bitsPerRecord == 0)
        return false;
    std::uint64_t const recordBitPos =
        static_cast<std::uint64_t>(info_->bitsPerRecord) * static_cast<std::uint64_t>(index);
    std::size_t const byteOffset = static_cast<std::size_t>(bitBase_)
        + static_cast<std::size_t>(recordBitPos >> 3);
    if (byteOffset >= data_->size())
        return false;
    CBitReader32 reader(data_->data(), data_->size(), byteOffset,
                        static_cast<std::size_t>(recordBitPos & 7));
    out = TQuadRecord{};
    out.index = index;
    std::uint32_t const isInternal = static_cast<std::uint32_t>(reader.NextBits(1));
    out.childFlag = isInternal ? 1 : 0;
    if (out.childFlag == 0) {
        std::uint32_t vals[2] = {};
        ManyBitsOnce(reader, vals, manyBitsA_, 2);
        out.nodeStart = vals[0];
        out.nodeCount = vals[1] + info_->baseNodeCount;
        if (mode != 0)
            out.sortPos = static_cast<std::uint32_t>(reader.NextBits(bitCount_));
    } else {
        std::uint32_t vals[3] = {};
        ManyBitsOnce(reader, vals, manyBitsB_, 3);
        out.childFlag = static_cast<std::int32_t>(vals[0] + 1);
        out.splitPos = static_cast<std::int32_t>(vals[1] + info_->baseSortPos);
        out.sortPos = vals[2];
    }
    return true;
}

bool CQuadTree::FindNext(TQuadRecord& out, int mode)
{
    while (stackTop_ > 0) {
        TStackEntry e = stack_[--stackTop_];
        // Rect intersection test (same as original)
        if (clipLeft_ >= clipRight_ || clipTop_ >= clipBottom_)
            continue;
        if (e.right <= clipLeft_ || e.bottom <= clipTop_ || e.left >= clipRight_ || e.top >= clipBottom_)
            continue;
        if (!GetQuad(out, e.index, mode))
            continue;
        if (out.childFlag == 0) {
            out.left = e.left;
            out.top = e.top;
            out.right = e.right;
            out.bottom = e.bottom;
            return true;
        }
        PushSplit(out, e.left, e.top, e.right, e.bottom);
    }
    return false;
}

} // namespace nav2

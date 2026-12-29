// CFaceFile.hpp - reader for faces.dat.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "nav2/CHuffman.hpp"
#include "nav2/TBytes.hpp"

namespace nav2 {

/// Header record stored in a faces.dat file.
struct TFaceHeader {
    static constexpr std::size_t kSize = 0x74;
    static constexpr std::size_t kWordCount = kSize / 4;

    std::array<std::uint32_t, kWordCount> words{};
};

/// Metadata parsed from a faces.met file.
struct TFaceMetInfo {
    std::uint32_t version = 0;
    std::uint8_t flag = 0;
    std::string sourceName;
    std::uint64_t field08 = 0;
    std::uint32_t field64c = 0;
    std::uint32_t field650 = 0;
    std::uint32_t field594 = 0;
    std::vector<CHuffmanTree> trees;
    std::vector<std::uint32_t> tailWords;
    // Tail fields (when 0x383c flag is not set): 0x3910,0x3914,0x3918,0x391c,0x788,0x78c,0x790,0x794,0x3924
    std::uint32_t tail3910 = 0;
    std::uint32_t tail3914 = 0;
    std::uint32_t tail3918 = 0;
    std::uint32_t tail391c = 0;
    std::uint32_t tail788 = 0;
    std::uint32_t tail78c = 0;
    std::uint32_t tail790 = 0;
    std::uint32_t tail794 = 0;
    std::uint32_t tail3924 = 0;
    bool valid = false;
};

/// Decoded face record.
struct TFaceRec {
    std::uint32_t type = 0;
    std::uint32_t pointCount = 0;
    std::int32_t x = 0;
    std::int32_t y = 0;
    std::vector<std::pair<std::int32_t, std::int32_t>> points;
};

/// Per-quad coordinate bounds used by face record decoding (version > 760).
struct TFaceQuadBounds {
    std::int32_t minX = 0;
    std::int32_t minY = 0;
    std::int32_t maxX = 0;
    std::int32_t maxY = 0;
    bool valid = false;
};

/// Parsed contents of a faces.dat file.
class CFaceFile {
public:
    static CFaceFile FromBuffer(TBytes const& data);
    static CFaceFile FromFile(std::string const& path);
    static TFaceMetInfo ParseMet(TBytes const& data);
    static TFaceMetInfo ParseMetFile(std::string const& path);
    static std::vector<TFaceRec> DecodeRecords(TBytes const& dat, TFaceMetInfo const& met,
                                               std::size_t byteOffset, std::size_t maxRecords = 16);
    std::vector<TFaceRec> DecodeAllFaces(TBytes const& dat, TFaceMetInfo const& met,
                                        std::vector<TFaceQuadBounds> const* quadBounds = nullptr) const;

    bool Valid() const { return valid_; }
    std::uint32_t Version() const { return version_; }
    std::uint32_t RecordsStartOffset() const { return recordsStartOffset_; }
    std::uint32_t DataOffset() const { return dataOffset_; }
    TFaceHeader const& Header() const { return header_; }
    std::vector<std::uint32_t> const& IndexWords() const { return indexWords_; }
    std::vector<std::uint32_t> const& PrefixTable() const { return prefixTable_; }
    std::uint32_t IndexCount() const { return indexCount_; }
    std::vector<std::uint32_t> const& IndexA() const { return indexA_; }
    std::vector<std::uint32_t> const& IndexB() const { return indexB_; }

private:
    bool valid_ = false;
    std::uint32_t version_ = 0;
    std::uint32_t recordsStartOffset_ = 0;
    std::uint32_t dataOffset_ = 0;
    TFaceHeader header_{};
    std::vector<std::uint32_t> indexWords_;
    std::vector<std::uint32_t> prefixTable_;
    std::uint32_t indexCount_ = 0;
    std::vector<std::uint32_t> indexA_;
    std::vector<std::uint32_t> indexB_;
};

} // namespace nav2

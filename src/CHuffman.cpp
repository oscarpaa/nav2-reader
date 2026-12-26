// CHuffman.cpp - Huffman trees and dictionary decoding for Nav2 maps.
#include "nav2/CHuffman.hpp"

#include <stdexcept>

#include "nav2/COsalText.hpp"

namespace nav2 {

CHuffmanTree CHuffmanTree::FromBlob(std::uint8_t const* blob, std::size_t size,
                                    std::uint32_t symbolBase, unsigned leafBits)
{
    CBitReader32 reader(blob, size);
    CHuffmanTree tree;
    tree.root_ = ParseSubtree(reader, tree.nodes_, symbolBase, leafBits);
    return tree;
}

int CHuffmanTree::ParseSubtree(CBitReader32& reader,
                               std::vector<THuffmanNode>& nodes,
                               std::uint32_t symbolBase,
                               unsigned leafBits)
{
    int const index = static_cast<int>(nodes.size());
    nodes.emplace_back();

    if (reader.NextBits(1) == 0) {
        THuffmanNode node;
        node.leaf = true;
        node.symbol = symbolBase + reader.NextBits(leafBits);
        nodes[static_cast<std::size_t>(index)] = node;
    } else {
        int const first = ParseSubtree(reader, nodes, symbolBase, leafBits);
        int const second = ParseSubtree(reader, nodes, symbolBase, leafBits);
        THuffmanNode node;
        node.leaf = false;
        node.first = first;
        node.second = second;
        nodes[static_cast<std::size_t>(index)] = node;
    }
    return index;
}

std::uint32_t CHuffmanTree::Decode(CBitReader32& reader) const
{
    if (root_ < 0)
        throw std::runtime_error("CHuffmanTree::Decode on an empty tree");

    int index = root_;
    while (!nodes_[static_cast<std::size_t>(index)].leaf) {
        THuffmanNode const& node = nodes_[static_cast<std::size_t>(index)];
        index = reader.NextBits(1) == 1 ? node.first : node.second;
        if (index < 0)
            throw std::runtime_error("CHuffmanTree::Decode: corrupt node");
    }
    return nodes_[static_cast<std::size_t>(index)].symbol;
}

CDictionaryDecoder CDictionaryDecoder::FromBuffer(std::uint8_t const* data,
                                                  std::size_t size,
                                                  std::size_t* consumed)
{
    CDictionaryDecoder dictionary;
    if (consumed)
        *consumed = 0;
    if (!data || size < 16)
        return dictionary;
    // Bytes 1 and 2 of the header are a fixed magic (0x010100 as a word).
    if (data[0] != 1 || data[1] != 1)
        return dictionary;
    dictionary.countBits_ = data[2];
    dictionary.symbolBits_ = data[3];
    dictionary.symbolBase_ = U32Le(data + 4);
    dictionary.symbolCount_ = U32Le(data + 8);
    std::uint32_t const compressed = U32Le(data + 0xc);
    if (dictionary.countBits_ == 0 || dictionary.countBits_ > 32
        || dictionary.symbolBits_ > 32) {
        return dictionary;
    }
    if (size < 16u + compressed)
        return dictionary;

    // The bit stream starts `countBits` bits into the blob
    // (the blob pointer is 4-byte aligned, so its address bits add nothing).
    CBitReader32 reader(data + 0x10, size - 0x10, 0, dictionary.countBits_);
    std::uint32_t const entryCount = reader.NextBits(dictionary.countBits_);
    dictionary.entries_.resize(entryCount);
    dictionary.symbols_.resize(dictionary.symbolCount_);
    std::uint32_t written = 0;
    for (TEntry& entry : dictionary.entries_) {
        std::uint32_t const count = reader.NextBits(dictionary.countBits_);
        entry.offset = written;
        entry.count = count;
        if (written + count > dictionary.symbolCount_)
            return CDictionaryDecoder();
        for (std::uint32_t i = 0; i < count; ++i)
            dictionary.symbols_[written + i] = reader.NextBits(dictionary.symbolBits_);
        written += count;
    }
    dictionary.valid_ = true;
    if (consumed)
        *consumed = 16u + compressed;
    return dictionary;
}

std::vector<std::uint32_t> CDictionaryDecoder::Decode(std::uint32_t code) const
{
    if (!valid_)
        return {};
    if (code < symbolBase_)
        return {code};
    std::uint32_t const index = code - symbolBase_;
    if (index >= entries_.size())
        return {};
    TEntry const& entry = entries_[index];
    return std::vector<std::uint32_t>(symbols_.begin() + entry.offset,
                                      symbols_.begin() + entry.offset + entry.count);
}

std::vector<std::uint32_t> DecodeHuffmanString(CBitReader32& reader,
                                              CHuffmanTree const& tree,
                                              CDictionaryDecoder const* dictionary,
                                              std::size_t maxSymbols)
{
    std::vector<std::uint32_t> out;
    while (out.size() < maxSymbols) {
        std::uint32_t const code = tree.Decode(reader);
        if (code == 0)
            break;
        if (dictionary == nullptr) {
            out.push_back(code);
            continue;
        }
        for (std::uint32_t symbol : dictionary->Decode(code)) {
            if (out.size() >= maxSymbols)
                break;
            out.push_back(symbol);
        }
    }
    return out;
}

TBytes DecodeHuffmanTdes(CBitReader32& reader, CHuffmanTree const& tree,
                         CDictionaryDecoder const* dictionary,
                         std::size_t maxLength, bool utf16)
{
    if (maxLength < 2)
        maxLength = 2;
    TBytes buffer(maxLength);
    std::size_t capacity = maxLength;
    std::size_t count = 0;
    std::size_t position = 0;
    bool wide = false;
    int pending = -1;
    int gtState = 0;

    while (count < capacity) {
        std::uint32_t const code = tree.Decode(reader);
        if (code == 0)
            break;
        std::vector<std::uint32_t> const symbols =
            dictionary ? dictionary->Decode(code)
                       : std::vector<std::uint32_t>{code};
        for (std::uint32_t symbol : symbols) {
            bool const atStart = gtState < 2 ? count == 0 : gtState == 1;
            if (atStart && symbol == '>') {
                ++gtState;
                count = 0;
                continue;
            }
            // TBitReader32::NextHuffmanString checks capacity - count before
            // emitting each symbol; the wide conversion already accounts for
            // the two-byte ">>" marker that DoConvertTo16 prepends.
            if (count >= capacity)
                break;
            if (gtState == 1) {
                buffer[position++] = '>';
                ++count;
                gtState = 0;
            } else if (gtState == 2) {
                if (pending < 0) {
                    pending = static_cast<int>(symbol);
                    continue;
                }
                symbol = COsalText::DecodeUnicode(static_cast<std::uint8_t>(pending),
                                                  static_cast<std::uint8_t>(symbol));
                pending = -1;
            }

            if (!utf16 && symbol < 0xA0) {
                if (wide) {
                    buffer[position++] = static_cast<std::uint8_t>(symbol);
                    buffer[position++] = '!';
                } else {
                    buffer[position++] = static_cast<std::uint8_t>(symbol);
                }
            } else {
                if (!wide) {
                    std::size_t const written =
                        COsalText::DoConvertTo16(buffer.data(), static_cast<int>(count),
                                                 static_cast<int>(capacity));
                    capacity = (capacity > 2 ? (capacity - 2) / 2 : 0);
                    position = written;
                    wide = true;
                    if (count >= capacity)
                        break;
                }
                std::uint32_t const encoded = COsalText::EncodeUnicode(symbol);
                buffer[position++] = static_cast<std::uint8_t>(encoded);
                buffer[position++] = static_cast<std::uint8_t>(encoded >> 8);
            }
            ++count;
        }
        if (count >= capacity)
            break;
    }

    std::size_t length = wide ? (count + 1) * 2 : count;
    if (length > buffer.size())
        length = buffer.size();
    buffer.resize(length);
    return buffer;
}

TBytes DecodeHuffmanSubstring(CBitReader32& reader, CHuffmanTree const& tree,
                              std::size_t symbolCount,
                              std::size_t maxLength, bool utf16)
{
    if (maxLength < 2)
        maxLength = 2;
    TBytes buffer(maxLength);
    std::size_t capacity = maxLength;
    std::size_t count = 0;
    std::size_t position = 0;
    bool wide = false;
    int pending = -1;
    int gtState = 0;
    int remaining = static_cast<int>(symbolCount);

    auto append = [&](std::uint32_t symbol) {
        if (count >= capacity)
            return false;
        if (!utf16 && symbol < 0xA0) {
            if (wide) {
                buffer[position++] = static_cast<std::uint8_t>(symbol);
                buffer[position++] = '!';
            } else {
                buffer[position++] = static_cast<std::uint8_t>(symbol);
            }
        } else {
            if (!wide) {
                std::size_t const written =
                    COsalText::DoConvertTo16(buffer.data(),
                                             static_cast<int>(count),
                                             static_cast<int>(capacity));
                capacity = (capacity > 2 ? (capacity - 2) / 2 : 0);
                position = written;
                wide = true;
                if (count >= capacity)
                    return false;
            }
            std::uint32_t const encoded = COsalText::EncodeUnicode(symbol);
            buffer[position++] = static_cast<std::uint8_t>(encoded);
            buffer[position++] = static_cast<std::uint8_t>(encoded >> 8);
        }
        ++count;
        return true;
    };

    while (remaining > 0 && count < capacity) {
        std::uint32_t const code = tree.Decode(reader);
        if (code == 0)
            break;

        bool const atStart = gtState < 2 ? count == 0 : gtState == 1;
        if (atStart && code == '>') {
            ++gtState;
            count = 0;
            ++remaining; // the marker itself is not an output character
        } else {
            if (gtState == 1) {
                append('>');
                gtState = 0;
            }
            if (gtState == 2) {
                if (pending < 0) {
                    pending = static_cast<int>(code);
                    ++remaining;
                } else {
                    std::uint32_t const symbol =
                        COsalText::DecodeUnicode(static_cast<std::uint8_t>(pending),
                                                 static_cast<std::uint8_t>(code));
                    pending = -1;
                    gtState = 0;
                    append(symbol);
                }
            } else {
                append(code);
            }
        }
        --remaining;
        if (count >= capacity)
            break;
    }

    std::size_t length = wide ? (count + 1) * 2 : count;
    if (length > buffer.size())
        length = buffer.size();
    buffer.resize(length);
    return buffer;
}

THuffmanHeader ReadHuffmanHeader(std::uint8_t const* data, std::size_t size)
{
    if (size < 9)
        throw std::runtime_error("truncated Huffman tree header");

    THuffmanHeader header;
    header.symbolBase = U32Le(data);
    header.leafBits = data[4];
    header.blobSize = U16Le(data + 5);
    header.nodeCount = U16Le(data + 7);
    if (size < 9u + static_cast<std::size_t>(header.blobSize))
        throw std::runtime_error("truncated Huffman tree blob");
    header.blob.assign(data + 9, data + 9 + header.blobSize);
    return header;
}

THuffmanHeader ReadHuffmanHeaderPadded(std::uint8_t const* data, std::size_t size)
{
    if (size < 10)
        throw std::runtime_error("truncated Huffman tree header");

    THuffmanHeader header;
    header.symbolBase = U32Le(data);
    header.leafBits = data[4];
    header.blobSize = U16Le(data + 6);
    header.nodeCount = U16Le(data + 8);
    if (size < 10u + static_cast<std::size_t>(header.blobSize))
        throw std::runtime_error("truncated Huffman tree blob");
    header.blob.assign(data + 10, data + 10 + header.blobSize);
    return header;
}

THuffmanHeader ReadHuffmanHeader(std::istream& in)
{
    std::uint8_t header[9];
    if (!in.read(reinterpret_cast<char*>(header), sizeof(header)))
        throw std::runtime_error("truncated Huffman tree header");

    THuffmanHeader result;
    result.symbolBase = U32Le(header);
    result.leafBits = header[4];
    result.blobSize = U16Le(header + 5);
    result.nodeCount = U16Le(header + 7);
    result.blob.resize(result.blobSize);
    if (result.blobSize
        && !in.read(reinterpret_cast<char*>(result.blob.data()), result.blobSize)) {
        throw std::runtime_error("truncated Huffman tree blob");
    }
    return result;
}

} // namespace nav2

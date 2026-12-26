// CBlowfish.hpp - C++ implementation of the CBlowfish class.
//
// The libtomcrypt CFB mode feeds Blowfish big-endian 32-bit words, whereas
// CBlowFish (the engine's own class) is little-endian, so Process swaps
// each word around the core.
#pragma once

#include <array>

#include "nav2/CBlowFish.hpp"

namespace nav2 {

class CBlowfish {
public:
    void Initialize(unsigned char const (&key)[16]);
    bool Process(unsigned char* in, unsigned char* out, unsigned int length);
    void Done();

private:
    CBlowFish core_;
    std::array<unsigned char, 8> iv_{};
    std::array<unsigned char, 8> pad_{};
    unsigned int padLength_ = 0;
    bool valid_ = false;
};

} // namespace nav2

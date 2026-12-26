// CPhonemeFile.cpp - reader for cphoneme.dat.
#include "nav2/CPhonemeFile.hpp"

#include "nav2/TBytes.hpp"

namespace nav2 {

CPhonemeFile CPhonemeFile::FromBuffer(TBytes const& data)
{
    CPhonemeFile file;
    if (data.size() < kMagicSize + 8)
        return file;
    if (!(data[0] == 'P' && data[1] == 'H' && data[2] == 'O' && data[3] == 'N'
          && data[4] == 'E' && data[5] == 'M' && data[6] == 'E' && data[7] == 'I'
          && data[8] == 'N' && data[9] == 'F' && data[10] == 'O' && data[11] == 0))
        return file;

    file.sectionOffset_ = U32Le(data.data() + 0x0c);
    file.recordCount_ = U32Le(data.data() + 0x10);

    for (std::size_t offset = kMagicSize; offset + 4 <= data.size() && file.table_.size() < 16; offset += 4)
        file.table_.push_back(U32Le(data.data() + offset));

    file.valid_ = true;
    return file;
}

CPhonemeFile CPhonemeFile::FromFile(std::string const& path)
{
    return FromBuffer(ReadFile(path));
}

} // namespace nav2

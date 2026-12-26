// CEncryptionInfoMap.cpp - C++ implementation of the CEncryptionInfoMap class.
#include "nav2/CEncryptionInfoMap.hpp"

#include <cstring>

namespace nav2 {

CEncryptionInfoMap::CEncryptionInfoMap() = default;

CEncryptionInfoMap::~CEncryptionInfoMap()
{
    Empty();
}

void CEncryptionInfoMap::Empty()
{
    for (auto& entry : entries_)
        entry = TEntry{};
    count_ = 0;
    accessCounter_ = 0;
}

bool CEncryptionInfoMap::GetItem(unsigned char const* name, TEncryptionInfoItem& item)
{
    char const* const key = reinterpret_cast<char const*>(name);

    for (std::uint32_t i = 0; i < count_; ++i) {
        TEntry& entry = entries_[i];
        if (entry.name != key)
            continue;

        std::memcpy(item.data, entry.data.data(), sizeof(item.data));
        item.field14 = entry.field14;
        item.field18 = entry.field18;
        item.field1c = entry.field1c;
        item.field20 = entry.field20;
        item.field24 = entry.field24;
        item.field28 = entry.field28;

        entry.access = accessCounter_++;
        return true;
    }
    return false;
}

bool CEncryptionInfoMap::CheckItem(unsigned char const* name)
{
    TEncryptionInfoItem item;
    return GetItem(name, item);
}

void CEncryptionInfoMap::AddItem(TEncryptionInfoItem const& item)
{
    if (CheckItem(reinterpret_cast<unsigned char const*>(item.name)))
        return;

    if (count_ == kCapacity) {
        // Evict the entry whose last access is the oldest (unsigned age).
        std::uint32_t victim = 0;
        std::uint32_t maxAge = 0;
        for (std::uint32_t i = 0; i < kCapacity; ++i) {
            std::uint32_t const age = accessCounter_ - entries_[i].access;
            if (age > maxAge) {
                maxAge = age;
                victim = i;
            }
        }
        entries_[victim] = entries_[count_ - 1];
        --count_;
    }

    TEntry& entry = entries_[count_];
    entry.name = item.name != nullptr ? item.name : "";
    std::memcpy(entry.data.data(), item.data, entry.data.size());
    entry.field14 = item.field14;
    entry.field18 = item.field18;
    entry.field1c = item.field1c;
    entry.field20 = item.field20;
    entry.field24 = item.field24;
    entry.field28 = item.field28;
    entry.access = accessCounter_;

    ++count_;
    ++accessCounter_;
}

} // namespace nav2

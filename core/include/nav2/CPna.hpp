// CPna.hpp - contents of a Nav2 .pna file.
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "nav2/TBytes.hpp"

namespace nav2 {

/// The file is line oriented. Lines of the form `key=value` are stored with
/// their key; bare lines are kept in order. For a typical map:
///
///     ID=Example.pna
///     141726311      <- product id
///     1170           <- map version
///     build=13175
///     id=3407108     <- map id
class CPna {
public:
    struct TEntry {
        std::string key;
        std::string value;
        bool hasKey = false;
    };

    static CPna Parse(TBytes const& data);
    static CPna Parse(std::string_view text);
    static CPna FromFile(std::filesystem::path const& path);

    std::vector<TEntry> const& Entries() const { return entries_; }

    std::optional<std::string> Get(std::string_view key) const;
    std::optional<std::int64_t> GetInt(std::string_view key) const;

    /// Values of the lines that had no `key=`.
    std::vector<std::string> Values() const;

    std::optional<std::string> Id() const;
    /// First bare value, e.g. 141726311.
    std::optional<std::int64_t> ProductId() const;
    /// Second bare value, e.g. 1170.
    std::optional<std::int64_t> Version() const;
    /// `build=...`.
    std::optional<std::int64_t> Build() const;
    /// `id=...`.
    std::optional<std::int64_t> MapId() const;

private:
    std::vector<TEntry> entries_;
};

} // namespace nav2

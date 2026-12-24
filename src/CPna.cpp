// CPna.cpp - contents of a Nav2 .pna file.
#include "nav2/CPna.hpp"

#include <charconv>
#include <stdexcept>

namespace nav2 {

CPna CPna::Parse(TBytes const& data)
{
    return Parse(std::string_view(reinterpret_cast<char const*>(data.data()),
                                  data.size()));
}

CPna CPna::Parse(std::string_view text)
{
    CPna pna;
    while (!text.empty()) {
        std::size_t const end = text.find('\n');
        std::string_view line =
            end == std::string_view::npos ? text : text.substr(0, end);
        text = end == std::string_view::npos ? std::string_view{}
                                            : text.substr(end + 1);
        if (!line.empty() && line.back() == '\r')
            line.remove_suffix(1);
        if (line.empty())
            continue;

        TEntry entry;
        std::size_t const equals = line.find('=');
        if (equals == std::string_view::npos) {
            entry.value = std::string(line);
        } else {
            entry.hasKey = true;
            entry.key = std::string(line.substr(0, equals));
            entry.value = std::string(line.substr(equals + 1));
        }
        pna.entries_.push_back(std::move(entry));
    }
    return pna;
}

CPna CPna::FromFile(std::filesystem::path const& path)
{
    return Parse(ReadFile(path));
}

std::optional<std::string> CPna::Get(std::string_view key) const
{
    for (TEntry const& entry : entries_)
        if (entry.hasKey && entry.key == key)
            return entry.value;
    return std::nullopt;
}

std::optional<std::int64_t> CPna::GetInt(std::string_view key) const
{
    std::optional<std::string> const value = Get(key);
    if (!value)
        return std::nullopt;
    std::int64_t result = 0;
    char const* first = value->data();
    char const* last = first + value->size();
    auto const parsed = std::from_chars(first, last, result);
    if (parsed.ec != std::errc{} || parsed.ptr != last)
        return std::nullopt;
    return result;
}

std::vector<std::string> CPna::Values() const
{
    std::vector<std::string> result;
    for (TEntry const& entry : entries_)
        if (!entry.hasKey)
            result.push_back(entry.value);
    return result;
}

std::optional<std::string> CPna::Id() const { return Get("ID"); }

std::optional<std::int64_t> CPna::ProductId() const
{
    std::vector<std::string> const values = Values();
    if (values.size() < 1)
        return std::nullopt;
    std::int64_t result = 0;
    auto const parsed = std::from_chars(values[0].data(),
                                       values[0].data() + values[0].size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != values[0].data() + values[0].size())
        return std::nullopt;
    return result;
}

std::optional<std::int64_t> CPna::Version() const
{
    std::vector<std::string> const values = Values();
    if (values.size() < 2)
        return std::nullopt;
    std::int64_t result = 0;
    auto const parsed = std::from_chars(values[1].data(),
                                       values[1].data() + values[1].size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != values[1].data() + values[1].size())
        return std::nullopt;
    return result;
}

std::optional<std::int64_t> CPna::Build() const { return GetInt("build"); }
std::optional<std::int64_t> CPna::MapId() const { return GetInt("id"); }

} // namespace nav2

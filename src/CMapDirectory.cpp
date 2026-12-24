// CMapDirectory.cpp - inventory of a Nav2 map directory.
#include "nav2/CMapDirectory.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <stdexcept>
#include <unordered_set>

namespace nav2 {

namespace {

std::vector<CMapDirectory::TFileKind> const kKnownFiles = {
    {"mapinfo.dat", "Map header: magic, version, flags and table counters", true},
    {"cnode.dat", "Compressed node records (page table)", true},
    {"cline.dat", "Compressed line/road records", true},
    {"cname.dat", "Compressed street and place names", true},
    {"tables.dat", "Lookup tables (countries, road classes, ...)", true},
    {"faces.dat", "Map face polygons", false},
    {"faces.met", "Map face metadata", false},
    {"borders.dat", "Country border geometry", false},
    {"housenrs.dat", "House numbers", false},
    {"poi.dat", "Points of interest", false},
    {"crpoi.dat", "Rich POI content", false},
    {"cphoneme.dat", "Phoneme data for spoken names", false},
    {"mctx.dat", "Map context data", false},
    {"smart_area.dat", "Smart area data", false},
    {"smart_address.dat", "Smart address data", false},
    {"MapServerPatch.dat", "Server-side map patch", false},
    {"MapUserPatch.dat", "User map patch", false},
    {"MapPatch.dat", "Map patch", false},
    {"traffic.dat", "Traffic (TMC) metadata", false},
    {"tmccodes.dat", "TMC location codes", false},
    {"tmctable.ttd", "TMC location table", false},
    {"profiles.dat", "Routing profiles", false},
    {"cities.dat", "City index", false},
    {"boundaries.dat", "Administrative boundaries", false},
};

std::string Lower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

bool EndsWithCi(std::string const& value, std::string const& suffix)
{
    if (value.size() < suffix.size())
        return false;
    return Lower(value.substr(value.size() - suffix.size())) == Lower(suffix);
}

std::string ReadHeaderHex(std::filesystem::path const& path,
                          std::size_t maxBytes = 16)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        return {};
    std::uint8_t buffer[16] = {};
    std::size_t const want = std::min(maxBytes, sizeof(buffer));
    in.read(reinterpret_cast<char*>(buffer), static_cast<std::streamsize>(want));
    std::size_t const got = static_cast<std::size_t>(in.gcount());
    return HexPreview(buffer, got, got);
}

CMapDirectory::TFileEntry DescribeFile(std::filesystem::path const& path,
                                       std::string const& name)
{
    CMapDirectory::TFileEntry entry;
    entry.name = name;
    std::error_code error;
    if (std::filesystem::is_regular_file(path, error)) {
        entry.present = true;
        entry.size = std::filesystem::file_size(path, error);
        entry.headerHex = ReadHeaderHex(path);
    }
    return entry;
}

void AppendCameras(CMapDirectory::TMapMetadata& metadata,
                   std::filesystem::path const& path)
{
    TOv2File parsed = ParseOv2(ReadFile(path));
    if (!metadata.cameras) {
        metadata.cameras = TOv2File{};
        metadata.camerasPath = path;
    }
    TOv2File& target = *metadata.cameras;
    target.deleted += parsed.deleted;
    target.unknown += parsed.unknown;
    for (std::string const& warning : parsed.warnings)
        target.warnings.push_back(path.filename().string() + ": " + warning);
    for (TOv2Record& record : parsed.records)
        target.records.push_back(std::move(record));
}

} // namespace

std::vector<CMapDirectory::TFileKind> const& CMapDirectory::KnownMapFiles()
{
    return kKnownFiles;
}

CMapDirectory::TFileEntry const*
CMapDirectory::TFileEntry::Find(std::vector<TFileEntry> const& entries,
                                std::string const& name)
{
    for (TFileEntry const& entry : entries)
        if (entry.name == name)
            return &entry;
    return nullptr;
}

CMapDirectory::TFileEntry const*
CMapDirectory::TMapMetadata::FindFile(std::string const& name) const
{
    if (TFileEntry const* entry = TFileEntry::Find(files, name))
        return entry;
    return TFileEntry::Find(extraFiles, name);
}

CMapDirectory::TMapMetadata CMapDirectory::Load(std::filesystem::path const& directory,
                                                std::filesystem::path const& camerasPath)
{
    std::error_code error;
    if (!std::filesystem::is_directory(directory, error))
        throw std::runtime_error("not a directory: " + directory.string());

    TMapMetadata metadata;
    metadata.directory = directory;

    std::unordered_set<std::string> known;
    for (TFileKind const& kind : kKnownFiles)
        known.insert(kind.name);

    for (TFileKind const& kind : kKnownFiles)
        metadata.files.push_back(DescribeFile(directory / kind.name, kind.name));

    for (auto const& item : std::filesystem::directory_iterator(directory)) {
        if (!item.is_regular_file(error))
            continue;
        std::string const name = item.path().filename().string();
        if (known.count(name))
            continue;
        metadata.extraFiles.push_back(DescribeFile(item.path(), name));
    }
    std::sort(metadata.extraFiles.begin(), metadata.extraFiles.end(),
              [](TFileEntry const& a, TFileEntry const& b) {
                  return a.name < b.name;
              });

    std::vector<std::filesystem::path> pnaFiles;
    for (TFileEntry const& entry : metadata.extraFiles)
        if (EndsWithCi(entry.name, ".pna"))
            pnaFiles.push_back(directory / entry.name);
    std::sort(pnaFiles.begin(), pnaFiles.end());
    if (!pnaFiles.empty())
        metadata.pna = CPna::FromFile(pnaFiles.front());

    std::filesystem::path const mapinfoPath = directory / "mapinfo.dat";
    if (std::filesystem::is_regular_file(mapinfoPath, error))
        metadata.mapinfo = ParseMapInfo(ReadFile(mapinfoPath));

    if (!camerasPath.empty()) {
        if (std::filesystem::is_directory(camerasPath, error)) {
            std::vector<std::filesystem::path> ov2Files;
            for (auto const& item : std::filesystem::directory_iterator(camerasPath))
                if (item.is_regular_file()
                    && EndsWithCi(item.path().filename().string(), ".ov2"))
                    ov2Files.push_back(item.path());
            std::sort(ov2Files.begin(), ov2Files.end());
            for (auto const& path : ov2Files)
                AppendCameras(metadata, path);
        } else if (std::filesystem::is_regular_file(camerasPath, error)) {
            AppendCameras(metadata, camerasPath);
        }
    }

    for (TFileEntry const& entry : metadata.files)
        if (entry.present && Lower(entry.name).find("truck") != std::string::npos)
            metadata.truckDataPresent = true;
    for (TFileEntry const& entry : metadata.extraFiles)
        if (Lower(entry.name).find("truck") != std::string::npos)
            metadata.truckDataPresent = true;

    metadata.truckNote = metadata.truckDataPresent
        ? "Truck data file present; restriction decoding is pending."
        : "No truck data file detected. Truck restrictions live in line "
          "properties and are decoded when geometry support lands.";

    return metadata;
}

} // namespace nav2

// CMapDirectory.hpp - inventory of a Nav2 map directory.
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "nav2/CPna.hpp"
#include "nav2/TBytes.hpp"
#include "nav2/TMapInfo.hpp"
#include "nav2/TOv2.hpp"

namespace nav2 {

/// Nav2 files this reader knows about, with a short description.
class CMapDirectory {
public:
    struct TFileKind {
        char const* name;
        char const* description;
        bool required;
    };

    struct TFileEntry {
        std::string name;
        bool present = false;
        std::uint64_t size = 0;
        std::string headerHex;

        /// Finds a file by name in either list.
        static TFileEntry const* Find(std::vector<TFileEntry> const& entries,
                                      std::string const& name);
    };

    /// Vehicle dimensions used by truck maps. The values will be filled once
    /// truck restrictions in line properties are decoded.
    struct TVehicleProfile {
        std::optional<double> heightM;
        std::optional<double> widthM;
        std::optional<double> lengthM;
        std::optional<double> grossWeightKg;
        std::optional<double> axleWeightKg;
    };

    struct TMapMetadata {
        std::filesystem::path directory;
        std::optional<CPna> pna;
        std::optional<TMapInfo> mapinfo;
        std::vector<TFileEntry> files;      // known Nav2 files
        std::vector<TFileEntry> extraFiles; // anything else in the directory
        std::optional<TOv2File> cameras;
        std::filesystem::path camerasPath;
        bool truckDataPresent = false;
        std::string truckNote;
        TVehicleProfile vehicleProfile;

        TFileEntry const* FindFile(std::string const& name) const;
    };

    static std::vector<TFileKind> const& KnownMapFiles();

    /// Inventory a map directory. If `camerasPath` points to an OV2 file or a
    /// directory containing OV2 files, those are parsed as safety cameras.
    static TMapMetadata Load(std::filesystem::path const& directory,
                             std::filesystem::path const& camerasPath = {});
};

} // namespace nav2

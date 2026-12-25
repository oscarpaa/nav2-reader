cmake_minimum_required(VERSION 3.20)
project(nav2reader LANGUAGES CXX VERSION 0.1.0)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenSSL REQUIRED)

add_library(nav2
    src/TBytes.cpp
    src/CBitReader32.cpp
    src/CHuffman.cpp
    src/COsalText.cpp
    src/TMapInfo.cpp
    src/CPna.cpp
    src/TOv2.cpp
    src/CMapDirectory.cpp
    src/CData.cpp
    src/CNameFile.cpp
    src/CLineFile.cpp
    src/CGeoProjection.cpp
    src/CMapGeometry.cpp
    src/CBorderFile.cpp
    src/CFaceFile.cpp
    src/CHouseNumberFile.cpp
    src/CCrPoiFile.cpp
    src/CPhonemeFile.cpp
    src/CTmcCodesFile.cpp
    src/CTrafficFile.cpp
    src/CProfilesFile.cpp
    src/CMetFile.cpp
    src/CCityMapFile.cpp
    src/COverviewFile.cpp
    src/CMapInfo.cpp
    src/CTablesFile.cpp
    src/CPoiFile.cpp
    src/CTimeZoneTable.cpp
    src/CBlowFish.cpp
    src/CBlowFishCBC.cpp
    src/CBlowfish.cpp
    src/CDecryptStrategy.cpp
    src/CEncryptionInfoMap.cpp
    src/CMetaFile.cpp
    src/CRSA.cpp
    src/CDRM.cpp
    src/CDRMFileProvider.cpp
    src/CDRMManager.cpp
    src/CSessionKey.cpp
    src/CTripEncryptionStrategy.cpp
    src/CTripEncryptionBlowFish.cpp
    src/CTripEncryptionBlowFishRSA.cpp
    src/RGameFile.cpp
    src/RProtectedGameFile.cpp
)
target_include_directories(nav2 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(nav2 PUBLIC OpenSSL::Crypto)
target_compile_options(nav2 PRIVATE -Wall -Wextra -Wpedantic -Wno-deprecated-declarations)

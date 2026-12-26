cmake_minimum_required(VERSION 3.20)

find_package(OpenSSL REQUIRED)

add_library(core
        src/CBitReader32.cpp
        src/CBlowFish.cpp
        src/CBlowFishCBC.cpp
        src/CBlowfish.cpp
        src/CBorderFile.cpp
        src/CCityMapFile.cpp
        src/CCrPoiFile.cpp
        src/CDRM.cpp
        src/CDRMFileProvider.cpp
        src/CDRMManager.cpp
        src/CData.cpp
        src/CDecryptStrategy.cpp
        src/CEncryptionInfoMap.cpp
        src/CFaceFile.cpp
        src/CGeoProjection.cpp
        src/CHouseNumberFile.cpp
        src/CHuffman.cpp
        src/CLineFile.cpp
        src/CMapDirectory.cpp
        src/CMapGeometry.cpp
        src/CMapInfo.cpp
        src/CMetFile.cpp
        src/CMetaFile.cpp
        src/CNameFile.cpp
        src/COsalText.cpp
        src/COverviewFile.cpp
        src/CPhonemeFile.cpp
        src/CPna.cpp
        src/CPoiFile.cpp
        src/CProfilesFile.cpp
        src/CRSA.cpp
        src/CSessionKey.cpp
        src/CTablesFile.cpp
        src/CTimeZoneTable.cpp
        src/CTmcCodesFile.cpp
        src/CTrafficFile.cpp
        src/CTripEncryptionBlowFish.cpp
        src/CTripEncryptionBlowFishRSA.cpp
        src/CTripEncryptionStrategy.cpp
        src/Camera.cpp
        src/MapDecoder.cpp
        src/MapRenderer.cpp
        src/RGameFile.cpp
        src/RProtectedGameFile.cpp
        src/TBytes.cpp
        src/TMapInfo.cpp
        src/TOv2.cpp
)

target_include_directories(core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(core PUBLIC cxx_std_20)

if (ANDROID)
    find_library(GLES3_LIB GLESv3)
    find_library(LOG_LIB log)
    target_link_libraries(core PUBLIC ${GLES3_LIB} ${LOG_LIB} OpenSSL::Crypto)
else()
    find_package(PkgConfig QUIET)
    if (PKG_CONFIG_FOUND)
        pkg_check_modules(GLES3 QUIET glesv2)
    endif()
    if (GLES3_FOUND)
        target_include_directories(core PUBLIC ${GLES3_INCLUDE_DIRS})
        target_link_directories(core PUBLIC ${GLES3_LIBRARY_DIRS})
        target_link_libraries(core PUBLIC ${GLES3_LIBRARIES} OpenSSL::Crypto)
    else()
        find_library(GLES3_LIB NAMES GLESv2 GLESv3 GL)
        target_link_libraries(core PUBLIC ${GLES3_LIB} OpenSSL::Crypto)
    endif()
endif()

add_library(map_core ALIAS core)

cmake_minimum_required(VERSION 3.20)

find_package(OpenSSL REQUIRED)

add_library(core
        src/nav2/CBitReader32.cpp
        src/nav2/CBlowFish.cpp
        src/nav2/CBlowFishCBC.cpp
        src/nav2/CBlowfish.cpp
        src/nav2/CBorderFile.cpp
        src/nav2/CCityMapFile.cpp
        src/nav2/CCrPoiFile.cpp
        src/nav2/CDRM.cpp
        src/nav2/CDRMManager.cpp
        src/nav2/CData.cpp
        src/nav2/CDecryptStrategy.cpp
        src/nav2/CEncryptionInfoMap.cpp
        src/nav2/CFaceFile.cpp
        src/nav2/CGeoProjection.cpp
        src/nav2/CHouseNumberFile.cpp
        src/nav2/CHuffman.cpp
        src/nav2/CLineFile.cpp
        src/nav2/CMapDirectory.cpp
        src/nav2/CMapGeometry.cpp
        src/nav2/CMapInfo.cpp
        src/nav2/CMetFile.cpp
        src/nav2/CMetaFile.cpp
        src/nav2/CNameFile.cpp
        src/nav2/CQuadTree.cpp
        src/nav2/CAreaResolver.cpp
        src/nav2/COsalText.cpp
        src/nav2/COverviewFile.cpp
        src/nav2/CPhonemeFile.cpp
        src/nav2/CPna.cpp
        src/nav2/CPoiFile.cpp
        src/nav2/CProfilesFile.cpp
        src/nav2/CRSA.cpp
        src/nav2/CSessionKey.cpp
        src/nav2/CTablesFile.cpp
        src/nav2/CTimeZoneTable.cpp
        src/nav2/CTmcCodesFile.cpp
        src/nav2/CTrafficFile.cpp
        src/nav2/CTripEncryptionBlowFish.cpp
        src/nav2/CTripEncryptionBlowFishRSA.cpp
        src/nav2/CTripEncryptionStrategy.cpp
        src/gl/Camera.cpp
        src/gl/MapDecoder.cpp
        src/gl/MapRenderer.cpp
        src/nav2/RGameFile.cpp
        src/nav2/RProtectedGameFile.cpp
        src/nav2/TBytes.cpp
        src/nav2/TMapInfo.cpp
        src/nav2/TOv2.cpp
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

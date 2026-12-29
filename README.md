# nav2-reader

A reader and renderer for Nav2 map data.

This project was built with the help of Ghidra, based on analysis of the NavCore 9.884 map format.

## Supported map versions

Currently supported/tested map format versions: 770 and 810.

Supported data/layers:

- Roads (node/line geometry)
- Faces (area polygons such as land/water/terrain areas)

## Requirements

- CMake and a C++20 compiler
- OpenSSL (`libcrypto`)
- GLFW3 (`pkg-config` package `glfw3`, for the desktop demo)
- OpenGL ES (`GLESv2`/`GLESv3`)

## OpenGL demo

A desktop OpenGL ES 3.0 demo (`map_desktop`) renders decoded map roads and faces.

Build:

```sh
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

Run:

```sh
map_desktop <map_path> <ttgo.bif>
```

### Iberia

<!-- Add Iberia screenshot here -->
![Iberia](docs/images/iberia.png)

## What is implemented

### Nav2 map primitives

| Header | Contents |
|---|---|
| `TBytes.hpp` | `TBytes` byte buffer, `ReadFile`, little-endian helpers (`U16Le`, `U32Le`, `S32Le`), `HexPreview`. |
| `CBitReader32.hpp` | LSB-first bit reader over 32-bit little-endian words (`NextBits`, `Align`, `Skip`). |
| `CHuffman.hpp` | `CHuffmanTree`, `CDictionaryDecoder`, `THuffmanHeader`, `ReadHuffmanHeader`, `DecodeHuffmanString`, `DecodeHuffmanTdes`. |
| `TMapInfo.hpp` | Parsed `mapinfo.dat` header (`TMapInfo`, counter groups, `ParseMapInfo`). |
| `CPna.hpp` | `.pna` metadata file (`CPna`, `Parse`, `FromFile`, id/product/version/build/map id). |
| `TOv2.hpp` | TomTom OV2 POI/camera records (`TOv2Record`, `TOv2File`, `ParseOv2`). |
| `CMapDirectory.hpp` | Map directory inventory (`TFileKind`, `TFileEntry`, `TVehicleProfile`, `TMapMetadata`, `KnownMapFiles`, `Load`). |
| `CData.hpp` | Map data reader: locates the node page descriptor table in the decrypted `.meta`, decodes node records from `cnode.dat` (`TNodeRec`, `GetNode`). |
| `CNameFile.hpp` | Name layer (`cname.dat`): locates the map header, name page base/size table, name Huffman tree and data base in the `.meta` (`TNameFileInfo`, `TNameFileLayout`, `Locate`), and decodes names (`NameFileBitPosition`, `ReadNameData`, `ReadName`, `GetNameIDList`, `DecodeNameId`). |
| `CLineFile.hpp` | Road graph layer (`cline.dat`): locates the count/delta Huffman trees from the contiguous tree block read by `ReadHuffmanTrees` and the average line bits per page (`TLineFileInfo`, `Locate`), computes `LineFileBitPosition`, decodes the outgoing line list (`GetUptoIDs`, `GetLineNr`) and the leading line attributes (`GetLineProperties`: road class, flags, name reference, speed codes). |
| `CMapInfo.hpp` | `mapinfo.dat` header (`STREET` magic, version, bounding box, flags). |
| `CTablesFile.hpp` | `tables.dat` header (declared size, four section offsets, field widths). |
| `CPoiFile.hpp` | `poi.dat` header (`POIS` magic, version, format, record stream offset). |
| `CTimeZoneTable.hpp` | Country/timezone table at the start of the decrypted `.meta` (`CTimeZoneTable::Parse`). |
| `COsalText.hpp` | OSAL text encoding (`EncodeUnicode`, `DecodeUnicode`, `DoConvertTo16`). |
| `CGeoProjection.hpp` | Map coordinate grid to WGS84 conversion (`TGeoPoint`, `TMapPoint`, `CGeoProjection::ToGeo`/`FromGeo`). |
| `CMapGeometry.hpp` | High-level road geometry reader combining the node, line and projection layers (`TRoadSegment`, `CMapGeometry::GetNodeGeo`, `GetNodeSegments`, `ForEachSegment`). |
| `TLaneInformation.hpp` | Lane guidance information types (`TLaneInformation`, `TLaneInfoEntry`, `TLaneSubEntry`). |
| `CBorderFile.hpp` | Reader for the size-prefixed block table in `borders.dat`. |
| `CCityMapFile.hpp` | Reader for `citymap.dat`. |
| `CFaceFile.hpp` | Reader for `faces.dat` header/index and face record decoding (`TFaceRec`, `TFaceMetInfo`, quad-based decode). |
| `CMetFile.hpp` | Reader for `.met` map metadata files. |
| `COverviewFile.hpp` | Reader for `overview.dat`. |
| `CQuadTree.hpp` | Quad tree structures and traversal used for node/face spatial lookup. |
| `CAreaResolver.hpp` | Area/quad resolver for selecting node/face quads by bounds. |
| `CHouseNumberFile.hpp` | Reader for the `housenrs.dat` file header and contents. |
| `CCrPoiFile.hpp` | Reader for the `crpoi.dat` file header and section offsets. |
| `CPhonemeFile.hpp` | Reader for the `cphoneme.dat` file header. |
| `CTmcCodesFile.hpp` | Reader for the `tmccodes.dat` header and value table. |
| `CTrafficFile.hpp` | Reader for the `traffic.dat` text file. |
| `CProfilesFile.hpp` | Reader for the `profiles.dat` file header and contents. |

### Renderer / demo

| Header | Contents |
|---|---|
| `Camera.hpp` | Camera/view state for the map viewer. |
| `MapDecoder.hpp` | Map decode entry point and decoded tile data structures. |
| `MapRenderer.hpp` | OpenGL ES 3.0 renderer for tiles, roads and faces. |

### DRM and crypto

| Header | Contents |
|---|---|
| `CBlowFish.hpp` | Blowfish ECB core with standard key schedule, `Encode`/`Decode`, one-shot `Encrypt`/`Decrypt`. |
| `CBlowFishCBC.hpp` | CBC layered on `CBlowFish` (`Decode`, `Decrypt`). |
| `CBlowfish.hpp` | libtomcrypt-style CFB-64 wrapper with big-endian Blowfish words. |
| `CDecryptStrategy.hpp` | File/resource decryption dispatcher: running-XOR, Blowfish-CBC, word-reversed Blowfish, TTS base-95 codec and BifPassword. |
| `CEncryptionInfoMap.hpp` | Fixed 24-entry LRU map of encryption metadata. |
| `CMetaFile.hpp` | Decodes a `.meta` payload with its 16-byte meta code (CBlowfish CFB-64). |
| `CRSA.hpp` | RSA public-key wrapper (`SetPublicKey`, `Encrypt`, `Verify`, `PublicDecrypt`); OpenSSL backend. |
| `CDRM.hpp` | DRM engine: embedded public-key tables, content and certificate loading, signature verification, revocation list, encryption-parameter cache. |
| `CDRMManager.hpp` | Platform DRM facade: certificates, device/machine/media ids, protected file construction. |
| `CSessionKey.hpp` | TT Plus service session keys. |
| `CTripEncryptionStrategy.hpp` | Trip encryption hierarchy (base strategy). |
| `CTripEncryptionBlowFish.hpp` | Blowfish-based trip encryption. |
| `CTripEncryptionBlowFishRSA.hpp` | Trip encryption with RSA-exported keys. |
| `RProtectedGameFile.hpp` | Read-only DRM-protected file with a 1 KiB decrypted block cache. |

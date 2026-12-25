# Bugs

## Route number payload width unknown for self-reference lines
- **Area:** `CLineFile::GetLineProperties` / `CLineFile::GetLaneInformation`
- **Symptom:** Self-reference line records with a route number payload may be parsed incorrectly when the payload is non-empty.
- **Cause:** The route number payload width is not known.
- **Impact:** Potential bitstream desynchronization for affected nodes when a route number payload is present.

## Shape point sections not decoded
- **Area:** `CLineFile::GetLaneInformation`
- **Symptom:** Lines carrying shape-point data cannot be parsed by the lane-information record walk.
- **Cause:** Shape-point count/width/tree mapping is not implemented.
- **Impact:** Safe failure (`false`) when such a section is present.

## Lane guidance section not decoded
- **Area:** `CLineFile::GetLaneInformation`
- **Symptom:** Lines carrying lane guidance data cannot be fully decoded.
- **Cause:** The lane guidance block tree/width mapping is not implemented.
- **Impact:** Safe failure (`false`) when such a section is present.

## Traffic extension and restriction sections not decoded
- **Area:** `CLineFile`
- **Symptom:** Lines carrying traffic extension or restriction data cannot be fully decoded by the full-record walk.
- **Cause:** Section layouts are not implemented.
- **Impact:** Safe failure (`false`) when such sections are present.

## Node count mismatch between header and decodable nodes
- **Area:** `CData`
- **Symptom:** The declared node count can be larger than the number of nodes that can be decoded contiguously.
- **Cause:** Not yet identified.
- **Impact:** `NodeCount()` may over-report; `GetNode()` fails for nodes beyond the decodable range.

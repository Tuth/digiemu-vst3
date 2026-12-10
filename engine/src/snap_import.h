// The upstream snapshot (.snap) -> the native boot image (DGNATIVE2), in C++.
//
// The standalone digiemu (the upstream's portable app) boots a firmware once
// and keeps its snapshots in <app>/firmware/<slug>/snapshots/<name>/*.snap:
// a Python pickle (protocol 4) of plain dicts, lists, ints, floats, strings
// and zlib-compressed 1 MiB pages - no classes. tools/snap_export2.py turned
// that pickle into the native engine's image with Python; this does the same
// with no Python at all (a pickle subset reader and an inflate), so the
// plugin can boot from the user's own standalone install and ships no
// firmware-derived bytes of its own.
//
// The output is byte-identical to tools/snap_export2.py (measured against the
// shipped digiemu.native, sha256 13367e92d5e6c9ad...).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace cf {

// .snap bytes -> DGNATIVE2 bytes. false + *err on anything unexpected.
bool importSnapshot(const std::vector<uint8_t>& snap, std::vector<uint8_t>& out,
                    std::string* err);

// The same, from a file.
bool importSnapshotFile(const std::string& path, std::vector<uint8_t>& out,
                        std::string* err);

// zlib stream -> bytes (RFC 1950/1951, Adler-32 checked). false on any error.
bool zlibInflate(const uint8_t* src, size_t n, std::vector<uint8_t>& out);

}  // namespace cf

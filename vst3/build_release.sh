#!/usr/bin/env bash
# The release plugin: one binary (Unicorn, Capstone and the C runtime linked
# in), no log, no measuring. Out: vst3/release/digiemu.vst3.
#   prerequisites: bash tools/build_unicorn.sh --static
#                  bash tools/build_capstone.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "${HERE}/../third_party/static/capstone.lib" ] || { echo "run tools/build_unicorn.sh --static and tools/build_capstone.sh first" >&2; exit 1; }
BUILD="${BUILD_DIR:-${HERE}/build-release}"
OUT="${HERE}/release/digiemu.vst3"
cmake -S "${HERE}" -B "${BUILD}" -G "Visual Studio 17 2022" -A x64 \
  -DDIGIEMU_RELEASE=ON -DSMTG_CREATE_MODULE_INFO=OFF \
  -DSMTG_ENABLE_VST3_HOSTING_EXAMPLES=OFF -DSMTG_ENABLE_VST3_PLUGIN_EXAMPLES=OFF \
  -DSMTG_ENABLE_VSTGUI_SUPPORT=OFF -DSMTG_RUN_VST_VALIDATOR=OFF \
  -DSMTG_CREATE_PLUGIN_LINK=OFF \
  -DDIGIEMU_UNICORN_DIR="${HERE}/../third_party/static"
# (the SDK's own bundle-finishing steps fail on a network drive; the DLL is
# what counts, and its presence is checked)
BIN="${BUILD}/VST3/Release/digiemu_vst3.vst3/Contents/x86_64-win/digiemu_vst3.vst3"
rm -f "${BIN}"
cmake --build "${BUILD}" --config Release --target digiemu_vst3 || true
[ -f "${BIN}" ] || { echo "[release] the build failed" >&2; exit 1; }
rm -rf "${OUT}"
mkdir -p "${OUT}/Contents/x86_64-win" "${OUT}/Contents/Resources"
cp "${BIN}" "${OUT}/Contents/x86_64-win/digiemu.vst3"
cp "${HERE}/../LICENSE" "${OUT}/Contents/Resources/LICENSE.txt"
cp "${HERE}/../THIRD-PARTY.md" "${OUT}/Contents/Resources/THIRD-PARTY.md"
find "${OUT}" -type f

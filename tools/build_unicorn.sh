#!/bin/bash
# Build the plugin's unicorn.dll: Unicorn 2.1.4 (pinned commit) + the
# upstream digiemu patches (vendored in patches/upstream, SHA-256 pinned
# as digiemu-src's own install-patched-unicorn.ps1 does) + this project's speed patch
# (patches/unicorn-2.1.4-m68k-digikit-dsp.patch). m68k target only.
#
# Output: third_party/unicorn-build/unicorn.dll (+ .pdb), which
# vst3/build_bundle.sh picks up when it exists. Nothing outside this
# repository is modified (the venv's unicorn.dll is left alone).
#
# --static: static libraries (static C runtime) to third_party/static instead,
# for the one-file release plugin (DIGIEMU_RELEASE).
#
# usage: bash tools/build_unicorn.sh [--static] [--source GIT_URL_OR_PATH]
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# The upstream patches are vendored in patches/upstream (see its README);
# DIGIEMU_SRC=<digiemu checkout> uses that tree's patches/ instead.
UPSTREAM_PATCHES="${DIGIEMU_SRC:+${DIGIEMU_SRC}/patches}"
UPSTREAM_PATCHES="${UPSTREAM_PATCHES:-${HERE}/patches/upstream}"
SOURCE="https://github.com/unicorn-engine/unicorn.git"
STATIC=0
if [ "${1:-}" = "--static" ]; then STATIC=1; shift; fi
if [ "${1:-}" = "--source" ]; then SOURCE="$2"; fi
COMMIT=8028ec436f2d9376525352dd38ed9ed6b9f6be10
OUT="${HERE}/third_party/unicorn-build"

# name:sha256 - the upstream's own pins (tools/install-patched-unicorn.ps1)
UP_PATCHES=(
  "unicorn-2.1.4-m68k-hook-ccr-sync.patch:56de71acf2adbd5ca2f448095478e65e49fd79d378aeb5b5e4217d2c90f52f4e"
  "unicorn-2.1.4-m68k-emac-mac-load.patch:ac128dd6836997de55e0d2ad70d7a2978639168090f552c5634da50fddc70bfe"
  "unicorn-2.1.4-m68k-emac-modes.patch:5fc44429ea913c5256c34a6e9c93ab90f727f120b4f12922a8f35a952fd1dace"
  "unicorn-2.1.4-m68k-fast-mem.patch:7f79332f318352cbd8055386dbf5149efc801d0663ae2450e33f9f39fed53374"
  "unicorn-2.1.4-m68k-digikit-accel.patch:7048704a068cb074b93b751df4b1a73fd8972c1c0cc27e30774c4c2771ec2b5c"
  "unicorn-2.1.4-m68k-digikit-speed.patch:9560613223502656e82adc1ecc36d5d8486995bed13ea8ddad168f8c4558a799"
  "unicorn-2.1.4-tcg-aarch64-addsub2.patch:42e7ebca72efd671f6ed1e012bd5284d8bf0c99a6308c82ddef21e0951aee96e"
)
OUR_PATCH="${HERE}/patches/unicorn-2.1.4-m68k-digikit-dsp.patch"
# M16a: the inline block budget, the inline exit check and the RAM fast path
OUR_PATCH2="${HERE}/patches/unicorn-2.1.4-m68k-digikit-fastpath.patch"

WORK="$(cygpath -m "$(mktemp -d)")"   # a Windows path: cmake runs with MSYS_NO_PATHCONV
trap 'rm -rf "${WORK}"' EXIT

for e in "${UP_PATCHES[@]}"; do
  f="${UPSTREAM_PATCHES}/${e%%:*}"
  want="${e##*:}"
  got="$(sha256sum "${f}" | cut -d' ' -f1)"
  if [ "${got}" != "${want}" ]; then
    echo "error: unexpected SHA-256 for ${f}" >&2; exit 2
  fi
done

git clone --quiet --branch 2.1.4 --depth 1 "${SOURCE}" "${WORK}/src"
head="$(git -C "${WORK}/src" rev-parse HEAD)"
if [ "${head}" != "${COMMIT}" ]; then
  echo "error: tag 2.1.4 resolved to ${head}, expected ${COMMIT}" >&2; exit 2
fi
for e in "${UP_PATCHES[@]}"; do
  git -C "${WORK}/src" apply "${UPSTREAM_PATCHES}/${e%%:*}"
done
git -C "${WORK}/src" apply "${OUR_PATCH}"
git -C "${WORK}/src" apply "${OUR_PATCH2}"

if [ "${STATIC}" = 1 ]; then
  OUT="${HERE}/third_party/static"
  MSYS_NO_PATHCONV=1 cmake -S "${WORK}/src" -B "${WORK}/build" \
    -G 'Visual Studio 17 2022' -A x64 -DBUILD_SHARED_LIBS=OFF \
    -DUNICORN_LEGACY_STATIC_ARCHIVE=OFF -DUNICORN_INSTALL=OFF \
    -DUNICORN_ARCH=m68k -DUNICORN_BUILD_TESTS=OFF \
    -DCMAKE_POLICY_DEFAULT_CMP0091=NEW -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded "-DCMAKE_C_FLAGS_RELEASE=/O2 /Ob2 /DNDEBUG /d1trimfile:$(cygpath -w "${WORK}")\\" > "${WORK}/configure.log"
  cmake --build "${WORK}/build" --config Release --target unicorn -- -m \
    > "${WORK}/build.log" || { tail -30 "${WORK}/build.log"; exit 2; }
  mkdir -p "${OUT}"
  cp -r "${WORK}/src/include" "${OUT}/"
  for l in unicorn unicorn-common m68k-softmmu; do
    cp "$(find "${WORK}/build" -name "${l}.lib" | grep Release | head -1)" "${OUT}/"
  done
  ls -la "${OUT}"
  exit 0
fi

# MSYS_NO_PATHCONV: Git Bash would turn /MD into a path.
MSYS_NO_PATHCONV=1 cmake -S "${WORK}/src" -B "${WORK}/build" \
  -G 'Visual Studio 17 2022' -A x64 \
  -DCMAKE_BUILD_TYPE=Release -DUNICORN_ARCH=m68k -DUNICORN_BUILD_TESTS=OFF \
  "-DCMAKE_C_FLAGS_RELEASE=/MD /O2 /Ob2 /DNDEBUG /Zi" \
  "-DCMAKE_SHARED_LINKER_FLAGS_RELEASE=/DEBUG /OPT:REF /OPT:ICF /INCREMENTAL:NO" \
  > "${WORK}/configure.log"
cmake --build "${WORK}/build" --config Release --target unicorn -- -m \
  > "${WORK}/build.log" || { tail -30 "${WORK}/build.log"; exit 2; }

mkdir -p "${OUT}"
cp "${WORK}/build/Release/unicorn.dll" "${WORK}/build/Release/unicorn.pdb" "${OUT}/"
echo "unicorn commit=${COMMIT}"
echo "our patch sha256=$(sha256sum "${OUR_PATCH}" | cut -d' ' -f1)"
echo "our patch 2 sha256=$(sha256sum "${OUR_PATCH2}" | cut -d' ' -f1)"
echo "library=${OUT}/unicorn.dll sha256=$(sha256sum "${OUT}/unicorn.dll" | cut -d' ' -f1)"

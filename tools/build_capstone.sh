#!/bin/bash
# Build Capstone 5.0.7 (BSD) as a static library, M68K only, into
# third_party/static, for the one-file release plugin (DIGIEMU_RELEASE).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${HERE}/third_party/static"
WORK="$(cygpath -m "$(mktemp -d)")"
trap 'rm -rf "${WORK}"' EXIT
git clone --quiet --branch 5.0.7 --depth 1 https://github.com/capstone-engine/capstone.git "${WORK}/src"
echo "capstone commit $(git -C "${WORK}/src" rev-parse HEAD)"
MSYS_NO_PATHCONV=1 cmake -S "${WORK}/src" -B "${WORK}/build" -G 'Visual Studio 17 2022' -A x64 \
  -DBUILD_SHARED_LIBS=OFF -DCAPSTONE_ARCHITECTURE_DEFAULT=OFF -DCAPSTONE_M68K_SUPPORT=ON \
  -DCMAKE_POLICY_DEFAULT_CMP0091=NEW -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded -DCAPSTONE_BUILD_TESTS=OFF -DCAPSTONE_BUILD_CSTOOL=OFF \
  > "${WORK}/configure.log"
cmake --build "${WORK}/build" --config Release -- -m > "${WORK}/build.log" || { tail -30 "${WORK}/build.log"; exit 2; }
mkdir -p "${OUT}"
cp "$(find "${WORK}/build" -name capstone.lib | grep Release | head -1)" "${OUT}/capstone.lib"
mkdir -p "${OUT}/include"
cp -r "${WORK}/src/include/capstone" "${OUT}/include/"
grep -iE "RuntimeLibrary" "${WORK}/build/"capstone*.vcxproj | sort | uniq -c | head -4
ls -la "${OUT}"

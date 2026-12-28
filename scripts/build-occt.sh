#!/usr/bin/env bash
# Builds OCCT (OpenCASCADE) statically into the local cache, once per version.
# Sourced by occt-env.sh; prints nothing when the install already exists.
#   OCCT_TAG      git tag to build (default below)
#   OCCT_PREFIX   install folder (default ~/.cache/cam-develop/occt-<tag>)
set -euo pipefail

OCCT_TAG="${OCCT_TAG:-V8_0_2}"
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
OCCT_PREFIX="${OCCT_PREFIX:-$CACHE/occt-$OCCT_TAG}"

if [[ -f "$OCCT_PREFIX/include/Standard_Version.hxx" && -f "$OCCT_PREFIX/lib/libTKernel.a" ]]; then
  exit 0
fi

WORK="$CACHE/occt-build-$OCCT_TAG"
mkdir -p "$WORK"
if [[ ! -d "$WORK/src/.git" ]]; then
  echo "cam-develop: fetching OCCT $OCCT_TAG" >&2
  rm -rf "$WORK/src"
  git clone -q --depth 1 --branch "$OCCT_TAG" https://github.com/Open-Cascade-SAS/OCCT "$WORK/src"
fi

echo "cam-develop: building OCCT $OCCT_TAG → $OCCT_PREFIX (takes a while)" >&2
GENERATOR="Unix Makefiles"
case "$(uname -s)" in
  # Git Bash has no make; WinLibs/MinGW ship ninja.
  MINGW* | MSYS* | CYGWIN*) GENERATOR="Ninja" ;;
esac
cmake -S "$WORK/src" -B "$WORK/build" -G "$GENERATOR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$OCCT_PREFIX" \
  -DBUILD_LIBRARY_TYPE=Static \
  -DBUILD_MODULE_Draw=FALSE \
  -DBUILD_MODULE_Visualization=FALSE \
  -DBUILD_MODULE_ApplicationFramework=TRUE \
  -DBUILD_MODULE_DataExchange=TRUE \
  -DBUILD_DOC_Overview=FALSE \
  -DUSE_D3D=FALSE -DUSE_DRACO=FALSE -DUSE_EIGEN=FALSE -DUSE_FFMPEG=FALSE \
  -DUSE_FREEIMAGE=FALSE -DUSE_FREETYPE=FALSE -DUSE_GLES2=FALSE -DUSE_OPENGL=FALSE \
  -DUSE_OPENVR=FALSE -DUSE_RAPIDJSON=FALSE -DUSE_TBB=FALSE -DUSE_TCL=FALSE \
  -DUSE_TK=FALSE -DUSE_VTK=FALSE -DUSE_XLIB=FALSE \
  -DINSTALL_DIR_LIB=lib -DINSTALL_DIR_INCLUDE=include >&2
# macOS has no nproc of its own.
JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu)"
cmake --build "$WORK/build" -j "$JOBS" >&2
cmake --install "$WORK/build" >&2
echo "cam-develop: OCCT $OCCT_TAG installed" >&2

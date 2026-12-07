#!/usr/bin/env bash
# Launch cam-develop with OCCT resource paths and sysroot libs.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SYS="${RUSTCHROME_SYSROOT:-$HOME/.local/opt/rustchrome-sysroot}"
OCCT_SRC="${OCCT_SRC:-$HOME/.cargo/registry/src/index.crates.io-1949cf8c6b5b557f/occt-sys-7.8.1/OCCT}"

export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$SYS/usr/bin:/usr/bin:/bin"
export LD_LIBRARY_PATH="$SYS/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export DISPLAY="${DISPLAY:-:10.0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
if [[ ! -d "$XDG_RUNTIME_DIR" ]]; then
  export XDG_RUNTIME_DIR="/tmp/runtime-$(id -u)"
  mkdir -p "$XDG_RUNTIME_DIR"
  chmod 700 "$XDG_RUNTIME_DIR"
fi

export CSF_OCCTResourcePath="$OCCT_SRC/src"
export CSF_StandardDefaults="$OCCT_SRC/src/StdResource"
export CSF_PluginDefaults="$OCCT_SRC/src/StdResource"
export CSF_XCAFDefaults="$OCCT_SRC/src/XCAFResource"
export CSF_STEPDefaults="$OCCT_SRC/src/XSTEPResource"
export CSF_XmlOcafResource="$OCCT_SRC/src/XmlOcafResource"
export CSF_ShadersDirectory="$OCCT_SRC/src/Shaders"

# Prefer local install (build machine). Fall back to cargo release output.
LOCAL_DIST="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/dist/cam-develop"
LOCAL_TARGET="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/target/release/cam-develop"
if [[ -x "$LOCAL_DIST" ]]; then
  BIN="$LOCAL_DIST"
elif [[ -x "$LOCAL_TARGET" ]]; then
  BIN="$LOCAL_TARGET"
else
  echo "Missing local binary — run scripts/build.sh first" >&2
  echo "  expected: $LOCAL_DIST" >&2
  exit 1
fi

exec "$BIN" "$@"

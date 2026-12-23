#!/usr/bin/env bash
# Launch cam-develop with OCCT resource paths and sysroot libs.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SYS="${RUSTCHROME_SYSROOT:-$HOME/.local/opt/rustchrome-sysroot}"
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
EXE=""

case "$(uname -s)" in
  MINGW* | MSYS* | CYGWIN*)
    # Windows (Git Bash): keep the user's PATH (MinGW runtime DLLs), C:/... paths.
    CACHE="$(cygpath -m "$CACHE")"
    # Git's own /mingw64/bin carries an older libstdc++-6.dll; the binary
    # needs the one of the compiler it was built with.
    if GXX="$(command -v g++)"; then
      export PATH="$(dirname "$GXX"):$PATH"
    fi
    EXE=".exe"
    ;;
  *)
    export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$SYS/usr/bin:/usr/bin:/bin"
    export LD_LIBRARY_PATH="$SYS/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    export DISPLAY="${DISPLAY:-:10.0}"
    export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
    if [[ ! -d "$XDG_RUNTIME_DIR" ]]; then
      export XDG_RUNTIME_DIR="/tmp/runtime-$(id -u)"
      mkdir -p "$XDG_RUNTIME_DIR"
      chmod 700 "$XDG_RUNTIME_DIR"
    fi
    ;;
esac

OCCT_RES="${OCCT_RES:-$CACHE/occt-V8_0_2/share/opencascade/resources}"
export CSF_OCCTResourcePath="$OCCT_RES"
export CSF_StandardDefaults="$OCCT_RES/StdResource"
export CSF_PluginDefaults="$OCCT_RES/StdResource"
export CSF_XCAFDefaults="$OCCT_RES/XCAFResource"
export CSF_STEPDefaults="$OCCT_RES/XSTEPResource"
export CSF_XmlOcafResource="$OCCT_RES/XmlOcafResource"
export CSF_ShadersDirectory="$OCCT_RES/Shaders"

# Prefer local install (build machine). Fall back to cargo release output.
LOCAL_DIST="$CACHE/dist/cam-develop$EXE"
LOCAL_TARGET="$CACHE/target/release/cam-develop$EXE"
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

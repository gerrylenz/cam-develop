# Shared env for cam-develop builds/tests (sourced by build.sh / test.sh).
# OCCT is process-global / not thread-safe — callers decide cargo flags.
#
# Build artifacts MUST stay on the local machine disk. Project source may live
# on NFS (/home/projekte); writing target/ there over WLAN is extremely slow.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SYS="${RUSTCHROME_SYSROOT:-$HOME/.local/opt/rustchrome-sysroot}"
LOCAL_CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"

# Windows (Git Bash / MSYS2): cargo, git, MinGW gcc, cmake and ninja come from
# the user's PATH (e.g. WinLibs); the Linux sysroot does not apply. Paths are
# handed to native tools in C:/... form.
case "$(uname -s)" in
  MINGW* | MSYS* | CYGWIN*) CAM_WINDOWS=1 ;;
  *) CAM_WINDOWS=0 ;;
esac
export CAM_WINDOWS

if [[ "$CAM_WINDOWS" == 1 ]]; then
  LOCAL_CACHE="$(cygpath -m "$LOCAL_CACHE")"
  # Git's own /mingw64/bin carries an older libstdc++-6.dll that comes first
  # in Git Bash; binaries built here (tests too) need the compiler's.
  if GXX="$(command -v g++)"; then
    export PATH="$(dirname "$GXX"):$PATH"
  fi
  # libgit2 in cargo often fails on Windows networks; the git CLI does not.
  export CARGO_NET_GIT_FETCH_WITH_CLI=true
  # opencascade-sys's OCCT finder declares cmake_minimum_required < 3.5,
  # which CMake 4 refuses without this.
  export CMAKE_POLICY_VERSION_MINIMUM="${CMAKE_POLICY_VERSION_MINIMUM:-3.5}"
  # Link with the LLD that comes with Rust (build.rs hands it to gcc); the GNU
  # linker stays when it is missing or with CAM_LINKER=gnu.
  unset CAM_LLD_DIR
  if [[ "${CAM_LINKER:-lld}" == lld ]]; then
    _lld="$(cygpath -m "$(rustc --print sysroot)")/lib/rustlib/x86_64-pc-windows-gnu/bin/gcc-ld"
    if [[ -f "$_lld/ld.lld.exe" ]]; then
      export CAM_LLD_DIR="$_lld"
    fi
    unset _lld
  fi
elif [[ "$(uname -s)" == Darwin ]]; then
  # macOS: clang from the Xcode command line tools, cmake from the PATH; the
  # Linux sysroot does not apply.
  export PATH="$HOME/.cargo/bin:$PATH"
  # Oldest macOS the program runs on, the same for OCCT, the bridges and Rust.
  export MACOSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET:-13.3}"
  # As on Windows: CMake 4 refuses opencascade-sys's OCCT finder otherwise.
  export CMAKE_POLICY_VERSION_MINIMUM="${CMAKE_POLICY_VERSION_MINIMUM:-3.5}"
else
  export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$SYS/usr/bin:/usr/bin:/bin"
  export CC="${CC:-gcc}"
  export CXX="${CXX:-g++}"
  export CPATH="${CPATH:-$SYS/usr/include:$SYS/usr/include/x86_64-linux-gnu}"
  export C_INCLUDE_PATH="${C_INCLUDE_PATH:-$SYS/usr/include:$SYS/usr/include/x86_64-linux-gnu}"
  export CPLUS_INCLUDE_PATH="${CPLUS_INCLUDE_PATH:-$SYS/usr/include/c++/14:$SYS/usr/include/x86_64-linux-gnu/c++/14:$SYS/usr/include:$SYS/usr/include/x86_64-linux-gnu}"
  export LIBRARY_PATH="${LIBRARY_PATH:-$SYS/usr/lib/x86_64-linux-gnu}"
  export LD_LIBRARY_PATH="$SYS/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
fi
LOCAL_TARGET="$LOCAL_CACHE/target"

mkdir -p "$LOCAL_TARGET"

# Always prefer local target. If CARGO_TARGET_DIR is unset OR points at a
# network filesystem / the NFS project tree, force the local cache path.
_force_local_target() {
  local want="$LOCAL_TARGET"
  local cur="${CARGO_TARGET_DIR:-}"
  local fs=""
  if [[ -n "$cur" ]]; then
    fs="$(findmnt -no FSTYPE -T "$cur" 2>/dev/null || true)"
  fi
  case "${fs}" in
    nfs|nfs4|cifs|smb|fuse.sshfs)
      echo "cam-develop: overriding networked CARGO_TARGET_DIR ($cur → $want)" >&2
      export CARGO_TARGET_DIR="$want"
      return
      ;;
  esac
  if [[ -z "$cur" ]]; then
    export CARGO_TARGET_DIR="$want"
    return
  fi
  # Also catch /home/projekte/... even if findmnt misreports.
  case "$cur" in
    /home/projekte/*|/mnt/*|/net/*)
      echo "cam-develop: overriding project-tree CARGO_TARGET_DIR ($cur → $want)" >&2
      export CARGO_TARGET_DIR="$want"
      ;;
    *)
      export CARGO_TARGET_DIR="$cur"
      ;;
  esac
}
_force_local_target
unset -f _force_local_target

# cargo with incremental builds: parts kept from a build that was broken off
# may not fit together, and linking then fails on every later build (seen
# 2026-12-28, with both linkers). They are dropped and it is built once more.
cam_cargo() {
  if [[ "${CARGO_INCREMENTAL:-0}" != 1 ]]; then
    cargo "$@"
    return
  fi
  local log rc=0 color=auto
  [[ -t 2 ]] && color=always
  log="$(mktemp)"
  { CARGO_TERM_COLOR="${CARGO_TERM_COLOR:-$color}" cargo "$@" 2>&1 | tee "$log" >&2; rc="${PIPESTATUS[0]}"; } || true
  if [[ "$rc" != 0 ]] && grep -qE 'undefined (symbol|reference)' "$log"; then
    echo "cam-develop: kept parts of earlier builds do not fit — building anew" >&2
    rm -rf "${CARGO_TARGET_DIR:?}/release/incremental"
    rc=0
    cargo "$@" || rc=$?
  fi
  rm -f "$log"
  return "$rc"
}

# OCCT 8, built once into the local cache by build-occt.sh (static libs).
export OCCT_TAG="${OCCT_TAG:-V8_0_2}"
if [[ -z "${OCCT_ROOT:-}" ]]; then
  export OCCT_ROOT="$LOCAL_CACHE/occt-$OCCT_TAG"
  OCCT_PREFIX="$OCCT_ROOT" bash "$ROOT/scripts/build-occt.sh" || return 1 2>/dev/null || exit 1
fi
# opencascade-sys finds OCCT through CMake (find_package) under this root.
export DEP_OCCT_ROOT="$OCCT_ROOT"
mkdir -p "$CARGO_TARGET_DIR/release"

# Ensure machine-local cargo config so plain `cargo build` (ohne Script) nicht
# wieder ins NFS-target schreibt. Datei ist gitignored.
_cargo_cfg="$ROOT/.cargo/config.toml"
mkdir -p "$ROOT/.cargo"
if [[ ! -f "$_cargo_cfg" ]] || ! grep -q "$LOCAL_TARGET" "$_cargo_cfg" 2>/dev/null; then
  cat > "$_cargo_cfg" <<EOF
# Auto-generated by scripts/occt-env.sh — local build artifacts only.
# Source may live on NFS; do not point target-dir at the project tree.
[build]
target-dir = "$LOCAL_TARGET"
EOF
  echo "cam-develop: wrote $_cargo_cfg → target-dir=$LOCAL_TARGET" >&2
fi
unset _cargo_cfg

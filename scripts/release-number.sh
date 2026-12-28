# shellcheck shell=bash
# Build numbers against the published releases; sourced by build.sh, build-appimage.sh,
# build-windows-zip.sh, build-macos-app.sh and release.sh.
#
# Every machine counts its builds itself. The update search compares version
# numbers only, so a release from a machine that lags behind would look older
# than one already published. The tags on GitHub are the common reference.
# Needs git only (public repository, no login).
RELEASE_REPO="gerrylenz/cam-develop"
# CAM_RELEASE_REMOTE: another repository to look at (for trying this out).
RELEASE_REMOTE="${CAM_RELEASE_REMOTE:-https://github.com/$RELEASE_REPO.git}"

# major.minor from Cargo.toml.
release_series() { # <project root>
  sed -n 's/^version = "\([0-9]*\.[0-9]*\)\..*/\1/p' "$1/Cargo.toml" | head -1
}

# Highest published build number of a series, empty when there is none.
# Fails when the tags cannot be read.
published_build() { # <major.minor>
  local tags limit=()
  # macOS has no timeout command.
  command -v timeout >/dev/null && limit=(timeout 30)
  tags="$(GIT_TERMINAL_PROMPT=0 ${limit[@]+"${limit[@]}"} git ls-remote --tags --refs "$RELEASE_REMOTE" 2>/dev/null)" || return 1
  sed -n "s#^.*refs/tags/v${1/./\\.}\.\([0-9][0-9]*\)\$#\1#p" <<<"$tags" | sort -n | tail -1
}

# Before a build: lifts the local counter to the highest published number, so
# the build gets a higher one. Never lowers it. Offline it only warns.
raise_build_number() { # <project root> <cache dir>
  local series published counter="$2/build_number" series_file="$2/build_number.series" own=""
  series="$(release_series "$1")"
  if ! published="$(published_build "$series")"; then
    echo "Warnung: GitHub nicht erreichbar, Build-Nummer nicht mit den Releases abgeglichen." >&2
    return 0
  fi
  [[ -n "$published" ]] || return 0
  # A counter of another series does not count (build.sh starts again at 0).
  if [[ -f "$counter" && "$(cat "$series_file" 2>/dev/null)" == "$series" ]]; then
    own="$(tr -cd '0-9' <"$counter")"
  fi
  if [[ -z "$own" ]] || ((own < published)); then
    mkdir -p "$2"
    printf '%s\n' "$published" >"$counter"
    printf '%s\n' "$series" >"$series_file"
    echo "Build-Nummer: auf GitHub ist v$series.$published die höchste, hier war es ${own:-keine} — es geht dort weiter."
  fi
}

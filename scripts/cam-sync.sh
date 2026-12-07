#!/usr/bin/env bash
# Gleicht cam-develop zwischen USB-Stick und Festplatte ab.
# Aufgerufen über scripts/toHdd und scripts/toUsb.
#
# rsync --checksum vergleicht den Dateiinhalt. Unveränderte Dateien
# werden übersprungen. Bei geänderten Dateien gehen nur die abweichenden
# Blöcke über die Leitung.
# Zeitstempel werden nicht mitkopiert: der Stick ist FAT, dessen Zeiten
# sind zu grob und würden sonst unveränderte Dateien anfassen.
set -euo pipefail

HDD_DIR="${CAM_HDD:-/home/projekte/cam-develop}"
DIR_NAME="cam-develop"

usage() {
  cat <<'EOF'
Verwendung:
  scripts/toHdd [--dry-run] [--delete] [usb-pfad]
  scripts/toUsb [--dry-run] [--delete] [usb-pfad]

  toHdd   USB-Stick  ->  /home/projekte/cam-develop
  toUsb   /home/projekte/cam-develop  ->  USB-Stick

Ohne usb-pfad wird ein entfernbarer Datenträger gesucht, auf dem
cam-develop liegt. Der Pfad darf der Mountpoint oder das Verzeichnis
cam-develop selbst sein.

  --dry-run, -n   zeigt die Änderungen, schreibt nichts
  --delete        entfernt im Ziel Dateien, die in der Quelle fehlen
                  (ohne diese Option bleiben solche Dateien liegen)

Festplattenpfad überschreiben:  CAM_HDD=/anderer/pfad scripts/toHdd
EOF
}

die() {
  echo "Fehler: $*" >&2
  exit 1
}

is_removable_source() {
  local src="$1" disk
  [[ "$src" == /dev/* ]] || return 1
  disk="$(lsblk -ndo PKNAME "$src" 2>/dev/null || true)"
  if [[ -z "$disk" ]]; then
    disk="$(basename "$src")"
  fi
  [[ -r "/sys/block/$disk/removable" ]] || return 1
  [[ "$(cat "/sys/block/$disk/removable")" == "1" ]]
}

resolve_given_usb() {
  local p="$1" parent
  if [[ -d "$p" ]]; then
    p="$(readlink -f "$p")"
    if [[ "$(basename "$p")" == "$DIR_NAME" ]]; then
      USB_DIR="$p"
      return
    fi
    USB_DIR="$p/$DIR_NAME"
    return
  fi
  parent="$(dirname "$p")"
  if [[ -d "$parent" && "$(basename "$p")" == "$DIR_NAME" ]]; then
    USB_DIR="$(readlink -f "$parent")/$DIR_NAME"
    return
  fi
  die "USB-Pfad nicht gefunden: $1"
}

discover_usb() {
  local -a preferred=() fallback=()
  local -A seen=()
  local base mnt real src mountpoint
  local -a roots=()

  [[ -d "/media/$USER" ]] && roots+=("/media/$USER")
  [[ -d "/run/media/$USER" ]] && roots+=("/run/media/$USER")
  [[ -d /media ]] && roots+=("/media")
  [[ -d /mnt ]] && roots+=("/mnt")

  shopt -s nullglob
  for base in "${roots[@]}"; do
    for mnt in "$base"/*; do
      [[ -d "$mnt" ]] || continue
      real="$(readlink -f "$mnt")"
      [[ -n "${seen[$real]:-}" ]] && continue
      src="$(findmnt -nro SOURCE --target "$mnt" 2>/dev/null || true)"
      [[ -n "$src" ]] || continue
      mountpoint="$(findmnt -nro TARGET --target "$mnt" 2>/dev/null || true)"
      [[ "$mountpoint" == "$real" ]] || continue
      is_removable_source "$src" || continue
      seen[$real]=1
      if [[ -d "$real/$DIR_NAME" ]]; then
        preferred+=("$real/$DIR_NAME")
      else
        fallback+=("$real/$DIR_NAME")
      fi
    done
  done
  shopt -u nullglob

  if [[ ${#preferred[@]} -eq 1 ]]; then
    USB_DIR="${preferred[0]}"
    return
  fi
  if [[ ${#preferred[@]} -gt 1 ]]; then
    echo "Mehrere USB-Sticks mit ${DIR_NAME} gefunden:" >&2
    printf '  %s\n' "${preferred[@]}" >&2
    die "Bitte den gewünschten Pfad angeben."
  fi
  if [[ ${#fallback[@]} -eq 1 ]]; then
    USB_DIR="${fallback[0]}"
    return
  fi
  if [[ ${#fallback[@]} -gt 1 ]]; then
    echo "Mehrere USB-Sticks gefunden, keiner enthält ${DIR_NAME}:" >&2
    printf '  %s\n' "${fallback[@]}" >&2
    die "Bitte den gewünschten Pfad angeben."
  fi
  die "Kein USB-Stick gefunden. Stick einhängen oder den Pfad angeben."
}

fstype_of() {
  findmnt -nro FSTYPE --target "$1" 2>/dev/null || true
}

direction="${1:-}"
if [[ $# -gt 0 ]]; then
  shift
fi

case "$direction" in
  to-hdd | to-usb) ;;
  -h | --help | "")
    usage
    exit 0
    ;;
  *)
    usage >&2
    die "Unbekannte Richtung: $direction"
    ;;
esac

dry_run=0
do_delete=0
usb_arg=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    -n | --dry-run) dry_run=1 ;;
    --delete) do_delete=1 ;;
    -h | --help)
      usage
      exit 0
      ;;
    --)
      shift
      break
      ;;
    -*)
      die "Unbekannte Option: $1"
      ;;
    *)
      if [[ -n "$usb_arg" ]]; then
        die "Nur ein USB-Pfad erlaubt."
      fi
      usb_arg="$1"
      ;;
  esac
  shift
done

if [[ $# -gt 0 ]]; then
  die "Nur ein USB-Pfad erlaubt."
fi

USB_DIR=""
if [[ -n "$usb_arg" ]]; then
  resolve_given_usb "$usb_arg"
else
  discover_usb
fi
[[ -n "$USB_DIR" ]] || die "USB-Pfad konnte nicht bestimmt werden."

hdd_dir="$(readlink -f "$HDD_DIR")"
usb_real="$USB_DIR"
if [[ -d "$USB_DIR" ]]; then
  usb_real="$(readlink -f "$USB_DIR")"
fi

[[ "$usb_real" != "$hdd_dir" ]] || die "Quelle und Ziel sind dasselbe Verzeichnis."
case "$usb_real/" in
  "$hdd_dir/"*) die "USB-Pfad liegt innerhalb der Festplatte: $usb_real" ;;
esac
case "$hdd_dir/" in
  "$usb_real/"*) die "Festplattenpfad liegt innerhalb des USB-Pfads: $hdd_dir" ;;
esac

case "$direction" in
  to-hdd)
    src="$usb_real"
    dest="$hdd_dir"
    label="USB -> Festplatte"
    ;;
  to-usb)
    src="$hdd_dir"
    dest="$usb_real"
    label="Festplatte -> USB"
    ;;
esac

[[ -d "$src" ]] || die "Quelle fehlt: $src"
if [[ -z "$(find "$src" -mindepth 1 -print -quit)" ]]; then
  die "Quelle ist leer, es wird nichts übertragen: $src"
fi

if [[ ! -d "$dest" ]]; then
  if [[ "$direction" == "to-usb" ]]; then
    parent="$(dirname "$dest")"
    [[ -d "$parent" ]] || die "USB-Stick ist nicht eingehängt: $parent"
    if [[ "$dry_run" -eq 0 ]]; then
      mkdir -p "$dest"
    fi
  else
    die "Ziel fehlt: $dest"
  fi
fi

opts=(
  -r
  --checksum
  --partial
  --human-readable
  --itemize-changes
  --info=stats2,progress2
)

dest_fs="$(fstype_of "$(dirname "$dest")")"
case "$dest_fs" in
  vfat | msdos | exfat)
    # FAT kann keine Symlinks speichern. Inhalte werden als Dateien kopiert.
    opts+=(--copy-links)
    ;;
  *)
    opts+=(--links)
    ;;
esac

if [[ "$dry_run" -eq 1 ]]; then
  opts+=(--dry-run)
fi
if [[ "$do_delete" -eq 1 ]]; then
  opts+=(--delete --delete-delay)
fi

echo "Richtung:  $label"
echo "Quelle:    $src"
echo "Ziel:      $dest"
echo "Abgleich:  Prüfsumme, nur geänderte Inhalte"
if [[ "$do_delete" -eq 1 ]]; then
  echo "Löschen:   ja, Ziel wird an die Quelle angeglichen"
else
  echo "Löschen:   nein, zusätzliche Dateien im Ziel bleiben"
fi
if [[ "$dry_run" -eq 1 ]]; then
  echo "Modus:     Probelauf, es wird nichts geschrieben"
fi
echo

rsync "${opts[@]}" -- "$src"/ "$dest"/

if [[ "$dry_run" -eq 0 ]]; then
  sync -- "$dest"
fi

#!/usr/bin/env bash
set -euo pipefail

# Assemble and verify Nova-C IM-3 lunar .pak tile pyramids (Linux / macOS / WSL).
# Supports Google Drive folder ID (via rclone or gdown) OR --local-dir containing
# direct .pak files or split chunks (*.pak.part00, *.pak.part01, ...).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
DRIVE_FOLDER_ID=""
LOCAL_DIR=""
TARGET_DIR="${HOME}/nova-c-im3-paks"
SKIP_IF_VERIFIED=0
FORCE=0
VERIFY_PAK=0

HEIGHT_NAME="height_l0_l8.pak"
HEIGHT_BYTES=19100308727
HEIGHT_SHA="cc6334144f1e9aa45e1e9182a73128994652be653978a0d02efabbae8e6bcc27"

ALBEDO_NAME="albedo_l0_l7.pak"
ALBEDO_BYTES=3284298769
ALBEDO_SHA="57bdce8a0405b6d1ed93f9fd88a5a8b46ee122f6ebe34306ea6de95d25f58b65"

usage() {
  cat <<EOF
Usage: $0 [options]
  --drive-folder-id <ID>   Google Drive folder ID (default folder: 11P8RavvRqZkQlyFePlIyJhkNrlAyr2Qa)
  --local-dir <DIR>        Local directory with downloaded .pak files or *.pak.part* chunks
  --target-dir <DIR>       Destination directory for verified .pak files (default: ${TARGET_DIR})
  --skip-if-verified       Skip copy/download if target files already match size & SHA-256
  --force                  Overwrite existing target files even if size matches
  --verify-pak             Also run 'pak_tiles verify' if compiled under target/{release,debug}
  -h, --help               Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --drive-folder-id) DRIVE_FOLDER_ID="$2"; shift 2 ;;
    --local-dir)       LOCAL_DIR="$2"; shift 2 ;;
    --target-dir)      TARGET_DIR="$2"; shift 2 ;;
    --skip-if-verified) SKIP_IF_VERIFIED=1; shift ;;
    --force)           FORCE=1; shift ;;
    --verify-pak)      VERIFY_PAK=1; shift ;;
    -h|--help)         usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

if [[ -f "${REPO_ROOT}/SHA256SUMS" ]]; then
  while read -r hash fname; do
    fname="${fname#\*}"
    case "${fname}" in
      "${HEIGHT_NAME}") HEIGHT_SHA="${hash}" ;;
      "${ALBEDO_NAME}") ALBEDO_SHA="${hash}" ;;
    esac
  done < "${REPO_ROOT}/SHA256SUMS"
fi

file_size_bytes() {
  if stat -c %s "$1" >/dev/null 2>&1; then
    stat -c %s "$1"
  else
    stat -f %z "$1"
  fi
}

sha256_file() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  else
    shasum -a 256 "$1" | awk '{print $1}'
  fi
}

verify_one() {
  local name="$1" expected_bytes="$2" expected_sha="$3"
  local path="${TARGET_DIR}/${name}"
  if [[ ! -f "${path}" ]]; then
    echo "  [MISS] ${name} not found in ${TARGET_DIR}" >&2
    return 1
  fi
  local actual_bytes
  actual_bytes="$(file_size_bytes "${path}")"
  if [[ "${actual_bytes}" != "${expected_bytes}" ]]; then
    echo "  [FAIL] ${name}: size ${actual_bytes} != expected ${expected_bytes}" >&2
    return 1
  fi
  echo "  [HASH] Verifying SHA-256 of ${name} (${actual_bytes} bytes)..."
  local actual_sha
  actual_sha="$(sha256_file "${path}")"
  if [[ "${actual_sha}" != "${expected_sha}" ]]; then
    echo "  [FAIL] ${name}: sha256 ${actual_sha} != expected ${expected_sha}" >&2
    return 1
  fi
  echo "  [OK]   ${name} verified (${actual_bytes} bytes, sha256 match)"
  return 0
}

stage_one() {
  local name="$1" expected_bytes="$2" src_dir="$3"
  local dest="${TARGET_DIR}/${name}"
  if [[ ${FORCE} -eq 0 && -f "${dest}" && "$(file_size_bytes "${dest}")" == "${expected_bytes}" ]]; then
    echo "  [SKIP] ${name} already present with expected size; will verify SHA-256."
    return 0
  fi
  local direct="${src_dir}/${name}"
  shopt -s nullglob
  local chunks=( "${src_dir}/${name}".part* )
  shopt -u nullglob

  if [[ -f "${direct}" ]]; then
    local real_src real_dst
    real_src="$(cd "$(dirname "${direct}")" && pwd)/$(basename "${direct}")"
    real_dst="$(cd "${TARGET_DIR}" && pwd)/${name}"
    if [[ "${real_src}" != "${real_dst}" ]]; then
      local tmp="${dest}.tmp.$$"
      echo "  [COPY] ${direct} -> ${dest}"
      cp "${direct}" "${tmp}"
      mv -f "${tmp}" "${dest}"
    fi
  elif [[ ${#chunks[@]} -gt 0 ]]; then
    local tmp="${dest}.tmp.$$"
    echo "  [JOIN] Assembling ${name} from ${#chunks[@]} chunks -> ${dest}"
    trap 'rm -f "${tmp}"' ERR
    cat "${chunks[@]}" > "${tmp}"
    mv -f "${tmp}" "${dest}"
    trap - ERR
  else
    echo "  [WARN] Could not find ${name} or ${name}.part* in ${src_dir}" >&2
  fi
}

mkdir -p "${TARGET_DIR}"
echo "=== Nova-C IM-3 Asset Setup ==="
echo "Target directory: ${TARGET_DIR}"

ALREADY_OK=0
if [[ ${SKIP_IF_VERIFIED} -eq 1 && ${FORCE} -eq 0 ]]; then
  if verify_one "${HEIGHT_NAME}" "${HEIGHT_BYTES}" "${HEIGHT_SHA}" && verify_one "${ALBEDO_NAME}" "${ALBEDO_BYTES}" "${ALBEDO_SHA}"; then
    ALREADY_OK=1
  fi
fi

if [[ ${ALREADY_OK} -eq 0 ]]; then
  SRC_DIR="${LOCAL_DIR}"
  if [[ -z "${SRC_DIR}" && -n "${DRIVE_FOLDER_ID}" ]]; then
    DL_DIR="${TARGET_DIR}/_drive_download"
    mkdir -p "${DL_DIR}"
    if command -v rclone >/dev/null 2>&1; then
      echo "Downloading Drive folder ${DRIVE_FOLDER_ID} with rclone..."
      rclone copy --drive-root-folder-id "${DRIVE_FOLDER_ID}" gdrive: "${DL_DIR}" --progress
    elif command -v gdown >/dev/null 2>&1; then
      echo "Downloading Drive folder ${DRIVE_FOLDER_ID} with gdown..."
      gdown --folder "https://drive.google.com/drive/folders/${DRIVE_FOLDER_ID}" -O "${DL_DIR}"
    else
      echo "ERROR: Neither rclone nor gdown is installed. Download from https://drive.google.com/drive/folders/${DRIVE_FOLDER_ID} and re-run with --local-dir <DIR>." >&2
      exit 1
    fi
    SRC_DIR="${DL_DIR}"
  fi

  if [[ -n "${SRC_DIR}" ]]; then
    stage_one "${HEIGHT_NAME}" "${HEIGHT_BYTES}" "${SRC_DIR}"
    stage_one "${ALBEDO_NAME}" "${ALBEDO_BYTES}" "${SRC_DIR}"
  fi

  echo "Verifying final .pak archives..."
  verify_one "${HEIGHT_NAME}" "${HEIGHT_BYTES}" "${HEIGHT_SHA}"
  verify_one "${ALBEDO_NAME}" "${ALBEDO_BYTES}" "${ALBEDO_SHA}"
fi

if [[ ${VERIFY_PAK} -eq 1 ]]; then
  PAK_BIN=""
  if [[ -x "${REPO_ROOT}/target/release/pak_tiles" ]]; then
    PAK_BIN="${REPO_ROOT}/target/release/pak_tiles"
  elif [[ -x "${REPO_ROOT}/target/debug/pak_tiles" ]]; then
    PAK_BIN="${REPO_ROOT}/target/debug/pak_tiles"
  fi
  if [[ -n "${PAK_BIN}" ]]; then
    "${PAK_BIN}" verify "${TARGET_DIR}/${HEIGHT_NAME}"
    "${PAK_BIN}" verify "${TARGET_DIR}/${ALBEDO_NAME}"
  else
    echo "WARN: pak_tiles not built yet; build with 'cargo build --release --bin pak_tiles' first." >&2
  fi
fi

echo ""
echo "=== Ready! Export NOVA_TILES_PAK ==="
echo "  export NOVA_TILES_PAK="${TARGET_DIR}""

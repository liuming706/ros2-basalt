#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
THIRD_PARTY_DIR="${REPO_ROOT}/third_party"
BASALT_DIR="${THIRD_PARTY_DIR}/basalt"
BASALT_REPO_URL="git@github.com:liuming706/basalt.git"
BASALT_BRANCH="feat/ros2_bag"
BASALT_CLONED_THIS_RUN=0
BASALT_WRAPPER_PATCH="${REPO_ROOT}/patches/basalt_ros2_compat.patch"
BASALT_CORE_PATCH="${REPO_ROOT}/patches/basalt_ros2_core.patch"
BASALT_HEADERS_OVERLAY="${REPO_ROOT}/patches"
MIN_CMAKE_VERSION="3.24.0"

version_ge() {
  [[ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | tail -n1)" == "$1" ]]
}

ensure_modern_cmake() {
  local cmake_cmd="cmake"
  local cmake_version=""

  if command -v cmake >/dev/null 2>&1; then
    cmake_version="$(cmake --version | awk 'NR==1 {print $3}')"
  fi

  if [[ -n "${cmake_version}" ]] && version_ge "${cmake_version}" "${MIN_CMAKE_VERSION}"; then
    printf '%s' "${cmake_cmd}"
    return 0
  fi

  echo "cmake >= ${MIN_CMAKE_VERSION} is required (found '${cmake_version:-none}')." >&2
  echo "Install a newer CMake, for example with: python3 -m pip install --user 'cmake>=${MIN_CMAKE_VERSION},<4'" >&2
  exit 1
}

require_command() {
  local cmd="$1"
  local package_hint="$2"
  if ! command -v "${cmd}" >/dev/null 2>&1; then
    echo "Missing required command '${cmd}'. Install it first (${package_hint})." >&2
    exit 1
  fi
}

ensure_vcpkg_tools() {
  local cmd answer
  local -a missing=() install_cmd=()
  for cmd in curl zip unzip tar; do
    if ! command -v "${cmd}" >/dev/null 2>&1; then
      missing+=("${cmd}")
    fi
  done
  if (( ${#missing[@]} == 0 )); then
    return 0
  fi

  echo "Missing vcpkg tools: ${missing[*]}" >&2
  if ! command -v apt-get >/dev/null 2>&1; then
    echo "apt-get is unavailable. Install the missing tools manually and rerun this script." >&2
    exit 1
  fi
  if (( EUID != 0 )); then
    require_command sudo "run 'apt-get install ${missing[*]}' as root"
    install_cmd=(sudo)
  fi
  install_cmd+=(apt-get install -y "${missing[@]}")

  printf 'Run "%s"? [y/N] ' "${install_cmd[*]}" >&2
  if ! read -r answer || [[ "${answer,,}" != y && "${answer,,}" != yes ]]; then
    echo "Installation cancelled. Basalt setup stopped." >&2
    exit 1
  fi

  "${install_cmd[@]}"
  for cmd in "${missing[@]}"; do
    require_command "${cmd}" "apt install ${cmd}"
  done
}

mkdir -p "${THIRD_PARTY_DIR}"

CMAKE_BIN="$(ensure_modern_cmake)"
echo "Using cmake from ${CMAKE_BIN}"

require_command git "apt install git"
require_command ninja "apt install ninja-build"
require_command cc "apt install build-essential"
require_command c++ "apt install build-essential"
require_command python3 "apt install python3"
ensure_vcpkg_tools

NINJA_BIN="$(command -v ninja)"
CC_BIN="$(command -v cc)"
CXX_BIN="$(command -v c++)"
BUILD_JOBS="${BASALT_BUILD_JOBS:-2}"

if [[ ! -d "${BASALT_HEADERS_OVERLAY}/basalt-headers" ]]; then
  echo "Missing Basalt headers overlay at ${BASALT_HEADERS_OVERLAY}/basalt-headers" >&2
  exit 1
fi

basalt_vcpkg_triplet() {
  case "$(uname -m)" in
    aarch64|arm64) printf '%s' "arm64-linux" ;;
    *) printf '%s' "x64-linux" ;;
  esac
}

verify_mei_installation() {
  local triplet="$1"
  local include_dir="${BASALT_DIR}/build/relwithdebinfo/vcpkg_installed/${triplet}/include/basalt"
  local mei_header="${include_dir}/camera/mei_camera.hpp"
  local generic_header="${include_dir}/camera/generic_camera.hpp"
  local serialization_header="${include_dir}/serialization/headers_serialization.h"

  if [[ ! -f "${mei_header}" ]] \
      || ! grep -q "MeiCamera" "${generic_header}" \
      || ! grep -q "MeiCamera" "${serialization_header}"; then
    echo "Basalt Mei camera support was not installed from the overlay." >&2
    echo "Expected Mei registration under ${include_dir}" >&2
    echo "Delete ${BASALT_DIR}/build/relwithdebinfo and rerun this script." >&2
    exit 1
  fi
  echo "Verified Mei camera support in ${include_dir}"
}

configure_core_vcpkg_manifest() {
  local manifest_path="${BASALT_DIR}/vcpkg.json"
  if [[ ! -f "${manifest_path}" ]]; then
    echo "Expected Basalt manifest at ${manifest_path}" >&2
    exit 1
  fi

  python3 - "${manifest_path}" <<'PY'
import json
import sys
from pathlib import Path

manifest_path = Path(sys.argv[1])
data = json.loads(manifest_path.read_text())

data["dependencies"] = [
    "eigen3",
    "fmt",
    "magic-enum",
    "nlohmann-json",
    "tbb",
    "basalt-headers",
    "opengv",
]
data["overrides"] = []

manifest_path.write_text(json.dumps(data, indent=2) + "\n")
PY
}

export VCPKG_OVERLAY_PORTS="${BASALT_HEADERS_OVERLAY}"
echo "Using vcpkg overlay ports from ${VCPKG_OVERLAY_PORTS}"

apply_patch_once() {
  local patch_path="$1"
  local description="$2"
  if git -C "${BASALT_DIR}" apply --reverse --check "${patch_path}" \
      >/dev/null 2>&1; then
    echo "${description} is already applied"
  else
    git -C "${BASALT_DIR}" apply --check "${patch_path}"
    git -C "${BASALT_DIR}" apply "${patch_path}"
    echo "Applied ${description}"
  fi
}

update_basalt_checkout() {
  if [[ ! -d "${BASALT_DIR}/.git" ]]; then
    if [[ -e "${BASALT_DIR}" ]]; then
      echo "Basalt path exists but is not a Git checkout: ${BASALT_DIR}" >&2
      exit 1
    fi
    echo "Cloning Basalt branch ${BASALT_BRANCH} from ${BASALT_REPO_URL}"
    git clone --recursive --branch "${BASALT_BRANCH}" \
      "${BASALT_REPO_URL}" "${BASALT_DIR}"
    BASALT_CLONED_THIS_RUN=1
    echo "Using newly cloned Basalt branch ${BASALT_BRANCH}"
    return
  fi

  BASALT_CLONED_THIS_RUN=0
  echo "Using existing Basalt checkout without modifying it: ${BASALT_DIR}"
}

update_basalt_checkout

if [[ "${BASALT_CLONED_THIS_RUN}" == "1" ]]; then
  apply_patch_once "${BASALT_WRAPPER_PATCH}" "basalt_wrapper estimator patch"
  apply_patch_once "${BASALT_CORE_PATCH}" "basalt_wrapper core-only build patch"

  # Avoid the upstream GUI, dataset, test, and device dependency graph. The ROS 2
  # node needs only the estimator library and uses the system OpenCV from rosdep.
  configure_core_vcpkg_manifest
else
  echo "Skipping Basalt source patches and manifest changes for existing checkout"
fi

if [[ "${BASALT_CLONED_THIS_RUN}" == "1" &&
      -x "${BASALT_DIR}/thirdparty/vcpkg/bootstrap-vcpkg.sh" ]]; then
  if [[ ! -x "${BASALT_DIR}/thirdparty/vcpkg/vcpkg" ]] \
      || ! "${BASALT_DIR}/thirdparty/vcpkg/vcpkg" version >/dev/null 2>&1; then
    rm -f "${BASALT_DIR}/thirdparty/vcpkg/vcpkg"
    "${BASALT_DIR}/thirdparty/vcpkg/bootstrap-vcpkg.sh" -disableMetrics
  fi
elif [[ ! -x "${BASALT_DIR}/thirdparty/vcpkg/vcpkg" ]]; then
  echo "Existing Basalt checkout has no bootstrapped vcpkg; refusing to modify it." >&2
  echo "Bootstrap vcpkg manually or remove the checkout to let this script clone a fresh one." >&2
  exit 1
fi

"${CMAKE_BIN}" --preset relwithdebinfo \
  -S "${BASALT_DIR}" \
  -B "${BASALT_DIR}/build/relwithdebinfo" \
  -DBASALT_BUILD_ROS2_WRAPPER_CORE_ONLY=ON \
  -DVCPKG_OVERLAY_PORTS:STRING="${BASALT_HEADERS_OVERLAY}" \
  -DCXX_MARCH="${BASALT_CXX_MARCH:-native}" \
  -DCMAKE_MAKE_PROGRAM="${NINJA_BIN}" \
  -DCMAKE_C_COMPILER="${CC_BIN}" \
  -DCMAKE_CXX_COMPILER="${CXX_BIN}"
verify_mei_installation "$(basalt_vcpkg_triplet)"
"${CMAKE_BIN}" --build "${BASALT_DIR}/build/relwithdebinfo" -j"${BUILD_JOBS}"
verify_mei_installation "$(basalt_vcpkg_triplet)"

if [[ "${BASALT_STRIP_LIBRARY:-0}" == "1" ]]; then
  strip --strip-debug "${BASALT_DIR}/build/relwithdebinfo/libbasalt.so"
  echo "Stripped Basalt debug symbols for packaging"
fi

echo "Basalt is ready at ${BASALT_DIR}"

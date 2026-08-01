#!/usr/bin/env bash
# Install the I-3DVO overlay into the pinned aerial-autonomy-stack workspace.
#
# Why a copy and not a symlink: `sim_run.sh` bind-mounts only
# `aircraft/aircraft_ws/src` into the aircraft container, so a symlink pointing
# anywhere outside that directory resolves on the host but dangles inside the
# container. The package is therefore copied in, with `i3dvo/` and `aas/`
# vendored alongside it so `find_packages()` installs all three into the
# container's site-packages -- no pip step and no change to AAS's own files.
#
# The copy is registered in the submodule's .git/info/exclude, so
# `git submodule status` stays clean. Re-run after editing i3dvo/ or aas/.
#
#   ./ros2/install_overlay.sh              install or refresh
#   ./ros2/install_overlay.sh --uninstall  remove it again

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
AAS_SRC="${REPO_ROOT}/third_party/aerial-autonomy-stack/aircraft/aircraft_ws/src"
TARGET="${AAS_SRC}/i3dvo_avoidance"
EXCLUDE_ENTRY="aircraft/aircraft_ws/src/i3dvo_avoidance/"

if [[ ! -d "${AAS_SRC}" ]]; then
  echo "error: ${AAS_SRC} not found." >&2
  echo "Run: git submodule update --init third_party/aerial-autonomy-stack" >&2
  exit 1
fi

if [[ -n "${1:-}" && "${1}" != "--uninstall" ]]; then
  echo "error: unknown argument '${1}'. Use no argument, or --uninstall." >&2
  exit 1
fi

# The only irreversible line in this script. Refuse to run it on anything that
# is not the directory this script owns.
if [[ "${TARGET}" != */aircraft_ws/src/i3dvo_avoidance ]]; then
  echo "error: refusing to remove unexpected path '${TARGET}'." >&2
  exit 1
fi
rm -rf "${TARGET}"

if [[ "${1:-}" == "--uninstall" ]]; then
  echo "Removed ${TARGET}"
  exit 0
fi

cp -r "${REPO_ROOT}/ros2/i3dvo_avoidance" "${TARGET}"
cp -r "${REPO_ROOT}/i3dvo" "${TARGET}/i3dvo"
cp -r "${REPO_ROOT}/aas" "${TARGET}/aas"
find "${TARGET}" -name '__pycache__' -type d -prune -exec rm -rf {} +

# Mission files are read from aircraft_resources/missions by mission_node.
MISSIONS="${REPO_ROOT}/third_party/aerial-autonomy-stack/aircraft/aircraft_resources/missions"
MISSION_NAMES=()
for path in "${REPO_ROOT}"/ros2/missions/*.yaml; do
  MISSION_NAMES+=("$(basename "${path}")")
done
for name in "${MISSION_NAMES[@]}"; do
  cp "${REPO_ROOT}/ros2/missions/${name}" "${MISSIONS}/${name}"
done

# Keep the submodule's own git status clean.
SUBMODULE_GIT="$(git -C "${REPO_ROOT}/third_party/aerial-autonomy-stack" rev-parse --git-dir)"
EXCLUDE_FILE="${SUBMODULE_GIT}/info/exclude"
mkdir -p "$(dirname "${EXCLUDE_FILE}")"
for entry in "${EXCLUDE_ENTRY}" "${MISSION_NAMES[@]/#/aircraft/aircraft_resources/missions/}"; do
  if ! grep -qxF "${entry}" "${EXCLUDE_FILE}" 2>/dev/null; then
    echo "${entry}" >> "${EXCLUDE_FILE}"
  fi
done

echo "Installed ${TARGET}"
for name in "${MISSION_NAMES[@]}"; do
  echo "Installed ${MISSIONS}/${name}"
done
echo
echo "Next, from third_party/aerial-autonomy-stack/tools_and_docs:"
echo "  ./sim_build.sh                       # first build takes ~45 min"
echo "  NUM_QUADS=2 DEV=true ./sim_run.sh"
echo "then inside the aircraft container:"
echo "  colcon build --packages-select i3dvo_avoidance && source install/setup.bash"
echo "  ros2 run i3dvo_avoidance i3dvo_avoidance --ros-args -r __ns:=/Drone\$DRONE_ID -p use_sim_time:=true"

#!/usr/bin/env bash
# Run INSIDE the container (bash sim/build_crazysim.sh).
# Follows the current CrazySim README:
#   - official cflib installed from source (not pip release, not a submodule)
#   - firmware SITL built with cmake/make
#   - MuJoCo backend: packages in sim/requirements.txt (+ drone-models submodule)
# Versions are pinned in sim/versions.env and sim/requirements.txt.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # repo root (/work in the container)
cd "$ROOT"
trap 'echo; echo "BUILD FAILED at line $LINENO of sim/build_crazysim.sh: $BASH_COMMAND"' ERR

# Pinned commits (CRAZYSIM_COMMIT, CFLIB_COMMIT), so an outside update can't break a build.
source "$ROOT/sim/versions.env"

# fetch <folder> <url> <commit>: clone at the pinned commit. A folder that is already
# there is left alone, with a warning if it is on another commit.
fetch() {
    local dir=$1 url=$2 commit=$3 have
    if [ ! -d "$dir" ]; then
        git clone "$url" "$dir"
        git -C "$dir" checkout --quiet --detach "$commit"
    fi
    have=$(git -C "$dir" rev-parse HEAD 2>/dev/null || echo unknown)
    if [ "$have" != "$commit" ]; then
        echo "WARNING: $dir is at $have, not the pinned $commit."
        echo "         Building it as it is. For the pinned version, rename the folder and re-run."
        return
    fi
    # Also on a re-run, so a download that was cut off gets finished.
    git -C "$dir" submodule update --init --recursive
}
fetch CrazySim https://github.com/gtfactslab/CrazySim.git "$CRAZYSIM_COMMIT"
fetch crazyflie-lib-python https://github.com/bitcraze/crazyflie-lib-python.git "$CFLIB_COMMIT"

# Ubuntu 22.04's pip is too old for cflib's build backend in editable mode,
# so upgrade the build tools and do a regular (non-editable) install.
python3 -m pip install --user -U pip setuptools wheel
# Pinned packages first, so that cflib accepts them instead of picking its own versions.
python3 -m pip install --user -r sim/requirements.txt
(cd crazyflie-lib-python && python3 -m pip install --user .)

cd CrazySim/crazyflie-firmware

# drone-models is a submodule of tools/crazyflie-simulation (nested), normally
# already fetched by the recursive clone. Only fetch it if it is empty.
SIM=tools/crazyflie-simulation
if [ ! -f "$SIM/simulator_files/mujoco/drone-models/pyproject.toml" ]; then
    (cd "$SIM" && git submodule update --init simulator_files/mujoco/drone-models)
fi

mkdir -p sitl_make/build
# Only the firmware (cf2). "make all" also builds a Gazebo plugin, which the MuJoCo
# simulator does not use, and which fails the whole build where Gazebo is not set up.
(cd sitl_make/build && cmake .. && make cf2 -j4)

# Our four-drone spawn list (1 m apart along x)
cp "$ROOT/sim/agents.txt" "$SIM/drone_spawn_list/surg_four.txt"

echo
echo "Build finished. Launch with:"
echo "  bash sim/launch_headless.sh -m cf2x_T350 -f surg_four.txt"

#!/usr/bin/env bash
# One-shot setup of the grc_meta / BDD / motion-spec workspace in ~/ws
# for the collab_icra simulation demo.
#
#   bash ~/ws/setup-collab-icra.sh            # auto-detects the ROS distro
#   ROS_DISTRO=jazzy bash ~/ws/setup-collab-icra.sh
#   GRC_GIT_TRANSPORT=https bash ~/ws/setup-collab-icra.sh   # no GitHub SSH key
#
# Safe to rerun: an existing checkout is updated (--ff) instead of re-cloned.
set -euo pipefail

WS="${GRC_WS:-$HOME/ws}"
GEN="$WS/generation"
TRANSPORT="${GRC_GIT_TRANSPORT:-ssh}"

say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
die() { printf '\033[1;31mError: %s\033[0m\n' "$*" >&2; exit 1; }

# --- ROS distro -------------------------------------------------------------
if [ -z "${ROS_DISTRO:-}" ]; then
    for d in jazzy lyrical; do
        [ -f "/opt/ros/$d/setup.bash" ] && { ROS_DISTRO=$d; break; }
    done
fi
[ -n "${ROS_DISTRO:-}" ] || die "no ROS 2 found in /opt/ros (jazzy or lyrical). Set ROS_DISTRO=..."
[ -f "/opt/ros/$ROS_DISTRO/setup.bash" ] || die "/opt/ros/$ROS_DISTRO/setup.bash not found"
say "Workspace: $WS   ROS distro: $ROS_DISTRO   git transport: $TRANSPORT"

command -v git >/dev/null || die "git is missing"
command -v uv  >/dev/null || die "uv is missing: pip install uv  (or https://astral.sh/uv)"

# --- 1. clone grc_meta and run its setup ------------------------------------
mkdir -p "$WS/src"
if [ ! -d "$WS/src/grc_meta/.git" ]; then
    url=git@github.com:secorolab/grc_meta.git
    [ "$TRANSPORT" = https ] && url=https://github.com/secorolab/grc_meta.git
    say "Cloning grc_meta"
    git clone "$url" "$WS/src/grc_meta"
    mode=()
else
    say "grc_meta already present: updating repos and rebuilding what moved"
    mode=(--ff)
fi

# 2. generation folder for motion-spec output, ignored by colcon
mkdir -p "$GEN"
touch "$GEN/COLCON_IGNORE"
export MOTION_SPEC_GEN="$GEN"

say "Running grc_meta script-setup (rosdep, venv, colcon build)"
say "If it stops with an 'apt-get install' line: run that line, then rerun this script."
GRC_GIT_TRANSPORT="$TRANSPORT" "$WS/src/grc_meta/script-setup" "${mode[@]}" "$WS" "$ROS_DISTRO"

# --- 3. shell startup lines -------------------------------------------------
case "${SHELL:-}" in *zsh) rc="$HOME/.zshrc"; ext=zsh ;; *) rc="$HOME/.bashrc"; ext=bash ;; esac
ENV_FILE="$WS/setup-grc.$ext"
[ -f "$ENV_FILE" ] || die "expected $ENV_FILE after setup, not found"

marker="# >>> grc collab_icra >>>"
if ! grep -qF "$marker" "$rc" 2>/dev/null; then
    say "Adding MOTION_SPEC_GEN and the workspace environment to $rc"
    cat >> "$rc" <<EOF

$marker
export MOTION_SPEC_GEN="$GEN"
source "\$($WS/src/grc_meta/script-grc source)"
# <<< grc collab_icra <<<
EOF
fi

# --- 4. motion-spec setup + health check ------------------------------------
say "Sourcing $ENV_FILE and installing STST through motion-spec"
# The env file is written for your login shell (zsh or bash), so source it there.
"${SHELL:-bash}" -c "source '$ENV_FILE' && export MOTION_SPEC_GEN='$GEN' \
    && motion-spec setup --prefix \"\$GRC_WS\" \
    && { motion-spec health --target mujoco || echo '(health check reported problems, see above)'; }"

say "Done. Open a NEW terminal (or: source $ENV_FILE && export MOTION_SPEC_GEN=$GEN)"
echo "Then run the demo with:  $WS/run-collab-icra.sh help"

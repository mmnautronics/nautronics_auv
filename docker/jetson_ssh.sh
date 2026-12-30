# shellcheck shell=bash
# Shared by deploy.sh and fetch.sh: one SSH connection, so the password is
# asked only once.
TARGET=${1:-sye@192.168.1.10}
DEST=auv_ws/src/nautronics_auv
# shellcheck disable=SC2034  # used by deploy.sh
MODELS=auv_vision/models
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$REPO" || exit

_dir=$(mktemp -d)
SSH=(ssh -o ConnectTimeout=8 -o "ControlPath=$_dir/s")
export GIT_SSH_COMMAND="ssh -o ControlPath=$_dir/s"
trap '"${SSH[@]}" -O exit "$TARGET" 2>/dev/null || true; rm -rf "$_dir"' EXIT
"${SSH[@]}" -o ControlMaster=yes -o ControlPersist=yes -fN "$TARGET"

on_jetson() { "${SSH[@]}" "$TARGET" "cd $DEST && $1"; }

# Files saved from inside the container belong to root; give them back to the
# user, otherwise git on the Jetson cannot update them.
fix_owner() {
    on_jetson 'if docker inspect auv >/dev/null 2>&1; then
        docker exec auv chown -R "$(id -u):$(id -g)" /workspace/src/nautronics_auv; fi'
}

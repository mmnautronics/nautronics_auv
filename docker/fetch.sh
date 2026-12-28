#!/bin/bash
# Jetson -> laptop: brings the commits made on the Jetson to this computer.
# The Jetson needs no internet; push to GitHub from here afterwards.
# usage: docker/fetch.sh [user@host]
set -euo pipefail
# shellcheck source=docker/jetson_ssh.sh
source "$(dirname "${BASH_SOURCE[0]}")/jetson_ssh.sh"

fix_owner
if [[ -n $(on_jetson "git status --porcelain") ]]; then
    echo "note: the Jetson has uncommitted changes, they are NOT fetched:" >&2
    on_jetson "git status --short" >&2
fi

BRANCH=$(on_jetson "git symbolic-ref --short HEAD")
git fetch "$TARGET:$DEST" "$BRANCH"
if [[ $(git symbolic-ref --short HEAD) == "$BRANCH" ]]; then
    if ! git merge --ff-only FETCH_HEAD; then
        echo "Not merged. If both sides have new commits, run: git merge FETCH_HEAD" >&2
        exit 1
    fi
elif git show-ref --quiet "refs/heads/$BRANCH"; then
    git switch "$BRANCH"
    git merge --ff-only FETCH_HEAD
else
    git switch -c "$BRANCH" FETCH_HEAD
fi
echo "This computer is on '$BRANCH'. To send it to GitHub: git push -u origin $BRANCH"

#!/bin/bash
# Laptop -> Jetson: sends the commits of the current branch and the YOLO models.
# usage: docker/deploy.sh [user@host]
set -euo pipefail
# shellcheck source=docker/jetson_ssh.sh
source "$(dirname "${BASH_SOURCE[0]}")/jetson_ssh.sh"

BRANCH=$(git symbolic-ref --short HEAD)
if [[ -n $(git status --porcelain --untracked-files=no) ]]; then
    echo "note: uncommitted changes on this computer are NOT sent; commit them first." >&2
fi

"${SSH[@]}" "$TARGET" "mkdir -p $DEST && cd $DEST && { test -d .git || git init -q -b none; }"
fix_owner
if [[ -n $(on_jetson "git status --porcelain --untracked-files=no") ]]; then
    echo "The Jetson has uncommitted changes. Commit them there and run docker/fetch.sh first." >&2
    exit 1
fi
# updateInstead: a push also updates the files on the Jetson
on_jetson "git config receive.denyCurrentBranch updateInstead
    git config user.name '$(git config user.name)'
    git config user.email '$(git config user.email)'"
if ! git push "$TARGET:$DEST" "$BRANCH"; then
    echo "The Jetson has commits this computer does not. Run docker/fetch.sh first." >&2
    exit 1
fi
on_jetson "git switch -q '$BRANCH'"

# Not in git, because of .gitignore
if [[ -d $MODELS ]]; then
    rsync -rt -e "${SSH[*]}" "$MODELS"/ "$TARGET:$DEST/$MODELS/"
fi
echo "The Jetson is on '$BRANCH': $(on_jetson 'git log -1 --format="%h %s"')"
echo "Run 'auv build' there if files, launch files, configs or messages changed."

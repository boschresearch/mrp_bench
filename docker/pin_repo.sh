#!/bin/bash
# Check out the last commit before $PIN_DATE on the current branch of a git repo.
set -e
cd "$1"
c=$(git rev-list -1 --before="${PIN_DATE:-2023-02-22}" HEAD)
if [ -n "$c" ]; then git checkout -q "$c"; fi
echo "[pin] $1 -> $(git log -1 --format='%h %ad' --date=short)"

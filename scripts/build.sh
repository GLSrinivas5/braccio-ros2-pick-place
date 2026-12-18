#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
python3 scripts/check.py
plugin=src/runtime_link_attacher
rev=3bc594bbb076756b80fc3c3969f3283b94d935d7
if [[ ! -e "$plugin" ]]; then
  git clone --no-checkout https://github.com/PasFar/runtime_link_attacher.git "$plugin"
  git -C "$plugin" checkout --detach "$rev"
fi
if [[ $(git -C "$plugin" rev-parse HEAD) != "$rev" || -n $(git -C "$plugin" status --porcelain) ]]; then
  echo "Check the plugin revision and local edits. No files replaced."
  exit 1
fi
colcon build --symlink-install

#!/bin/sh
# Clones ForeverValidator at the commit this port was verified against.
set -e
FV_COMMIT=d3692efb0be6b4c43e34b4abc98b48499ac912bc
DIR=$(cd "$(dirname "$0")/.." && pwd)/third_party/ForeverValidator
if [ ! -d "$DIR/.git" ]; then
  git clone https://github.com/Skycrafter-dev/ForeverValidator.git "$DIR"
fi
git -C "$DIR" fetch --quiet origin
git -C "$DIR" checkout --quiet "$FV_COMMIT"
echo "ForeverValidator $FV_COMMIT at $DIR"

#!/bin/bash
# Compile a separate UI executable from the operator's working tree.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
build=${1:-$HOME/ws_moveit/build/ruka_ball}
echo "cdece0a8eed3411b4c5636725db0cb5525fc2508c33fe5b46bd8b88f73417d1e  $here/../src/ruka_cv.cpp" | sha256sum -c
tmp=$(mktemp -d)
cd "$build"
patch --batch --fuzz=0 -o "$tmp/ruka_cv.cpp" "$here/../src/ruka_cv.cpp" < "$here/cyphal.patch"
flags=CMakeFiles/ruka_cv.dir/flags.make
read -ra args <<< "$(sed -n 's/^CXX_[A-Z]* = //p' "$flags" | tr '\n' ' ')"
/usr/bin/c++ "${args[@]}" -c "$tmp/ruka_cv.cpp" -o "$tmp/node.o"
read -ra link <<< "$(cat CMakeFiles/ruka_cv.dir/link.txt)"
test "${link[2]}" = -o
/usr/bin/c++ "$tmp/node.o" -o "$tmp/ruka_cv" "${link[@]:4}"
echo "$tmp/ruka_cv"

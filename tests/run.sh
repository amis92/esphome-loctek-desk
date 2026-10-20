#!/usr/bin/env bash
# Builds and runs the host-side unit tests. Needs g++ (or clang++).
# Only the ESPHome-free sources are compiled: protocol.cpp and motion.cpp.
set -euo pipefail
cd "$(dirname "$0")"
CXX="${CXX:-g++}"
SRC=../components/loctek_desk
FLAGS=(-std=c++17 -Wall -Wextra -Werror -O1 -g -D_GLIBCXX_ASSERTIONS)
if [[ "$(uname -s)" == Linux ]]; then
  FLAGS+=(-fsanitize=address,undefined)
fi
mkdir -p build
libs=()
for f in "$SRC/protocol.cpp" "$SRC/motion.cpp"; do
  if [[ -f "$f" ]]; then libs+=("$f"); fi
done
for t in test_*.cpp; do
  name="${t%.cpp}"
  "$CXX" "${FLAGS[@]}" -o "build/$name" "$t" "${libs[@]}"
  "./build/$name"
done

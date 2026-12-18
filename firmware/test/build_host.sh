#!/bin/sh
# Compile the sketch for the PC with mocked Arduino/LoRa. Usage: sh build_host.sh <out> [-D flags...]
# Example: sh build_host.sh /tmp/relay -DNODE_ROLE=ROLE_RELAY -DNODE_ID=3
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$1"; shift
g++ -std=gnu++11 -O1 -Wall -Wextra -Wno-unused-function -Wno-unused-variable \
    -I"$HERE/mocks" -I"$HERE/../gods_hand_node" "$@" \
    -x c++ "$HERE/../gods_hand_node/gods_hand_node.ino" \
    -x c++ "$HERE/mocks/mock_runtime.cpp" "$HERE/mocks/mock_main.cpp" -o "$OUT"

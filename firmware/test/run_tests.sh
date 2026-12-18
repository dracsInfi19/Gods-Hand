#!/bin/sh
# Firmware checks that run on a PC (need g++): core unit tests, build matrix, end-to-end simulation.
# Run with: sh firmware/test/run_tests.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
echo "== core unit tests"
g++ -std=c++11 -Wall -Wextra -I"$HERE/../gods_hand_node" "$HERE/test_core.cpp" -o /tmp/gh_test_core && /tmp/gh_test_core
echo "== build matrix (4 roles x 3 boards x GPS on/off)"
for role in "ROLE_SOS 1" "ROLE_SOS 2" "ROLE_RELAY 3" "ROLE_GATEWAY 0"; do
  set -- $role
  for board in BOARD_GENERIC_DEVKIT BOARD_TTGO_LORA32 BOARD_HELTEC_V2; do
    for gps in 0 1; do
      sh "$HERE/build_host.sh" /tmp/gh_matrix -DNODE_ROLE=$1 -DNODE_ID=$2 -DBOARD=$board -DUSE_GPS=$gps
    done
  done
done
echo "build matrix OK"
echo "== end-to-end simulation (about 60 s)"
python3 "$HERE/e2e_host.py"

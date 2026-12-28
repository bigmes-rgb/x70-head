#!/bin/bash
# The head's network lines against stray packets: the real viscaPoll() and viscaLinkGone() of x70_head.ino, cut out of
# the sketch, with a UDP port that behaves as the ESP32 core's (while a packet lies there unread, no other comes in).
#   bash tests/second_line_test.sh
set -e
cd "$(dirname "$0")/.."
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
awk '/^void viscaLinkGone\(\)/{p=1} /^\/\/ -+ updates from GitHub/{p=0} p' x70_head/x70_head.ino > "$t/poll.inc"
grep -q "void viscaPoll()" "$t/poll.inc"
g++ -std=c++17 -O1 -Wall -I"$t" tests/second_line_test.cpp -o "$t/a"
"$t/a"

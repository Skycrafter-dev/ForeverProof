#!/bin/sh
# The whole-tick vector sets used by the README's results (set the game files first):
#   A10_MAP        A10-Acrobatic.Challenge.Gbx
#   A10_REPLAY     a finished A10 replay (8.80, by Phip)
#   A01_REPLAY     the A01 TAS replay with the uber at race tick 1022 (17.61)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
: "${A10_MAP:?}" "${A10_REPLAY:?}" "${A01_REPLAY:?}"
MAP=$A10_MAP OUT=$HERE/vtick_a10 sh "$HERE/build_vtick.sh"
REPLAY=$A10_REPLAY OUT=$HERE/vtick_a10fin STARTS=0,100,500,780,850,870,875,878,879 sh "$HERE/build_vtick.sh"
REPLAY=$A10_REPLAY OUT=$HERE/vtick_a10full STARTS=$(seq -s, 0 100 800),$(seq -s, 810 10 870),879 sh "$HERE/build_vtick.sh"
REPLAY=$A01_REPLAY OUT=$HERE/vtick_a01 STARTS=1000,1015,1020,1021,1022 sh "$HERE/build_vtick.sh"
REPLAY=$A01_REPLAY OUT=$HERE/vtick_a01full STARTS=$(seq -s, 0 100 1700),$(seq -s, 1710 10 1760) sh "$HERE/build_vtick.sh"

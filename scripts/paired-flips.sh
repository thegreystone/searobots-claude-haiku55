#!/usr/bin/env bash
# Paired comparison of two Haiku55Batch runs over the same seeds.
#
# usage: scripts/paired-flips.sh before.txt after.txt
#
# Prints, for every seed present in both runs, how the outcome changed, e.g.
#   LOSS->WIN 5
#   WIN->LOSS 2
# Because the simulation is deterministic per seed, these flips are the right way to judge a
# change: an unpaired win-rate gap of a few games out of 96 is within noise.
set -euo pipefail

if [[ $# -ne 2 ]]; then
	echo "usage: $0 before.txt after.txt" >&2
	exit 2
fi

extract() {
	grep -E '^seed=' "$1" | awk '{print $1, $2}' | sort
}

join <(extract "$1") <(extract "$2") \
	| awk '{ transitions[$2 "->" $3]++ } END { for (t in transitions) print t, transitions[t] }' \
	| sort

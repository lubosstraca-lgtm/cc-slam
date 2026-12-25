#!/bin/bash
# Builds and runs the standalone engine tests of all plugins (pure C++17, no CloudCompare / Qt).
# Used by CI (.github/workflows/build.yml); run locally from the repository root: tests/run_all.sh
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${OUT:-/tmp/slam-tests}
mkdir -p "$OUT"
CXX="${CXX:-g++} -O2 -std=c++17 -pthread -Wall -Wextra -Werror -Islamkit/core"
SK=slamkit/core
N=qSlamNormals/core V=qSlamVector/core G=qSlamGround/core H=qGhostFilter/core T=qTreeSeg/core

# the shared engine sources are compiled once (objects), the tests only link them
obj() { local o="$OUT/$(echo "$1" | tr '/' '_').o"; [ "$o" -nt "$1" ] || $CXX -c "$1" -I$V -I$N -I$G -I$H -I$T -o "$o"; echo "$o"; }
build() {
	local name=$1; shift; echo "--- $name"
	local args=()
	for a in "$@"; do if [[ "$a" == */core/*.cpp ]]; then args+=("$(obj "$a")"); else args+=("$a"); fi; done
	$CXX "${args[@]}" -o "$OUT/$name"
}
run() { build "$@"; "$OUT/$1" > "$OUT/$1.log" 2>&1 || { tail -20 "$OUT/$1.log"; exit 1; }; tail -1 "$OUT/$1.log"; }

# SLAM normals
build normals_core -I$N tests/normals/run_core.cpp $N/SlamNormalsCore.cpp $SK/Voxel.cpp
# SLAM vectorization
build vector_edge -I$V tests/vector/run_edge.cpp $V/EdgeCore.cpp
build vector_shape -I$V tests/vector/run_shape.cpp $V/EdgeCore.cpp
run vector_join -I$V tests/vector/run_join.cpp $V/EdgeCore.cpp $V/EdgeDxf.cpp
run vector_arcs -I$V tests/vector/run_arcs.cpp $V/EdgeCore.cpp $V/EdgeDxf.cpp
build vector_dev -I$V tests/vector/run_dev.cpp $V/EdgeCore.cpp
build vector_room -I$V tests/vector/run_room.cpp $V/EdgeCore.cpp
build vector_open -I$V tests/vector/run_open.cpp $V/EdgeCore.cpp
run vector_trace -I$V tests/vector/run_trace.cpp $V/LineCore.cpp $V/TraceCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_wire -I$V tests/vector/run_wire.cpp $V/WireCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_shape2 -I$V tests/vector/run_shape2.cpp $V/EdgeCore.cpp
# SLAM ground (terrain levels; the terrain edge tool of the vectorization)
run ground -I$V -I$G tests/ground/run_ground.cpp $V/EdgeCore.cpp $G/GroundCore.cpp
# Ghost filter
run ghosts_core -I$H tests/ghosts/run_core.cpp $H/GhostCore.cpp $SK/Trajectory.cpp
build ghosts_file -I$H tests/ghosts/run_file.cpp $H/GhostCore.cpp $SK/Trajectory.cpp
# TreeSeg (console app, needs data: built only)
build treeseg_cli -I$T tests/treeseg/treeseg_cli.cpp $T/TreeSegCore.cpp $T/TreeSegDxf.cpp
# Line tracing V2 (lines, drawn profiles, wires) with its own copy of the shared code
(
	V=v2/qSlamVector/core W=v2/qSlamTraceV2/core
	E="$W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp v2/slamkit/core/RunIndex.cpp"
	for t in v2:lines seed_v2:seed edit_v2:edit corner_v2:corner profsec_v2:profsec wire_v2:wire wirenet:wirenet profile_v2:profile; do
		run tracev2_${t#*:} -I$V -I$W tests/v2/run_${t%:*}.cpp $E
	done
)
# slamkit
run slamkit -I$SK tests/slamkit/run_slamkit.cpp $SK/RunIndex.cpp $SK/Trajectory.cpp $SK/Voxel.cpp
echo "all engine tests passed"

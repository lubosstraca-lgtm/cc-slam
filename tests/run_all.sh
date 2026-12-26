#!/bin/bash
# Builds and runs the standalone engine tests of all plugins (pure C++17, no CloudCompare / Qt).
# Used by CI (.github/workflows/build.yml); run locally from the repository root: tests/run_all.sh
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${OUT:-/tmp/slam-tests}
C=qSlamCheck/core
P=qSlamPano/core
mkdir -p "$OUT"
CXX="${CXX:-g++} -O2 -std=c++17 -pthread -Wall -Wextra -Werror -Islamkit/core"
SK=slamkit/core
N=qSlamNormals/core V=qSlamVector/core G=qSlamGround/core H=qGhostFilter/core T=qTreeSeg/core T2=qTreeSegV2/core W=qSlamTraceV2/core I=qSlamIntensity/core B=qSlamBrush/core

# the shared engine sources are compiled once (objects), the tests only link them
obj() { local o="$OUT/$(echo "$1" | tr '/' '_').o"; [ "$o" -nt "$1" ] || $CXX -c "$1" -I$V -I$N -I$G -I$H -I$T -I$T2 -I$C -I$P -I$W -I$I -I$B -IqSlamFind/core -o "$o"; echo "$o"; }
build() {
	local name=$1; shift; echo "--- $name"
	local args=()
	for a in "$@"; do if [[ "$a" == */core/*.cpp ]]; then args+=("$(obj "$a")"); else args+=("$a"); fi; done
	$CXX "${args[@]}" -o "$OUT/$name"
}
run() { build "$@"; "$OUT/$1" > "$OUT/$1.log" 2>&1 || { tail -20 "$OUT/$1.log"; exit 1; }; tail -1 "$OUT/$1.log"; }

# SLAM normals
build normals_core -I$N tests/normals/run_core.cpp $N/SlamNormalsCore.cpp $N/PyramidNormals.cpp $N/ScannerPath.cpp $SK/Voxel.cpp
run normals_merged -I$N tests/normals/run_merged.cpp $N/SlamNormalsCore.cpp $N/PyramidNormals.cpp $N/ScannerPath.cpp $SK/Voxel.cpp
run normals_pyramid -I$N tests/normals/run_pyramid.cpp $N/SlamNormalsCore.cpp $N/PyramidNormals.cpp $N/ScannerPath.cpp $SK/Voxel.cpp
# SLAM vectorization
build vector_edge -I$V tests/vector/run_edge.cpp $V/EdgeCore.cpp
build vector_shape -I$V tests/vector/run_shape.cpp $V/EdgeCore.cpp
run vector_join -I$V tests/vector/run_join.cpp $V/EdgeCore.cpp $V/EdgeDxf.cpp
run vector_arcs -I$V tests/vector/run_arcs.cpp $V/EdgeCore.cpp $V/EdgeDxf.cpp
build vector_dev -I$V tests/vector/run_dev.cpp $V/EdgeCore.cpp
build vector_room -I$V tests/vector/run_room.cpp $V/EdgeCore.cpp
build vector_open -I$V tests/vector/run_open.cpp $V/EdgeCore.cpp
run vector_trace -I$V tests/vector/run_trace.cpp $V/LineCore.cpp $V/TraceCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
ESTN=1 "$OUT/vector_trace" > "$OUT/vector_trace_estn.log" 2>&1 || { tail -20 "$OUT/vector_trace_estn.log"; exit 1; }; echo "pipes without normals: $(tail -1 $OUT/vector_trace_estn.log)"
LAZYN=1 "$OUT/vector_trace" > "$OUT/vector_trace_lazyn.log" 2>&1 || { tail -20 "$OUT/vector_trace_lazyn.log"; exit 1; }; echo "pipes, normals only where traced: $(tail -1 $OUT/vector_trace_lazyn.log)"
run vector_beam -I$V tests/vector/run_beam.cpp $V/LineCore.cpp $V/TraceCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_sharpness -I$V tests/vector/run_sharpness.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_arms -I$V tests/vector/run_arms.cpp $V/TraceCore.cpp $V/WireCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_profile -I$V tests/vector/run_profile.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_wire -I$V tests/vector/run_wire.cpp $V/WireCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run vector_shape2 -I$V tests/vector/run_shape2.cpp $V/EdgeCore.cpp
run vector_holes -I$V tests/vector/run_holes.cpp $V/WallHoles.cpp $V/EdgeCore.cpp
run vector_frame -I$V tests/vector/run_frame.cpp $V/WallFrame.cpp $V/EdgeCore.cpp $V/EdgeDxf.cpp
# Line tracing V2 (lines and drawn profiles; V1 numbers printed for comparison)
run tracev2_lines -I$V -I$W tests/v2/run_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_seed -I$V -I$W tests/v2/run_seed_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_edit -I$V -I$W tests/v2/run_edit_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_corner -I$V -I$W tests/v2/run_corner_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_profsec -I$V -I$W tests/v2/run_profsec_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_wire -I$V -I$W tests/v2/run_wire_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_wirenet -I$V -I$W tests/v2/run_wirenet.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_presets -I$V -I$W tests/v2/run_presets_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfilePresets.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_hand -I$V -I$W tests/v2/run_hand_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfilePresets.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
run tracev2_profile -I$V -I$W tests/v2/run_profile_v2.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $SK/RunIndex.cpp
# The highlighter (brush_file needs data: built only)
run brush -I$V -I$W -I$B -Itests/brush tests/brush/run_brush.cpp $B/BrushCore.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $V/TraceCore.cpp $SK/RunIndex.cpp
build brush_file -I$V -I$W -I$B -Itests/brush tests/brush/brush_file.cpp $B/BrushCore.cpp $W/TraceV2.cpp $W/WireNet.cpp $V/ProfileCore.cpp $V/LineCore.cpp $V/EdgeCore.cpp $V/TraceCore.cpp $SK/RunIndex.cpp
# SLAM intensity (raw XT32 pcap reader, normalisation over passes; intensity_file needs data: built only)
run intensity -I$I tests/intensity/run_intensity.cpp $I/HesaiRaw.cpp $I/IntensityCore.cpp $SK/Trajectory.cpp
build intensity_file -I$I tests/intensity/intensity_file.cpp $I/HesaiRaw.cpp $I/IntensityCore.cpp $SK/Trajectory.cpp
# SLAM ground (terrain levels; the terrain edge tool of the vectorization)
run ground -I$V -I$G tests/ground/run_ground.cpp $V/EdgeCore.cpp $G/GroundCore.cpp
run ground_ramp -I$G tests/ground/run_ramp.cpp $G/GroundCore.cpp
run ground_scenes -I$G tests/ground/run_scenes.cpp $G/GroundCore.cpp
run ground_layers -I$G tests/ground/run_layers.cpp $G/TerrainLayers.cpp $G/GroundCore.cpp
run ground_export -I$G tests/ground/run_export.cpp $G/DtmExport.cpp $G/GroundCore.cpp
# Ghost filter
run treeseg_ground -I$T tests/treeseg/run_ground.cpp $T/TreeSegCore.cpp
run ghosts_core -I$H tests/ghosts/run_core.cpp $H/GhostCore.cpp $SK/Trajectory.cpp
build ghosts_file -I$H tests/ghosts/run_file.cpp $H/GhostCore.cpp $SK/Trajectory.cpp
# TreeSeg (console app, needs data: built only)
build treeseg_cli -I$T tests/treeseg/treeseg_cli.cpp $T/TreeSegCore.cpp $T/TreeSegDxf.cpp
# TreeSeg V2 engine
run treeseg2_synth -I$T2 tests/treeseg2/run_synth.cpp $T2/TreeSeg2Core.cpp $T2/TreeGrow.cpp $T2/TreeTerrain.cpp
build treeseg2_cli -I$T2 tests/treeseg2/treeseg2_cli.cpp $T2/TreeSeg2Core.cpp $T2/TreeGrow.cpp $T2/TreeTerrain.cpp
# SLAM panorámy (pano_check potrebuje dáta: len sa zostaví)
run pano -I$P tests/pano/run_pano.cpp $P/PanoCore.cpp
build pano_check -I$P tests/pano/pano_check.cpp $P/PanoCore.cpp
# search by example
run find -IqSlamFind/core tests/find/run_find.cpp qSlamFind/core/PatternFind.cpp
# slamkit
run xray_tiff -IqXRay/core tests/xray/run_tiff.cpp qXRay/core/TiledTiff.cpp
run check_gcp -IqSlamCheck/core tests/check/run_gcp.cpp qSlamCheck/core/GcpCore.cpp
build check_gcp_file -IqSlamCheck/core tests/check/run_gcp_file.cpp qSlamCheck/core/GcpCore.cpp
run slamkit -I$SK tests/slamkit/run_slamkit.cpp $SK/RunIndex.cpp $SK/Trajectory.cpp $SK/Voxel.cpp
run clip -I$SK tests/slamkit/run_clip.cpp
# DGN V8 export (zlib in the tests; SLAMKIT_DGN_SEED=<seed.dgn> adds a conversion with a real seed)
run dgn -I$SK tests/dgn/run_dgn.cpp $SK/DgnV8.cpp $SK/DxfDgn.cpp -lz
build dxf2dgn -I$SK tests/dgn/dxf2dgn.cpp $SK/DgnV8.cpp $SK/DxfDgn.cpp -lz
echo "all engine tests passed"

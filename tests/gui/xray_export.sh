#!/bin/bash
# X-ray export in a real CloudCompare on Linux (Xvfb + Mesa), no dialogs:
#   tests/gui/xray_export.sh <CloudCompare binary> <out dir>
# The qXRay plugin builds a synthetic scene in S-JTSK-like coordinates (global shift) with red
# 1 m markers at known places, sets a top orthographic view and exports (see qXRay.cpp, XRayExport.cpp:
# SLAMKIT_XRAY_TEST_RUN / _SYNTH / _WAIT, SLAMKIT_XRAY_TEST="area;res;format;path").
# Building CloudCompare: clone CloudCompare at the CC commit of the CI, init CCCoreLib (+ its
# nanoflann), QDarkStyleSheet, qPCP; link the plugin folders into plugins/private; cmake -G Ninja
# -DOPTION_BUILD_CCVIEWER=OFF -DPLUGIN_...=ON (as in .github/workflows/build.yml); cmake --install.
set -e
CC=$1; OUT=${2:-/tmp/xray_test}
mkdir -p "$OUT"
Xvfb :98 -screen 0 1600x1000x24 -nolisten tcp >/dev/null 2>&1 &
XV=$!
trap "kill $XV" EXIT
sleep 2
run() { DISPLAY=:98 LIBGL_ALWAYS_SOFTWARE=1 SLAMKIT_XRAY_TEST_RUN=$1 SLAMKIT_XRAY_TEST_SYNTH=1 SLAMKIT_XRAY_TEST_WAIT=3000 \
        SLAMKIT_XRAY_TEST="$2" timeout 900 "$CC" 2>&1 | grep "X-ray test" || true; }
run nofilter "2;0.05;1;$OUT/plain.png"     # one block, PNG: walls + markers must be where expected
run 1        "2;0.01;0;$OUT/xray.tif"      # 4 blocks, GeoTIFF with the X-ray filter
run nofilter "0;0.02;3;$OUT/tiles.png"     # current view, PNG tiles
ls -la "$OUT"

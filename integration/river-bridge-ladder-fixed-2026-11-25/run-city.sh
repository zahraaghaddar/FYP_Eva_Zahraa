#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
for arg in "$@"; do
    if [[ "$arg" == --moving-obstacle || "$arg" == --reroute || "$arg" == --reroute-late || "$arg" == --stop-only ]]; then
        exec bash "$root/run-safety-display.sh" --city "$@"
    fi
done
flags="-O2 -std=c++17 -DTINYXML_USE_STL -DTIXML_USE_STL"
includes=""
libs=""
if [[ "$(uname -s)" == Darwin ]]; then
    prefix="$(brew --prefix)"
    includes="-I$prefix/include"
    flags="$flags -Wno-deprecated-declarations -DGL_DO_NOT_WARN_IF_MULTI_GL_VERSION_HEADERS_INCLUDED"
    libs="-L$prefix/lib -lGLEW -lmuparser -framework OpenGL -framework GLUT"
fi
make -C "$root/simulatorCore/src" ../lib/libsimCatoms3D.a -j4 GLOBAL_CCFLAGS="$flags" GLOBAL_INCLUDES="$includes"
make -C "$root/applicationsSrc/catoms3DLadderPairs" -j4 GLOBAL_CCFLAGS="$flags" GLOBAL_INCLUDES="$includes" GLOBAL_LIBS="$libs"
if [[ "${1:-}" == --build-only ]]; then exit 0; fi
scenario=city_river.xml
if [[ "${1:-}" == --blocked-landing ]]; then scenario=city_river_blocked_landing.xml; shift; fi
export CATOMS_NATIVE_PLANNER="$root/applicationsBin/catoms3DLadderPairs/nativePairPlanner"
run_dir="$(mktemp -d "$root/applicationsBin/city-run.XXXXXX")"
cp "$root/applicationsBin/catoms3DLadderPairs/$scenario" "$run_dir/scenario.xml"
cd "$run_dir"
echo "Run logs: $run_dir"
if [[ "${1:-}" == --headless ]]; then
    exec "$root/applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs" -a 12345 -c scenario.xml -t -s 4000000000
fi
exec "$root/applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs" -a 12345 -c scenario.xml -r

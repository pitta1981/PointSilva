#!/bin/zsh
# Builds one of the headless harnesses in this directory against an existing
# Ninja build of PointSilva Studio:
#
#     bench/harness/build.sh <viewer build dir> <harness.cpp> <output name>
#
# The harness is compiled with the viewer's own flags (taken from the build
# directory) and linked against the viewer's object files — everything except
# main.cpp.o — so it exercises exactly the code that build contains. Building
# the same harness against two build directories (say, a worktree of an older
# commit and the current tree) and comparing their output is how a change to
# the LOD or selection code can be checked for identical results:
#
#   lodbench  <cloud> [--budget N] [--zoom F] [--spacing PX] [--color elev|density|attr:N]
#             LOD re-evaluation + rebuild and render times, with and without a
#             PointMask; hashes of the geometry handed to VTK and of the frame.
#   seltest   <cloud> [zoom]     lasso / surface / noise queries: size, hash, time.
#   masktest  <cloud> <tmp dir>  PointMask behaviour and persistence checks.
#   styletest <cloud> [0|1]      renders per synthetic mouse event (offscreen).
#   guitest   <cloud>            the same through the real window (opens it briefly).
set -e
B=${1:A}; SRC=${2:A}; OUT=$3
cd $B
# Object paths of the PointSilvaStudio target (studio/CMakeLists.txt).
EXE=PointSilvaStudio
DIR=studio/CMakeFiles/$EXE.dir
CC=$(ninja -t commands $DIR/render/LodManager.cpp.o | tail -1)
CC=${CC//$DIR\/render\/LodManager.cpp.o/$OUT.o}
CC=$(echo "$CC" | sed -E "s# -c [^ ]*LodManager.cpp# -c $SRC#")
eval "$CC"
LD=$(ninja -t commands $EXE | tail -1)
LD=${LD//$DIR\/app\/main.cpp.o/$OUT.o}
LD=$(echo "$LD" | sed -E "s# -o $EXE # -o $OUT #")
eval "$LD"
echo "built $B/$OUT"

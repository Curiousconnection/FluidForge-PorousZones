#!/bin/bash
# Reverse-direction check (room -> window) on an existing WtAdapter case: same mesh + porous zone,
# flow enters through the 19 heat-exchanger face fields (fixed total pressure 0 = still room air)
# and leaves through the spigot face ("inlet" patch) with a fixed volumetric flow rate.
# usage: wt_reverse.sh <source case dir> <name> <Q m3/s> [iterations] [rev|fwd]
# fwd = original direction, only the flow rate is changed (for 30/90 m3/h comparisons).
source /usr/lib/openfoam/openfoam2506/etc/bashrc
set -e
SRC=$(readlink -f "$1"); NAME=$2; Q=$3; ITER=${4:-1500}; DIR=${5:-rev}
DST=~/wt_reverse/$NAME
rm -rf "$DST"; mkdir -p "$DST"
cp -r "$SRC/system" "$SRC/constant" "$SRC/0" "$DST/"
cd "$DST"
rm -rf constant/polyMesh/sets

FD="foamDictionary -disableFunctionEntries"
if [ "$DIR" = fwd ]; then
  $FD -entry boundaryField.inlet.volumetricFlowRate -set "constant $Q" 0/U >/dev/null 2>&1
else
$FD -entry internalField -set "uniform (-1 0 0)" 0/U >/dev/null 2>&1
$FD -entry boundaryField.inlet -set "{ type flowRateOutletVelocity; volumetricFlowRate constant $Q; value uniform (0 0 0); }" 0/U >/dev/null 2>&1
for f in k omega; do
  v=$($FD -entry boundaryField.inlet.value -value 0/$f)
  $FD -entry boundaryField.inlet -set "{ type inletOutlet; inletValue $v; value $v; }" 0/$f >/dev/null 2>&1
done
for i in $(seq -w 1 19); do
  $FD -entry boundaryField.outlet_$i -set "{ type pressureInletOutletVelocity; value uniform (0 0 0); }" 0/U >/dev/null 2>&1
  $FD -entry boundaryField.outlet_$i -set "{ type totalPressure; p0 uniform 0; value uniform 0; }" 0/p >/dev/null 2>&1
done
fi
$FD -entry endTime -set $ITER system/controlDict >/dev/null 2>&1
$FD -entry writeInterval -set $ITER system/controlDict >/dev/null 2>&1

decomposePar -force > log.decomposePar 2>&1
mpirun -np 16 simpleFoam -parallel > log.simpleFoam 2>&1
echo "done $NAME"

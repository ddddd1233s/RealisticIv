#!/usr/bin/env bash
set -euo pipefail
report_dir="${1:-mts-api-report}"
signatures="$report_dir/public-signatures.txt"
bytecode="$report_dir/moving-vehicle-bytecode.txt"
metadata="$report_dir/mcmod.info"
summary="$report_dir/compatibility-summary.txt"
for file in "$signatures" "$bytecode" "$metadata"; do
  if [[ ! -s "$file" ]]; then echo "Missing API report input: $file" >&2; exit 1; fi
done
: > "$summary"
pass() { printf 'PASS %s\n' "$1" | tee -a "$summary"; }
require() {
  local file="$1" needle="$2" description="$3"
  if ! grep -Fq "$needle" "$file"; then
    echo "FAIL: missing $description ($needle) in $file" >&2
    exit 1
  fi
  pass "$description"
}
require "$metadata" '"version": "25.0.0"' 'exact MTS version 25.0.0 metadata'
require "$metadata" '"mcversion": "1.12.2"' 'Minecraft 1.12.2 metadata'
for symbol in 'public void update();' 'groundDeviceCollective' 'headingVector' 'sideVector' 'getMass' 'motion' 'rotation'; do
  require "$signatures" "$symbol" "vehicle/chassis API: $symbol"
done
for symbol in 'frontLeftGDB' 'frontRightGDB' 'rearLeftGDB' 'rearRightGDB' 'groundedGroundDevices' 'getGroundDevices'; do
  require "$signatures" "$symbol" "four-corner topology: $symbol"
done
for symbol in 'wheelbasePoint' 'contactThisTick' 'angularVelocity' 'motiveFrictionVar' 'lateralFrictionVar' 'getWidth' 'getHeight'; do
  require "$signatures" "$symbol" "wheel contact API: $symbol"
done
for symbol in 'contactPoint' 'isGrounded' 'isAirborne' 'isBlockedVertically' 'isAbleToDoGroundOperations' 'isCollided' 'contactedEntity' 'isUsingLiquidBoxes' 'collisionDepth'; do
  require "$signatures" "$symbol" "ground-box API: $symbol"
done
for symbol in 'getBlockHit' 'isBlockLiquid' 'getBlockSlipperiness' 'isBlockSolid' 'blockPosition' 'hitPosition' 'drivenWheels' 'currentGearVar' 'gearRatioVar' 'running' 'dragCoefficientVar' 'axleRatioVar'; do
  require "$signatures" "$symbol" "terrain/powertrain API: $symbol"
done
line_forces=$(grep -n -m1 'Method getForcesAndMotions:()V' "$bytecode" | cut -d: -f1)
line_ground=$(grep -n -m1 'Method performGroundOperations:()V' "$bytecode" | cut -d: -f1)
line_move=$(grep -n -m1 'Method moveVehicle:()V' "$bytecode" | cut -d: -f1)
if [[ -z "$line_forces" || -z "$line_ground" || -z "$line_move" ]] || (( line_forces >= line_ground || line_ground >= line_move )); then
  echo "FAIL: MTS update boundary order changed (forces=$line_forces ground=$line_ground move=$line_move)" >&2
  exit 1
fi
pass "update() order: getForcesAndMotions -> performGroundOperations -> moveVehicle"
printf 'MTS 25.0.0 / Minecraft 1.12.2 reflective API contract passed.\n' | tee -a "$summary"

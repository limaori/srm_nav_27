#!/usr/bin/env bash
# Rebuild the tilted MID-360 prior from the official map-frame cloud. Keep COS intact.
set -e
cd "$(dirname "$(readlink -f "$0")")/../.."
source scripts/setup/env_srm27.sh
export SRM27_ROBOT_MODEL=dongshao SRM27_DONGSHAO_MODE=normal
bundle="$PWD/maps/pcd/map_bundles/rmul_2027_dongshao"
./scripts/mapping/build_zloc_map_bundle.sh --simulation --name rmul_2027 \
  --out-bundle "$bundle" --x-min 0 --x-max 12.6 --y-min 0 --y-max 8.6 \
  --query-step 1.25 --bundle-step 1.0 --scan-voxel 0.07 --map-voxel 0.08
printf '%s\n' '{"map_name":"rmul_2027","robot_model":"dongshao","dongshao_mode":"normal","mode":"sim"}' > "$bundle/nav_debug.json"

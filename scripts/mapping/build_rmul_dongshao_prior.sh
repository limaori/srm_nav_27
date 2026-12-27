#!/usr/bin/env bash
# Rebuild the tilted MID-360 prior from the official map-frame cloud. Keep COS intact.
set -e
cd "$(dirname "$(readlink -f "$0")")/../.."
source scripts/setup/env_srm27.sh
export SRM27_ROBOT_MODEL=dongshao SRM27_DONGSHAO_MODE=normal
field="${1:-rmul_2027}"
case "$field" in
  rmul_2027) xmax=12.6; ymax=8.6 ;;
  rmuc_2027) xmax=28.0; ymax=16.0 ;;
  *) echo "Usage: $0 [rmul_2027|rmuc_2027]" >&2; exit 2 ;;
esac
bundle="$PWD/maps/pcd/map_bundles/${field}_dongshao"
./scripts/mapping/build_zloc_map_bundle.sh --simulation --name "$field" \
  --out-bundle "$bundle" --x-min 0 --x-max "$xmax" --y-min 0 --y-max "$ymax" \
  --query-step 1.25 --bundle-step 1.0 --scan-voxel 0.07 --map-voxel 0.08
printf '{"map_name":"%s","robot_model":"dongshao","dongshao_mode":"normal","mode":"sim"}\n' \
  "$field" > "$bundle/nav_debug.json"

#!/bin/bash
# Fetch the two figure-8 runs of the authors' public Drive folder (578 MB):
# PERAL (16 cm robot) and the Mecanum robot with a fixed LiDAR.
# Usage: docker/fetch_data.sh <data>
set -euo pipefail
out=${1:?usage: fetch_data.sh <data>}
get() { # id size file
  local file="$out/$3"
  mkdir -p "$(dirname "$file")"
  if [ "$(stat -c %s "$file" 2>/dev/null)" = "$2" ]; then return; fi
  curl -fsSL -C - --retry 5 -o "$file" \
    "https://drive.usercontent.google.com/download?id=$1&export=download&confirm=t"
  if [ "$(stat -c %s "$file")" != "$2" ]; then
    echo "$file is incomplete or was refused by Google Drive (expected $2 bytes)" >&2
    exit 1
  fi
}
get 1mW8LlXtQ3DnOUzRurpWNmzvSuKE3oNY6 230088704 haloball_fig8/bag.mcap
get 1ejLpnVG8WnVWjQuJ1dngRizsZ2MMqKh4 114161 haloball_fig8/odom.csv
get 1zNx7g7zgc5yz0lHPjsRyjMB0jZtt54X3 6234971 haloball_fig8/map.pcd
get 1EsVx9X2G_kT_4BxzZCxMGfnBH_r3P4KS 331739136 car_fig8/bag.mcap
get 1Mo7eR82PWKTZOvKAvi27vtdVvgKlR2hX 167965 car_fig8/odom.csv
get 1O9klY3NEFGWqTjddaLHV-FQVah-o60TR 9052187 car_fig8/map.pcd
(cd "$out" && sha256sum -- */bag.mcap)

#!/usr/bin/env bash
# Builds and runs official HKU HBA (hku-mars/HBA, RA-L 2023) on the LIO-SAM
# export of dataset 2, for an accuracy comparison with our in-house BA.
#
# Input : /home/hong/data2/export_liosam/official/{pcd/, pose.json}
# Output: pose_iter_{1,2,3}.json (optimized poses after each pass)
set -u
DATA=/home/hong/data2
SCRIPTS=$(cd "$(dirname "$0")" && pwd)
IMAGE=${IMAGE:-ros1_backup:latest}
PROXY=${PROXY:-http://127.0.0.1:7897}

docker run --rm --net=host --entrypoint /bin/bash \
  -e HTTP_PROXY="$PROXY" -e HTTPS_PROXY="$PROXY" \
  -e http_proxy="$PROXY" -e https_proxy="$PROXY" \
  -e NO_PROXY=localhost,127.0.0.1,::1 \
  -e OFFICIAL_DATA="${OFFICIAL_DATA:-official}" \
  -v "$DATA":/data \
  -v "$SCRIPTS":/mnt/scripts:ro \
  "$IMAGE" \
  /mnt/scripts/official_hba_inner.sh

#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Print the publication date of the ROS 2 apt repository for an Ubuntu suite.
# Docker builds pass it as ROS_APT_STAMP (see ros2/Dockerfile) so their cached
# apt layers are rebuilt after every ROS sync. It is only a cache key; apt still
# verifies the signed repository itself, which is served over plain HTTP.
set -euo pipefail
suite="${1:-resolute}"
release="$(curl -fsSL "http://packages.ros.org/ros2/ubuntu/dists/${suite}/InRelease")"
stamp="$(sed -n 's/^Date: //p' <<<"$release")"
if [ -z "$stamp" ]; then
  echo "No Date field in the ROS 2 apt InRelease for ${suite}" >&2
  exit 1
fi
printf '%s\n' "$stamp"

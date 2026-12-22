#!/usr/bin/env bash
# Decide which CI image a run uses, by the content of its inputs instead of by branch or PR.
#
#   docker_image_tag.sh <ros1|ros2> <floating image, e.g. ubiagni/mujoco_ros:jazzy-ci-mj4.1.0> "<build args>"
#
# The immutable tag is <floating>-<hash12>. The hash covers the files the image is built from plus the build args, so an
# amend, a rebase or a force-push that leaves them alone yields the same tag and rebuilds nothing, and two PRs with equal
# inputs share one image. The floating tag moves only when hybrid-devel is pushed (docker.*.yaml, publish job).
#
# Writes to $GITHUB_OUTPUT: image (what the run should use), hash_image, floating, exists, can_push.
# A run that cannot push (a fork PR has no registry secrets) and finds no image for its inputs falls back to the
# floating image: best effort, the Dockerfile change is then not exercised.
set -euo pipefail

FLAVOR=$1
FLOATING=$2
ARGS=$3

case "$FLAVOR" in
  ros1) PATHS=(.docker/Dockerfile.ros1 .docker/mujoco_installer.sh .dockerignore mujoco_studio ':(glob).github/workflows/*.ros1.rosinstall') ;;
  ros2) PATHS=(.docker/Dockerfile.ros2 .docker/mujoco_installer.sh .dockerignore mujoco_studio ':(glob).github/workflows/*.ros2.rosinstall') ;;
  *) echo "unknown flavor $FLAVOR" >&2; exit 1 ;;
esac

# Blob ids of the committed files: content-based, independent of mtimes and of the checkout path.
HASH=$({ echo "$ARGS"; git ls-files -s -- "${PATHS[@]}"; } | sha256sum | cut -c1-12)
HASH_IMAGE="${FLOATING}-${HASH}"

if docker buildx imagetools inspect "$HASH_IMAGE" >/dev/null 2>&1; then EXISTS=true; else EXISTS=false; fi
if [[ -n "${DH_TOKEN:-}" ]]; then CAN_PUSH=true; else CAN_PUSH=false; fi

IMAGE=$HASH_IMAGE
if [[ "$EXISTS" == false && "$CAN_PUSH" == false ]]; then
  echo "::warning::no image for these inputs and no registry secrets: using $FLOATING instead"
  IMAGE=$FLOATING
fi

{
  echo "image=$IMAGE"
  echo "hash_image=$HASH_IMAGE"
  echo "floating=$FLOATING"
  echo "exists=$EXISTS"
  echo "can_push=$CAN_PUSH"
} | tee -a "${GITHUB_OUTPUT:-/dev/stdout}"

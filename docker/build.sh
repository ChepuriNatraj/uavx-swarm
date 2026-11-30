#!/bin/bash
set -eu
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "${HERE}/.." && pwd)"
ORG_TREE="${ORG_TREE:?set ORG_TREE to a git checkout of the organizers meity_grand_challenge tree with uavsim/build compiled}"
FUEL_CACHE="${FUEL_CACHE:-${REPO}/assets/fuel_cache}"
CTX="${CTX:-${HERE}/.ctx}"
REV="$(git -C "${REPO}" rev-parse HEAD 2>/dev/null || echo local)"
TAG="${1:-${REV:0:7}}"
IMAGE="${IMAGE_REPO:-sky_sprinters/uavx-swarm}"

for f in libArduPilotPlugin libCameraZoomPlugin libGstCameraPlugin libParachutePlugin; do
  [ -f "${ORG_TREE}/uavsim/build/${f}.so" ] || { echo "missing ${ORG_TREE}/uavsim/build/${f}.so; build uavsim first (uavsim/.devcontainer postCreate)" >&2; exit 1; }
done
for m in "oak tree" "pine tree"; do
  [ -d "${FUEL_CACHE}/fuel.gazebosim.org/openrobotics/models/${m}" ] || { echo "missing ${m} in ${FUEL_CACHE}" >&2; exit 1; }
done
if [ "${REV}" != "local" ] && [ -n "$(git -C "${REPO}" status --porcelain -- src assets docker)" ]; then
  echo "warning: uncommitted changes in src, assets or docker go into the image" >&2
fi

rm -rf "${CTX}"
mkdir -p "${CTX}/workspace" "${CTX}/fuel_cache"
git -C "${ORG_TREE}" archive HEAD | tar -x -C "${CTX}/workspace"
rm -rf "${CTX}/workspace/.devcontainer" "${CTX}/workspace/.vscode"
cp -a "${ORG_TREE}/uavsim/build" "${CTX}/workspace/uavsim/build"
mkdir -p "${CTX}/workspace/test/stage2"
rsync -a --exclude '__pycache__' --exclude 'runs' "${REPO}/src/" "${CTX}/workspace/test/stage2/"
cp "${REPO}/assets/drone/registry/vehicles/"*.yaml "${CTX}/workspace/uavsim/registry/vehicles/"
rsync -a "${REPO}/assets/drone/registry/payloads/" "${CTX}/workspace/uavsim/registry/payloads/"
rsync -a "${REPO}/assets/drone/models/" "${CTX}/workspace/uavsim/models/"
cp -a "${FUEL_CACHE}/." "${CTX}/fuel_cache/"
cp "${HERE}/Dockerfile" "${CTX}/"
cp "${REPO}/requirements.txt" "${CTX}/requirements-stage2.txt"
echo "uavx-swarm ${REV}, organizer tree $(git -C "${ORG_TREE}" rev-parse HEAD)" > "${CTX}/workspace/test/stage2/SOURCE.txt"
( cd "${CTX}/workspace" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > "${CTX}/SOURCE_SHA256.txt" )

docker build --build-arg SOURCE_COMMIT="${REV}" -t "${IMAGE}:${TAG}" -t "${IMAGE}:latest" "${CTX}"
docker image ls "${IMAGE}"
echo "built ${IMAGE}:${TAG} (also :latest)"
echo "save for another machine: docker save ${IMAGE}:${TAG} ${IMAGE}:latest | gzip > uavx-swarm-${TAG}.tar.gz"

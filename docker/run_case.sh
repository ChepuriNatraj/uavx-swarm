#!/bin/bash
set -u
if [ "$#" -lt 2 ]; then
  echo "usage: run_case.sh <label> <seed> [KEY=VAL...]" >&2
  echo "  KEY=VAL: T_MAX, R_SAFE, R_COMM edit test/params.yaml; VEHICLES=N sets the drone count (default: enough for an arm that reaches the far corner plus battery spares, from R_COMM, R_SAFE and T_MAX)" >&2
  echo "  anything else, for example SWARM_CONFIG='{...}', is passed to the mission as an environment variable" >&2
  echo "  env: IMAGE (default sky_sprinters/uavx-swarm:latest), OUT_DIR (default ./uavx_results), GPUS (default all)," >&2
  echo "       CPUS (limit, default none), PANEL_PORT (host port of the control panel, default 8047, 0 = no panel page)" >&2
  exit 2
fi
LABEL="$1"; SEED="$2"; shift 2
IMAGE="${IMAGE:-sky_sprinters/uavx-swarm:latest}"
OUT_ROOT="${OUT_DIR:-$PWD/uavx_results}"
GPUS="${GPUS:-all}"
CPUS="${CPUS:-}"
PANEL_PORT="${PANEL_PORT:-8047}"
NAME="uavx_run_${LABEL}"

case "${LABEL}" in
  ""|*[!A-Za-z0-9_.-]*) echo "label may only contain letters, digits, _ . -" >&2; exit 2 ;;
esac
case "${SEED}" in
  ""|*[!0-9]*) echo "seed must be a non-negative integer" >&2; exit 2 ;;
esac
case "${PANEL_PORT}" in
  ""|*[!0-9]*) echo "PANEL_PORT must be a number" >&2; exit 2 ;;
esac

T_MAX=""; R_SAFE=""; R_COMM=""; VEHICLES=""
ENVS=()
for PAIR in "$@"; do
  case "${PAIR}" in
    T_MAX=*) T_MAX="${PAIR#T_MAX=}" ;;
    R_SAFE=*) R_SAFE="${PAIR#R_SAFE=}" ;;
    R_COMM=*) R_COMM="${PAIR#R_COMM=}" ;;
    VEHICLES=*) VEHICLES="${PAIR#VEHICLES=}" ;;
    [A-Za-z_]*=*) ENVS+=(-e "${PAIR}") ;;
    *) echo "bad argument ${PAIR}, expected KEY=VAL" >&2; exit 2 ;;
  esac
done
for V in "${T_MAX}" "${R_SAFE}" "${R_COMM}" "${VEHICLES}"; do
  case "${V}" in
    *[!0-9.]*) echo "numeric settings must be plain numbers, got ${V}" >&2; exit 2 ;;
  esac
done

if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
  echo "image ${IMAGE} not found; docker load -i the saved tar first (see docker/REPRODUCE.md)" >&2
  exit 1
fi
if docker container inspect "${NAME}" >/dev/null 2>&1; then
  echo "container ${NAME} already exists; choose another label or remove it yourself" >&2
  exit 1
fi

OUT="${OUT_ROOT}/${LABEL}"
if [ -e "${OUT}" ] && [ -n "$(ls -A "${OUT}" 2>/dev/null)" ]; then
  echo "${OUT} is not empty; choose another label or output dir" >&2
  exit 1
fi
mkdir -p "${OUT}"

RUN_OPTS=(--gpus "${GPUS}" -e NVIDIA_DRIVER_CAPABILITIES=all -e GZ_IP=127.0.0.1 -e ROS_LOCALHOST_ONLY=1 -w /workspace)
EGL_VENDOR="${EGL_VENDOR:-/usr/share/glvnd/egl_vendor.d/10_nvidia.json}"
if [ -f "${EGL_VENDOR}" ]; then
  RUN_OPTS+=(-v "${EGL_VENDOR}:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro")
else
  echo "warning: ${EGL_VENDOR} not found; Gazebo may render the cameras on the CPU and run very slowly (set EGL_VENDOR to the host's NVIDIA EGL vendor file)" >&2
fi
if [ "${PANEL_PORT}" = "0" ]; then
  RUN_OPTS+=(--network none)
else
  RUN_OPTS+=(-p "127.0.0.1:${PANEL_PORT}:8047")
fi
[ -n "${CPUS}" ] && RUN_OPTS+=(--cpus "${CPUS}")

CREATED=0
cleanup() {
  if [ "${CREATED}" = "1" ]; then
    docker rm -f "${NAME}" >/dev/null 2>&1
    CREATED=0
  fi
}
trap cleanup EXIT
trap 'echo "interrupted" >&2; exit 130' INT TERM

docker run -d --name "${NAME}" "${RUN_OPTS[@]}" "${IMAGE}" sleep infinity >/dev/null || { echo "docker run failed; check the NVIDIA driver and nvidia-container-toolkit (see docker/REPRODUCE.md)" >&2; exit 1; }
CREATED=1

PREP='
set -eu
cd /workspace/test
[ -n "${T_MAX}" ] && sed -i "s/^T_MAX_BATTERY:.*/T_MAX_BATTERY: ${T_MAX}/" params.yaml
[ -n "${R_SAFE}" ] && sed -i "s/^R_SAFE:.*/R_SAFE: ${R_SAFE}/" params.yaml
[ -n "${R_COMM}" ] && sed -i "s/^R_COMM:.*/R_COMM: ${R_COMM}/" params.yaml
if [ -z "${VEHICLES}" ]; then
  VEHICLES="$(python3 -c "import json; print(json.load(open(\"stage2/swarm/common/mission_config.json\"))[\"vehicles\"])")"
fi
if [ "${VEHICLES}" = "auto" ]; then
  PADS="$(cd /workspace/uavsim && python3 -c "from uavsim.site import SiteLayout; print(SiteLayout().pad_capacity)" 2>/dev/null || echo 24)"
  VEHICLES="$(cd stage2 && python3 -c "import yaml; from swarm.common.config import fleet_from_params; print(fleet_from_params(yaml.safe_load(open(\"../params.yaml\")), pads=${PADS}))")"
  echo "fleet: ${VEHICLES} drones (the site has ${PADS} pads)"
fi
case "${VEHICLES}" in
  ""|*[!0-9]*) echo "could not determine vehicle count: ${VEHICLES}" >&2; exit 1 ;;
esac
sed "/^fleet:/,/^spawn:/ s/^    count: [0-9]*$/    count: ${VEHICLES}/; s/^name: .*/name: swarm_${VEHICLES}/" stage2/fleet_template.yaml > stage2/fleet.yaml
grep -q "^    count: ${VEHICLES}$" stage2/fleet.yaml
echo "${VEHICLES}" > /tmp/uavx_vehicles
'
docker exec -e T_MAX="${T_MAX}" -e R_SAFE="${R_SAFE}" -e R_COMM="${R_COMM}" -e VEHICLES="${VEHICLES}" "${NAME}" bash -c "${PREP}" > "${OUT}/prep.log" 2>&1 || { echo "preparation failed, see ${OUT}/prep.log" >&2; cat "${OUT}/prep.log" >&2; exit 1; }
VEHICLES="$(docker exec "${NAME}" cat /tmp/uavx_vehicles | tr -d '\r\n')"
echo "label=${LABEL} seed=${SEED} vehicles=${VEHICLES} image=${IMAGE} cpus=${CPUS:-all}"
if [ "${PANEL_PORT}" != "0" ]; then
  echo "control panel (kill, radio off/on, bit error rate, R_COMM): http://127.0.0.1:${PANEL_PORT}/ once the mission starts"
  ENVS+=(-e "SWARM_PANEL_SERVE=0.0.0.0:8047")
fi

docker exec "${NAME}" bash -c "rm -rf /tmp/uavsim; source /opt/ros/humble/setup.bash && cd /workspace/uavsim && ./bin/uavsim up /workspace/test/stage2/fleet.yaml --team sky_sprinters --seed ${SEED}" > "${OUT}/up.log" 2>&1
UP_STATUS=$?
if [ "${UP_STATUS}" -ne 0 ]; then
  echo "uavsim up exited ${UP_STATUS}; see ${OUT}/up.log" >&2
fi

if [ "${UP_STATUS}" -eq 0 ]; then
  echo "world is up; mission running (this takes hours: the simulator runs slower than real time)"
  docker exec -e FLEET_LABEL="${LABEL}" ${ENVS[@]+"${ENVS[@]}"} "${NAME}" bash -c "source /opt/ros/humble/setup.bash && cd /workspace/test/stage2 && python3 swarm_run.py" > "${OUT}/mission.log" 2>&1
  MISSION_STATUS=$?
  echo "mission exited ${MISSION_STATUS}"
else
  MISSION_STATUS="${UP_STATUS}"
fi

docker exec "${NAME}" bash -c "source /opt/ros/humble/setup.bash && cd /workspace/uavsim && ./bin/uavsim down /workspace/test/stage2/fleet.yaml" > "${OUT}/down.log" 2>&1

RUN_NAME="$(docker exec "${NAME}" bash -c "ls -d /workspace/test/stage2/runs/${LABEL}_* 2>/dev/null | tail -1 | xargs -r basename" | tr -d '\r\n')"
if [ -z "${RUN_NAME}" ]; then
  echo "no run folder was produced; see ${OUT}/up.log and ${OUT}/mission.log" >&2
  exit 1
fi

POST='
set -u
RUN="/workspace/test/stage2/runs/${RUN_NAME}"
TRUTH="$(ls /workspace/uavsim/uavsim_runs/*/ground_truth.json 2>/dev/null | tail -1)"
[ -n "${TRUTH}" ] && cp "${TRUTH}" "${RUN}/ground_truth.json"
cp /workspace/test/params.yaml "${RUN}/params.yaml"
cp /workspace/test/stage2/fleet.yaml "${RUN}/fleet.yaml"
cp /workspace/test/stage2/SOURCE.txt "${RUN}/SOURCE.txt" 2>/dev/null
true
'
docker exec -e RUN_NAME="${RUN_NAME}" "${NAME}" bash -c "${POST}" > "${OUT}/post.log" 2>&1
docker exec -i "${NAME}" bash -c "cat > /workspace/test/stage2/runs/${RUN_NAME}/mission.log" < "${OUT}/mission.log"
if ! docker exec "${NAME}" test -f "/workspace/test/stage2/runs/${RUN_NAME}/ground_truth.json"; then
  echo "warning: no ground_truth.json found, scoring will be incomplete" >&2
fi

docker exec "${NAME}" bash -c "cd /workspace/test/stage2 && python3 score_swarm.py runs/${RUN_NAME}" > "${OUT}/score.log" 2>&1
SCORE_STATUS=$?

docker cp "${NAME}:/workspace/test/stage2/runs/${RUN_NAME}" "${OUT}/" >/dev/null || { echo "docker cp of the run folder failed" >&2; exit 1; }
docker cp "${NAME}:/workspace/uavsim/uavsim_runs" "${OUT}/" >/dev/null 2>&1 || echo "warning: the organizers' run archive (uavsim_runs) was not copied" >&2

echo "${LABEL} finished (mission exit ${MISSION_STATUS}, scorer exit ${SCORE_STATUS})"
echo "results: ${OUT}/${RUN_NAME}"
echo "score:   ${OUT}/${RUN_NAME}/score.json"
echo "log:     ${OUT}/score.log"
echo "organizers' run archive: $(ls "${OUT}"/uavsim_runs/*.tar.gz 2>/dev/null | tail -1)"
echo "team log: ${OUT}/${RUN_NAME}/team_log/"
if [ "${MISSION_STATUS}" -ne 0 ]; then
  echo "the mission failed (exit ${MISSION_STATUS}); see ${OUT}/mission.log and fleet.json" >&2
  exit "${MISSION_STATUS}"
fi
exit "${SCORE_STATUS}"

ARG BASE_IMAGE=theamanansari/meity-uav-challenge@sha256:fffd75d1b83d5d8f554bc6a6597360ce28b2c62a2a47eae97ae6db0aa8e0b22b
FROM ${BASE_IMAGE}

ARG SOURCE_COMMIT=unknown
LABEL org.opencontainers.image.title="uavx-swarm" \
      org.opencontainers.image.description="Sky Sprinters UAV-X Stage 2 swarm on the organizers uavsim image, 1 km forest world" \
      org.opencontainers.image.revision="${SOURCE_COMMIT}"

USER root
RUN mkdir -p /workspace && chown meitychallenge:meitychallenge /workspace
USER meitychallenge

RUN mkdir -p /home/meitychallenge/.gz
COPY --chown=meitychallenge:meitychallenge fuel_cache/ /home/meitychallenge/.gz/fuel/

COPY --chown=meitychallenge:meitychallenge requirements-stage2.txt /home/meitychallenge/requirements-stage2.txt
RUN pip list --user --format=freeze | LC_ALL=C sort | diff /home/meitychallenge/requirements-stage2.txt -
RUN python3 -c "import cv2, pymavlink, yaml, numpy; assert hasattr(cv2, 'aruco'); print(cv2.__version__)"

COPY --chown=meitychallenge:meitychallenge workspace/ /workspace/

RUN test -f /workspace/uavsim/bin/uavsim \
 && test -f /workspace/test/params.yaml \
 && test -f /workspace/test/stage2/swarm_run.py \
 && test -f /workspace/test/stage2/fleet_template.yaml \
 && test -f /workspace/test/stage2/panel/panel_server.py \
 && test -f /workspace/uavsim/registry/vehicles/iris_cam3wide_fixed.yaml \
 && test -d /workspace/uavsim/models/camera_imx708_wide_fixed \
 && test -d "/home/meitychallenge/.gz/fuel/fuel.gazebosim.org/openrobotics/models/oak tree" \
 && test -d "/home/meitychallenge/.gz/fuel/fuel.gazebosim.org/openrobotics/models/pine tree" \
 && for f in libArduPilotPlugin libCameraZoomPlugin libGstCameraPlugin libParachutePlugin; do test -f "/workspace/uavsim/build/${f}.so" || exit 1; done \
 && ! (for f in /workspace/uavsim/build/*.so; do ldd "$f"; done | grep -q "not found")

ENV GZ_IP=127.0.0.1 \
    ROS_LOCALHOST_ONLY=1

WORKDIR /workspace

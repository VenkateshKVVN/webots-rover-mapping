# Python packages come from a separate stage because the Webots image has no pip.
FROM python:3.10-slim AS packages
COPY pyproject.toml README.md /src/
COPY src /src/src
RUN pip install --no-cache-dir --target /packages /src

# Webots downloads its stock models and textures at startup, and has hung when GitHub dropped the
# connection. The ones lab.wbt needs are built into the image, so a run needs no internet.
FROM alpine/git:v2.49.1 AS assets
RUN git clone --quiet --depth 1 --filter=blob:none --sparse --branch R2025a \
        https://github.com/cyberbotics/webots.git /webots \
    && cd /webots \
    && git sparse-checkout set --no-cone \
        '/projects/objects/backgrounds/protos/TexturedBackground*.proto' \
        '/projects/objects/floors/protos/*.proto' \
        '/projects/objects/solids/protos/SolidBox.proto' \
        '/projects/appearances/protos/BrushedAluminium.proto' \
        '/projects/appearances/protos/Parquetry.proto' \
        '/projects/appearances/protos/RedBricks.proto' \
        '/projects/appearances/protos/textures/brushed_aluminium/' \
        '/projects/appearances/protos/textures/parquetry/' \
        '/projects/appearances/protos/textures/red_bricks/' \
        '/projects/default/worlds/textures/*.jpg' \
        '/projects/default/worlds/textures/cubic/mountains_*' \
        '/projects/samples/devices/worlds/textures/tank_wheel.jpg'

FROM cyberbotics/webots:R2025a-ubuntu22.04
COPY --from=packages /packages /packages
COPY --from=assets /webots/projects /usr/local/webots/projects
COPY webots /project/webots
RUN sed -i 's#https://raw.githubusercontent.com/cyberbotics/webots/R2025a/#webots://#' \
    /project/webots/worlds/lab.wbt
ENV PYTHONPATH=/packages PATH=/packages/bin:$PATH
WORKDIR /project

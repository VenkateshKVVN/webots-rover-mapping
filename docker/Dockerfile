# Python packages come from a separate stage because the Webots image has no pip.
FROM python:3.10-slim AS packages
COPY pyproject.toml README.md /src/
COPY src /src/src
RUN pip install --no-cache-dir --target /packages /src

FROM cyberbotics/webots:R2025a-ubuntu22.04
COPY --from=packages /packages /packages
COPY webots /project/webots
ENV PYTHONPATH=/packages PATH=/packages/bin:$PATH
WORKDIR /project

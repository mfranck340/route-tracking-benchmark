FROM ubuntu:22.04
ARG ACADOS_COMMIT=de42a54bf31d95bcea907ebc280b6ec678c7bd36
ARG LEADERBOARD_COMMIT=2165f5e4a53be8e96c501fa39965800489b1a0a5
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    MPLCONFIGDIR=/tmp/matplotlib \
    OPENBLAS_NUM_THREADS=1 \
    OMP_NUM_THREADS=1
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3 python3-pip python3-dev python3-venv build-essential cmake git curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
COPY requirements.txt requirements-docker.txt constraints-docker.txt /tmp/
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements.txt -r /tmp/requirements-docker.txt -c /tmp/constraints-docker.txt
# Only the four navigation helper modules imported by this project are needed.
ARG CARLA_COMMIT=294096eb1c38eabf246e4f3a9cdab704e33a7f4c
RUN mkdir -p /opt/carla-python/agents/navigation /opt/carla-python/agents/tools \
    && touch /opt/carla-python/agents/__init__.py \
       /opt/carla-python/agents/navigation/__init__.py /opt/carla-python/agents/tools/__init__.py \
    && for module in navigation/global_route_planner.py navigation/local_planner.py navigation/controller.py tools/misc.py; do \
         curl --fail --location --retry 3 --max-time 120 \
           "https://raw.githubusercontent.com/carla-simulator/carla/${CARLA_COMMIT}/PythonAPI/carla/agents/${module}" \
           -o "/opt/carla-python/agents/${module}" || exit 1; \
       done \
    && curl --fail --location --retry 3 --max-time 120 \
       "https://raw.githubusercontent.com/carla-simulator/carla/${CARLA_COMMIT}/LICENSE" \
       -o /opt/carla-python/LICENSE
RUN mkdir -p /opt/carla-routes \
    && curl --fail --location --retry 3 \
       "https://raw.githubusercontent.com/carla-simulator/leaderboard/${LEADERBOARD_COMMIT}/data/routes_training.xml" \
       -o /opt/carla-routes/routes_training.xml
# acados v0.6.1, pinned to its release commit; generic kernels are CPU-portable.
ARG BLASFEO_COMMIT=0a3df8683c6bf9d98168d616e0c5d05938c9d51c
ARG HPIPM_COMMIT=bad1123a96136fce3cdd8bbcbe24b853d012b840
RUN mkdir -p /opt/acados \
    && curl --fail --location --retry 3 --max-time 120 \
       "https://codeload.github.com/acados/acados/tar.gz/${ACADOS_COMMIT}" \
       | tar -xz --strip-components=1 -C /opt/acados \
    && curl --fail --location --retry 3 --max-time 120 \
       "https://codeload.github.com/giaf/blasfeo/tar.gz/${BLASFEO_COMMIT}" \
       | tar -xz --strip-components=1 -C /opt/acados/external/blasfeo \
    && curl --fail --location --retry 3 --max-time 120 \
       "https://codeload.github.com/giaf/hpipm/tar.gz/${HPIPM_COMMIT}" \
       | tar -xz --strip-components=1 -C /opt/acados/external/hpipm \
    && cmake -S /opt/acados -B /opt/acados/build \
       -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/acados \
       -DBLASFEO_TARGET=GENERIC -DHPIPM_TARGET=GENERIC \
    && cmake --build /opt/acados/build --parallel 4 \
    && cmake --install /opt/acados/build \
    && python3 -m pip install --no-cache-dir --no-build-isolation /opt/acados/interfaces/acados_template
ENV PYTHONPATH=/workspace:/opt/carla-python \
    ACADOS_SOURCE_DIR=/opt/acados \
    LD_LIBRARY_PATH=/opt/acados/lib \
    DDMPC_SOLVER_DIR=/opt/ddmpc-solver/c_generated_code \
    DDMPC_ROUTES_FILE=/opt/carla-routes/routes_training.xml
# Check the upstream binary and avoid cached, expired GitHub redirect URLs.
RUN mkdir -p /opt/acados/bin \
    && curl --fail --location --retry 3 --retry-all-errors --max-time 120 \
      "https://github.com/acados/tera_renderer/releases/download/v0.2.1/t_renderer-v0.2.1-linux-amd64?download=1&build=$(date +%s)" \
      -o /opt/acados/bin/t_renderer \
    && echo '64a0a0f8d85be0b92234231fd1a9ff50c9d8f13d6208063707e56c9354a976d3  /opt/acados/bin/t_renderer' | sha256sum --check \
    && chmod +x /opt/acados/bin/t_renderer \
    && /opt/acados/bin/t_renderer --version
COPY control_entrypoint.sh /usr/local/bin/control-entrypoint
RUN chmod +x /usr/local/bin/control-entrypoint
COPY code_control/ /workspace/code_control/
COPY dataset/ /workspace/dataset/
COPY scripts/ /workspace/scripts/
RUN python3 -m code_control.controller.MPC_ADAPTIVE.generate_code \
    && python3 scripts/smoke_test.py \
    && python3 -m pip check \
    && python3 -m pip freeze > /opt/validation-requirements.txt
ENTRYPOINT ["/usr/local/bin/control-entrypoint"]
CMD ["bash"]

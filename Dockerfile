# legged-wb-mpc: the four whole-body MPC formulations for a quadruped, headless.
#
# Build:  docker build -t legged-wb-mpc .
# Run:    docker run --rm legged-wb-mpc                                (short demo, a few minutes)
#         docker run --rm -e PUSH=1 legged-wb-mpc                      (also 12 pushes per formulation)
#         docker run --rm legged-wb-mpc bash docker/run_dds.sh CFWD    (pipeline of the readme)
#         docker run --rm -v <out>:/out -e OUT=/out legged-wb-mpc bash docker/run_full.sh   (all cases, hours)
# No GPU, no display and no robot are needed.
FROM mambaorg/micromamba:1.5.10-jammy

USER root
RUN apt-get -o Acquire::Retries=5 update \
 && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
      ca-certificates curl make libeigen3-dev xvfb libgl1-mesa-dri libgl1 libglx-mesa0 python3 \
 && rm -rf /var/lib/apt/lists/*

# environment.yml of the repository; the aligator build is the last one before the repository (30 June 2026).
COPY environment.yml /tmp/environment.yml
RUN micromamba create -y -f /tmp/environment.yml "aligator=0.19.0=*_2" \
 && micromamba clean -afy \
 && micromamba list -n wbmpc > /opt/conda_versions.txt

# unitree_sdk2: last commit before the repository date
ARG SDK2=e02dc701548fc81a5fa06e6734e98540329a2377
RUN curl -fL --retry 10 --retry-all-errors -o /tmp/sdk2.tar.gz \
      "https://github.com/unitreerobotics/unitree_sdk2/archive/${SDK2}.tar.gz" \
 && mkdir /tmp/sdk2 && tar -xzf /tmp/sdk2.tar.gz -C /tmp/sdk2 --strip-components=1 \
 && micromamba run -n wbmpc cmake -S /tmp/sdk2 -B /tmp/sdk2/build \
      -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics -DBUILD_EXAMPLES=OFF \
 && micromamba run -n wbmpc cmake --install /tmp/sdk2/build \
 && rm -rf /tmp/sdk2 /tmp/sdk2.tar.gz

ARG MUJOCO=3.3.6
RUN mkdir -p /opt/mujoco && curl -fL --retry 10 --retry-all-errors -C - -o /tmp/mujoco.tar.gz \
      "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO}/mujoco-${MUJOCO}-linux-x86_64.tar.gz" \
 && tar -xzf /tmp/mujoco.tar.gz -C /opt/mujoco --strip-components=1 && rm /tmp/mujoco.tar.gz

RUN useradd -m demo && mkdir -p /work && chown demo:demo /work
USER demo
WORKDIR /work
ENV LD_LIBRARY_PATH=/opt/mujoco/lib OMP_WAIT_POLICY=passive
COPY --chown=demo:demo CMakeLists.txt ./
COPY --chown=demo:demo aligator_ext aligator_ext
COPY --chown=demo:demo config config
COPY --chown=demo:demo include include
COPY --chown=demo:demo robot robot
COPY --chown=demo:demo simulate simulate
COPY --chown=demo:demo src src
# Flat ground: the authors' scene without its boxes (the first one is a step 1.25 m in front of the robot)
RUN ln -s /opt/mujoco simulate/mujoco \
 && grep -v 'type="box"' robot/go2/scene.xml > robot/go2/scene_flat.xml \
 && micromamba run -n wbmpc cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
 && micromamba run -n wbmpc cmake --build build -j2
RUN micromamba run -n wbmpc cmake -S simulate -B simulate/build \
 && micromamba run -n wbmpc cmake --build simulate/build -j2
COPY --chown=demo:demo docker/bench docker/bench
RUN micromamba run -n wbmpc cmake -S docker/bench -B docker/bench/build \
 && micromamba run -n wbmpc cmake --build docker/bench/build -j2
COPY --chown=demo:demo docker/*.sh docker/*.py docker/

ENTRYPOINT ["micromamba", "run", "-n", "wbmpc"]
CMD ["bash", "docker/run_demo.sh"]

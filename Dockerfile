# Replication Dockerfile for Crocoddyl (Mastalli et al., ICRA 2020), CPU-only.
#
# Two installs side by side:
#  * /opt/crocoddyl-head : the repository checkout (C++ library + C++ benchmarks),
#    built from source with OpenMP multi-threading (BUILD_WITH_NTHREADS=3), no Python.
#  * /opt/openrobots     : robotpkg binary crocoddyl 3.2.1 + Python bindings
#    (closest released version to the checkout) used for the Python examples/benchmarks.
#
# Build (max 3 jobs):
#   docker build --progress=plain --build-arg JOBS=3 -t osrr/loco-3d__crocoddyl:demo .
# Run the demo (C++ benchmarks 1..3 threads + Python gait/biped solves):
#   docker run --rm --cpus=3 --name osrr_crocoddyl osrr/loco-3d__crocoddyl:demo
#   (env: DEMO_TRIALS [1000] trials per timing benchmark, DEMO_THREADS [3], DEMO_BIPED_TRIALS [2000])
FROM ubuntu:24.04
ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg lsb-release build-essential cmake git pkg-config \
      libboost-all-dev libeigen3-dev python3 python3-numpy python3-scipy python3-matplotlib \
    && install -d /etc/apt/keyrings \
    && curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc -o /etc/apt/keyrings/robotpkg.asc \
    && echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub noble robotpkg" > /etc/apt/sources.list.d/robotpkg.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      robotpkg-jrl-cmakemodules robotpkg-pinocchio robotpkg-example-robot-data \
      robotpkg-py312-eigenpy robotpkg-py312-pinocchio robotpkg-py312-example-robot-data \
    && rm -rf /var/lib/apt/lists/*
ENV CMAKE_PREFIX_PATH=/opt/openrobots

# --- repository checkout: C++ library + benchmarks (no Python bindings) ---
COPY CMakeLists.txt package.xml crocoddyl.cmake pyproject.toml /src/crocoddyl/
COPY .git /src/crocoddyl/.git
COPY cmake /src/crocoddyl/cmake
COPY include /src/crocoddyl/include
COPY src /src/crocoddyl/src
COPY bindings /src/crocoddyl/bindings
COPY benchmark /src/crocoddyl/benchmark
COPY examples /src/crocoddyl/examples
COPY unittest /src/crocoddyl/unittest
COPY notebooks /src/crocoddyl/notebooks
COPY doc /src/crocoddyl/doc
COPY docker/bench /src/crocoddyl/docker/bench
COPY docker/fddp_threads_bench.cpp /src/crocoddyl/docker/
RUN cmake -S /src/crocoddyl -B /build/crocoddyl -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/opt/crocoddyl-head -DBUILD_PYTHON_INTERFACE=OFF \
      -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARK=ON \
      -DBUILD_WITH_IPOPT=OFF -DBUILD_WITH_ODYN=OFF \
      -DBUILD_WITH_MULTITHREADS=ON -DBUILD_WITH_NTHREADS=3 \
    && cmake --build /build/crocoddyl -j${JOBS} \
    && cmake --install /build/crocoddyl \
    && cmake -S /src/crocoddyl/docker/bench -B /build/bench -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_PREFIX_PATH="/opt/crocoddyl-head;/opt/openrobots" \
    && cmake --build /build/bench -j${JOBS}

# --- binary crocoddyl 3.2.1 with Python bindings (installed after the source build
#     so that its headers in /opt/openrobots/include cannot shadow the checkout's) ---
RUN apt-get update && apt-get install -y --no-install-recommends robotpkg-py312-crocoddyl \
    && rm -rf /var/lib/apt/lists/*
COPY docker /src/crocoddyl/docker
WORKDIR /src/crocoddyl
CMD ["bash", "/src/crocoddyl/docker/run_demo.sh"]

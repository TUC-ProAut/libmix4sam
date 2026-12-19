# libmix4sam (Pfeifer, Lange, Protzel, "Advancing Mixture Models for Least
# Squares Optimization", RA-L 2021) in Docker, CPU only.
#
# Builds GTSAM 4.2a9 with the repository's gtsamConfig.cmake preload (MATLAB
# toolbox switched off, Python wrapper on), then libmix4sam with its C++
# example and Python wrapper.
#
# Build:
#   docker build -t osrr/tuc-proaut__libmix4sam:demo .
# Run the demo (C++ + Python examples, then a small Monte Carlo 2D point-set
# registration comparing MaxMix / SumMix / MaxSumMix):
#   docker run --rm osrr/tuc-proaut__libmix4sam:demo
# Options (environment variables): DEMO_MC_RUNS (default 50),
# DEMO_OUTPUT_DIR (default: a fresh temporary directory).
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG GTSAM_VERSION=4.2a9
ARG JOBS=3

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libboost-all-dev libtbb-dev \
        python3 python3-dev python3-pip python3-setuptools \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir "numpy<2" "pyparsing<3.2"

# GTSAM, configured with the preload file shipped in the repository.
COPY gtsamConfig.cmake /opt/libmix4sam-src/gtsamConfig.cmake
RUN git clone --depth 1 --branch ${GTSAM_VERSION} https://github.com/borglab/gtsam.git /opt/gtsam-src \
    && cmake -S /opt/gtsam-src -B /opt/gtsam-build \
         -C /opt/libmix4sam-src/gtsamConfig.cmake \
         -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF \
         -DGTSAM_PYTHON_VERSION=3.10 \
         -DCMAKE_INSTALL_PREFIX=/usr/local \
    && make -C /opt/gtsam-build -j${JOBS} install \
    && make -C /opt/gtsam-build python-install \
    && rm -rf /opt/gtsam-build /opt/gtsam-src \
    && ldconfig

# libmix4sam itself (system-installed GTSAM, no MATLAB wrapper). Its CMake
# calls find_package(Eigen3) in the system-GTSAM branch, so Eigen's CMake
# config must be present (GTSAM itself uses its bundled Eigen).
RUN apt-get update && apt-get install -y --no-install-recommends libeigen3-dev \
    && rm -rf /var/lib/apt/lists/*
COPY CMakeLists.txt libmix4sam.i libmix4samConfig.cmake.in /opt/libmix4sam-src/
COPY libmix4sam /opt/libmix4sam-src/libmix4sam
COPY examples /opt/libmix4sam-src/examples
COPY python /opt/libmix4sam-src/python
COPY matlab /opt/libmix4sam-src/matlab
COPY doc /opt/libmix4sam-src/doc
RUN cmake -S /opt/libmix4sam-src -B /opt/libmix4sam-build \
         -DCMAKE_BUILD_TYPE=Release \
         -DUSE_LOCAL_GTSAM_BUILD=OFF -DUSE_LOCAL_GTSAM_INSTALL=OFF \
         -DLIBMIX4SAM_BUILD_MATLAB_WRAP=OFF \
         -DLIBMIX4SAM_BUILD_PYTHON_WRAP=ON \
         -DLIBMIX4SAM_BUILD_EXAMPLES=ON \
    && make -C /opt/libmix4sam-build -j${JOBS} \
    && make -C /opt/libmix4sam-build python-install \
    && make -C /opt/libmix4sam-build install \
    && ldconfig

COPY docker /opt/libmix4sam-src/docker
RUN useradd -m demo
USER demo
WORKDIR /home/demo
CMD ["bash", "/opt/libmix4sam-src/docker/run_demo.sh"]

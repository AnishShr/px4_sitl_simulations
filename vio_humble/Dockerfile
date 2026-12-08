# vio_humble_sim: the VIO estimators (OpenVINS, SuperVINS, LET-VINS) on ROS 2 Humble, with the GPU, for live runs against
# this repository's PX4 simulations and for replaying ROS 2 (MCAP) bags.
# Humble, not the host's Jazzy: the estimators' ROS 2 ports are Humble. Humble and Jazzy talk over DDS on one domain.
# GPU runtime: CUDA 12.8 (Blackwell GPUs such as the RTX 50 series need >= 12.8), cuDNN 9, ONNX Runtime 1.22.
# The image holds only the dependencies. The workspace (vio_humble_ws/: vio_bringup + the estimators, patched by
# setup_workspace.py) is mounted from the host (docker-compose.yml) and built in the container with colcon; build/,
# install/ and log/ stay on the host.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        git wget curl unzip build-essential cmake pkg-config python-is-python3 python3-pip nano \
        python3-colcon-common-extensions \
        # Ceres build deps
        libeigen3-dev libgoogle-glog-dev libgflags-dev libatlas-base-dev libsuitesparse-dev \
        # OpenVINS + SuperVINS: Boost, OpenCV 4.5 (apt), JPEG/PNG (SuperVINS loop fusion)
        libboost-all-dev libopencv-dev libjpeg-dev libpng-dev \
        # ROS 2: images (raw + compressed), tf, MCAP bags, viewers
        ros-humble-cv-bridge ros-humble-image-transport ros-humble-image-transport-plugins \
        ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-rosbag2-storage-mcap \
        ros-humble-rqt-image-view ros-humble-image-tools \
    && rm -rf /var/lib/apt/lists/*

# Ceres 2.1 (SuperVINS needs >= 2.1; Ubuntu 22.04 has 2.0). CPU only. OpenVINS's ov_init uses it too.
ARG CERES_VERSION=2.1.0
RUN wget -q https://github.com/ceres-solver/ceres-solver/archive/refs/tags/${CERES_VERSION}.tar.gz -O /tmp/ceres.tgz \
 && tar -xzf /tmp/ceres.tgz -C /tmp \
 && cmake -S /tmp/ceres-solver-${CERES_VERSION} -B /tmp/ceres-build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local -DUSE_CUDA=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_BENCHMARKS=OFF \
 && cmake --build /tmp/ceres-build -j"$(nproc)" \
 && cmake --install /tmp/ceres-build \
 && ldconfig \
 && rm -rf /tmp/ceres.tgz /tmp/ceres-solver-${CERES_VERSION} /tmp/ceres-build

# evo (trajectory evaluation, plots to files) and rosbags (reads the camera calibration from ROS 2 bags).
# numpy < 2: cv_bridge and rclpy are built against Ubuntu's numpy 1.x, which a pip numpy 2 would shadow.
RUN pip3 install --no-cache-dir "numpy<2" evo rosbags && evo_config set plot_backend Agg

# CUDA 12.8 runtime libs + cuDNN 9 for ONNX Runtime's CUDA provider (no nvcc needed)
RUN wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb \
 && dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb \
 && apt-get update && apt-get install -y --no-install-recommends \
        cuda-cudart-12-8 libcublas-12-8 libcufft-12-8 libcurand-12-8 cuda-nvrtc-12-8 \
        libcudnn9-cuda-12 \
    && rm -rf /var/lib/apt/lists/*

# ONNX Runtime GPU, CUDA 12 build. SuperVINS's CMakeLists expect
# /opt/onnxruntime.
ARG ORT_VERSION=1.22.0
RUN wget -q https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/onnxruntime-linux-x64-gpu-${ORT_VERSION}.tgz \
 && tar -xzf onnxruntime-linux-x64-gpu-${ORT_VERSION}.tgz -C /opt \
 && ln -s /opt/onnxruntime-linux-x64-gpu-${ORT_VERSION} /opt/onnxruntime \
 && rm onnxruntime-linux-x64-gpu-${ORT_VERSION}.tgz

# One matplotlib for Python. evo needs >= 3.6, so pip put 3.10 in /usr/local next to Ubuntu's 3.5 (python3-matplotlib,
# which rqt_plot depends on). Ubuntu's mpl_toolkits (a .pth file and a regular package) was still the one found, and
# its 3D axes don't import with matplotlib 3.10: no 3D view in the live plot, no evo plots. Without the .pth and with
# pip's mpl_toolkits a regular package too, pip's is found first. The last line fails the build if 3D axes don't work.
RUN rm -f /usr/lib/python3/dist-packages/matplotlib-*-nspkg.pth \
 && touch /usr/local/lib/python3.10/dist-packages/mpl_toolkits/__init__.py \
 && python3 -c "import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as p; p.figure().add_subplot(projection='3d')"

# ONNX Runtime for Python, the same version and build (CUDA 12, cuDNN 9: the libraries above) as the C++ one in
# /opt/onnxruntime that let_vins and SuperVINS use, for vio_bringup's letnet_view.py (LET-NET2's output on a bag).
# numpy < 2 again, so the install can't pull numpy 2 over the one cv_bridge and rclpy need.
RUN pip3 install --no-cache-dir "numpy<2" onnxruntime-gpu==1.22.0

ENV PATH=/usr/local/cuda-12.8/bin:${PATH} \
    LD_LIBRARY_PATH=/opt/onnxruntime/lib:/usr/local/cuda-12.8/lib64 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    WS=/root/vio_humble_ws

WORKDIR ${WS}

# .hushlogin: skips the sudo hint in /etc/bash.bashrc (its `groups` call complains about the host's render group)
RUN touch /root/.hushlogin \
 && echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
 && echo "[ -f ${WS}/install/setup.bash ] && source ${WS}/install/setup.bash" >> /root/.bashrc

CMD ["bash"]

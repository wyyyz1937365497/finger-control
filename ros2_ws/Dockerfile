# ROS 2 Jazzy toolchain for the finger stack.
# Prefers released community packages; only the joint estimator and the
# MuJoCo bridge are local code.
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive

# USTC mirrors: Ubuntu deb822 sources and the ROS 2 apt repository.
RUN sed -i 's@//archive.ubuntu.com@//mirrors.ustc.edu.cn@g; s@//security.ubuntu.com@//mirrors.ustc.edu.cn@g' \
        /etc/apt/sources.list.d/ubuntu.sources \
 && sed -i 's@//packages.ros.org@//mirrors.ustc.edu.cn@g' /etc/apt/sources.list.d/ros2.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-apriltag-ros \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-rosbag2 \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-image-transport \
        ros-jazzy-image-transport-plugins \
        ros-jazzy-cv-bridge \
        ros-jazzy-compressed-image-transport \
        ros-jazzy-xacro \
        ros-jazzy-rmw-cyclonedds-cpp \
        python3-opencv \
        python3-numpy \
        python3-scipy \
        python3-pip \
        python3-colcon-common-extensions \
        openssh-server \
        v4l-utils \
        libosmesa6 \
        libegl1 \
        ffmpeg \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --break-system-packages --no-cache-dir \
        --index-url https://mirrors.ustc.edu.cn/pypi/simple mujoco==3.3.7 \
 || pip install --break-system-packages --no-cache-dir mujoco==3.3.7

SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
 && echo "source /ws/install/setup.bash 2>/dev/null || true" >> /root/.bashrc

RUN mkdir -p /run/sshd && \
    sed -i 's/#PermitRootLogin.*/PermitRootLogin prohibit-password/; s/#PasswordAuthentication.*/PasswordAuthentication no/' /etc/ssh/sshd_config

COPY entrypoint.sh /usr/local/bin/container-entrypoint.sh
RUN chmod +x /usr/local/bin/container-entrypoint.sh

ENV MUJOCO_GL=egl
ENV PYOPENGL_PLATFORM=egl

WORKDIR /ws
CMD ["/usr/local/bin/container-entrypoint.sh"]

# ROS 2 Jazzy toolchain for calibrated control and hardware-free simulation.
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive

# USTC mirrors. The ROS image ships ros2.sources (deb822) with an inline key
# and a deb-src entry; USTC does not mirror the ROS source packages.
RUN set -e; \
    for f in /etc/apt/sources.list /etc/apt/sources.list.d/*.sources /etc/apt/sources.list.d/*.list; do \
        [ -f "$f" ] || continue; \
        sed -i -e 's@//archive.ubuntu.com@//mirrors.ustc.edu.cn@g' \
               -e 's@//security.ubuntu.com@//mirrors.ustc.edu.cn@g' \
               -e 's@//packages.ros.org@//mirrors.ustc.edu.cn@g' \
               -e 's@^Types: deb deb-src$@Types: deb@' \
               -e '/^[[:space:]]*deb-src/d' "$f"; \
    done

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
        ros-jazzy-v4l2-camera \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rmw-fastrtps-cpp \
        python3-opencv \
        python3-numpy \
        python3-scipy \
        python3-pip \
        python3-pytest \
        python3-colcon-common-extensions \
        openssh-server \
        v4l-utils \
        libosmesa6 \
        libegl1 \
        libglfw3 \
        ffmpeg \
        gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-bad \
        gstreamer1.0-plugins-ugly \
        gstreamer1.0-libav \
        gstreamer1.0-tools \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --break-system-packages --no-cache-dir \
        --index-url https://mirrors.ustc.edu.cn/pypi/simple mujoco==3.3.7 \
 || pip install --break-system-packages --no-cache-dir mujoco==3.3.7

SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
 && echo "source /ws/ros2_ws/install/setup.bash 2>/dev/null || true" >> /root/.bashrc

RUN mkdir -p /run/sshd && \
    sed -i 's/#PermitRootLogin.*/PermitRootLogin prohibit-password/; s/#PasswordAuthentication.*/PasswordAuthentication no/' /etc/ssh/sshd_config

COPY entrypoint.sh /usr/local/bin/container-entrypoint.sh
RUN chmod +x /usr/local/bin/container-entrypoint.sh

ENV MUJOCO_GL=osmesa
ENV PYOPENGL_PLATFORM=osmesa
RUN printf 'MUJOCO_GL=osmesa\nPYOPENGL_PLATFORM=osmesa\n' >> /etc/environment

WORKDIR /ws
CMD ["/usr/local/bin/container-entrypoint.sh"]

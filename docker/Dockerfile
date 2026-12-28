FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ackermann-msgs \
    ros-humble-can-msgs \
    ros-humble-ros2-socketcan \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-vision-msgs \
    ros-humble-robot-localization \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-plugins \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-robot-state-publisher \
    ros-humble-rqt \
    ros-humble-rqt-common-plugins \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    python3-pandas \
    python3-pil \
    python3-yaml \
    python3-pyqt5 \
    libyaml-cpp-dev \
    libeigen3-dev \
    can-utils \
    libgl1-mesa-dri \
 && rm -rf /var/lib/apt/lists/*

RUN echo 'source /opt/ros/humble/setup.bash' >> /etc/bash.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /etc/bash.bashrc \
 && echo '[ -f /usr/share/gazebo/setup.sh ] && source /usr/share/gazebo/setup.sh' >> /etc/bash.bashrc

# W13：一键复现（在干净环境里 30 分钟跑通）
# 构建：docker build -t ur5-vision-grasp .
# 运行（WSLg 下可直接显示 GUI）：
#   docker run -it --rm -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#     --network host ur5-vision-grasp bash
#   （容器内）source install/setup.bash && ros2 launch ur5_vision_grasp sim_bringup.launch.py
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-desktop \
        ros-humble-moveit \
        ros-humble-gazebo-ros-pkgs \
        ros-humble-gazebo-ros2-control \
        ros-humble-joint-state-publisher-gui \
        ros-humble-rqt-image-view \
        ros-humble-rqt-tf-tree \
        ros-humble-tf-transformations \
        ros-humble-xacro \
        python3-pip python3-colcon-common-extensions \
        git build-essential \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir numpy==1.26.4 transforms3d

WORKDIR /root
COPY . /root/ur5-vision-grasp

RUN cd /root/ur5-vision-grasp \
    && git clone -b humble https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver.git src/Universal_Robots_ROS2_Driver \
    && git clone -b humble https://github.com/AndrejOrsula/pymoveit2.git src/pymoveit2 \
    && python3 src/ur5_vision_workcell/scripts/gen_assets.py \
    && . /opt/ros/humble/setup.bash \
    && rosdep update && rosdep install --from-paths src --ignore-src -r -y \
    && colcon build --symlink-install

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
    && echo "source /root/ur5-vision-grasp/install/setup.bash" >> /root/.bashrc \
    && echo "export GAZEBO_MODEL_PATH=\$GAZEBO_MODEL_PATH:/root/ur5-vision-grasp/src/ur5_vision_workcell/models" >> /root/.bashrc

CMD ["bash"]

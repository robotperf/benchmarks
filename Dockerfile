# RobotPerf (ICRA 2024): CPU perception benchmarks a1, a2, a5 (and a3 with an extra rosbag),
# grey-box (LTTng tracing) and black-box (MonitorNode), headless, ROS 2 Humble.
#
# Build:
#   docker build -t robotperf:demo .
# Run (default demo: 5 repeats of a1, a2 and a5, grey-box and black-box; about 17 minutes):
#   docker run --rm --shm-size=1g robotperf:demo
# Only compare the paper's Fig. 2 and control claim with the result files of this repository:
#   docker run --rm robotperf:demo python3 /opt/demo/check_paper.py
# Benchmark a3 (2.7 GB rosbag perception/image3 from the authors' Drive folder, see docker/get_image3.sh):
#   docker run --rm --shm-size=1g -v <absolute path of image3>:/tmp/benchmark_ws/src/rosbags/perception/image3:ro \
#     robotperf:demo python3 /opt/demo/run_demo.py --benchmarks a3 a1 --repeats 3
#
# Not covered, because the packages they need are not public or need accelerators: control and manipulation
# (robotcore_control_ros2, robotcore_manipulation_moveit2), power (robotcore-power), localization (Isaac ROS).
FROM ros:humble-perception

SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      babeltrace2 python3-bt2 lttng-tools liblttng-ust-dev python3-lttng python3-tk python3-pip \
      python3-pandas python3-yaml curl git \
      ros-humble-rmw-cyclonedds-cpp ros-humble-theora-image-transport \
      ros-humble-compressed-image-transport ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins \
      ros-humble-rosbag2-compression-zstd ros-humble-rosbag2-py ros-humble-launch-testing-ros \
      ros-humble-launch-testing-ament-cmake ros-humble-ros-testing ros-humble-gazebo-msgs \
    && rm -rf /var/lib/apt/lists/*
# bokeh 2: benchmark_utilities imports bokeh.plotting.figure.Figure, removed in bokeh 3
RUN pip3 install --no-cache-dir "bokeh==2.4.3" "wasabi==1.1.2" "plotly==5.15.0" "numpy<2" "psutil==5.9.5"

# The authors' scripts hard-code the workspace /tmp/benchmark_ws
WORKDIR /tmp/benchmark_ws/src
# Forks used by the authors: the analysis scripts need tracepoints (image_proc_resize_cb_init, header stamps)
# that exist only in ros-acceleration/image_pipeline. The Humble binaries are built without LTTng, so
# tracetools is rebuilt here too.
RUN git clone -q https://github.com/robotperf/ros2_tracing && \
    git -C ros2_tracing checkout -q 548634dd2837d65c043436c8186614e924be5c6c && \
    git clone -q https://github.com/ros-acceleration/image_pipeline && \
    git -C image_pipeline checkout -q ac01e15 && \
    git clone -q https://github.com/robotperf/ros2_benchmark && \
    git -C ros2_benchmark checkout -q bea8982f01fcc61c27b3c518ed7f3afad66e5fe5
ARG BAGS=https://raw.githubusercontent.com/robotperf/rosbags/09f0787ed4bff494a962a48a5ae73f4383d252db
RUN mkdir -p rosbags/perception/image && cd rosbags/perception/image && \
    curl -fsSLO $BAGS/perception/image/metadata.yaml && \
    curl -fsSLO $BAGS/perception/image/rosbag2_2023_01_28-08_44_42_0.db3
COPY benchmarks benchmarks/benchmarks
COPY docker/power_msgs power_msgs

WORKDIR /tmp/benchmark_ws
RUN source /opt/ros/humble/setup.bash && MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
      --packages-select tracetools tracetools_read tracetools_trace tracetools_launch \
        tracetools_image_pipeline image_proc stereo_image_proc tracetools_benchmark ros2benchmark \
        benchmark_utilities power_msgs ros2_benchmark_interfaces ros2_benchmark \
        a1_perception_2nodes a2_rectify a3_stereo_image_proc a5_resize \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    source install/setup.bash && ros2 run tracetools status

COPY docker/run_demo.py docker/check_paper.py docker/entrypoint.sh /opt/demo/
RUN chmod +x /opt/demo/entrypoint.sh && useradd -m demo && chown demo:demo /tmp/benchmark_ws
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
USER demo
ENTRYPOINT ["/opt/demo/entrypoint.sh"]
CMD ["python3", "/opt/demo/run_demo.py"]

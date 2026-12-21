FROM ros:jazzy-perception

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ROS is already in the image. Install only packages from Ubuntu archives.
RUN set -eux; \
    for f in /etc/apt/sources.list.d/*ros*; do \
      if [ -e "$f" ]; then mv "$f" "$f.disabled"; fi; \
    done; \
    apt-get -o Acquire::Retries=5 update; \
    apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
      build-essential cmake git libtins-dev nlohmann-json3-dev \
      python3-colcon-common-extensions python3-rosdep; \
    rm -rf /var/lib/apt/lists/*; \
    for f in /etc/apt/sources.list.d/*ros*.disabled; do \
      if [ -e "$f" ]; then mv "$f" "${f%.disabled}"; fi; \
    done

RUN source /opt/ros/jazzy/setup.bash \
    && ros2 pkg prefix ros2launch \
    && ros2 pkg prefix diagnostic_msgs \
    && ros2 pkg prefix sensor_msgs \
    && ros2 pkg prefix visualization_msgs

WORKDIR /workspace
CMD ["bash"]

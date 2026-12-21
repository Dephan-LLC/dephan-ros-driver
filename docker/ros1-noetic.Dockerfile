FROM ros:noetic-perception

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ROS is already in the image. Install only packages from Ubuntu archives.
RUN set -eux; \
    for f in /etc/apt/sources.list.d/*ros*; do \
      if [ -e "$f" ]; then mv "$f" "$f.disabled"; fi; \
    done; \
    apt-get -o Acquire::Retries=5 update; \
    apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
      build-essential cmake git libgtest-dev libtins-dev nlohmann-json3-dev; \
    rm -rf /var/lib/apt/lists/*; \
    for f in /etc/apt/sources.list.d/*ros*.disabled; do \
      if [ -e "$f" ]; then mv "$f" "${f%.disabled}"; fi; \
    done

RUN source /opt/ros/noetic/setup.bash \
    && rospack find roslaunch \
    && rospack find diagnostic_msgs \
    && rospack find sensor_msgs \
    && rospack find visualization_msgs

WORKDIR /workspace
CMD ["bash"]

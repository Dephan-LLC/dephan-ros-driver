# DEPHAN LiDAR driver for ROS 2 Jazzy

Use this driver with DEPHAN M1 and M360 firmware that sends **936-byte UDP payloads**.
Each revolution contains 20 packets of 115 measurements. The node publishes
`LaserScan`, `PointCloud2` and diagnostics. You can also replay a PCAP file.

| ROS | Ubuntu | Branch | Guide |
| --- | --- | --- | --- |
| ROS 2 Jazzy | 24.04 | [`main`](https://github.com/Dephan-LLC/dephan-ros-driver/tree/main) | [Install Jazzy](https://dephan-llc.github.io/dephan-ros-driver/jazzy/installation.html) |
| ROS 1 Noetic | 20.04 | [`ros1`](https://github.com/Dephan-LLC/dephan-ros-driver/tree/ros1) | [Install Noetic](https://dephan-llc.github.io/dephan-ros-driver/noetic/installation.html) |

## Build on Ubuntu 24.04

Start with [**ROS 2 Jazzy**](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), its development tools, Git and an initialized
`rosdep`. For an existing workspace, copy only [the package](src/mech_lidar_driver)
into its `src/` directory. For a fresh checkout, run these commands in Bash.

```bash
source /opt/ros/jazzy/setup.bash
git clone --branch main https://github.com/Dephan-LLC/dephan-ros-driver.git
cd dephan-ros-driver
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build
source install/setup.bash
```

## Get the first scan

1. Check the LiDAR address and connect the host on the same subnet. The example uses
   `192.168.0.120` for the LiDAR and `192.168.0.1` for the host.
2. In the LiDAR web interface, set the UDP destination to **your host's IP** and
   port `50007`. Check that scanning is active. The driver listens for data and
   leaves the device settings unchanged at startup.
3. Start the node. Set `source_ip` to the **LiDAR's IP**.

```bash
ros2 launch mech_lidar_driver udp.launch.py source_ip:=192.168.0.120 udp_port:=50007
```

Open another terminal in the repository root. Check that diagnostics report
`Streaming` and that the scan rate follows the motor speed.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo --once /diagnostics
ros2 topic hz /scan
```

In RViz, set **Fixed Frame** to `laser` and add a LaserScan display on `/scan`
or a PointCloud2 display on `/points`. For a robot, publish the measured transform
from `base_link` to `laser`. Set `range_min_m` and `range_max_m` to match the
device. The defaults of 0 and 100 m are software settings.

## Test without hardware

Run the tests and the local UDP publisher/subscriber check after building.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
source install/setup.bash
bash src/mech_lidar_driver/test/udp_smoke.sh
```

To replay a recording, supply the absolute path to the capture.

```bash
ros2 launch mech_lidar_driver pcap.launch.py pcap_path:=/data/lidar.pcap
```

## Integration resources

- [Driver parameters, multiple LiDARs and troubleshooting](https://dephan-llc.github.io/dephan-ros-driver/jazzy/dephan_node.html)
- [Docker](https://dephan-llc.github.io/dephan-ros-driver/jazzy/docker.html) and [HTTP commands](https://dephan-llc.github.io/dephan-ros-driver/jazzy/http_api.html)
- [Report an issue](https://github.com/Dephan-LLC/dephan-ros-driver/issues) with the model, firmware, driver commit, ROS distribution and diagnostics.
- [BSD 3-Clause license](LICENSE)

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

## Try the demo without hardware

With RViz2 installed (`ros-jazzy-rviz2` on Ubuntu), run the demo in the same terminal.

```bash
ros2 launch mech_lidar_driver demo.launch.py
```

The [sample PCAP](src/mech_lidar_driver/samples/room_corridor.pcap) simulates a 30-second drive through
a furnished room and corridor. It loops at 10 Hz with 2,300 points per scan.
The generator adds Gaussian range noise with a standard deviation of 10 mm
and simulates intensity. RViz2 shows `/scan` in the `laser` frame on a 1 m grid.
The demo publishes no odometry or map.

In Docker or on a machine without a display, run the same replay without RViz2.

```bash
ros2 launch mech_lidar_driver demo.launch.py rviz:=false
```

Press Ctrl+C to stop playback before starting the live driver. To regenerate
the sample, run `python3 tools/generate_demo_pcap.py` from the repository root
and rebuild the package.

## Connect a LiDAR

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
from `base_link` to `laser`.

**Sensor frame.** The first ray points along `+X` (away from the connectors on the M360).
Angles increase counterclockwise when viewed from above. The default `angle_offset_deg`
is now `0.0`. If you compensated for the old +90° offset, check your launch arguments,
JSON configuration and transform from `base_link` to `laser`.

## Filter close returns

The minimum range filter is off by default (`range_min_m:=0.0`). To exclude
returns closer than 20 cm, start the driver with the following command.

```bash
ros2 launch mech_lidar_driver udp.launch.py source_ip:=192.168.0.120 range_min_m:=0.2
```

The threshold is in metres and appears in `LaserScan.range_min`. A return
at exactly 20 cm is kept. Closer rays keep their indices with `-Inf` range,
zero intensity and `NaN` XYZ. The same parameter works for PCAP and the demo.

## Test without hardware

Run the unit tests and check both UDP loopback and PCAP replay after building.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
source install/setup.bash
bash src/mech_lidar_driver/test/udp_smoke.sh
bash src/mech_lidar_driver/test/pcap_smoke.sh
```

To replay your own recording, supply the absolute path to the capture.

```bash
ros2 launch mech_lidar_driver pcap.launch.py pcap_path:=/data/lidar.pcap
```

## Integration resources

- [Driver parameters, multiple LiDARs and troubleshooting](https://dephan-llc.github.io/dephan-ros-driver/jazzy/dephan_node.html)
- [Docker](https://dephan-llc.github.io/dephan-ros-driver/jazzy/docker.html) and [HTTP commands](https://dephan-llc.github.io/dephan-ros-driver/jazzy/http_api.html)
- [Report an issue](https://github.com/Dephan-LLC/dephan-ros-driver/issues) with the model, firmware, driver commit, ROS distribution and diagnostics.
- [BSD 3-Clause license](LICENSE)

Install the driver for ROS 2 Jazzy
==================================

These instructions use Ubuntu 24.04 and the ``main`` branch.
See `all installation guides <https://dephan-llc.github.io/dephan-ros-driver/>`_ for other versions.

Build the package
-----------------

Install `ROS 2 Jazzy <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>`_ and its development tools, including
``colcon``, ``rosdep`` and Git. Run ``sudo rosdep init`` once if
you have never initialized rosdep on this machine. Open Bash and run the
following commands in a directory where you want the new workspace.

.. code-block:: bash

    source /opt/ros/jazzy/setup.bash
    git clone --branch main https://github.com/Dephan-LLC/dephan-ros-driver.git
    cd dephan-ros-driver
    rosdep update --rosdistro jazzy
    rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
    colcon build
    source install/setup.bash

In an existing workspace, place just ``src/mech_lidar_driver`` in the workspace
source directory, then run the dependency and build steps from the workspace
root. The system libraries are ``libtins-dev`` and ``nlohmann-json3-dev``.
A :doc:`Docker image <docker>` is also available for building from source.

.. _demo-replay:

Try the demo without hardware
-----------------------------

After building, start the demo in the same terminal. The graphical view
requires RViz2, included in ROS Desktop. On Ubuntu you can also install
it separately with ``sudo apt install ros-jazzy-rviz2``.

.. code-block:: bash

    ros2 launch mech_lidar_driver demo.launch.py

The simulated LiDAR travels through a furnished room, follows the corridor
and returns through a second doorway. The 30-second recording loops at
10 Hz with 2,300 points per scan. Range noise is Gaussian with a standard
deviation of 10 mm. The generator simulates intensity from surface material,
distance and angle of incidence.

RViz2 shows ``/scan`` from above on a 1 m grid. The view stays in the
``laser`` frame, so the walls appear to move around the sensor.
The demo publishes no odometry or map. To inspect the point cloud,
disable **LaserScan** and enable **PointCloud2** in the Displays panel.

In Docker or on a host without a display, start the demo without RViz2.

.. code-block:: bash

    ros2 launch mech_lidar_driver demo.launch.py rviz:=false

Press Ctrl+C to stop playback. To see the :ref:`minimum range filter
<minimum-range>` in RViz, replay the same scene with a 2 m threshold.

.. code-block:: bash

    ros2 launch mech_lidar_driver demo.launch.py range_min_m:=2.0

Stop playback before starting the live driver.

The source file is ``src/mech_lidar_driver/samples/room_corridor.pcap``.
To regenerate it, run the following command at the repository root and
rebuild the package to update the installed copy.

.. code-block:: bash

    python3 tools/generate_demo_pcap.py

Verify without a device
-----------------------

From the repository root, run the unit tests and both integration checks.
The first check sends synthetic UDP packets over loopback. The second
replays the sample without RViz2 and checks for changing scans, matching
point clouds and streaming diagnostics.

.. code-block:: bash

    colcon test --return-code-on-test-failure
    colcon test-result --verbose
    source install/setup.bash
    bash src/mech_lidar_driver/test/udp_smoke.sh
    bash src/mech_lidar_driver/test/pcap_smoke.sh

Connect a LiDAR
---------------

#. Check that the host and the LiDAR have distinct IPv4 addresses on the same
   subnet. The examples use host ``192.168.0.1`` and LiDAR ``192.168.0.120``.
#. In the device web interface, set the UDP destination to the host address
   and port ``50007``. Check that scanning is active and that the host firewall
   accepts inbound UDP on that port.
#. Launch the driver with the device's source address. This is a receive
   filter. Starting the node does not change the LiDAR configuration.

.. code-block:: bash

    ros2 launch mech_lidar_driver udp.launch.py source_ip:=192.168.0.120 udp_port:=50007

In another Bash terminal at the same workspace root, verify the live stream.

.. code-block:: bash

    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    ros2 topic echo --once /diagnostics
    ros2 topic hz /scan

Expect ``Streaming`` and one scan per revolution. In RViz select ``laser`` as the
fixed frame, then display ``/scan`` or ``/points``. For mounting offsets and
network troubleshooting, see :doc:`dephan_node`.

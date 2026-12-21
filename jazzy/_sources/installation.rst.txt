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

Verify without a device
-----------------------

Run the following commands at the root of the checkout. The smoke test uses
synthetic packets on the loopback interface.

.. code-block:: bash

    colcon test --return-code-on-test-failure
    colcon test-result --verbose
    source install/setup.bash
    bash src/mech_lidar_driver/test/udp_smoke.sh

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

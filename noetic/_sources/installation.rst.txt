Install the driver for ROS 1 Noetic
===================================

These instructions use Ubuntu 20.04 and the ``ros1`` branch.
See `all installation guides <https://dephan-llc.github.io/dephan-ros-driver/>`_ for other versions.

Build the package
-----------------

Install `ROS 1 Noetic <https://wiki.ros.org/noetic/Installation/Ubuntu>`_ and its development tools, including
``catkin_make``, ``rosdep`` and Git. Run ``sudo rosdep init`` once if
you have never initialized rosdep on this machine. Open Bash and run the
following commands in a directory where you want the new workspace.

.. code-block:: bash

    source /opt/ros/noetic/setup.bash
    git clone --branch ros1 https://github.com/Dephan-LLC/dephan-ros-driver.git
    cd dephan-ros-driver
    rosdep update --rosdistro noetic --include-eol-distros
    rosdep install --from-paths src --ignore-src --rosdistro noetic -y
    catkin_make install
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

    catkin_make run_tests
    catkin_test_results --verbose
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

    roslaunch mech_lidar_driver udp.launch source_ip:=192.168.0.120 udp_port:=50007

In another Bash terminal at the same workspace root, verify the live stream.

.. code-block:: bash

    source /opt/ros/noetic/setup.bash
    source install/setup.bash
    rostopic echo -n 1 /diagnostics
    rostopic hz /scan

Expect ``Streaming`` and one scan per revolution. In RViz select ``laser`` as the
fixed frame, then display ``/scan`` or ``/points``. For mounting offsets and
network troubleshooting, see :doc:`dephan_node`.

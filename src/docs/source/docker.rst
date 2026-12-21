Docker for ROS 1 Noetic
=======================

With Docker Compose installed, run the following commands from the root of
the ``ros1`` checkout. Compose mounts the checkout at ``/workspace`` and maps
UDP port 50007 to the same port inside the container.

.. code-block:: bash

    docker compose -f docker/compose.yml build ros1-noetic
    docker compose -f docker/compose.yml run --rm --service-ports ros1-noetic

Inside the container, build the package and source the workspace.

.. code-block:: bash

    source /opt/ros/noetic/setup.bash
    catkin_make install
    source install/setup.bash

Play the :ref:`sample recording <demo-replay>` without RViz or a physical
LiDAR. Press Ctrl+C to stop playback.

.. code-block:: bash

    roslaunch mech_lidar_driver demo.launch rviz:=false

For live scans, start the receiver with the LiDAR's source address.

.. code-block:: bash

    roslaunch mech_lidar_driver udp.launch source_ip:=192.168.0.120

Use a separate checkout for container builds to avoid mixing host and container
build paths. If you change the UDP port, change the Compose mapping, launch
argument and device destination together. The mapping above covers LiDAR input
only. ROS discovery and topic transport between hosts need their own network
configuration.

Docker Desktop can rewrite the source IP. On an isolated test network, use
``source_ip:=0.0.0.0`` to check the stream without the filter. Keep each LiDAR
on a separate destination port. Supply ``http_host`` explicitly if using HTTP
debug topics with the filter disabled.

Choose your ROS distribution
============================

Both versions of the DEPHAN LiDAR driver publish ``LaserScan``, ``PointCloud2``
and diagnostics for the M1 and M360. Each includes a sample PCAP recording.

ROS 2 Jazzy
-----------

For new integrations on **Ubuntu 24.04**, use the
`main branch <https://github.com/Dephan-LLC/dephan-ros-driver/tree/main>`_.

* `Install the driver for Jazzy <jazzy/installation.html>`_
* `Try the demo without hardware <jazzy/installation.html#demo-replay>`__
* `Configure the LiDAR node <jazzy/dephan_node.html>`__

ROS 1 Noetic
------------

For existing ROS 1 systems on **Ubuntu 20.04**, use the
`ros1 branch <https://github.com/Dephan-LLC/dephan-ros-driver/tree/ros1>`_.

* `Install the driver for Noetic <noetic/installation.html>`_
* `Try the demo without hardware <noetic/installation.html#demo-replay>`__
* `Configure the LiDAR node <noetic/dephan_node.html>`__

.. toctree::
   :caption: Driver guides
   :hidden:

   ROS 2 Jazzy <https://dephan-llc.github.io/dephan-ros-driver/jazzy/>
   ROS 1 Noetic <https://dephan-llc.github.io/dephan-ros-driver/noetic/>

.. toctree::
   :caption: Project
   :hidden:

   GitHub repository <https://github.com/Dephan-LLC/dephan-ros-driver>
   Report an issue <https://github.com/Dephan-LLC/dephan-ros-driver/issues>

DEPHAN LiDAR driver for ROS 1 Noetic
====================================

The driver receives M1 and M360 scan packets over UDP or reads them from a PCAP
recording. Check the packet format for your firmware before connecting a robot.
Each UDP payload contains a 16-byte header and 115 pairs of 32-bit distance and
intensity values. A full scan contains 2,300 samples.

Start with :doc:`installation`, then :doc:`dephan_node` to configure the
coordinate frame, timing and topic names.

.. toctree::
   :maxdepth: 2
   :caption: Integration

   installation
   dephan_node
   docker
   http_api

.. toctree::
   :maxdepth: 1
   :caption: C++ reference
   :glob:

   cpp_src/*

For another ROS distribution, see the `installation guide <https://dephan-llc.github.io/dephan-ros-driver/>`_.

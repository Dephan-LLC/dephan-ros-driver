Configure the LiDAR node
========================

Input and output
----------------

See :ref:`demo-replay` to try the included PCAP. Use ``udp.launch``
for live packets. For your own recording, use
``pcap.launch`` with the absolute path to the capture. The
recording loops at the end. Use a capture of one LiDAR per file. A file
without any complete scans in the selected mode produces an error. For
partial revolutions, use the SINGLE mode described below.

.. code-block:: bash

    roslaunch mech_lidar_driver pcap.launch pcap_path:=/data/lidar.pcap

The UDP and PCAP launch files use relative topic names by default. Without
a namespace they resolve to the following topics. The demo explicitly uses
``/scan`` and ``/points``.

.. list-table::
   :header-rows: 1
   :widths: 23 32 45

   * - Topic
     - Message
     - Content
   * - ``/scan``
     - ``LaserScan``
     - Ranges in metres, intensity, ``-Inf`` for close returns and ``+Inf`` for missing echoes
   * - ``/points``
     - ``PointCloud2``
     - XYZ in metres, z = 0, ``NaN`` for missing or out-of-range points
   * - ``/diagnostics``
     - ``DiagnosticArray``
     - Stream state, packet and scan counts, socket recovery

With ``capture_type:=FULL`` the node waits for 20 distinct packet positions
in the same revolution. A complete scan contains 2,300 rays. A missing
packet causes that revolution to be dropped. Use ``capture_type:=SINGLE``
for one 115-ray message per packet.

Geometry and time
-----------------

The default ``laser`` frame has its origin at the scan centre. The first
ray of a revolution points along +X. Angles increase counterclockwise
when viewed from above, with +Z pointing up. On the M360, +X points
away from the connectors.

The last column follows the top view in the M360 manual, with the
connectors on the right. The M1 uses the same encoder indices and
axes, but its zero ray points up in the corresponding drawing.

.. list-table::
   :header-rows: 1

   * - Ray index
     - Angle
     - Sensor axis
     - M360 top view
   * - 0
     - 0°
     - +X
     - Left
   * - 575
     - 90°
     - +Y
     - Down
   * - 1150
     - 180°
     - −X
     - Right
   * - 1725
     - 270°
     - −Y
     - Up

The M360 web preview and its ``scan.xyz`` export use screen coordinates.
With zero rotation and inversion off, the exported X and Y have the
opposite signs to the sensor coordinates. Display settings do not
affect UDP packets.

For sample ``i`` (0 to 114) in a UDP or PCAP packet, the ray index is
``ENC + i``. Its angle in degrees is ``(ENC + i) * 360 / 2300 + angle_offset_deg``.
In ``FULL`` mode the scan begins at index 0. In ``SINGLE`` mode each scan
begins at the packet's ``ENC``. For range R and angle θ, the point is
``(R cos θ, R sin θ, 0)``. The same rotation applies to zone markers.

.. note::

   The default ``angle_offset_deg`` is now **0°**. If your installation
   compensated for the previous +90° default, check the offset in your
   JSON file, launch arguments and static transform. Use the measured
   mounting pose for the transform from ``base_link`` to ``laser``.
   An explicit offset still rotates the output counterclockwise for
   positive values.

The driver estimates the first ray's ROS timestamp from host receipt time,
encoder position and rotation frequency. Network and host scheduling delays
remain. The device timestamp may be on a different clock. Do not assume
hardware time synchronization. Both output messages share the same header.

.. _minimum-range:

Filter close returns
--------------------

Set ``range_min_m`` in metres in the JSON file or as a launch argument.
The default of ``0.0`` disables the minimum range filter. For example, to
exclude returns closer than 20 cm on a live sensor, use the following command.

.. code-block:: bash

    roslaunch mech_lidar_driver udp.launch source_ip:=192.168.0.120 range_min_m:=0.2

The driver reports the threshold in ``LaserScan.range_min`` for UDP and
PCAP in both ``FULL`` and ``SINGLE`` modes. A reading exactly at the threshold
retains its range and intensity. Below the threshold the driver publishes
``-Inf`` and zero intensity. A missing echo remains ``+Inf``. These values
follow `ROS REP 117 <https://www.ros.org/reps/rep-0117.html>`_.

Both cases produce ``NaN`` for all three coordinates in ``PointCloud2``.
The array sizes, ray angles and timing stay unchanged. Filtering affects
ROS messages only. The device settings and original PCAP stay unchanged.

Choose ``0 <= range_min_m < range_max_m``. The upper limit defaults to
100 metres. It sets ``LaserScan.range_max`` and excludes more distant points
from the cloud. Consumers should discard scan values above ``range_max``.

JSON configuration
------------------

Use ``config`` for a JSON file and pass individual launch arguments to
override its values. In JSON, ``ip``, ``port`` and ``topic`` correspond to
``source_ip``, ``udp_port`` and ``scan_topic``. An example for a rear LiDAR
is shown below.

.. code-block:: json

    {
        "mode": "UDP",
        "ip": "192.168.0.121",
        "port": 50008,
        "topic": "scan",
        "pointcloud_topic": "points",
        "capture_type": "FULL",
        "frame_id": "rear_laser",
        "range_min_m": 0.0,
        "range_max_m": 100.0
    }

.. code-block:: bash

    roslaunch mech_lidar_driver udp.launch config:=/data/rear.json

To run the executable directly, pass ``--config /data/rear.json``. With no
arguments it uses the built-in UDP settings. Start roscore first for direct execution.

.. code-block:: bash

    rosrun mech_lidar_driver mech_driver --config /data/rear.json

Multiple LiDARs
---------------

Set a distinct destination port on each device. Run each command in its own
terminal with the workspace sourced.

.. code-block:: bash

    roslaunch mech_lidar_driver udp.launch namespace:=front node_name:=front_driver \
      source_ip:=192.168.0.120 udp_port:=50007 frame_id:=front_laser

.. code-block:: bash

    roslaunch mech_lidar_driver udp.launch namespace:=rear node_name:=rear_driver \
      source_ip:=192.168.0.121 udp_port:=50008 frame_id:=rear_laser

Subscribe to ``/front/scan`` and ``/rear/scan``. Publish both transforms from
the robot base to ``front_laser`` and ``rear_laser``. For optional HTTP zone
visualization, enable ``safety_debug:=true``. By default the HTTP client uses
the configured device IP. With a wildcard filter or PCAP input, specify
``http_host`` explicitly. See :doc:`http_api` for one-shot requests.

Troubleshooting
---------------

* **No scan data** after two seconds. Check that the device sends UDP to
  the correct host and port. On Linux, inspect packet lengths with
  ``sudo tcpdump -ni any -c 10 'udp dst port 50007'``. Expect a 936-byte
  UDP payload. Verify the source address and any container port mapping.
* **Packet count increases but scans stop**. Check packet loss, firmware
  compatibility and the destination port. Try ``capture_type:=SINGLE`` to
  distinguish incomplete revolutions from a lack of incoming data.
* **RViz shows no data**. Set the fixed frame to the scan frame or provide
  a valid transform. Verify the namespace and actual topic name.
* **Socket error**. The node retries with a delay starting at
  ``udp_reconnect_initial_ms`` (250 ms) up to ``udp_reconnect_max_ms``
  (5,000 ms). Diagnostics are enabled by default with a one-second period.
  Adjust ``no_data_timeout_s`` to change when a missing scan raises a warning.

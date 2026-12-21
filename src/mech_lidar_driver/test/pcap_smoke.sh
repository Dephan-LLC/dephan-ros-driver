#!/usr/bin/env bash
exec bash "$(dirname "$0")/stream_smoke.sh" pcap_smoke 98 demo.launch.py \
    rviz:=false

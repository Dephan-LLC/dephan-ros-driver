#!/usr/bin/env bash
exec bash "$(dirname "$0")/stream_smoke.sh" pcap_smoke 11398 demo.launch \
    rviz:=false

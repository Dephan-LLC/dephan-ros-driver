#!/usr/bin/env bash
exec bash "$(dirname "$0")/stream_smoke.sh" udp_smoke 11397 udp.launch \
    source_ip:=127.0.0.1 udp_port:=51007 range_min_m:=0.2

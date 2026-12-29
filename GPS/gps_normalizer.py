#!/usr/bin/env python3
"""Turn a GPS RMC reading into vehicle speed (mph and km/h).

Without a satellite fix there is no speed field at all, only fix=0, so a
lost signal never shows up as "the car stopped".
"""

import time


MPH_PER_KNOT = 1.150779
KMH_PER_KNOT = 1.852


def normalize_gps_frame(raw_frame, device_id):
    has_fix = raw_frame["status"] == "A" and raw_frame["speed_knots"] != ""

    fields = {"fix": int(has_fix)}
    if has_fix:
        knots = float(raw_frame["speed_knots"])
        fields["speed_mph"] = round(knots * MPH_PER_KNOT, 2)
        fields["speed_kmh"] = round(knots * KMH_PER_KNOT, 2)

    return {
        "device_type": "gps",
        "device_id":   device_id,
        "timestamp":   int(raw_frame.get("rx_timestamp") or time.time()),
        "fields":      fields,
    }

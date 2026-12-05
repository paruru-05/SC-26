# -*- coding: utf-8 -*-
"""Command protocol parsing/validation."""
import time


def parse_ws_payload(payload):
    """Parse 'vx,vy,om,spd' -> (vx,vy,om,spd) or None."""
    try:
        if isinstance(payload, (bytes, bytearray)):
            payload = payload.decode("utf-8", "ignore")
        parts = payload.strip().split(",")
        if len(parts) != 4:
            return None
        vx, vy, om, spd = [float(x) for x in parts]
        return vx, vy, om, spd
    except Exception:
        return None


def parse_http_query(qs):
    """Parse 'vx=..&vy=..&om=..&spd=..' -> dict of floats (clamped later)."""
    d = {}
    for kv in qs.split("&"):
        if "=" in kv:
            k, v = kv.split("=", 1)
            d[k.strip()] = v.strip()
    def getf(k, default=0.0):
        try:
            return float(d.get(k, default))
        except ValueError:
            return 0.0
    return getf("vx"), getf("vy"), getf("om"), getf("spd", 0.5)
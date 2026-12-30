#!/usr/bin/env python3
"""Verify Gen1 fixture packet boundaries and visible pixels with host software decoding."""
import hashlib
import json
from pathlib import Path
import subprocess as sp

FIXTURES = Path(__file__).parent / "fixtures/iris"


def validate(name, vector):
    path = FIXTURES / name
    codec = "h264" if name.startswith("h264") else "hevc"
    ten = name.startswith("main10")
    if hashlib.sha256(path.read_bytes()).hexdigest() != vector["compressed"]:
        raise ValueError(name + " has a different compressed digest")
    packets = json.loads(sp.check_output([
        "ffprobe", "-v", "error", "-f", codec, "-show_entries",
        "packet=size:stream=profile,width,height,pix_fmt", "-of", "json", path,
    ]))
    lengths = [int(pkt["size"]) for pkt in packets["packets"]]
    track, = packets["streams"]
    dims = track["width"], track["height"]
    if dims != (384, 256) or track["profile"] != ("Main 10" if ten else "Main"):
        raise ValueError(name + " has the wrong dimensions or profile")
    if vector["lengths"] != lengths or sum(lengths) != path.stat().st_size:
        raise ValueError(name + " has different access-unit boundaries")
    output = "p010le" if ten else "nv12"
    raw = sp.check_output([
        "ffmpeg", "-nostdin", "-loglevel", "error", "-hwaccel", "none", "-f", codec,
        "-i", path, "-pix_fmt", output, "-f", "rawvideo", "-",
    ])
    stride = 384 * 256 * 3 // (1 if ten else 2)
    frames = [hashlib.sha256(raw[i:i+stride]).hexdigest() for i in range(0, len(raw), stride)]
    if (len(raw) != len(lengths) * stride or len(set(frames)) != len(frames)
            or frames != vector["pictures"]):
        raise ValueError(name + " has different reference pictures")
    print("PASS", name, output, len(frames), "pictures")


if __name__ == "__main__":
    for name, vector in json.loads((FIXTURES / "vectors.json").read_text()).items():
        validate(name, vector)

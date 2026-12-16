import struct
from types import SimpleNamespace as NS

import cv2
import numpy as np
from ros_bridge import _cloud_packet, _front_frame, _raw_frame


def test_cloud_includes_pose_and_skips_padding_and_nan():
    row = struct.pack(">ffffff", 1, 2, 3, float("nan"), 0, 0) + bytes(8)
    msg = NS(width=2, height=2, data=row * 2, row_step=32, point_step=12,
             is_bigendian=True, fields=[NS(name=k, offset=4*i, datatype=7)
                                       for i, k in enumerate("xyz")])
    packet = _cloud_packet(msg, dict(x=9,y=0,z=0,qx=0,qy=0,qz=0,qw=1))
    assert struct.unpack("<13f", packet) == (9,0,0,0,0,0,1,1,2,3,1,2,3)


def test_video():
    raw = NS(encoding="rgb8", width=1, height=1, step=4, data=bytes([1,2,3,0]))
    assert _raw_frame(raw).tolist() == [[[3,2,1]]]
    jpeg = cv2.imencode(".jpg", np.zeros((720,1280,3),np.uint8))[1].tobytes()
    assert _front_frame(NS(video720p=jpeg,video360p=b"")).shape == (720,1280,3)
    assert _front_frame(NS(data=b"bad")) is None


def test_annex_b_video():
    import av
    from fractions import Fraction

    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height = 320, 180
    encoder.pix_fmt = "yuv420p"
    encoder.time_base = Fraction(1, 30)
    encoder.options = {"tune": "zerolatency"}
    decoder = av.CodecContext.create("h264", "r")
    results = []
    for _ in range(6):
        frame = av.VideoFrame.from_ndarray(np.zeros((180,320,3),np.uint8),format="rgb24")
        for packet in encoder.encode(frame):
            result = _front_frame(NS(video720p=bytes(packet)), decoder)
            if result is not None:
                results.append(result.shape)
    assert (180,320,3) in results

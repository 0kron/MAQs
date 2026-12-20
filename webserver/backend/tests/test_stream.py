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

from authority import ControlAuthority
from config import BackendConfig
from ros_bridge import RosBridgeManager
import json
import time


def bridge():
    return RosBridgeManager(BackendConfig(profile="bag"), ControlAuthority())


def test_floor_and_distant_points_survive_filter():
    data = np.array([[.7, .2, -.31], [10, 0, 1], [0, 0, 0], [np.nan, 1, 2]], "<f4")
    msg = NS(width=4, height=1, data=data.tobytes(), row_step=48, point_step=12,
             is_bigendian=False, fields=[NS(name=k, offset=4*i, datatype=7)
                                       for i, k in enumerate("xyz")])
    packet = _cloud_packet(msg, None)
    np.testing.assert_allclose(np.frombuffer(packet, "<f4")[7:], data[:2].flatten())


def test_native_after_480p_preserves_source_bytes_and_metadata():
    b = bridge()
    jpeg = cv2.imencode(".jpg", np.zeros((720,1280,3),np.uint8))[1].tobytes()
    b.set_camera_settings("primary", resolution="480p")
    b.receive_compressed(jpeg, 1.)
    assert b.cameras["primary"].height == 480
    for i, mode in enumerate(("native","720p")):
        b.set_camera_settings("primary", resolution=mode)
        b.receive_compressed(jpeg, 2.+i)
        image,meta = b.get_camera_frame("primary")
        assert image == jpeg and (meta["width"],meta["height"]) == (1280,720)
    b.receive_compressed(b"invalid", 4.)
    assert b._last_compressed_at == 3.


def test_legacy_boxes_scale_to_source_and_expire():
    b = bridge()
    b.cameras["primary"].source_size = (1280,720)
    b.receive_detections(json.dumps([{"model":"yolo","conf":.8,"label":"bag",
                                      "bbox":[320,180,960,540]}]), time.monotonic())
    det = b.telemetry_snapshot()["perception"]["detections"][0]
    assert det["bbox"] == [.25,.25,.5,.5] and det["confidence"] == .8
    b._det_times.clear()
    assert not b.telemetry_snapshot()["perception"]["detections"]


def test_current_detection_format_and_bad_box():
    b = bridge()
    b.receive_detections(json.dumps({"inference_ms":42, "detections":[
        {"label":"hat","bbox":[.25,.25,.5,.5],"confidence":.9},
        {"label":"invalid","bbox":[1,2]}]}),time.monotonic())
    perception=b.telemetry_snapshot()["perception"]
    assert perception["inference_ms"] == 42
    assert len(perception["detections"]) == 1
    assert perception["detections"][0]["bbox"] == [.25,.25,.5,.5]


def test_unavailable_model_service_does_not_report_yolo_enabled():
    b = bridge()
    assert not b.set_perception_toggles({"yolo": True})["yolo"]
    assert b.telemetry_snapshot()["perception"]["error"] == "Vision node unavailable"

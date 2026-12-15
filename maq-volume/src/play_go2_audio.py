#!/usr/bin/env python3
"""
Play any WAV file or speak text (--text) on the Unitree Go2 EDU built-in speaker
via /api/audiohub/request (4001/4003/4002) and set speaker volume via /api/vui/request (1003).

Run on the Go2 Jetson (unitree@192.168.123.18):
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 ~/play_go2_audio.py ~/test_audio.wav --volume 10 --gain 2.0
    python3 ~/play_go2_audio.py --text "Hello RoboCup Rescue" --volume 10
"""

import argparse
import base64
import io
import json
import shutil
import subprocess
import tempfile
import time
import wave

import numpy as np
import rclpy
from rclpy.node import Node
from unitree_api.msg import Request, Response

API_VUI_SET_VOLUME = 1003  # Go2 VUI volume: 0..10
API_AUDIO_START = 4001
API_AUDIO_STOP = 4002
API_AUDIO_CHUNK = 4003


def make_req(api_id: int, parameter: str = "") -> Request:
    req = Request()
    req.header.identity.id = int(time.time() * 1e6) & 0x7FFFFFFFFFFFFFFF
    req.header.identity.api_id = api_id
    req.parameter = parameter
    return req


def text_to_wav_file(text: str, out_path: str) -> None:
    """Synthesize speech locally using espeak-ng / espeak / pico2wave if installed."""
    if shutil.which("pico2wave"):
        subprocess.run(["pico2wave", "-w", out_path, text], check=True)
        return
    for bin_name in ("espeak-ng", "espeak"):
        if shutil.which(bin_name):
            subprocess.run([bin_name, "-s", "150", "-w", out_path, text], check=True)
            return
    raise RuntimeError(
        "No offline TTS binary (espeak/espeak-ng/pico2wave) found on Jetson. "
        "Generate a WAV on your laptop and pass it as an argument."
    )


def apply_gain_to_wav(wav_path: str, gain: float):
    with wave.open(wav_path, "rb") as wf:
        params = wf.getparams()
        raw = wf.readframes(wf.getnframes())
        duration = wf.getnframes() / float(wf.getframerate())

    if abs(gain - 1.0) > 1e-3 and params.sampwidth == 2:
        samples = np.frombuffer(raw, dtype=np.int16).astype(np.float32) * gain
        samples = np.clip(samples, -32768, 32767).astype(np.int16)
        raw = samples.tobytes()

    buf = io.BytesIO()
    with wave.open(buf, "wb") as out:
        out.setparams(params)
        out.writeframes(raw)
    return buf.getvalue(), duration, params.framerate, params.nchannels


def main() -> None:
    parser = argparse.ArgumentParser(description="Play WAV or TTS text on Go2 built-in speaker")
    parser.add_argument("wav", nargs="?", default="/home/unitree/test_audio.wav", help="Path to WAV file")
    parser.add_argument("--text", type=str, default="", help="Text to speak (uses offline TTS on Jetson)")
    parser.add_argument("--volume", type=int, default=10, help="Go2 speaker volume 0-10 (default: 10)")
    parser.add_argument("--gain", type=float, default=1.5, help="Digital volume boost multiplier (default: 1.5)")
    parser.add_argument("--chunk-size", type=int, default=16384, help="Base64 chunk size (default: 16384)")
    parser.add_argument("--delay", type=float, default=0.10, help="Delay between chunks in sec (default: 0.10)")
    args = parser.parse_args()

    wav_path = args.wav
    tmp_file = None
    if args.text:
        tmp_file = tempfile.NamedTemporaryFile(suffix=".wav", delete=False)
        tmp_file.close()
        wav_path = tmp_file.name
        print(f"[TTS] Synthesizing: {args.text!r}")
        text_to_wav_file(args.text, wav_path)

    wav_bytes, duration, sr, ch = apply_gain_to_wav(wav_path, args.gain)
    print(f"[AUDIO] Ready: {sr} Hz, {ch}ch, {duration:.2f}s, gain={args.gain}x ({len(wav_bytes)} bytes)")

    b64_str = base64.b64encode(wav_bytes).decode("utf-8")
    chunks = [b64_str[i : i + args.chunk_size] for i in range(0, len(b64_str), args.chunk_size)]
    total = len(chunks)

    rclpy.init()
    node = Node("go2_audiohub_player")
    vui_pub = node.create_publisher(Request, "/api/vui/request", 10)
    pub = node.create_publisher(Request, "/api/audiohub/request", 10)
    node.create_subscription(
        Response,
        "/api/audiohub/response",
        lambda m: print(f"[AUDIOHUB RESP] api_id={m.header.identity.api_id} code={m.header.status.code}"),
        10,
    )
    time.sleep(0.5)

    try:
        # Set Go2 speaker volume (0-10) via VUI API
        vol = max(0, min(10, args.volume))
        print(f"[VUI] Setting Go2 speaker volume to {vol}/10")
        vui_pub.publish(make_req(API_VUI_SET_VOLUME, json.dumps({"volume": vol})))
        rclpy.spin_once(node, timeout_sec=0.15)
        time.sleep(0.15)

        print(f"[AUDIO] Playing via AudioHub ({total} chunks)...")
        pub.publish(make_req(API_AUDIO_START, ""))
        rclpy.spin_once(node, timeout_sec=0.15)
        time.sleep(0.1)

        for idx, chunk in enumerate(chunks, 1):
            payload = {
                "current_block_index": idx,
                "total_block_number": total,
                "block_content": chunk,
            }
            pub.publish(make_req(API_AUDIO_CHUNK, json.dumps(payload)))
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(args.delay)

        end_t = time.monotonic() + duration + 1.0
        while time.monotonic() < end_t:
            rclpy.spin_once(node, timeout_sec=0.2)

        pub.publish(make_req(API_AUDIO_STOP, ""))
        rclpy.spin_once(node, timeout_sec=0.2)
        print("[AUDIO] Done!")
    except KeyboardInterrupt:
        pub.publish(make_req(API_AUDIO_STOP, ""))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

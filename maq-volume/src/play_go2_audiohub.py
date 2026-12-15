#!/usr/bin/env python3
"""Test the Go2 AudioHub over ROS 2 DDS. No arguments means discovery only."""

import argparse
import base64
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import wave


REQUEST = "/api/audiohub/request"
RESPONSE = "/api/audiohub/response"
ENTER, UPLOAD, EXIT = 4001, 4003, 4002
BLOCK_SIZE = 16384


def synthesize(text):
    engine = shutil.which("espeak-ng") or shutil.which("espeak")
    if not engine:
        raise RuntimeError("No espeak-ng or espeak on this host. Try hello_robocup.wav.")
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "speech.wav"
        subprocess.run([engine, "-w", str(path), "--stdin"], input=text,
                       text=True, check=True)
        return path.read_bytes()


def prepare(data):
    with wave.open(io.BytesIO(data), "rb") as wav:
        frames = wav.getnframes()
        if not frames or wav.getsampwidth() != 2 or wav.getnchannels() != 1:
            raise ValueError("Expected a nonempty mono 16-bit PCM WAV.")
        if len(wav.readframes(frames)) != frames * 2:
            raise ValueError("Truncated WAV file.")
        duration = frames / wav.getframerate()
    encoded = base64.b64encode(data).decode("ascii")
    blocks = [encoded[i:i + BLOCK_SIZE] for i in range(0, len(encoded), BLOCK_SIZE)]
    return duration, blocks


class AudioHub:
    def __init__(self, node, ros, request, response):
        self.node = node
        self.ros = ros
        self.request = request
        self.pending = self.reply = None
        self.pub = node.create_publisher(request, REQUEST, 10)
        self.sub = node.create_subscription(response, RESPONSE, self.receive, 10)

    def receive(self, msg):
        identity = msg.header.identity
        if (identity.id, identity.api_id) == self.pending:
            self.reply = msg

    def wait(self, condition, seconds):
        end = time.monotonic() + seconds
        while self.ros.ok() and not condition():
            remaining = end - time.monotonic()
            if remaining <= 0:
                return False
            self.ros.spin_once(self.node, timeout_sec=min(0.1, remaining))
        return bool(condition())

    def discover(self):
        def ready():
            return self.pub.get_subscription_count() and self.node.count_publishers(RESPONSE)

        found = self.wait(ready, 6)
        print("AudioHub request listeners:", self.pub.get_subscription_count(),
              "response publishers:", self.node.count_publishers(RESPONSE))
        print("Voice request listeners:", self.node.count_subscribers("/api/voice/request"))
        if not found:
            raise RuntimeError("AudioHub endpoints missing. Nothing sent. Check ROS_DOMAIN_ID, "
                               "CycloneDDS interface and ros2 topic list -t on the robot.")

    def call(self, api, params=None):
        msg = self.request()
        identity = msg.header.identity
        identity.id = time.time_ns() // 1000
        identity.api_id = api
        msg.parameter = json.dumps(params or {}, separators=(",", ":"))
        self.pending = (identity.id, api)
        self.reply = None
        self.pub.publish(msg)
        if not self.wait(lambda: self.reply is not None, 3):
            raise RuntimeError(f"No matching reply for api_id={api} id={identity.id}")
        code = self.reply.header.status.code
        print("[RESP] api_id={} code={}".format(api, code), flush=True)
        if code:
            raise RuntimeError("AudioHub rejected request: " + str(self.reply.data)[:200])

    def play(self, duration, blocks):
        print("Uploading {:.2f}s WAV in {} blocks".format(duration, len(blocks)), flush=True)
        try:
            self.call(ENTER)
            for i, block in enumerate(blocks, 1):
                self.call(UPLOAD, {"current_block_index": i, "total_block_number": len(blocks),
                                   "block_content": block})
            print("Upload acknowledged. Listen for playback.", flush=True)
            time.sleep(duration + 1)
        finally:
            # A lost acknowledgement can still mean the robot entered megaphone mode.
            failed = sys.exc_info()[0] is not None
            try:
                self.call(EXIT)
            except Exception as exc:
                print("Could not confirm megaphone exit:", exc, file=sys.stderr)
                if not failed:
                    raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("wav", nargs="?", type=Path)
    source.add_argument("--tts", help="Synthesize locally with espeak-ng or espeak")
    args = parser.parse_args()
    clip = None
    if args.wav:
        clip = prepare(args.wav.read_bytes())
    elif args.tts:
        clip = prepare(synthesize(args.tts))

    import rclpy
    from unitree_api.msg import Request, Response

    print("ROS_DOMAIN_ID:", os.getenv("ROS_DOMAIN_ID", "0"), "RMW:",
          os.getenv("RMW_IMPLEMENTATION", "default"), flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node("go2_speaker_check")
    try:
        hub = AudioHub(node, rclpy, Request, Response)
        hub.discover()
        if clip:
            hub.play(*clip)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (ImportError, OSError, ValueError, RuntimeError, wave.Error, EOFError,
            subprocess.CalledProcessError) as error:
        sys.exit("Speaker test failed: {}".format(error))

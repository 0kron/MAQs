from __future__ import annotations

import asyncio
import json
import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from authority import ControlAuthority, OperatingMode
from config import BackendConfig, PROFILES
from ros_bridge import RosBridgeManager
from sessions import SessionManager

config = BackendConfig(profile=os.environ.get("MAQS_ROS_PROFILE", "real"))
sessions = SessionManager(sessions_root=config.sessions_dir)
authority = ControlAuthority(
    watchdog_ms=config.teleop_watchdog_ms,
    on_event=sessions.record_event,
)
ros_bridge = RosBridgeManager(config=config, authority=authority)


async def _watchdog_loop() -> None:
    while True:
        authority.check_watchdog()
        await asyncio.sleep(0.05)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    ros_bridge.start()
    task = asyncio.create_task(_watchdog_loop())
    try:
        yield
    finally:
        task.cancel()
        ros_bridge.stop()


app = FastAPI(title="MAQs Competition Interface Backend", version="1.0.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


class StopRequest(BaseModel):
    reason: str = "Operator Software Stop"


class ModeRequest(BaseModel):
    mode: OperatingMode


class ProfileRequest(BaseModel):
    profile: str


class CameraSettingsRequest(BaseModel):
    resolution: Optional[str] = None
    target_fps: Optional[int] = None
    jpeg_quality: Optional[int] = None


class PerceptionTogglesRequest(BaseModel):
    toggles: Dict[str, bool]


class FindingCreateRequest(BaseModel):
    title: str
    category: str = "object"
    payload: str = ""
    confidence: Optional[float] = None
    notes: str = ""
    source_camera: str = "primary"
    confirmed: bool = False


class FindingUpdateRequest(BaseModel):
    title: Optional[str] = None
    category: Optional[str] = None
    payload: Optional[str] = None
    notes: Optional[str] = None
    confirmed: Optional[bool] = None


class SessionSaveRequest(BaseModel):
    name: Optional[str] = None


@app.get("/api/health")
def get_health() -> Dict[str, Any]:
    return {
        "authority": authority.snapshot(),
        "telemetry": ros_bridge.telemetry_snapshot(),
        "capabilities": config.capabilities,
        "session": {
            "session_id": sessions.session_id,
            "saved_to_disk": sessions.saved_to_disk,
            "saved_path": sessions.saved_path,
            "findings_count": len(sessions.findings),
        },
    }


@app.get("/api/config")
def get_config() -> Dict[str, Any]:
    return {
        "active_profile": config.profile,
        "profiles": {
            name: {"name": p.name, "description": p.description}
            for name, p in PROFILES.items()
        },
        "capabilities": config.capabilities,
    }


@app.post("/api/config/profile")
def switch_profile(req: ProfileRequest) -> Dict[str, Any]:
    if req.profile not in PROFILES:
        raise HTTPException(status_code=400, detail=f"Unknown profile: {req.profile}")
    profile = ros_bridge.switch_profile(req.profile)
    sessions.record_event("profile_changed", {"profile": profile.name})
    return {"active_profile": profile.name, "description": profile.description}


@app.post("/api/control/stop")
def post_software_stop(req: StopRequest) -> Dict[str, Any]:
    return authority.software_stop(reason=req.reason)


@app.post("/api/control/clear-stop")
def post_clear_stop() -> Dict[str, Any]:
    return authority.clear_stop()


@app.post("/api/control/mode")
def post_mode(req: ModeRequest) -> Dict[str, Any]:
    return authority.request_mode(req.mode)


@app.post("/api/perception/toggles")
def post_perception_toggles(req: PerceptionTogglesRequest) -> Dict[str, bool]:
    updated = ros_bridge.set_perception_toggles(req.toggles)
    sessions.record_event("perception_toggles", updated)
    return updated


@app.post("/api/camera/{cam_id}/settings")
def post_camera_settings(cam_id: str, req: CameraSettingsRequest) -> Dict[str, Any]:
    try:
        return ros_bridge.set_camera_settings(
            cam_id,
            resolution=req.resolution,
            target_fps=req.target_fps,
            jpeg_quality=req.jpeg_quality,
        )
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


@app.get("/api/camera/{cam_id}/snapshot")
def get_camera_snapshot(cam_id: str) -> Response:
    jpeg, meta = ros_bridge.get_camera_frame(cam_id)
    if not jpeg:
        raise HTTPException(status_code=503, detail=f"No frame available for camera '{cam_id}'")
    return Response(
        content=jpeg,
        media_type="image/jpeg",
        headers={
            "X-Camera-Status": str(meta.get("status", "unknown")),
            "X-Camera-Fps": str(meta.get("fps", 0)),
        },
    )


@app.get("/api/camera/{cam_id}/stream")
async def get_camera_stream(cam_id: str) -> StreamingResponse:
    if cam_id not in ros_bridge.cameras:
        raise HTTPException(status_code=404, detail=f"Unknown camera: {cam_id}")

    async def frame_generator():
        while True:
            jpeg, meta = ros_bridge.get_camera_frame(cam_id)
            target_fps = max(1, int(meta.get("target_fps", 30)))
            if jpeg:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
                )
            await asyncio.sleep(1.0 / target_fps)

    return StreamingResponse(
        frame_generator(),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@app.get("/api/findings")
def get_findings():
    return sessions.list_findings()


@app.post("/api/findings")
def create_finding(req: FindingCreateRequest):
    jpeg, _ = ros_bridge.get_camera_frame(req.source_camera)
    return sessions.add_finding(
        title=req.title,
        category=req.category,
        payload=req.payload,
        confidence=req.confidence,
        notes=req.notes,
        source_camera=req.source_camera,
        image_bytes=jpeg,
        pose=ros_bridge.pose,
        confirmed=req.confirmed,
    )


@app.patch("/api/findings/{finding_id}")
def patch_finding(finding_id: str, req: FindingUpdateRequest):
    updated = sessions.update_finding(finding_id, req.model_dump(exclude_none=True))
    if not updated:
        raise HTTPException(status_code=404, detail="Finding not found")
    return updated


@app.delete("/api/findings/{finding_id}")
def delete_finding(finding_id: str):
    if not sessions.delete_finding(finding_id):
        raise HTTPException(status_code=404, detail="Finding not found")
    return {"deleted": finding_id}


@app.post("/api/session/save")
def save_session(req: SessionSaveRequest):
    return sessions.save_to_disk(name=req.name)


@app.get("/api/session/export")
def export_session():
    return JSONResponse(content=sessions.export_payload())


@app.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket) -> None:
    await websocket.accept()
    sessions.record_event("client_connected", {})

    async def sender() -> None:
        while True:
            payload = {
                "type": "state",
                "authority": authority.snapshot(),
                "telemetry": ros_bridge.telemetry_snapshot(),
                "capabilities": config.capabilities,
                "session": {
                    "session_id": sessions.session_id,
                    "saved_to_disk": sessions.saved_to_disk,
                    "findings_count": len(sessions.findings),
                },
            }
            await websocket.send_text(json.dumps(payload))
            await asyncio.sleep(0.1)  # 10 Hz state stream

    send_task = asyncio.create_task(sender())
    try:
        while True:
            raw = await websocket.receive_text()
            msg = json.loads(raw)
            msg_type = msg.get("type")
            if msg_type == "teleop":
                authority.submit_teleop(
                    vx=float(msg.get("vx", 0.0)),
                    vy=float(msg.get("vy", 0.0)),
                    wz=float(msg.get("wz", 0.0)),
                    deadman=bool(msg.get("deadman", False)),
                    source=str(msg.get("source", "keyboard")),
                    speed_limit=msg.get("speed_limit"),
                )
            elif msg_type == "ping":
                await websocket.send_text(json.dumps({"type": "pong", "ts": msg.get("ts")}))
    except WebSocketDisconnect:
        pass
    finally:
        send_task.cancel()
        authority.on_client_disconnect()
        sessions.record_event("client_disconnected", {})


_FRONTEND_DIST = Path(__file__).resolve().parents[1] / "frontend" / "dist"
if _FRONTEND_DIST.is_dir():
    app.mount("/assets", StaticFiles(directory=str(_FRONTEND_DIST / "assets")), name="assets")

    @app.get("/{full_path:path}")
    def serve_spa(full_path: str):
        candidate = _FRONTEND_DIST / full_path
        if full_path and candidate.is_file():
            return FileResponse(str(candidate))
        return FileResponse(str(_FRONTEND_DIST / "index.html"))

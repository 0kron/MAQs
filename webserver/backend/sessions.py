from __future__ import annotations

import base64
import json
import uuid
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class Finding:
    id: str
    title: str
    category: str  # object | qr | apriltag | hazmat | gauge | acuity | hazard | note
    payload: str = ""
    confidence: Optional[float] = None
    notes: str = ""
    source_camera: str = "primary"
    image_filename: Optional[str] = None
    image_data_url: Optional[str] = None
    pose: Optional[Dict[str, float]] = None
    created_at: str = field(default_factory=_utc_now)
    updated_at: str = field(default_factory=_utc_now)
    confirmed: bool = False


class SessionManager:
    """In-memory session and findings store with opt-in disk persistence.
    Nothing is written to disk until the operator explicitly saves the session."""

    def __init__(self, sessions_root: str = "sessions") -> None:
        self.sessions_root = Path(sessions_root)
        self.session_id: str = datetime.now(timezone.utc).strftime("run_%Y%m%d_%H%M%S")
        self.started_at: str = _utc_now()
        self.saved_to_disk: bool = False
        self.saved_path: Optional[str] = None
        self.events: List[Dict[str, Any]] = []
        self.findings: Dict[str, Finding] = {}

    def record_event(self, event_type: str, payload: Dict[str, Any]) -> None:
        self.events.append(
            {
                "timestamp": _utc_now(),
                "type": event_type,
                "payload": payload,
            }
        )
        # Keep in-memory event log bounded.
        if len(self.events) > 2000:
            self.events = self.events[-2000:]

    def list_findings(self) -> List[Dict[str, Any]]:
        return [asdict(f) for f in self.findings.values()]

    def add_finding(
        self,
        title: str,
        category: str,
        payload: str = "",
        confidence: Optional[float] = None,
        notes: str = "",
        source_camera: str = "primary",
        image_bytes: Optional[bytes] = None,
        pose: Optional[Dict[str, float]] = None,
        confirmed: bool = False,
    ) -> Dict[str, Any]:
        finding_id = uuid.uuid4().hex[:10]
        image_data_url = None
        image_filename = None
        if image_bytes:
            image_filename = f"finding_{finding_id}.jpg"
            image_data_url = "data:image/jpeg;base64," + base64.b64encode(image_bytes).decode("ascii")

        finding = Finding(
            id=finding_id,
            title=title,
            category=category,
            payload=payload,
            confidence=confidence,
            notes=notes,
            source_camera=source_camera,
            image_filename=image_filename,
            image_data_url=image_data_url,
            pose=pose,
            confirmed=confirmed,
        )
        self.findings[finding_id] = finding
        self.record_event("finding_added", {"id": finding_id, "title": title, "category": category})
        return asdict(finding)

    def update_finding(self, finding_id: str, updates: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        finding = self.findings.get(finding_id)
        if not finding:
            return None
        for key in ("title", "category", "payload", "notes", "confirmed"):
            if key in updates and updates[key] is not None:
                setattr(finding, key, updates[key])
        finding.updated_at = _utc_now()
        return asdict(finding)

    def delete_finding(self, finding_id: str) -> bool:
        if finding_id in self.findings:
            del self.findings[finding_id]
            self.record_event("finding_deleted", {"id": finding_id})
            return True
        return False

    def export_payload(self) -> Dict[str, Any]:
        return {
            "session_id": self.session_id,
            "started_at": self.started_at,
            "exported_at": _utc_now(),
            "saved_to_disk": self.saved_to_disk,
            "saved_path": self.saved_path,
            "findings_count": len(self.findings),
            "findings": self.list_findings(),
            "events": self.events,
        }

    def save_to_disk(self, name: Optional[str] = None) -> Dict[str, Any]:
        """Opt-in persistence: writes session.json and finding snapshots to disk."""
        folder_name = name.strip().replace(" ", "_") if name and name.strip() else self.session_id
        if Path(folder_name).name != folder_name or folder_name in ("", ".", ".."):
            raise ValueError("Invalid session name")
        target_dir = self.sessions_root / folder_name
        images_dir = target_dir / "images"
        images_dir.mkdir(parents=True, exist_ok=True)

        serialized_findings = []
        for finding in self.findings.values():
            entry = asdict(finding)
            if finding.image_data_url and finding.image_filename:
                raw_b64 = finding.image_data_url.split(",", 1)[-1]
                (images_dir / finding.image_filename).write_bytes(base64.b64decode(raw_b64))
                entry["image_data_url"] = None  # Keep session.json lightweight on disk.
            serialized_findings.append(entry)

        payload = {
            "session_id": folder_name,
            "started_at": self.started_at,
            "saved_at": _utc_now(),
            "findings": serialized_findings,
            "events": self.events,
        }
        (target_dir / "session.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

        self.saved_to_disk = True
        self.saved_path = str(target_dir)
        self.record_event("session_saved", {"path": self.saved_path})
        return {
            "session_id": folder_name,
            "saved_path": self.saved_path,
            "findings_saved": len(serialized_findings),
        }

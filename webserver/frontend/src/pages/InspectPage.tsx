import React, { useState } from 'react';
import { CameraFeed } from '../components/CameraFeed';
import { FindingsPanel } from '../components/FindingsPanel';
import type { BackendState, Finding } from '../types';

interface InspectPageProps {
  state: BackendState;
  findings: Finding[];
  onTogglePerception: (toggles: Record<string, boolean>) => void;
  onUpdateCamera: (camId: string, settings: { resolution?: string; target_fps?: number; jpeg_quality?: number }) => void;
  onAddFinding: (payload: {
    title: string;
    category: string;
    payload?: string;
    notes?: string;
    source_camera?: string;
  }) => Promise<void>;
}

const DETECTORS = [
  { key: 'yolo', label: 'YOLO' },
  { key: 'qr', label: 'QR' },
  { key: 'apriltag', label: 'AprilTag' },
  { key: 'gauge', label: 'Gauge' },
  { key: 'hazmat', label: 'Hazmat' },
  { key: 'acuity', label: 'Acuity' },
];

export const InspectPage: React.FC<InspectPageProps> = ({
  state,
  findings,
  onTogglePerception,
  onUpdateCamera,
  onAddFinding,
}) => {
  const { telemetry } = state;
  const toggles = telemetry.perception.toggles;
  const [showFindings, setShowFindings] = useState(false);

  return (
    <div style={{ display: 'flex', flexDirection: 'column', width: '100%', height: '100%', minHeight: 0 }}>
      <div style={{ flex: 1, display: 'flex', minHeight: 0 }}>
        <CameraFeed
          camId="primary"
          title="Camera (C1)"
          meta={telemetry.cameras.primary}
          detections={telemetry.perception.detections}
          onUpdateSettings={(s) => onUpdateCamera('primary', s)}
        />
        {showFindings && (
          <div style={{ width: 340, display: 'flex', flexShrink: 0 }}>
            <FindingsPanel findings={findings} onAddFinding={onAddFinding} />
          </div>
        )}
      </div>

      <div
        style={{
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'space-between',
          padding: '8px 12px',
          background: 'var(--bg-1)',
          borderTop: '1px solid var(--border)',
          flexShrink: 0,
        }}
      >
        <div className="toggle-bar">
          {DETECTORS.map((d) => {
            const active = Boolean(toggles[d.key]);
            return (
              <button
                key={d.key}
                className={`toggle-btn ${active ? 'on' : ''}`}
                onClick={() => onTogglePerception({ [d.key]: !active })}
              >
                {d.label}
              </button>
            );
          })}
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: 10 }}>
          <span className="meta-text">
            Inference: {telemetry.perception.inference_fps} FPS ({telemetry.perception.inference_ms}ms)
          </span>
          <button className="btn" onClick={() => setShowFindings((v) => !v)}>
            {showFindings ? 'Hide Findings' : `Findings (${findings.length})`}
          </button>
        </div>
      </div>
    </div>
  );
};

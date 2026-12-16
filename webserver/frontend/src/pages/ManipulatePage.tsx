import React from 'react';
import { Lock } from 'lucide-react';
import { CameraFeed } from '../components/CameraFeed';
import { SplitPane } from '../components/SplitPane';
import type { BackendState } from '../types';

interface ManipulatePageProps {
  state: BackendState;
  onUpdateCamera: (camId: string, settings: { resolution?: string; target_fps?: number; jpeg_quality?: number }) => void;
}

export const ManipulatePage: React.FC<ManipulatePageProps> = ({ state, onUpdateCamera }) => {
  const { telemetry, capabilities } = state;
  const armReady = Boolean(capabilities.arm_teleop);

  return (
    <SplitPane
      direction="horizontal"
      initialRatio={0.62}
      first={
        <CameraFeed
          camId="secondary"
          title="Arm Camera (C2)"
          meta={telemetry.cameras.secondary}
          onUpdateSettings={(s) => onUpdateCamera('secondary', s)}
        />
      }
      second={
        <div className="panel" style={{ flex: 1 }}>
          <div className="panel-header">
            <span>Arm &amp; Gripper Controls</span>
            <span className={`pill ${armReady ? 'ok' : 'stale'}`}>{armReady ? 'READY' : 'BACKEND PENDING (V2+)'}</span>
          </div>
          <div className="panel-body" style={{ display: 'flex', flexDirection: 'column', gap: 12 }}>
            {!armReady && (
              <div className="kv-card" style={{ borderColor: 'var(--warn)', display: 'flex', gap: 8, alignItems: 'center' }}>
                <Lock size={16} color="#fcd34d" />
                <div>
                  Arm teleoperation is locked until the arm ROS 2 capability is enabled on the backend. Switching
                  workspaces will never send accidental arm commands.
                </div>
              </div>
            )}
            <div className="kv-grid">
              <div className="kv-card">
                <div className="kv-label">XY Projection</div>
                <div className="kv-value" style={{ color: 'var(--text-1)' }}>
                  —
                </div>
              </div>
              <div className="kv-card">
                <div className="kv-label">XZ Projection</div>
                <div className="kv-value" style={{ color: 'var(--text-1)' }}>
                  —
                </div>
              </div>
              <div className="kv-card">
                <div className="kv-label">YZ Projection</div>
                <div className="kv-value" style={{ color: 'var(--text-1)' }}>
                  —
                </div>
              </div>
              <div className="kv-card">
                <div className="kv-label">Gripper State</div>
                <div className="kv-value" style={{ color: 'var(--text-1)' }}>
                  Unavailable
                </div>
              </div>
            </div>
          </div>
        </div>
      }
    />
  );
};

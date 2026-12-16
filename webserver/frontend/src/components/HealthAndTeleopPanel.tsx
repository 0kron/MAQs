import React, { useState } from 'react';
import { Gamepad2, HelpCircle, Keyboard } from 'lucide-react';
import type { AuthorityState, TelemetryState } from '../types';

interface HealthAndTeleopPanelProps {
  authority: AuthorityState;
  telemetry: TelemetryState;
  gamepadConnected: boolean;
  speedLimit: number;
  onSpeedLimitChange: (v: number) => void;
}

export const HealthAndTeleopPanel: React.FC<HealthAndTeleopPanelProps> = ({
  authority,
  telemetry,
  gamepadConnected,
  speedLimit,
  onSpeedLimitChange,
}) => {
  const [showMapping, setShowMapping] = useState(false);
  const [showTopics, setShowTopics] = useState(false);

  return (
    <div className="panel" style={{ flex: 1 }}>
      <div className="panel-header">
        <span>Robot status</span>
        <div style={{ display: 'flex', gap: 6 }}>
          <button className="btn" aria-pressed={showMapping} onClick={() => setShowMapping((v) => !v)}>
            <HelpCircle size={13} /> Controls
          </button>
          <button className="btn" aria-pressed={showTopics} onClick={() => setShowTopics((v) => !v)}>
            Topics
          </button>
        </div>
      </div>

      <div className="panel-body" style={{ display: 'flex', flexDirection: 'column', gap: 10 }}>
        {telemetry.profile !== 'demo' && (
          <div className="kv-card">
            {telemetry.ros2_error || (telemetry.profile === 'bag' ? 'Read only' :
              telemetry.cmd_subscribers ? 'Velocity subscribers: ' + telemetry.cmd_subscribers : 'No velocity subscriber')}
          </div>
        )}
        {showMapping && (
          <div className="kv-card" style={{ borderColor: 'var(--accent)' }}>
            <div className="kv-label" style={{ color: '#0369a1', fontWeight: 700 }}>
              CONTROLLER &amp; KEYBOARD MAPPINGS
            </div>
            <div style={{ lineHeight: 1.6, fontSize: 12 }}>
              <div>
                <strong>Gamepad:</strong> Hold <code>LB / L1</code> (Deadman) + Left Stick (Move X/Y) + Right Stick X (Yaw)
              </div>
              <div>
                <strong>Keyboard:</strong> Hold <code>Shift</code> (Deadman) + <code>W/A/S/D</code> (Move) + <code>Q/E</code> (Yaw)
              </div>
              <div style={{ color: 'var(--text-1)', marginTop: 4 }}>
                Watchdog zeroes velocity after {telemetry.thresholds.teleop_watchdog_ms}ms without input.
              </div>
            </div>
          </div>
        )}

        <div className="kv-grid">
          <div className="kv-card">
            <div className="kv-label">Controller</div>
            <div className="kv-value" style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
              {gamepadConnected ? <Gamepad2 size={16} color="#15803d" /> : <Keyboard size={16} color="#0369a1" />}
              {gamepadConnected ? 'Gamepad Ready' : 'Keyboard'}
            </div>
          </div>

          <div className="kv-card">
            <div className="kv-label">Deadman</div>
            <div className="kv-value" style={{ color: authority.deadman_engaged ? '#15803d' : 'var(--text-1)' }}>
              {authority.deadman_engaged ? 'Engaged' : 'Released'}
            </div>
          </div>

          <div className="kv-card">
            <div className="kv-label">Velocity · m/s, rad/s</div>
            <div className="kv-value">
              {authority.twist.vx.toFixed(2)}, {authority.twist.vy.toFixed(2)}, {authority.twist.wz.toFixed(2)}
            </div>
          </div>

          <div className="kv-card">
            <div className="kv-label">Camera / inference</div>
            <div className="kv-value">
              {telemetry.cameras.primary?.fps ?? 0} / {telemetry.perception.inference_fps} FPS
            </div>
          </div>
        </div>

        <div className="kv-card">
          <div style={{ display: 'flex', justifyContent: 'space-between', marginBottom: 4 }}>
            <span className="kv-label">Speed limit</span>
            <strong>{speedLimit.toFixed(2)} m/s</strong>
          </div>
          <input
            type="range"
            min={0.1}
            max={1.5}
            step={0.05}
            value={speedLimit}
            onChange={(e) => onSpeedLimitChange(Number(e.target.value))}
            style={{ width: '100%' }}
          />
        </div>

        {showTopics && (
          <div className="kv-card">
            <div className="kv-label" style={{ marginBottom: 6 }}>
              ADVANCED ROS 2 TOPICS ({telemetry.profile})
            </div>
            <table>
              <thead>
                <tr>
                  <th>Topic</th>
                  <th>Hz</th>
                  <th>Status</th>
                </tr>
              </thead>
              <tbody>
                {telemetry.topics.map((t) => (
                  <tr key={t.topic}>
                    <td>
                      <code>{t.topic}</code>
                    </td>
                    <td>{t.hz}</td>
                    <td>
                      <span className={`pill ${t.stale ? 'stale' : 'ok'}`}>{t.stale ? 'STALE' : 'LIVE'}</span>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
      </div>
    </div>
  );
};

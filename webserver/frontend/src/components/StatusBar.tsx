import React from 'react';
import {
  AlertOctagon,
  Battery,
  Bot,
  Camera,
  CheckCircle2,
  Gamepad2,
  Hand,
  Navigation,
  OctagonX,
  Save,
  Wifi,
  WifiOff,
} from 'lucide-react';
import type { BackendState, OperatingMode, WorkspacePage } from '../types';

interface StatusBarProps {
  page: WorkspacePage;
  onPageChange: (page: WorkspacePage) => void;
  state: BackendState;
  wsConnected: boolean;
  latencyMs: number | null;
  onSoftwareStop: () => void;
  onClearStop: () => void;
  onSwitchProfile: (profile: string) => void;
  onSaveSession: () => void;
}

function ModeIcon({ mode }: { mode: OperatingMode }) {
  if (mode === 'TELEOP') return <Gamepad2 size={14} />;
  if (mode === 'AUTONOMOUS') return <Bot size={14} />;
  return <AlertOctagon size={14} />;
}

export const StatusBar: React.FC<StatusBarProps> = ({
  page,
  onPageChange,
  state,
  wsConnected,
  latencyMs,
  onSoftwareStop,
  onClearStop,
  onSwitchProfile,
  onSaveSession,
}) => {
  const { authority, telemetry, session } = state;
  const battery = telemetry.battery;

  return (
    <header className="status-bar">
      <div className="status-group">
        <nav className="nav-tabs" aria-label="Workspaces">
          <button className={`nav-tab ${page === 'drive' ? 'active' : ''}`} onClick={() => onPageChange('drive')}>
            <Navigation size={14} /> Drive
          </button>
          <button className={`nav-tab ${page === 'inspect' ? 'active' : ''}`} onClick={() => onPageChange('inspect')}>
            <Camera size={14} /> Camera
          </button>
          <button
            className={`nav-tab ${page === 'manipulate' ? 'active' : ''}`}
            onClick={() => onPageChange('manipulate')}
          >
            <Hand size={14} /> Manipulate
          </button>
        </nav>

        <div className={`mode-badge mode-${authority.confirmed_mode}`}>
          <ModeIcon mode={authority.confirmed_mode} />
          <span>{authority.confirmed_mode}</span>
        </div>
      </div>

      <div className="status-group">
        <select
          aria-label="ROS 2 Topic Profile"
          value={telemetry.profile}
          onChange={(e) => onSwitchProfile(e.target.value)}
        >
          <option value="real">Real Go2</option>
          <option value="sim">Sim</option>
          <option value="bag">Bag</option>
        </select>

        <span className={`meta-text ${wsConnected && telemetry.ros2_connected ? '' : 'warn'}`}>
          {wsConnected ? <Wifi size={14} /> : <WifiOff size={14} />}
          {wsConnected ? (telemetry.ros2_connected ? 'ROS 2' : 'ROS 2 Offline') : 'Disconnected'}
          {latencyMs !== null && wsConnected ? ` · ${latencyMs}ms` : ''}
        </span>

        <span className={`meta-text ${battery.warning ? 'danger' : battery.stale ? 'warn' : ''}`}>
          <Battery size={14} />
          {battery.percentage !== null ? `${battery.percentage}%` : '—'}
        </span>

        <button className="btn" onClick={onSaveSession}>
          {session.saved_to_disk ? <CheckCircle2 size={13} /> : <Save size={13} />}
          {session.saved_to_disk ? 'Saved' : 'Save'}
        </button>

        {authority.stop_latched ? (
          <button className="btn btn-clear" onClick={onClearStop}>
            Clear Stop
          </button>
        ) : (
          <button className="btn btn-stop" onClick={onSoftwareStop}>
            <OctagonX size={15} />
            SOFT STOP
          </button>
        )}
      </div>
    </header>
  );
};

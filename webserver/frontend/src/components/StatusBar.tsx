import React from 'react';
import {
  AlertOctagon,
  Battery,
  Bot,
  Camera, Map,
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

  onSaveSession,
}) => {
  const { authority, telemetry, session } = state;
  const battery = telemetry.battery;

  return (
    <header className="status-bar">
      <div className="status-group">
        <nav className="nav-tabs" aria-label="Workspaces">
          {([
            ['drive','Drive',Navigation], ['inspect','Camera',Camera],
            ['map','Map',Map], ['manipulate','Manipulate',Hand],
          ] as const).map(([key,label,Icon])=>(
            <button key={key} className="nav-tab" aria-current={page === key ? 'page' : undefined}
              onClick={()=>onPageChange(key)}><Icon size={17}/>{label}</button>
          ))}
        </nav>

        <div className={`mode-text mode-${authority.confirmed_mode}`}>
          <ModeIcon mode={authority.confirmed_mode} />
          <span>{authority.confirmed_mode === 'TELEOP' ? 'Manual' : authority.confirmed_mode.toLowerCase()}</span>
        </div>
      </div>

      <div className="status-group">
        <span className="meta-text">
          {wsConnected ? <Wifi size={16}/> : <WifiOff size={16}/>}
          {telemetry.profile === 'demo' ? 'Offline demo' : !wsConnected ? 'Disconnected' :
            telemetry.profile + (telemetry.ros2_connected ? ' · ROS 2' : ' · ROS offline')}
          {latencyMs !== null && wsConnected ? ' · ' + latencyMs + ' ms' : ''}
        </span>

        <span className={`meta-text ${battery.warning ? 'danger' : battery.stale ? 'warn' : ''}`}>
          <Battery size={14} />
          {battery.percentage !== null ? `${battery.percentage}%` : '—'}
        </span>

        <button className="btn" disabled={telemetry.profile === "demo"} onClick={onSaveSession}>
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
            Soft stop
          </button>
        )}
      </div>
    </header>
  );
};

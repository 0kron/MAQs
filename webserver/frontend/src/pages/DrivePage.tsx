import React from 'react';
import { CameraFeed } from '../components/CameraFeed';
import { HealthAndTeleopPanel } from '../components/HealthAndTeleopPanel';
import { MapViewport } from '../components/MapViewport';
import { SplitPane } from '../components/SplitPane';
import type { BackendState } from '../types';

interface DrivePageProps {
  active: boolean;
  overhead: boolean;
  state: BackendState;
  gamepadConnected: boolean;
  speedLimit: number;
  onSpeedLimitChange: (v: number) => void;
  onUpdateCamera: (camId: string, settings: { resolution?: string; target_fps?: number; jpeg_quality?: number }) => void;
}

export const DrivePage: React.FC<DrivePageProps> = ({
  active, overhead,
  state,
  gamepadConnected,
  speedLimit,
  onSpeedLimitChange,
  onUpdateCamera,
}) => {
  const { authority, telemetry } = state;

  return (
    <SplitPane
      direction="horizontal"
      initialRatio={0.74}
      first={
        <div style={{ position: 'relative', flex: 1, display: 'flex', minWidth: 0, minHeight: 0 }}>
          <MapViewport overhead={overhead} telemetry={telemetry} />
          {active && <div className="drive-pip-camera">
            <CameraFeed
              camId="primary"
              title="CAM 1"
              meta={telemetry.cameras.primary}
              detections={telemetry.perception.detections}
              showControls={false}
              onUpdateSettings={(s) => onUpdateCamera('primary', s)}
            />
          </div>}
        </div>
      }
      second={
        <HealthAndTeleopPanel
          authority={authority}
          telemetry={telemetry}
          gamepadConnected={gamepadConnected}
          speedLimit={speedLimit}
          onSpeedLimitChange={onSpeedLimitChange}
        />
      }
    />
  );
};

import React, { useState } from 'react';
import { StatusBar } from './components/StatusBar';
import { useRobotBackend } from './hooks/useRobotBackend';
import { DrivePage } from './pages/DrivePage';
import { InspectPage } from './pages/InspectPage';
import { ManipulatePage } from './pages/ManipulatePage';
import type { WorkspacePage } from './types';

export const App: React.FC = () => {
  const [page, setPage] = useState<WorkspacePage>('drive');
  const {
    state,
    wsConnected,
    latencyMs,
    findings,
    gamepadConnected,
    speedLimit,
    setSpeedLimit,
    softwareStop,
    clearStop,
    switchProfile,
    updatePerceptionToggles,
    updateCameraSettings,
    addFinding,
    saveSession,
  } = useRobotBackend();

  return (
    <div className="app-shell">
      <StatusBar
        page={page}
        onPageChange={setPage}
        state={state}
        wsConnected={wsConnected}
        latencyMs={latencyMs}
        onSoftwareStop={() => softwareStop()}
        onClearStop={() => clearStop()}
        onSwitchProfile={(p) => switchProfile(p)}
        onSaveSession={() => saveSession()}
      />
      <main className="workspace-body">
        {page === 'drive' && (
          <DrivePage
            state={state}
            gamepadConnected={gamepadConnected}
            speedLimit={speedLimit}
            onSpeedLimitChange={setSpeedLimit}
            onUpdateCamera={updateCameraSettings}
          />
        )}
        {page === 'inspect' && (
          <InspectPage
            state={state}
            findings={findings}
            onTogglePerception={updatePerceptionToggles}
            onUpdateCamera={updateCameraSettings}
            onAddFinding={addFinding}
          />
        )}
        {page === 'manipulate' && <ManipulatePage state={state} onUpdateCamera={updateCameraSettings} />}
      </main>
    </div>
  );
};

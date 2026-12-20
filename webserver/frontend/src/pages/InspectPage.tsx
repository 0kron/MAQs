import { ScanLine, Expand, Shrink, SlidersHorizontal, NotebookText } from 'lucide-react';
import React, { useEffect, useState } from 'react';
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

  const [showModels, setShowModels] = useState(true);
  const [fit, setFit] = useState(false);
  const [settings, setSettings] = useState(false);
  const camera = telemetry.cameras.primary;

  const perception = telemetry.perception;
  const enabled = Object.values(toggles).some(Boolean);
  const [starting,setStarting] = useState(false);
  const hadResults = React.useRef(false);
  useEffect(()=>{
    if(!enabled) hadResults.current=false;
    if(perception.fresh) hadResults.current=true;
    if(!enabled || hadResults.current) {
      setStarting(false);
      return;
    }
    setStarting(true);
    const timer = window.setTimeout(()=>setStarting(false),10000);
    return ()=>window.clearTimeout(timer);
  },[enabled,perception.fresh]);
  const inference = perception.error || (enabled && perception.fresh === false
    ? starting ? 'Waiting for first result…' : 'Waiting for vision'
    : perception.fresh || enabled
      ? 'Inference '+perception.inference_fps+' fps · '+perception.detections.length+' detected'
      : 'Models off');

  return (
    <section className={fit ? 'inspection fit' : 'inspection'} aria-label="Front camera">
      <CameraFeed camId="primary" title="Front camera" meta={camera} immersive
        showControls={settings} detections={telemetry.perception.detections}
        onUpdateSettings={s => onUpdateCamera('primary', s)} />
      {showModels && [DETECTORS.slice(0,3), DETECTORS.slice(3)].map((group,i)=>(
        <div key={i} className={i ? 'models right' : 'models left'}>
          {group.map(({key,label})=>(
            <button key={key} className="switch" role="switch" aria-checked={!!toggles[key]}
              onClick={()=>onTogglePerception({[key]:!toggles[key]})}>{label}</button>
          ))}
        </div>
      ))}
      <div className="camera-footer">
        <span>{telemetry.profile === 'demo' ? 'Test image' : 'Front camera'}
          {camera.width > 0 && ' · '+camera.width+' × '+camera.height}
          {telemetry.profile !== 'demo' && ' · '+camera.fps+' fps · '+inference}
        </span>
        <div>
          <button aria-pressed={showModels} onClick={()=>setShowModels(!showModels)}
            title="Show or hide switches without stopping inference">
            <ScanLine/>Models
          </button>
          <button aria-pressed={fit} onClick={()=>setFit(!fit)}>
            {fit ? <Expand/> : <Shrink/>}{fit ? 'Fill' : 'Fit'}
          </button>
          {telemetry.profile !== 'demo' && <button aria-pressed={settings} onClick={()=>setSettings(!settings)}>
            <SlidersHorizontal/>Quality
          </button>}
          <button aria-expanded={showFindings} onClick={()=>setShowFindings(!showFindings)}>
            <NotebookText/>Findings · {findings.length}
          </button>
        </div>
      </div>
      {showFindings && <aside className="findings-drawer">
        <FindingsPanel findings={findings} onAddFinding={onAddFinding}/>
      </aside>}
    </section>
  );
};

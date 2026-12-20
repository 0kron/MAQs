import { demo } from '../demo';
import React from 'react';
import { AlertTriangle, CameraOff } from 'lucide-react';
import type { CameraMeta, Detection } from '../types';

interface CameraFeedProps {
  camId: 'primary' | 'secondary';
  title: string;
  meta: CameraMeta;
  detections?: Detection[];
  showControls?: boolean;
  immersive?: boolean;
  onUpdateSettings?: (settings: { resolution?: string; target_fps?: number; jpeg_quality?: number }) => void;
}

export const CameraFeed: React.FC<CameraFeedProps> = ({
  camId,
  title,
  meta,
  detections = [],
  showControls = true,
  immersive = false,
  onUpdateSettings,
}) => {
  const isLive = meta.status === 'live';

  return (
    <div onDoubleClick={e=>{if((e.target as HTMLElement).tagName === "IMG") void (document.fullscreenElement ? document.exitFullscreen() : (immersive ? document.documentElement : e.currentTarget).requestFullscreen())}} className={immersive ? "panel immersive" : "panel"} style={{ flex: 1 }}>
      {(!immersive || showControls) && <div className="panel-header">
        <span>
          {title} {meta.width > 0 ? `(${meta.width}×${meta.height})` : ''}
        </span>
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span className={`pill ${isLive ? 'ok' : meta.status === 'frozen' ? 'stale' : 'danger'}`}>
            {demo ? 'TEST' : meta.status.toUpperCase() + ' · ' + meta.fps + ' FPS'}
          </span>
          {!demo && showControls && onUpdateSettings && (
            <>
              <select
                aria-label={`${title} Resolution`}
                value={meta.resolution}
                onChange={(e) => onUpdateSettings({ resolution: e.target.value })}
              >
                <option value="native">Native (HQ)</option>
                <option value="1080p">1080p</option>
                <option value="720p">720p</option>
                <option value="480p">480p</option>
              </select>
              <select aria-label="JPEG quality" value={meta.source?.startsWith("JPEG") ? Math.min(95,meta.jpeg_quality) : meta.jpeg_quality} onChange={e=>onUpdateSettings({jpeg_quality:Number(e.target.value)})}>
                {(meta.source?.startsWith('JPEG') ? [95,92,80,65] : [98,95,92,80,65]).map(q=><option key={q} value={q}>{meta.source?.startsWith('JPEG') && q >= 95 && meta.source !== 'JPEG resized' ? 'Original JPEG' : 'JPEG '+q}</option>)}
              </select>
              <select
                aria-label={`${title} FPS`}
                value={meta.target_fps}
                onChange={(e) => onUpdateSettings({ target_fps: Number(e.target.value) })}
              >
                <option value={30}>30 FPS</option>
                <option value={20}>20 FPS</option>
                <option value={15}>15 FPS</option>
                <option value={10}>10 FPS</option>
              </select>
            </>
          )}
        </div>
      </div>}

      <div className="panel-body" style={{ padding: 6 }}>
        <div className="camera-stage">
          {meta.status === 'disconnected' ? (
            <div style={{ textAlign: 'center', color: 'var(--text-1)' }}>
              <CameraOff size={36} style={{ marginBottom: 8, opacity: 0.6 }} />
              <div>Camera feed disconnected</div>
              <div style={{ fontSize: 11, marginTop: 4 }}>
                Waiting for ROS 2 frames on <code>{camId}</code>
              </div>
            </div>
          ) : (
            <>
              <div className="frame" style={{'--ratio':meta.width && meta.height ? meta.width/meta.height : 16/9} as React.CSSProperties}>
              <img src={demo ? "/chart.svg" : `/api/camera/${camId}/stream`} alt={title} />
              {isLive && detections.map((det) => (
                <div
                  key={det.id}
                  className="camera-bbox"
                  style={{
                    left: `${det.bbox[0] * 100}%`,
                    top: `${det.bbox[1] * 100}%`,
                    width: `${det.bbox[2] * 100}%`,
                    height: `${det.bbox[3] * 100}%`,
                  }}
                >
                  <div className="camera-bbox-label" style={{bottom:det.bbox[1] < .10 ? "auto" : "100%", left:det.bbox[0] > .75 ? "auto" : -2, right:det.bbox[0] > .75 ? 0 : "auto"}}>
                    {det.label}
                    {det.confidence !== undefined ? ` ${(det.confidence * 100).toFixed(0)}%` : ''}
                    {det.payload ? ` · ${det.payload}` : ''}
                  </div>
                </div>
              ))}
              </div>
              {meta.status === 'frozen' && (
                <div className="camera-overlay-banner"><AlertTriangle size={16}/> Feed frozen · {meta.age_s ?? '?'}s ago</div>
              )}
            </>
          )}
        </div>
      </div>
    </div>
  );
};

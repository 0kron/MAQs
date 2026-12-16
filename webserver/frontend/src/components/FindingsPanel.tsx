import React, { useState } from 'react';
import { BookmarkPlus, Download } from 'lucide-react';
import type { Finding } from '../types';

interface FindingsPanelProps {
  findings: Finding[];
  onAddFinding: (payload: {
    title: string;
    category: string;
    payload?: string;
    notes?: string;
    source_camera?: string;
  }) => Promise<void>;
}

export const FindingsPanel: React.FC<FindingsPanelProps> = ({ findings, onAddFinding }) => {
  const [title, setTitle] = useState('');
  const [category, setCategory] = useState('object');
  const [payload, setPayload] = useState('');
  const [notes, setNotes] = useState('');

  const handleSubmit = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!title.trim()) return;
    await onAddFinding({ title: title.trim(), category, payload: payload.trim(), notes: notes.trim() });
    setTitle('');
    setPayload('');
    setNotes('');
  };

  return (
    <div className="panel" style={{ flex: 1 }}>
      <div className="panel-header">
        <span>Findings ({findings.length})</span>
        <a className="btn" href="/api/session/export" download="session_export.json" style={{ textDecoration: 'none' }}>
          <Download size={13} /> Export JSON
        </a>
      </div>
      <div className="panel-body" style={{ display: 'flex', flexDirection: 'column', gap: 10 }}>
        <form onSubmit={handleSubmit} style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div style={{ display: 'flex', gap: 6 }}>
            <input
              placeholder="Finding title (e.g. Flammable Placard)"
              value={title}
              onChange={(e) => setTitle(e.target.value)}
              style={{ flex: 1 }}
            />
            <select value={category} onChange={(e) => setCategory(e.target.value)}>
              <option value="object">Object</option>
              <option value="qr">QR Code</option>
              <option value="apriltag">AprilTag</option>
              <option value="hazmat">Hazmat</option>
              <option value="gauge">Gauge</option>
              <option value="acuity">Acuity</option>
              <option value="hazard">Hazard</option>
            </select>
          </div>
          <div style={{ display: 'flex', gap: 6 }}>
            <input
              placeholder="Decoded payload / reading (optional)"
              value={payload}
              onChange={(e) => setPayload(e.target.value)}
              style={{ flex: 1 }}
            />
            <button type="submit" className="btn btn-primary">
              <BookmarkPlus size={14} /> Log
            </button>
          </div>
        </form>

        <div style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          {findings.length === 0 ? (
            <div style={{ color: 'var(--text-1)', fontSize: 12 }}>No findings logged in this run yet.</div>
          ) : (
            findings.map((f) => (
              <div key={f.id} className="kv-card" style={{ display: 'flex', justifyContent: 'space-between', gap: 8 }}>
                <div>
                  <div style={{ fontWeight: 700 }}>
                    {f.title} <span className="pill">{f.category}</span>
                  </div>
                  {f.payload && <div style={{ color: '#93c5fd', marginTop: 2 }}>{f.payload}</div>}
                  <div style={{ color: 'var(--text-1)', fontSize: 11, marginTop: 3 }}>
                    {new Date(f.created_at).toLocaleTimeString()}
                    {f.pose ? ` · (${f.pose.x.toFixed(2)}, ${f.pose.y.toFixed(2)})` : ''}
                  </div>
                </div>
                {f.image_data_url && (
                  <img
                    src={f.image_data_url}
                    alt={f.title}
                    style={{ width: 64, height: 48, objectFit: 'cover', borderRadius: 4 }}
                  />
                )}
              </div>
            ))
          )}
        </div>
      </div>
    </div>
  );
};

import { demo, createDemo } from '../demo';
import { useCallback, useEffect, useRef, useState } from 'react';
import type { BackendState, Finding, OperatingMode } from '../types';

const INITIAL_STATE: BackendState = {
  authority: {
    confirmed_mode: 'TELEOP',
    pending_mode: null,
    stop_latched: false,
    stop_reason: null,
    faults: [],
    active_control_source: 'none',
    deadman_engaged: false,
    speed_limit: 0.6,
    watchdog_triggered: false,
    twist: { vx: 0, vy: 0, wz: 0 },
    active_task: null,
  },
  telemetry: {
    profile: demo ? 'demo' : 'real',
    ros2_connected: false,
    ros2_error: 'Connecting to backend...',
    pose: null,
    pose_age_s: null,
    pose_stale: true,
    localization_ok: false,
    battery: { percentage: null, voltage: null, age_s: null, stale: true, warning: false },
    imu: { yaw_rate: null, age_s: null, stale: true },
    cameras: {
      primary: {
        status: 'disconnected',
        age_s: null,
        fps: 0,
        width: 0,
        height: 0,
        resolution: 'native',
        target_fps: 30,
        jpeg_quality: 92,
      },
      secondary: {
        status: 'disconnected',
        age_s: null,
        fps: 0,
        width: 0,
        height: 0,
        resolution: 'native',
        target_fps: 30,
        jpeg_quality: 92,
      },
    },
    perception: {
      toggles: { yolo: false, qr: false, apriltag: false, gauge: false, hazmat: false, acuity: false },
      inference_fps: 0,
      inference_ms: 0,
      detections: [],
    },
    topics: [],
    thresholds: { telemetry_stale_s: 1.5, video_frozen_s: 2.0, teleop_watchdog_ms: 500 },
  },
  capabilities: {
    teleop: true,
    camera: true,
    map_3d: true,
    perception_live: true,
    findings: true,
    nav_goals: false,
    task_execution: false,
    map_management: false,
    audio: false,
    arm_teleop: false,
  },
  session: {
    session_id: 'unsaved',
    saved_to_disk: false,
    findings_count: 0,
  },
};

export function useRobotBackend(drive: boolean) {
  const [state, setState] = useState<BackendState>(INITIAL_STATE);
  const [wsConnected, setWsConnected] = useState(false);
  const [latencyMs, setLatencyMs] = useState<number | null>(null);
  const [findings, setFindings] = useState<Finding[]>([]);
  const [gamepadConnected, setGamepadConnected] = useState(false);
  const [speedLimit, setSpeedLimit] = useState(0.2);

  const wsRef = useRef<WebSocket | null>(null);
  const keysRef = useRef<Set<string>>(new Set());
  const lastState = useRef(-Infinity);
  const speedLimitRef = useRef(speedLimit);
  speedLimitRef.current = speedLimit;

  const refreshFindings = useCallback(async () => {
    try {
      const res = await fetch('/api/findings');
      if (res.ok) setFindings(await res.json());
    } catch {
      // Backend offline
    }
  }, []);

  // WebSocket connection with automatic reconnect (never replays old commands).
  useEffect(() => {
    if (demo) return;
    let cancelled = false;
    let reconnectTimer: number | undefined;
    let pingTimer: number | undefined;

    function connect() {
      const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
      const ws = new WebSocket(`${proto}//${window.location.host}/ws/telemetry`);
      wsRef.current = ws;
      ws.binaryType = 'arraybuffer';
      let scan: Pick<BackendState['telemetry'], 'cloud_xyz' | 'cloud_pose'> = {};

      ws.onopen = () => {
        if (cancelled) return;
        lastState.current = -Infinity;
        setWsConnected(true);
        refreshFindings();
        pingTimer = window.setInterval(() => {
          if (ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'ping', ts: performance.now() }));
          }
        }, 1500);
      };

      ws.onmessage = (ev) => {
        try {
          if (ev.data instanceof ArrayBuffer) {
            const [x,y,z,qx,qy,qz,qw] = new Float32Array(ev.data,0,7);
            scan = {cloud_xyz:new Float32Array(ev.data,28),cloud_pose: Number.isFinite(x) ? {x,y,z,qx,qy,qz,qw} : null};
            return;
          }
          const msg = JSON.parse(ev.data);
          if (msg.type === 'state') {
            lastState.current = performance.now();
            setState({
              authority: msg.authority,
              telemetry: msg.telemetry.cloud_fresh ? {...msg.telemetry,...scan} : msg.telemetry,
              capabilities: msg.capabilities,
              session: msg.session,
            });
          } else if (msg.type === 'pong' && typeof msg.ts === 'number') {
            setLatencyMs(Math.round(performance.now() - msg.ts));
          }
        } catch {
          // Ignore malformed message
        }
      };

      ws.onclose = () => {
        if (cancelled) return;
        keysRef.current.clear();
        setState(INITIAL_STATE);
        setWsConnected(false);
        if (pingTimer) clearInterval(pingTimer);
        if (!cancelled) {
          reconnectTimer = window.setTimeout(connect, 1500);
        }
      };
    }

    connect();
    return () => {
      cancelled = true;
      if (reconnectTimer) clearTimeout(reconnectTimer);
      if (pingTimer) clearInterval(pingTimer);
      wsRef.current?.close();
    };
  }, [refreshFindings]);

  const simulation = useRef<ReturnType<typeof createDemo>>();
  const current = useRef(state);
  current.current = state;
  // Keyboard & Gamepad teleop loop (20 Hz) with held deadman switch.
  useEffect(() => {
    if (demo) simulation.current ??= createDemo();
    let last = performance.now();
    let padReleased = false;
    const onKeyDown = (e: KeyboardEvent) => {
      if (!drive || e.repeat || (!demo && !wsConnected)) return;
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
      keysRef.current.add(e.code);
    };
    const onKeyUp = (e: KeyboardEvent) => {
      keysRef.current.delete(e.code);
    };
    const onBlur = () => keysRef.current.clear();

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);

    const interval = window.setInterval(() => {
      const ws = wsRef.current;
      if (!demo && (!ws || ws.readyState !== WebSocket.OPEN || ws.bufferedAmount > 0)) return;

      const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
      const pad = pads[0] ?? null;
      setGamepadConnected(Boolean(pad));

      let vx = 0;
      let vy = 0;
      let wz = 0;
      let deadman = false;
      let source = 'keyboard';
      const limit = speedLimitRef.current;

      const enabled = drive && document.hasFocus() && !current.current.authority.stop_latched &&
        (demo || performance.now() - lastState.current < 750);
      if (!enabled) {
        keysRef.current.clear();
        padReleased = false;
      }
      if (pad && enabled) {
        // LB / L1 (button 4) is the gamepad deadman switch.
        const lbPressed = Boolean(pad.buttons[4]?.pressed);
        if (!lbPressed) padReleased = true;
        const applyDeadzone = (v: number) => (Math.abs(v) < 0.12 ? 0 : v);
        const lx = applyDeadzone(pad.axes[0] ?? 0);
        const ly = applyDeadzone(pad.axes[1] ?? 0);
        const rx = applyDeadzone(pad.axes[2] ?? 0);
        if (lbPressed || Math.abs(lx) > 0 || Math.abs(ly) > 0 || Math.abs(rx) > 0) {
          source = 'gamepad';
          deadman = lbPressed && padReleased;
          vx = -ly * limit;
          vy = -lx * limit;
          wz = -rx * limit * 1.4;
        }
      }

      if (enabled && source === 'keyboard') {
        const keys = keysRef.current;
        deadman = keys.has('ShiftLeft') || keys.has('ShiftRight');
        if (keys.has('KeyW')) vx += limit;
        if (keys.has('KeyS')) vx -= limit;
        if (keys.has('KeyA')) vy += limit;
        if (keys.has('KeyD')) vy -= limit;
        if (keys.has('KeyQ')) wz += limit * 1.4;
        if (keys.has('KeyE')) wz -= limit * 1.4;
      }

      if (demo) {
        const now = performance.now();
        setState(simulation.current!(current.current,vx,vy,wz,deadman,Math.min(.1,(now-last)/1000)));
        last = now;
        return;
      }
      if (performance.now()-lastState.current > 2500 && lastState.current !== -Infinity) {
        ws!.close();
        return;
      }
      if (current.current.telemetry.profile === 'bag') return;
      ws!.send(
        JSON.stringify({
          type: 'teleop',
          vx,
          vy,
          wz,
          deadman,
          source,
          speed_limit: limit,
        }),
      );
    }, 50);

    return () => {
      keysRef.current.clear();
      clearInterval(interval);
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [drive,wsConnected]);

  const softwareStop = useCallback(async (reason = 'Operator Software Stop') => {
    if (demo) return setState(s=>({...s,authority:{...s.authority,stop_latched:true,confirmed_mode:'STOPPED'}}));
    await fetch('/api/control/stop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ reason }),
    });
  }, []);

  const clearStop = useCallback(async () => {
    if (demo) return setState(s=>({...s,authority:{...s.authority,stop_latched:false,confirmed_mode:'TELEOP'}}));
    await fetch('/api/control/clear-stop', { method: 'POST' });
  }, []);

  const requestMode = useCallback(async (mode: OperatingMode) => {
    await fetch('/api/control/mode', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ mode }),
    });
  }, []);

  const updatePerceptionToggles = useCallback(async (toggles: Record<string, boolean>) => {
    if (demo) return setState(s=>({...s,telemetry:{...s.telemetry,perception:{...s.telemetry.perception,toggles:{...s.telemetry.perception.toggles,...toggles}}}}));
    await fetch('/api/perception/toggles', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ toggles }),
    });
  }, []);

  const updateCameraSettings = useCallback(
    async (camId: string, settings: { resolution?: string; target_fps?: number; jpeg_quality?: number }) => {
      if (demo) return;
      await fetch(`/api/camera/${camId}/settings`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(settings),
      });
    },
    [],
  );

  const addFinding = useCallback(
    async (payload: {
      title: string;
      category: string;
      payload?: string;
      notes?: string;
      source_camera?: string;
    }) => {
      if (demo) return setFindings(f=>[...f,{id:String(f.length),category:payload.category,title:payload.title,payload:payload.payload||'',notes:payload.notes||'',source_camera:'primary',confidence:null,image_filename:null,image_data_url:null,pose:null,created_at:new Date().toISOString(),updated_at:'',confirmed:false}]);
      const res = await fetch('/api/findings', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      if (res.ok) await refreshFindings();
    },
    [refreshFindings],
  );

  const saveSession = useCallback(async (name?: string) => {
    if (demo) return null;
    const res = await fetch('/api/session/save', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name }),
    });
    return res.ok ? await res.json() : null;
  }, []);

  return {
    state,
    wsConnected,
    latencyMs,
    findings,
    gamepadConnected,
    speedLimit,
    setSpeedLimit,
    softwareStop,
    clearStop,
    requestMode,

    updatePerceptionToggles,
    updateCameraSettings,
    addFinding,
    saveSession,
    refreshFindings,
  };
}

import { Scan } from '../scan';
import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
// @ts-expect-error vendored JS module
import URDFLoader from '../vendor/urdf/URDFLoader.js';
import type { TelemetryState } from '../types';

interface MapViewportProps {
  telemetry: TelemetryState;
  overhead: boolean;
}

const MOTOR_ORDER = ['FR', 'FL', 'RR', 'RL'];

export const MapViewport: React.FC<MapViewportProps> = ({ telemetry, overhead }) => {
  const mountRef = useRef<HTMLDivElement>(null);
  const robotRef = useRef<any>(null);
  const scan=useRef<Scan>();
  const [voxelCount,setVoxelCount]=useState(0);
  const [driveMode,setDriveMode]=useState('Points');
  const [mapMode,setMapMode]=useState('Voxels');
  const mode = overhead ? mapMode : driveMode;
  const setMode = overhead ? setMapMode : setDriveMode;
  const switchView = useRef((top:boolean)=>{});
  const scale = useRef<HTMLDivElement>(null);
  const [failed,setFailed]=useState(false);
  const center=useRef(()=>{});
  const focused=useRef(false);
  const gridRef = useRef<THREE.GridHelper | null>(null);
  const [showGrid, setShowGrid] = useState(true);
  const [modelError,setModelError]=useState(false);
  const [urdfLoaded, setUrdfLoaded] = useState(false);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x091828);

    const camera = new THREE.PerspectiveCamera(
      50,
      container.clientWidth / Math.max(1, container.clientHeight),
      0.02,
      120,
    );
    camera.position.set(-4.5, -5.5, 4.8);

    let renderer: THREE.WebGLRenderer;
    try { renderer = new THREE.WebGLRenderer({ antialias:true }); }
    catch { setFailed(true); return; }
    let disposed=false;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0, 0, 0.32);

    const top = new THREE.OrthographicCamera(-6,6,4,-4,.01,200);
    top.up.set(0,1,0);
    top.position.set(0,0,70);
    // Keep the robot and its heading legible against the floor in plan view.
    const heading = new THREE.Group();
    const ink = new THREE.MeshBasicMaterial({color:0x072338,depthTest:false,depthWrite:false});
    const rim = new THREE.MeshBasicMaterial({color:0xffffff,depthTest:false,depthWrite:false});
    const outline = new THREE.Mesh(new THREE.RingGeometry(.415,.46,64),ink);
    const ring = new THREE.Mesh(new THREE.RingGeometry(.43,.445,64),rim);
    const arrow = new THREE.Mesh(new THREE.CircleGeometry(.104,3),ink);
    arrow.position.x=.54;
    outline.renderOrder=4;
    ring.renderOrder=5;
    arrow.renderOrder=6;
    heading.add(outline,ring,arrow);
    scene.add(heading);
    const pan = new OrbitControls(top,renderer.domElement);
    pan.enableRotate=false;
    pan.mouseButtons.LEFT = THREE.MOUSE.PAN;
    pan.touches.ONE = THREE.TOUCH.PAN;
    pan.minZoom=.1;
    pan.maxZoom=12;
    const updateScale=()=>{
      if (!scale.current) return;
      const px=container.clientHeight*top.zoom/8;
      const meters=[.05,.1,.2,.5,1,2,5,10,20].find(v=>v*px>=55) ?? 20;
      scale.current.style.width=meters*px+'px';
      scale.current.textContent=meters+' m';
    };
    pan.addEventListener('change',updateScale);
    switchView.current=(active)=>{
      controls.enabled=!active;
      pan.enabled=active;
      updateScale();
    };
    center.current=()=>{
      const target=robotRef.current?.position ?? new THREE.Vector3();
      if (pan.enabled) {
        top.position.set(target.x,target.y,70);
        pan.target.set(target.x,target.y,0);
        top.zoom=1;
        top.updateProjectionMatrix();
        pan.update();
        return;
      }
      controls.target.copy(target);
      camera.position.copy(target).add(new THREE.Vector3(-4.5,-5.5,4.8));
      controls.update();
    };
    scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 2.0));
    const dirLight = new THREE.DirectionalLight(0xffffff, 2.0);
    dirLight.position.set(3, -2, 5);
    scene.add(dirLight);

    const grid = new THREE.GridHelper(12, 24, 0x395a72, 0x193449);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.025;
    scene.add(grid);
    gridRef.current = grid;

    // Load real Unitree Go2 URDF
    const loader = new URDFLoader();
    loader.packages = { go2_description: '/assets/go2_description/' };
    loader.load('/assets/go2_description/urdf/go2_description.urdf', (model: any) => {
      if(disposed) return;
      model.position.z = 0.32;
      for (const leg of MOTOR_ORDER) {
        model.setJointValue(`${leg}_thigh_joint`, 0.8);
        model.setJointValue(`${leg}_calf_joint`, -1.5);
      }
      scene.add(model);
      robotRef.current = model;
      setUrdfLoaded(true);
    }, undefined, ()=>setModelError(true));

    scan.current=new Scan(scene);
    const resizeObserver = new ResizeObserver(() => {
      if (!container) return;
      const w = container.clientWidth;
      const h = Math.max(1, container.clientHeight);
      if (!w) return;
      camera.aspect = w / h;
      top.left = -4*w/h;
      top.right = 4*w/h;
      top.updateProjectionMatrix();
      updateScale();
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    });
    resizeObserver.observe(container);

    let rafId = 0;
    const animate = () => {
      rafId = requestAnimationFrame(animate);
      if (!container.clientWidth) return;
      if(controls.enabled) controls.update();
      const robot=robotRef.current;
      heading.visible=pan.enabled && !!robot?.visible;
      if (heading.visible) {
        heading.position.copy(robot.position);
        heading.rotation.z=robot.rotation.z;
      }
      renderer.render(scene, pan.enabled ? top : camera);
    };
    animate();

    return () => {
      cancelAnimationFrame(rafId);
      resizeObserver.disconnect();
      disposed=true;
      scan.current?.dispose();
      grid.dispose();
      outline.geometry.dispose();
      ring.geometry.dispose();
      arrow.geometry.dispose();
      ink.dispose();
      rim.dispose();
      pan.dispose();
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  useEffect(() => {
    switchView.current(overhead);
    if(overhead) center.current();
  }, [overhead]);

  useEffect(() => {
    if (gridRef.current) gridRef.current.visible = showGrid;
  }, [showGrid]);

  useEffect(() => {
    const localOnly = !!telemetry.cloud_xyz && !telemetry.cloud_pose;
    scan.current?.mode(mode === 'Voxels' && localOnly ? 'Points' : mode);
  }, [mode,telemetry.cloud_xyz,telemetry.cloud_pose]);

  useEffect(() => {
    const robot = robotRef.current;
    const p = telemetry.pose;
    const localOnly = telemetry.cloud_xyz && !telemetry.cloud_pose;
    if (robot) robot.visible = !localOnly && !telemetry.pose_stale;
    if (robot && p && !localOnly) {
      robot.position.set(p.x, p.y, p.z);
      if(!focused.current) { center.current(); focused.current=true; }
      robot.quaternion.set(p.qx, p.qy, p.qz, p.qw).normalize();
    }
  }, [telemetry.pose,telemetry.pose_stale,telemetry.cloud_xyz,telemetry.cloud_pose,urdfLoaded]);

  useEffect(() => {
    const robot = robotRef.current;
    const joints = telemetry.joints;
    if (!robot || !joints || joints.length < 12) return;
    MOTOR_ORDER.forEach((leg, idx) => {
      robot.setJointValue(`${leg}_hip_joint`, joints[idx * 3]);
      robot.setJointValue(`${leg}_thigh_joint`, joints[idx * 3 + 1]);
      robot.setJointValue(`${leg}_calf_joint`, joints[idx * 3 + 2]);
    });
  }, [telemetry.joints,urdfLoaded]);

  useEffect(() => {
    scan.current?.update(telemetry.cloud_xyz,telemetry.cloud_pose ?? null);
    setVoxelCount(scan.current?.count ?? 0);
  }, [telemetry.cloud_xyz,telemetry.cloud_pose]);

  return (
    <div className="panel map-panel" style={{ flex: 1 }}>
      <div className="panel-header">
        <span>{overhead ? 'Top view' : '3D view'} · {((telemetry.cloud_xyz?.length ?? 0)/3).toLocaleString()} pts{mode === 'Voxels' && ' · '+voxelCount.toLocaleString()+' voxels'}</span>
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span className={`meta-text ${telemetry.localization_ok ? '' : 'warn'}`}>
            {telemetry.cloud_pose ? 'Odom' : telemetry.cloud_xyz ? 'Local points · waiting for pose' : 'Waiting for scan'}
          </span>
          <button className="btn switch" role="switch" aria-checked={showGrid} onClick={() => setShowGrid((v) => !v)}>
            Grid
          </button>
          <div className="segmented">{['Points','Voxels','Off'].map(m=><button key={m} className="btn" aria-pressed={mode===m} onClick={()=>setMode(m)}>{m}</button>)}</div>
          <button className="btn" onClick={()=>center.current()}>Center</button>
          <button className="btn" onClick={()=>{
            scan.current?.clear();
            scan.current?.update(telemetry.cloud_xyz,telemetry.cloud_pose ?? null);
            setVoxelCount(scan.current?.count ?? 0);
          }}>Clear map</button>
        </div>
      </div>
      <div className="panel-body" style={{ padding: 0 }}>
        {modelError && <span>Go2 model unavailable</span>}
        {failed && <p>WebGL unavailable. Enable hardware acceleration or try another browser.</p>}
        {overhead && <div className="map-legend"><span>↑ +Y　 → +X</span><div ref={scale}/></div>}
        <div ref={mountRef} style={{ width: '100%', height: '100%' }} />
      </div>
    </div>
  );
};

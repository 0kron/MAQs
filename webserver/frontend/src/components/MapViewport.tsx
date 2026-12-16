import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
// @ts-expect-error vendored JS module
import URDFLoader from '../vendor/urdf/URDFLoader.js';
import type { TelemetryState } from '../types';

interface MapViewportProps {
  telemetry: TelemetryState;
}

const MOTOR_ORDER = ['FR', 'FL', 'RR', 'RL'];

export const MapViewport: React.FC<MapViewportProps> = ({ telemetry }) => {
  const mountRef = useRef<HTMLDivElement>(null);
  const robotRef = useRef<any>(null);
  const cloudGeoRef = useRef<THREE.BufferGeometry | null>(null);
  const cloudObjRef = useRef<THREE.Points | null>(null);
  const gridRef = useRef<THREE.GridHelper | null>(null);
  const [showGrid, setShowGrid] = useState(true);
  const [showLidar, setShowLidar] = useState(true);
  const [urdfLoaded, setUrdfLoaded] = useState(false);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf8fafc);

    const camera = new THREE.PerspectiveCamera(
      50,
      container.clientWidth / Math.max(1, container.clientHeight),
      0.02,
      120,
    );
    camera.position.set(1.8, -2.2, 1.3);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0, 0, 0.32);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 2.0));
    const dirLight = new THREE.DirectionalLight(0xffffff, 2.0);
    dirLight.position.set(3, -2, 5);
    scene.add(dirLight);

    const grid = new THREE.GridHelper(12, 24, 0xcbd5e1, 0xe2e8f0);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.025;
    scene.add(grid);
    gridRef.current = grid;

    // Load real Unitree Go2 URDF
    const loader = new URDFLoader();
    loader.packages = { go2_description: '/assets/go2_description/' };
    loader.load('/assets/go2_description/urdf/go2_description.urdf', (model: any) => {
      model.position.z = 0.32;
      for (const leg of MOTOR_ORDER) {
        model.setJointValue(`${leg}_thigh_joint`, 0.8);
        model.setJointValue(`${leg}_calf_joint`, -1.5);
      }
      scene.add(model);
      robotRef.current = model;
      setUrdfLoaded(true);
    });

    // Live LiDAR PointCloud
    const cloudGeo = new THREE.BufferGeometry();
    const cloudMat = new THREE.PointsMaterial({ color: 0x0f172a, size: 0.028, sizeAttenuation: true });
    const cloudPoints = new THREE.Points(cloudGeo, cloudMat);
    scene.add(cloudPoints);
    cloudGeoRef.current = cloudGeo;
    cloudObjRef.current = cloudPoints;

    const resizeObserver = new ResizeObserver(() => {
      if (!container) return;
      const w = container.clientWidth;
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    });
    resizeObserver.observe(container);

    let rafId = 0;
    const animate = () => {
      rafId = requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    return () => {
      cancelAnimationFrame(rafId);
      resizeObserver.disconnect();
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  useEffect(() => {
    if (gridRef.current) gridRef.current.visible = showGrid;
  }, [showGrid]);

  useEffect(() => {
    if (cloudObjRef.current) cloudObjRef.current.visible = showLidar;
  }, [showLidar]);

  useEffect(() => {
    const robot = robotRef.current;
    const p = telemetry.pose;
    if (robot && p) {
      robot.position.set(p.x, p.y, p.z);
      robot.quaternion.set(p.qx, p.qy, p.qz, p.qw).normalize();
    }
  }, [telemetry.pose]);

  useEffect(() => {
    const robot = robotRef.current;
    const joints = telemetry.joints;
    if (!robot || !joints || joints.length < 12) return;
    MOTOR_ORDER.forEach((leg, idx) => {
      robot.setJointValue(`${leg}_hip_joint`, joints[idx * 3]);
      robot.setJointValue(`${leg}_thigh_joint`, joints[idx * 3 + 1]);
      robot.setJointValue(`${leg}_calf_joint`, joints[idx * 3 + 2]);
    });
  }, [telemetry.joints]);

  useEffect(() => {
    const geo = cloudGeoRef.current;
    const pts = telemetry.cloud_xyz;
    if (!geo || !pts) return;
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    geo.computeBoundingSphere();
  }, [telemetry.cloud_xyz]);

  return (
    <div className="panel" style={{ flex: 1 }}>
      <div className="panel-header">
        <span>3D Map {!urdfLoaded ? '(Loading Go2 URDF...)' : ''}</span>
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span className={`meta-text ${telemetry.localization_ok ? '' : 'warn'}`}>
            {telemetry.localization_ok ? 'Localized' : 'Pose Stale'}
          </span>
          <button className="btn" onClick={() => setShowGrid((v) => !v)}>
            Grid: {showGrid ? 'On' : 'Off'}
          </button>
          <button className="btn" onClick={() => setShowLidar((v) => !v)}>
            LiDAR: {showLidar ? 'On' : 'Off'}
          </button>
        </div>
      </div>
      <div className="panel-body" style={{ padding: 0 }}>
        <div ref={mountRef} style={{ width: '100%', height: '100%' }} />
      </div>
    </div>
  );
};

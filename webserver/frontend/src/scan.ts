import * as THREE from 'three';
import type { TelemetryState } from './types';

const limit = 80000;
const cell = .075;
const tint = new THREE.Color();
function height(z:number) {
  return tint.setHSL(.61 - .56 * Math.min(1, Math.max(0,z/2)), .9, .6);
}

export class Scan {
  private cells = new Map<string,number>();
  private keys: string[]=[];
  private next=0;
  get count() { return this.cells.size; }
  private pointGeometry = new THREE.BufferGeometry();
  private positions = new THREE.BufferAttribute(new Float32Array(limit*3),3);
  private colors = new THREE.BufferAttribute(new Float32Array(limit*3),3);
  private points = new THREE.Points(this.pointGeometry,new THREE.PointsMaterial({
    vertexColors:true,size:.035,sizeAttenuation:true
  }));
  private cubes = new THREE.InstancedMesh(
    new THREE.BoxGeometry(cell*.94,cell*.94,cell*.94),
    new THREE.MeshLambertMaterial(),limit);
  private matrix = new THREE.Matrix4();

  constructor(scene:THREE.Scene) {
    this.pointGeometry.setAttribute('position',this.positions);
    this.pointGeometry.setAttribute('color',this.colors);
    this.pointGeometry.setDrawRange(0,0);
    this.cubes.count=0;
    this.cubes.frustumCulled=this.points.frustumCulled=false;
    scene.add(this.points,this.cubes);
  }

  clear() {
    this.cells.clear();
    this.keys.length=0;
    this.next=0;
    this.cubes.count=0;
  }

  mode(mode:string) {
    this.points.visible=mode==='Points';
    this.cubes.visible=mode==='Voxels';
  }

  update(xyz:Float32Array|undefined, pose:TelemetryState['pose']) {
    const n=Math.min(limit,(xyz?.length ?? 0)/3);
    this.pointGeometry.setDrawRange(0,n);
    if(!xyz || !n) return;
    const q = pose ? new THREE.Quaternion(pose.qx,pose.qy,pose.qz,pose.qw).normalize() : new THREE.Quaternion();
    const origin = pose ? new THREE.Vector3(pose.x,pose.y,pose.z) : new THREE.Vector3(0,0,.32);
    const p=new THREE.Vector3();
    let changed=false;
    for(let i=0;i<n;i++) {
      p.fromArray(xyz,3*i).applyQuaternion(q).add(origin);
      this.positions.setXYZ(i,p.x,p.y,p.z);
      const color=height(p.z);
      this.colors.setXYZ(i,color.r,color.g,color.b);
      if(!pose) continue;
      const x=Math.round(p.x/cell),y=Math.round(p.y/cell),z=Math.round(p.z/cell);
      const key=x+','+y+','+z;
      if(this.cells.has(key)) continue;
      // Recycle the oldest instance in constant time, even on a full map.
      const index=this.next;
      this.next=(index+1)%limit;
      if(this.keys[index]!==undefined) this.cells.delete(this.keys[index]);
      this.keys[index]=key;
      this.cells.set(key,index);
      this.cubes.setMatrixAt(index,this.matrix.makeTranslation(x*cell,y*cell,z*cell));
      this.cubes.setColorAt(index,color);
      changed=true;
    }
    this.positions.needsUpdate=this.colors.needsUpdate=true;
    this.cubes.count=this.cells.size;
    if(changed) this.cubes.instanceMatrix.needsUpdate=this.cubes.instanceColor!.needsUpdate=true;
  }

  dispose() {
    this.cubes.dispose();
    this.cubes.geometry.dispose();
    (this.cubes.material as THREE.Material).dispose();
    this.pointGeometry.dispose();
    this.points.material.dispose();
  }
}

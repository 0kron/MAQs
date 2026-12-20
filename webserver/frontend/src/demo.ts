import type { BackendState, TelemetryState } from './types';

export const demo = (import.meta as ImportMeta & { env: { MODE: string } }).env.MODE === 'demo';

function course() {
  const xyz: number[] = [];
  function plane(x:number,y:number,z:number,dx:number,dy:number,dz:number) {
    const u = Math.ceil((dx || dy) / .055), v = Math.ceil((dz || dy) / .055);
    for(let i=0;i<=u;i++) for(let j=0;j<=v;j++)
      xyz.push(x+dx*i/u, y+dy*(dx ? j/v : i/u), z+dz*j/v);
  }
  plane(-4,-3,0,9,6,0);
  plane(-4,3,0,9,0,2.1);
  plane(5,-3,0,0,6,2.1);
  function box(x:number,y:number,w:number,d:number,h:number) {
    plane(x,y,h,w,d,0);
    for(const a of [0,1]){
      plane(x+a*w,y,0,0,d,h);
      plane(x,y+a*d,0,w,0,h);
    }
  }
  for(let i=0;i<6;i++) box(1+i*.32,.6,.32,1.2,(i+1)*.16);
  box(2,-2,.85,.85,.82);
  box(3.6,-1.2,.55,.55,1.45);
  box(-2,1.4,1.3,.55,.55);
  return new Float32Array(xyz);
}

export function createDemo() {
  const world = course();
  let x=0,y=0,yaw=0;
  let cloud: Float32Array;
  let pose: TelemetryState['pose'];
  return (state: BackendState, vx:number, vy:number, wz:number, deadman:boolean, dt:number) => {
    const moving = deadman && !state.authority.stop_latched;
    if(!moving) vx=vy=wz=0;
    if (!cloud || vx || vy || wz) {
      yaw += wz*dt;
      const c=Math.cos(yaw), s=Math.sin(yaw);
      x += (vx*c-vy*s)*dt;
      y += (vx*s+vy*c)*dt;
      pose = {x,y,z:.32,qx:0,qy:0,qz:Math.sin(yaw/2),qw:Math.cos(yaw/2)};
      cloud = new Float32Array(world.length);
      for(let i=0;i<world.length;i+=3) {
        const dx=world[i]-x,dy=world[i+1]-y;
        cloud[i]=dx*c+dy*s;
        cloud[i+1]=-dx*s+dy*c;
        cloud[i+2]=world[i+2]-.32;
      }
    }
    const t=state.telemetry;
    return {...state,authority:{...state.authority,deadman_engaged:moving,twist:{vx,vy,wz}},
      telemetry:{...t,profile:'demo',ros2_error:null,pose,pose_stale:false,pose_age_s:0,
        localization_ok:true,cloud_xyz:cloud,cloud_pose:pose,
        battery:{percentage:86,voltage:28,age_s:0,stale:false,warning:false},
        imu:{yaw_rate:wz,age_s:0,stale:false},
        cameras:{...t.cameras,primary:{...t.cameras.primary,status:'live' as const,width:1920,height:1080}}}};
  };
}

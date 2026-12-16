import { connectBranch, connectCrossing, connectRoad, buildRoadNetwork } from '@khr3/roads';

export function straight(x,z,dx,dz,half=3,y=0,rise=0,options={}) {
  const k=half/Math.hypot(dx,dz);
  const span=(a,b,h)=>[[a-dz*k,h,b+dx*k],[a+dz*k,h,b-dx*k]];
  return connectRoad(span(x,z,y),span(x+dx,z+dz,y+rise),options);
}

export function curvedT(side) {
  const host=connectRoad([[-3,0,0],[3,0,0]],[[60,0,63],[60,0,57]]);
  const s=host.length/2, mid=host.at(s), dir=side==='left'?1:-1;
  const to=x=>mid.pos.map((p,i)=>p+dir*40*mid.left[i]+x*mid.tangent[i]);
  return connectBranch(host,side,s-3,s+3,[to(dir*3),to(-dir*3)]);
}

export function crossing(dx=80,dz=0) {
  const host=straight(0,-45,0,90,4,3,2,{bank:t=>0.04*Math.sin(Math.PI*t)});
  const branch=straight(-dx/2,-dz/2,dx,dz,2.5,4);
  return connectCrossing(host,branch);
}

export const compile=link=>buildRoadNetwork([link.host,link.branch],[link]);

export function fixtures() {
  const host=straight(0,-40,0,80);
  const t=connectBranch(host,'left',37,43,[[40,0,3],[40,0,-3]]);
  const bridge=straight(-40,0,80,0,3,6);
  return {T:compile(t), plus:compile(crossing()), oblique:compile(crossing(64,44)),
    inside:compile(curvedT('left')), outside:compile(curvedT('right')),
    bridge:buildRoadNetwork([host,bridge])};
}

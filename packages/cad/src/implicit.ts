import type { KhrColliderSpec, KhrImplicitShape } from '@khr3/core';
import { Box3, Quaternion, Vector3 } from 'three';

/** Promote local convex primitives. Preserve the input on uncertainty, including concave meshes. */
export function implicitCollider(input: KhrColliderSpec): KhrColliderSpec {
  if (input.shape.type !== 'convexHull') return input;
  const points = input.shape.vertices;
  if (points.length < 24 || points.length % 3) return input;
  const bounds = new Box3().setFromArray(points);
  const size = bounds.getSize(new Vector3());
  const center = bounds.getCenter(new Vector3());
  const eps = size.length() * 1e-6;
  if (!Number.isFinite(eps) || Math.min(...size.toArray()) <= eps) return input;
  function place(shape: KhrImplicitShape, up = new Vector3(0,1,0)): KhrColliderSpec {
    const q = new Quaternion(...input.localQuaternion);
    const p = center.clone().applyQuaternion(q).add(new Vector3(...input.localPosition));
    q.multiply(new Quaternion().setFromUnitVectors(new Vector3(0,1,0), up));
    return {...input, shape, localPosition:p.toArray(), localQuaternion:q.toArray()};
  }
  // All eight extrema must be present. A bounding box alone is insufficient.
  let mask = 0;
  for (let i=0; i<points.length; i+=3) {
    let code = 0;
    for (let j=0; j<3; j++) {
      if (Math.abs(points[i+j]-bounds.max.getComponent(j)) <= eps) code |= 1<<j;
      else if (Math.abs(points[i+j]-bounds.min.getComponent(j)) > eps) { code = -1; break; }
    }
    if (code >= 0) mask |= 1<<code;
  }
  if (mask === 255) return place({type:'box',size:size.toArray()});

  // Require full circular rings. Avoid promoting arches, low-sided prisms or partial sweeps.
  const half = size.multiplyScalar(.5);
  const p = new Vector3();
  for (let j=0; j<3; j++) {
    const u=(j+1)%3, v=(j+2)%3;
    const r=half.getComponent(u), h=half.getComponent(j);
    if (Math.abs(r-half.getComponent(v))>eps) continue;
    const rings = [new Set<number>(),new Set<number>()];
    let cylinder = true, capsule = h >= r, poles = 0;
    for (let i=0; i<points.length && (cylinder || capsule); i+=3) {
      p.fromArray(points,i).sub(center);
      const y=p.getComponent(j), x=p.getComponent(u), z=p.getComponent(v);
      const radius=Math.hypot(x,z);
      if (Math.abs(Math.abs(y)-h)>eps || (radius>eps && Math.abs(radius-r)>eps)) cylinder=false;
      if (Math.abs(Math.hypot(radius, Math.max(0,Math.abs(y)-(h-r)))-r)>eps) capsule=false;
      if (radius<=eps && Math.abs(Math.abs(y)-h)<=eps) poles |= y>0 ? 1 : 2;
      if (Math.abs(radius-r)<=eps) {
        const angle = Math.atan2(x,z);
        if (y>=-eps) rings[0].add(angle);
        if (y<=eps) rings[1].add(angle);
      }
    }
    if (!cylinder && !capsule) continue;
    if (!rings.every(set=>{
      const a=[...set].sort((a,b)=>a-b);
      return a.length>=12 && a.every((angle,i)=>(a[i+1]??a[0]+2*Math.PI)-angle<=Math.PI/6+1e-5);
    })) continue;
    const up=new Vector3().setComponent(j,1);
    if (cylinder) return place({type:'cylinder',radiusTop:r,radiusBottom:r,height:h*2},up);
    if (poles===3) return h-r<=eps ? place({type:'sphere',radius:r})
      : place({type:'capsule', radiusTop:r,radiusBottom:r,height:2*(h-r)},up);
  }
  return input;
}

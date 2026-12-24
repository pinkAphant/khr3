import { declarePrimitive } from './implicit.js';
import * as THREE from 'three';
import type { ShellFace, Vec2, Vec3 } from './types.js';
import { finalizeGeometry } from './finalize.js';
import {
  buildLoftedCenterSolid,
  buildQuadShellMesh,
  mirrorFacesX,
} from './loft.js';

export interface LoftSection {
  z: number;
  yBot: number;
  yTop: number;
  halfWBot: number;
  halfWTop: number;
}
import {
  buildExtrudedShapeMesh,
  createShapeFromContours2D,
  filletPolygon2D,
  makePlaneBasis3D,
  type ExtrudePlaneOptions,
  type HoleSpec2D,
  type PlaneBasis3D,
} from './shape.js';
import { makeChamferBox, makeLathe, makeSweptTube } from './hardware.js';
import { buildLoftedSolid } from './shells.js';
import { qMm } from './lattice.js';

export { applyBoxUVs, applyCadCreaseAttributes, finalizeGeometry, type FinalizeGeometryOptions } from './finalize.js';
export type { PlaneBasis3D, ShellFace, Vec2, Vec3 };
export {
  buildQuadShellMesh,
  createShapeFromContours2D,
  filletPolygon2D,
  makePlaneBasis3D,
  mirrorFacesX,
};

/** Standard chamfered CAD block mesh with box UVs and shadow flags. */
export function boxPart(
  name: string,
  size: [number, number, number],
  pos: [number, number, number],
  material: THREE.Material,
  flatShading = true,
): THREE.Mesh {
  const minDim = Math.min(size[0], size[1], size[2]);
  const bevel = Math.min(0.004, Math.max(0.0005, minDim * 0.08));
  const geo = makeChamferBox(size, bevel, {
    snapToLattice: false,
    flatShading,
    forceBoxUVs: true,
    uvTileM: 0.55,
  });
  declarePrimitive(geo, { type: 'box', size: [...size] });
  const mesh = new THREE.Mesh(geo, material);
  mesh.name = name;
  mesh.position.set(pos[0], pos[1], pos[2]);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

/** Standard KHR socket / IK anchor empty `THREE.Object3D`. */
export function makeSocket(name: string, pos: readonly [number, number, number]): THREE.Object3D {
  const o = new THREE.Object3D();
  o.name = name;
  o.position.set(pos[0], pos[1], pos[2]);
  return o;
}

/** Standard 2D polygon extrusion on any `PlaneBasis3D` with optional corner fillet & UVs. */
export function extrudeProfile(
  name: string,
  outer: readonly Vec2[],
  holes: readonly (readonly Vec2[] | HoleSpec2D)[],
  basis: PlaneBasis3D,
  depthM: number,
  material: THREE.Material,
  opts?: ExtrudePlaneOptions & { cornerRadiusM?: number; cornerSegs?: number; flatShading?: boolean },
): THREE.Mesh {
  const contour =
    opts?.cornerRadiusM && opts.cornerRadiusM > 1e-4
      ? filletPolygon2D(outer, opts.cornerRadiusM, opts.cornerSegs ?? 2)
      : outer;
  const shape = createShapeFromContours2D(contour, holes);
  const mesh = buildExtrudedShapeMesh(name, shape, basis, depthM, material, opts);
  mesh.geometry = finalizeGeometry(mesh.geometry, {
    flatShading: opts?.flatShading ?? true,
    forceBoxUVs: true,
  });
  return mesh;
}

/** Extrudes a centered, filleted rectangular plate on the XY plane along +Z. */
export function filletedPlate(
  name: string,
  size: [number, number, number],
  pos: [number, number, number],
  material: THREE.Material,
  filletFrac = 0.18,
  flatShading = true,
): THREE.Mesh {
  const [w, h, d] = size;
  const hw = w * 0.5;
  const hh = h * 0.5;
  const r = Math.min(hw, hh) * THREE.MathUtils.clamp(filletFrac, 0.02, 0.45);
  return extrudeProfile(
    name,
    [
      [-hw, -hh],
      [hw, -hh],
      [hw, hh],
      [-hw, hh],
    ],
    [],
    makePlaneBasis3D([pos[0], pos[1], pos[2]], [1, 0, 0], [0, 1, 0]),
    d,
    material,
    { offsetMode: 'centered', cornerRadiusM: r, cornerSegs: 2, flatShading },
  );
}

/** Standard lofted solid between two symmetric rectangular/trapezoidal cross-sections along Z. */
export function loftSections(
  name: string,
  rear: LoftSection,
  front: LoftSection,
  material: THREE.Material,
  flatShading = true,
): THREE.Mesh {
  const mesh = buildLoftedCenterSolid(name, rear, front, material);
  mesh.geometry = finalizeGeometry(mesh.geometry, {
    flatShading,
    forceBoxUVs: true,
  });
  return mesh;
}

/** Standard quad-shell panel mesh with box UVs and shading finalization. */
export function quadShellPart(
  name: string,
  faces: readonly ShellFace[],
  thicknessM: number,
  material: THREE.Material,
  role = 'static_part',
  flatShading = true,
): THREE.Mesh {
  const mesh = buildQuadShellMesh(name, faces, thicknessM, material, role);
  mesh.geometry = finalizeGeometry(mesh.geometry, {
    flatShading,
    forceBoxUVs: true,
  });
  return mesh;
}

/** Standard watertight revolved solid (around Y axis) backed by `makeLathe`. */
export function revolvePart(
  name: string,
  profile2D: readonly Vec2[],
  segments: number,
  material: THREE.Material,
  flatShading = true,
): THREE.Mesh {
  const closedProfile: Vec2[] = profile2D.map(([r, y]) => [Math.max(0, r), y]);
  if (closedProfile.length >= 2) {
    const first = closedProfile[0]!;
    const last = closedProfile[closedProfile.length - 1]!;
    const isClosed = Math.hypot(first[0] - last[0], first[1] - last[1]) < 1e-5;
    if (!isClosed) {
      if (first[0] > 1e-5 && last[0] > 1e-5) {
        if (closedProfile.length >= 3) {
          closedProfile.push([first[0], first[1]]);
        } else {
          closedProfile.unshift([0, first[1]]);
          closedProfile.push([0, last[1]]);
        }
      } else if (first[0] > 1e-5) {
        closedProfile.unshift([0, first[1]]);
      } else if (last[0] > 1e-5) {
        closedProfile.push([0, last[1]]);
      }
    }
  }
  const geo = makeLathe(closedProfile, Math.max(6, Math.round(segments)), {
    snapToLattice: false,
    flatShading,
    forceBoxUVs: true,
    uvTileM: 0.55,
  });
  const mesh = new THREE.Mesh(geo, material);
  mesh.name = name;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

/** Standard watertight cylindrical / tubular rail swept along 3D points backed by `makeSweptTube`. */
export function sweepPipe(
  name: string,
  points: readonly Vec3[],
  radius: number,
  material: THREE.Material,
  opts?: { tubularSegments?: number; radialSegments?: number; flatShading?: boolean },
): THREE.Mesh {
  const geo = makeSweptTube(points, radius, {
    tubularSegments: opts?.tubularSegments ?? 12,
    radialSegments: Math.max(5, opts?.radialSegments ?? 8),
    closed: false,
    cad: {
      snapToLattice: false,
      flatShading: opts?.flatShading ?? true,
      forceBoxUVs: true,
      uvTileM: 0.55,
    },
  });
  if (points.length === 2) {
    const axis = new THREE.Vector3(...points[1]!).sub(new THREE.Vector3(...points[0]!));
    const height = axis.length();
    if (height > 0)
      declarePrimitive(
        geo,
        { type: 'cylinder', radiusTop: radius, radiusBottom: radius, height },
        new THREE.Vector3(...points[0]!).addScaledVector(axis, 0.5).toArray(),
        new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis.normalize()).toArray(),
      );
  }
  const mesh = new THREE.Mesh(geo, material);
  mesh.name = name;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

export interface TransformOpts {
  pos?: Vec3;
  rot?: Vec3;
}

const DEFAULT_MESH_CAD_OPTS = {
  snapToLattice: false,
  flatShading: true,
  uvTileM: 1 / 0.65,
  edgeInkDeg: 23,
  forceBoxUVs: true,
} as const;

function wrapCadMesh(name: string, geo: THREE.BufferGeometry, mat: THREE.Material, opts?: TransformOpts): THREE.Mesh {
  const mesh = new THREE.Mesh(geo, mat);
  mesh.name = name;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  if (opts?.pos) {
    mesh.position.set(qMm(opts.pos[0]), qMm(opts.pos[1]), qMm(opts.pos[2]));
  }
  if (opts?.rot) {
    mesh.rotation.set(opts.rot[0], opts.rot[1], opts.rot[2]);
  }
  return mesh;
}

/** Lofts a closed solid from 3D station rings with 1 mm snapping and box UVs. */
export function loftClosedSectionRings(
  name: string,
  ringsInput: readonly (readonly Vec3[])[],
  mat: THREE.Material,
  opts?: TransformOpts & { capStart?: boolean; capEnd?: boolean },
): THREE.Mesh {
  const rings: Vec3[][] = ringsInput.map((r) => r.map((p) => [qMm(p[0]), qMm(p[1]), qMm(p[2])] as Vec3));
  const geo = buildLoftedSolid(rings, {
    ...DEFAULT_MESH_CAD_OPTS,
    capStart: opts?.capStart,
    capEnd: opts?.capEnd,
  });
  return wrapCadMesh(name, geo, mat, opts);
}

/** Revolves a `[radius, y]` profile around Y into a CAD mesh with optional X/Z tilt. */
export function revolveProfile(
  name: string,
  profileRY: readonly [number, number][],
  segments: number,
  mat: THREE.Material,
  opts?: TransformOpts & { rotateX?: number; rotateZ?: number },
): THREE.Mesh {
  const closedProfile: Vec2[] = profileRY.map(([r, y]) => [Math.max(0, qMm(r)), qMm(y)]);
  if (closedProfile.length >= 3) {
    const first = closedProfile[0]!;
    const last = closedProfile[closedProfile.length - 1]!;
    const isAnnular = first[0] > 1e-4 && last[0] > 1e-4;
    const isClosed = Math.hypot(first[0] - last[0], first[1] - last[1]) < 1e-4;
    if (isAnnular && !isClosed) {
      closedProfile.push([first[0], first[1]]);
    }
  }
  const rotate: Vec3 | undefined =
    opts?.rotateX || opts?.rotateZ ? [opts.rotateX ?? 0, 0, opts.rotateZ ?? 0] : undefined;
  const geo = makeLathe(closedProfile, Math.max(6, Math.round(segments)), {
    ...DEFAULT_MESH_CAD_OPTS,
    ...(rotate ? { rotate } : {}),
  });
  return wrapCadMesh(name, geo, mat, opts);
}

/** Sweeps a cylindrical tube along 3D points into a CAD mesh. */
export function sweepTube(
  name: string,
  pathPts: readonly Vec3[],
  radius: number,
  tubularSegments: number,
  radialSegments: number,
  mat: THREE.Material,
  opts?: TransformOpts,
): THREE.Mesh {
  const snappedPts: Vec3[] = pathPts.map((p) => [qMm(p[0]), qMm(p[1]), qMm(p[2])]);
  const geo = makeSweptTube(snappedPts, Math.max(0.004, radius), {
    tubularSegments: Math.max(2, Math.round(tubularSegments)),
    radialSegments: Math.max(5, Math.round(radialSegments)),
    closed: false,
    cad: DEFAULT_MESH_CAD_OPTS,
  });
  return wrapCadMesh(name, geo, mat, opts);
}

/** Builds a chamfered box CAD mesh with 1 mm position snapping. */
export function buildChamferBox(
  name: string,
  size: Vec3,
  chamfer: number,
  mat: THREE.Material,
  opts?: TransformOpts,
): THREE.Mesh {
  const safeSize: Vec3 = [Math.max(0.01, size[0]), Math.max(0.01, size[1]), Math.max(0.01, size[2])];
  const geo = makeChamferBox(safeSize, Math.max(0.001, chamfer), DEFAULT_MESH_CAD_OPTS);
  return wrapCadMesh(name, geo, mat, opts);
}

import * as THREE from 'three';
import { createCadMaterial } from '../carSurface.js';
import {
  buildWheelMeta,
  type EcctrlPropellerMeta,
  type EcctrlWheelMeta,
} from '../vehicleSpecs.js';
import { makeChamferBox, makeLathe, makeRing, makeSweptTube, makeTaperedStrut, type Vec3 } from "@khr3/cad";
import { buildWheelPuckGroup } from "../../vehicle/wheelMaker.js";
import { r3, type VehicleBuildContext } from './buildContext.js';

function makeMesh(
  name: string,
  geo: THREE.BufferGeometry,
  mat: THREE.Material,
  pos?: Vec3,
): THREE.Mesh {
  const mesh = new THREE.Mesh(geo, mat);
  mesh.name = name;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  if (pos) mesh.position.set(pos[0], pos[1], pos[2]);
  return mesh;
}

/** Builds underhood radiator + engine (part of the rigid chassis) and swept underbody exhaust pipe(s). */
export function buildEngineAndExhaust(ctx: VehicleBuildContext): void {
  const {
    spec, loadout, grid, mats, flatShading, chassisGroup,
    floorT, wallT, fasciaDepth, grilleHalfW, registerPart, makeSocket,
  } = ctx;
  const { halfW, floorY, beltY, yNoseBelt, zFront, zCowl, zRear, xWellIn } = grid;

  const bayFloorY = floorY + floorT + 0.02;
  const hoodClearY = Math.max(bayFloorY + 0.16, Math.min(beltY, yNoseBelt) - wallT * 2);
  const radZ = zFront - fasciaDepth - 0.065;
  const radH = Math.max(0.14, Math.min(0.36, hoodClearY - bayFloorY));
  const radW = Math.max(0.28, Math.min(xWellIn * 1.6, grilleHalfW * 1.85));
  const radY = bayFloorY + radH * 0.5;
  const radPos: Vec3 = [0, radY, radZ];
  chassisGroup.add(makeSocket('Socket_Radiator', radPos));

  const radGroup = new THREE.Group();
  radGroup.name = 'radiator';
  radGroup.position.set(radPos[0], radPos[1], radPos[2]);
  const fanR = Math.max(0.05, Math.min(radW, radH) * 0.34);
  radGroup.add(
    makeMesh(
      'radiator_core',
      makeChamferBox([radW, Math.max(0.04, radH - 0.028), 0.04], 0.005, { flatShading }),
      mats.panel('gearbox'),
      [0, -0.014, 0],
    ),
    makeMesh(
      'radiator_tank_top',
      makeChamferBox([radW * 1.02, 0.028, 0.052], 0.005, { flatShading }),
      mats.trim,
      [0, radH * 0.5 - 0.014, 0],
    ),
    makeMesh(
      'radiator_shroud',
      makeRing(fanR, fanR * 0.78, 0.026, 12, { flatShading }),
      mats.trim,
      [0, -0.01, -0.032],
    ),
  );
  chassisGroup.add(radGroup);
  registerPart('radiator', radGroup, 14, radPos);

  const bayFrontZ = radZ - 0.08;
  const bayRearZ = zCowl + 0.06;
  const engLen = Math.max(0.22, Math.min(0.62, bayFrontZ - bayRearZ));
  const engZ = (bayFrontZ + bayRearZ) * 0.5;
  const engW = Math.max(0.22, Math.min(0.46, xWellIn * 1.12));
  const engH = Math.max(0.16, Math.min(0.36, hoodClearY - bayFloorY));
  const engY = bayFloorY + engH * 0.5;
  const engPos: Vec3 = [0, engY, engZ];
  const engMassKg = r3(Math.max(95, spec.engineHp * 0.48));
  chassisGroup.add(makeSocket('Socket_Engine', engPos));

  const engGroup = new THREE.Group();
  engGroup.name = 'engine';
  engGroup.position.set(engPos[0], engPos[1], engPos[2]);
  const pulleyR = Math.max(0.035, Math.min(engW, engH) * 0.19);
  engGroup.add(
    makeMesh(
      'engine_block',
      makeChamferBox([engW, engH * 0.68, engLen], 0.014, { flatShading }),
      mats.panel('engine'),
      [0, -engH * 0.14, 0],
    ),
    makeMesh(
      'engine_plenum',
      makeChamferBox([engW * 0.78, engH * 0.28, engLen * 0.86], 0.012, { flatShading }),
      mats.panel('gearbox'),
      [0, engH * 0.34, 0],
    ),
    makeMesh(
      'engine_pulley',
      makeTaperedStrut([0, -engH * 0.08, engLen * 0.5], [0, -engH * 0.08, engLen * 0.5 + 0.03], pulleyR, pulleyR * 0.94, 10, { flatShading }),
      mats.trim,
    ),
  );
  chassisGroup.add(engGroup);
  registerPart('engine', engGroup, engMassKg, engPos);

  const exhaustMat = mats.panel('exhaust');
  const exhaustStartZ = zCowl;
  const exhaustEndZ = zRear - 0.05;
  const exhaustMidZ = (exhaustStartZ + exhaustEndZ) * 0.5;
  const exhaustY = floorY - 0.03;
  for (const s of (loadout.dualExhaust ? [-1, 1] : [-1]) as (1 | -1)[]) {
    const eName = s > 0 ? 'exhaust_l' : 'exhaust_r';
    const exX = s * Math.min(halfW * 0.42, xWellIn - 0.08);
    const pipeGeo = makeSweptTube(
      [
        [0, 0.012, exhaustStartZ - exhaustMidZ],
        [0, 0, 0],
        [0, -0.004, exhaustEndZ - exhaustMidZ],
      ],
      0.028,
      { tubularSegments: 8, radialSegments: 8, cad: { flatShading } },
    );
    const pipe = makeMesh(eName, pipeGeo, exhaustMat, [exX, exhaustY, exhaustMidZ]);
    pipe.add(makeSocket(`Socket_Exhaust_${s > 0 ? 'L' : 'R'}`, [0, -0.004, exhaustEndZ - exhaustMidZ]));
    chassisGroup.add(pipe);
    registerPart(eName, pipe, 6, [exX, exhaustY, exhaustMidZ]);
  }
}

/** Builds procedural wheels (`EcctrlWheelMeta`) and optional rear boost thrusters (`EcctrlPropellerMeta`). */
export function buildWheelsAndThrusters(
  ctx: VehicleBuildContext,
  centerOfMassY: number,
): { wheels: EcctrlWheelMeta[]; thrusters: EcctrlPropellerMeta[] } {
  const { spec, loadout, grid, mats, flatShading, root, chassisGroup, partsByName } = ctx;
  const { halfW, wheelR, wheelW, floorY, ySill, beltY, zRear, axlesZ, hubY, travel } = grid;

  const wheels: EcctrlWheelMeta[] = [];
  for (let a = 0; a < axlesZ.length; a++) {
    const az = axlesZ[a]!;
    const isFront = a === 0;
    const isDrive =
      loadout.drivetrain === 'awd' ||
      (loadout.drivetrain === 'fwd' && isFront) ||
      (loadout.drivetrain === 'rwd' && !isFront);
    const torqueWeight = loadout.drivetrain === 'awd' ? 0.5 : 1;

    for (const s of [1, -1] as const) {
      const tag = axlesZ.length === 2 ? `${isFront ? 'f' : 'r'}${s > 0 ? 'l' : 'r'}` : `a${a}_${s > 0 ? 'l' : 'r'}`;
      const wName = `wheel_${tag}`;
      const wx = s * (halfW - wheelW * 0.42);
      const wheelGroup = buildWheelPuckGroup(loadout.wheelPuck, s, wName, flatShading);
      wheelGroup.position.set(wx, hubY, az);
      root.add(wheelGroup);
      partsByName.set(wName, wheelGroup);

      wheels.push(
        buildWheelMeta({
          name: wName,
          position: [wx, hubY, az],
          radius: wheelR,
          width: wheelW,
          travel,
          steer: isFront,
          drive: isDrive,
          brake: true,
          driveTorqueWeight: torqueWeight,
        }),
      );
    }
  }

  const thrusters: EcctrlPropellerMeta[] = [];
  if (spec.defaultThrusters || loadout.addThrusters) {
    const tMat =
      loadout.finish === 'cad-harlequin'
        ? mats.panel('thruster')
        : createCadMaterial('Mat_thruster', 0x272a30, flatShading, { roughness: 0.34, metalness: 0.68 });
    const dashMat = mats.panel('interior_dash');
    const boostY = THREE.MathUtils.clamp(
      centerOfMassY,
      Math.max(ySill + 0.05, floorY + 0.17),
      beltY - 0.06,
    );
    const propCoords: {
      name: string;
      pos: [number, number, number];
      rot: [number, number, number];
      invertTorque: boolean;
      thrust: number;
      idleSpin: number;
      boostMultiplier: number;
    }[] = [
      {
        name: 'thruster_boost_l',
        pos: [halfW * 0.42, boostY, zRear - 0.13],
        rot: [Math.PI / 2, 0, 0],
        invertTorque: false,
        thrust: loadout.thrusterThrustN,
        idleSpin: 0,
        boostMultiplier: 1.5,
      },
      {
        name: 'thruster_boost_r',
        pos: [-halfW * 0.42, boostY, zRear - 0.13],
        rot: [Math.PI / 2, 0, 0],
        invertTorque: true,
        thrust: loadout.thrusterThrustN,
        idleSpin: 0,
        boostMultiplier: 1.5,
      },
    ];

    for (const tc of propCoords) {
      const tg = new THREE.Group();
      tg.name = tc.name;
      tg.position.set(tc.pos[0], tc.pos[1], tc.pos[2]);
      tg.rotation.set(tc.rot[0], tc.rot[1], tc.rot[2]);
      const ductGeo = makeLathe(
        [
          [0.16, -0.17],
          [0.11, 0.17],
          [0.085, 0.17],
          [0.13, -0.17],
          [0.16, -0.17],
        ],
        10,
        { snapToLattice: false, flatShading, forceBoxUVs: true, uvTileM: 0.55 },
      );
      const duct = makeMesh(`${tc.name}_duct`, ductGeo, tMat);
      tg.add(
        duct,
        makeMesh(`${tc.name}_vane_a`, makeChamferBox([0.22, 0.016, 0.045], 0.003, { flatShading }), dashMat, [0, 0.14, 0]),
        makeMesh(`${tc.name}_vane_b`, makeChamferBox([0.045, 0.016, 0.22], 0.003, { flatShading }), dashMat, [0, 0.14, 0]),
      );
      chassisGroup.add(tg);
      partsByName.set(tc.name, tg);
      thrusters.push({
        name: tc.name,
        position: tc.pos.slice() as [number, number, number],
        rotation: tc.rot.map(r3) as [number, number, number],
        maxThrust: tc.thrust,
        torqueRatio: 0,
        invertThrust: false,
        invertTorque: tc.invertTorque,
        spinVisual: false,
        idleSpin: tc.idleSpin,
        boostMultiplier: tc.boostMultiplier,
      });
    }
  }

  return { wheels, thrusters };
}

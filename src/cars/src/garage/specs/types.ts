import type { MassSummary } from "@khr3/cad";
import type { ArchetypeSpec as ArchetypeSpecBase } from "@khr3/archetype";
import { WheelPresetId, WheelPuckSpec } from "../../vehicle/wheelMaker.js";
import type { HullShapeSpec } from '../indexedHull.js';

export type { MassSummary, WheelPresetId, WheelPuckSpec };

export type VehicleArchetypeId = 'pickup' | 'pickup-ext' | 'car-2door-trunk' | 'car-4door-trunk' | 'minivan' | 'suv-4door';

/** True for every pickup-family archetype (standard cab + extended cab). */
export const isPickupArchetype = (id: VehicleArchetypeId): boolean => id === 'pickup' || id === 'pickup-ext';

export type FinishPresetId = 'cad-harlequin' | 'factory-gloss' | 'matte-primer' | 'kolmo-flat';
export type PartOffsetMap = Record<string, [number, number, number]>;

export type VehicleSemanticRole =
  | 'chassis'
  | 'hood'
  | 'fender'
  | 'engine'
  | 'radiator'
  | 'door_fl'
  | 'door_fr'
  | 'door_rl'
  | 'door_rr'
  | 'door_slide_l'
  | 'door_slide_r'
  | 'tailgate'
  | 'trunk'
  | 'moonroof'
  | 'glass'
  | 'wheel'
  | 'thruster'
  | 'mirror'
  | 'steering_wheel'
  | 'shifter'
  | 'seat'
  | 'bumper'
  | 'static_part';

export type ShapeExtrudePlaneId = 'side-zy' | 'front-xy' | 'top-xz';

export interface CustomShapePartSpec {
  id: string;
  name: string;
  plane: ShapeExtrudePlaneId;
  outer: [number, number][];
  holes: [number, number][][];
  thicknessM: number;
  bevelM: number;
  cornerRadiusM?: number;
  bendAngleDeg?: number;
  bendOffsetM?: number;
  bendRadiusM?: number;
  bendAxis?: 'u' | 'v';
  mirrorX: boolean;
  position: [number, number, number];
  colorHex: string;
  role: VehicleSemanticRole;
}

export type VehicleShapeOverrides = Partial<Pick<
  ArchetypeSpec,
  | 'lengthM' | 'widthM' | 'chassisBottomY' | 'beltlineY' | 'roofY'
  | 'hoodLenM' | 'cabLenM' | 'rearLenM'
  | 'hoodSlopeDeg' | 'windshieldDeg' | 'backlightDeg' | 'tumblehomeDeg' | 'approachDeg' | 'departureDeg'
  | 'noseTaperRatio' | 'tailTaperRatio' | 'rockerTuckM' | 'trunkSlopeDeg' | 'tailRakeDeg'
  | 'baseMassKg' | 'engineHp'
>>;

export interface VehicleLoadout {
  archetype: VehicleArchetypeId;
  finish: FinishPresetId;
  /** Default `true` (faceted flat shading); set `false` for smooth creased shading. */
  flatShading?: boolean;
  drivetrain: 'rwd' | 'fwd' | 'awd';
  wheelPuck: WheelPuckSpec;
  wheelbaseScale: number;
  trackScale: number;
  rideHeightM: number;
  suspensionTravelM: number;
  dualExhaust: boolean;
  moonroof: boolean;
  fenderFlares: boolean;
  addThrusters: boolean;
  thrusterThrustN: number;
  seatStyle: 'bucket' | 'bench';
  mirrorStyle: 'stock' | 'aero' | 'tow';
  /** `pickup-ext` only: add rear doors (extended-cab 4-door option). */
  fourDoor?: boolean;
  /** Retained optional for project-JSON backwards compatibility only. */
  hullLod?: 1 | 2 | 3 | 4;
  /** Unified indexed-hull curvature & feature-line parameters (`HullShapeSpec`). */
  hullShape?: Partial<HullShapeSpec>;
  bodyColorHex?: string;
  shape?: VehicleShapeOverrides;
  customShapes?: CustomShapePartSpec[];
}

export interface KhrJointSpec {
  nodeName: string;
  connectedNodeName: string;
  role: VehicleSemanticRole;
  kind: 'revolute' | 'prismatic' | 'fixed';
  axis: [number, number, number];
  limits: [number, number];
  stiffness: number;
  damping: number;
  massKg: number;
  breakawayImpulseNs: number;
  colliderSize?: [number, number, number];
}

export interface EcctrlWheelMeta {
  name: string;
  position: [number, number, number];
  radius: number;
  width: number;
  travel: number;
  steer: boolean;
  drive: boolean;
  brake: boolean;
  driveTorqueWeight?: number;
  tireGripFactor?: number;
}

export interface EcctrlPropellerMeta {
  name: string;
  position: [number, number, number];
  rotation: [number, number, number];
  maxThrust: number;
  torqueRatio: number;
  invertThrust: boolean;
  invertTorque: boolean;
  spinVisual?: boolean;
  boostMultiplier?: number;
  idleSpin?: number;
  parentJointNode?: string;
}

export interface ArchetypeSpec extends ArchetypeSpecBase {
  id: VehicleArchetypeId;
  label: string;
  shortLabel: string;
  lengthM: number;
  widthM: number;
  chassisBottomY: number;
  beltlineY: number;
  roofY: number;
  hoodLenM: number;
  cabLenM: number;
  rearLenM: number;
  hoodSlopeDeg: number;
  windshieldDeg: number;
  backlightDeg: number;
  tumblehomeDeg: number;
  approachDeg: number;
  departureDeg: number;
  noseTaperRatio: number;
  tailTaperRatio: number;
  rockerTuckM: number;
  trunkSlopeDeg: number;
  tailRakeDeg: number;
  axleZList: number[];
  defaultThrusters: boolean;
  baseMassKg: number;
  engineHp: number;
}

/** Shared manufacturing gauges for procedural ground-vehicle assemblies. */
export const VEHICLE_GAUGE = {
  bodyPanelThicknessM: 0.02,
  cabFrameWidthM: 0.06,
  glassThicknessM: 0.005,
  dashboardDepthM: 0.3,
  dashboardHeightM: 0.22,
  seatCushionThicknessM: 0.11,
  seatCushionDepthM: 0.42,
  seatPedestalWidthFraction: 0.6,
  seatPedestalDepthFraction: 0.72,
  windowLinerShaveM: 0.002,
  pickupRearWindowDropM: 0,
  moonroofMinRoofLenM: 0.42,
  moonroofHalfWidthFraction: 0.68,
  moonroofSpanFraction: 0.44,
  moonroofSpanMaxM: 0.68,
} as const;

const r3Spec = (n: number) => Math.round(n * 1000) / 1000;

/**
 * Canonical KHR/Ecctrl wheel metadata using physical suspension stroke `travel` (`EcctrlWheelMeta.travel`).
 */
export function buildWheelMeta(
  opts: Omit<EcctrlWheelMeta, 'travel' | 'radius' | 'width'> & {
    radius: number;
    width: number;
    travel: number;
  },
): EcctrlWheelMeta {
  const radius = r3Spec(opts.radius);
  const width = r3Spec(opts.width);
  const travel = r3Spec(Math.max(0.04, opts.travel));
  return {
    ...opts,
    radius,
    width,
    travel,
  };
}

/** Root-local Y of the lowest ShapeCastWheel contact patch (hub Y minus radius). */
export function wheelContactPlaneY(wheels: readonly EcctrlWheelMeta[]): number {
  if (wheels.length === 0) return 0;
  return Math.min(...wheels.map((wheel) => wheel.position[1] - wheel.radius));
}

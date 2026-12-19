/**
 * `@khr3/cad`: shared, headless CAD kernel for every Kolmo asset compiler.
 * Pure three.js + @khr3/core. No React, R3F, Zustand, Rapier, DOM or frame loop at module scope.
 */
export * from './types.js';
export * from './lattice.js';
export * from './options.js';
export * from './diagnostics.js';
export * from './shape.js';
export * from './loft.js';
export * from './ops.js';
export * from './finalize.js';
export * from './profiles.js';
export * from './shells.js';
export * from './hardware.js';
export * from './materials.js';
export * from './dispose.js';
export * from './mass.js';
export * from './wheelMaker.js';
export * from './clip.js';
export * from './machined.js';
export * from './export.js';
export * from './seating.js';
export * from './foils.js';
export * from './bundle.js';
export { readKolmoBundle, assetMetadataOptions, registerVehicleExtensions } from "./vehicleGlb.js";
export { exportVehicleGlb, type VehicleExportNode } from "./vehicleGlb.js";
export type { CarConfigType, CurveData, CurvePoint, DroneConfigType, TransmissionMode } from "./ecctrlTypes.js";

export {
    CAR_RECIPE_PRESETS,
    GENE_FIELDS,
    GENE_PAINT_PALETTE,
    GENE_WHEELS,
    GENE_WORD,
    applyCarRecipe,
    describeKolmogorovGene,
    formatKolmogorovGene,
    packKolmogorovGene,
    parseKolmogorovGene,
    unpackKolmogorovGene,
    type CarRecipe,
    type GeneFieldDesc,
    type GenePaintPaletteSlot,
} from "./garage/vehicleBlueprint.js";
export type { ParamDef, ParamGroup, ParamKind } from "./garage/vehicleBlueprint.js";
export type { ArchetypeSpec } from "./garage/vehicleSpecs.js";
export {
    patchBlueprintParam,
    readBlueprintParam,
} from "./garage/vehicleBlueprint.js";
export {
    DERBY_PANEL_ROLES,
    buildProceduralVehicle,
    buildVehicle,
    compileKolmogorovCarBundle,
    compileKolmogorovRecipeBundle,
    compileKolmogorovSpacecraftBundle,
    exportKhrBundleToGlb,
    exportKolmogorovCarGlb,
    formatGarageGene,
    loadKhrGlb,
    packGarageGene,
    parseGarageGene,
    rigToKhrBundle,
    unpackGarageGene,
    type BuiltVehicleRig,
    type CompileKolmogorovCarOptions,
    type DerbyPanelRole,
    type VehicleArchetypeId,
    type VehicleLoadout,
} from "./compiler.js";
export { disposeRigBundle } from "./garage/rigBundle.js";
export * from "./vehicle/bundle.js";
export * from "./vehicle/ecctrlTypes.js";
export * from "./vehicle/foils.js";
export * from "./vehicle/seating.js";
export * from "./vehicle/vehicleDamage.js";
export * from "./vehicle/vehicleExport.js";
export * from "./vehicle/vehicleGlb.js";
export * from "./vehicle/vehicleKhrExport.js";
export * from "./vehicle/wheelMaker.js";

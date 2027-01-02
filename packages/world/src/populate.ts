import type { Heightfield } from "./index.js";
import {
    createMulberry32,
    deriveSeed,
    pointToPolygonSignedDist2,
    polygonsClearance2,
    segmentsIntersect2,
    type Vec2,
} from "./math.js";
import { canPlaceOnTerrain, sampleField, terrainSurface, validDimensions } from "./surface.js";

/** Duck-typed cross-section compatible with `@khr3/roads` (`RoutedRoad`, `SplineRoad`) and `@khr3/world` (`River`). */
export interface CorridorSampleLike {
    readonly s: number;
    readonly pos: readonly [number, number, number];
    readonly tangent: readonly [number, number, number];
    readonly left: readonly [number, number, number];
    readonly halfWidth?: number;
    readonly edges?: readonly [readonly [number, number, number], readonly [number, number, number]];
}

export interface CorridorSegmentLike {
    readonly length: number;
    readonly halfWidth?: number;
    readonly samples: readonly CorridorSampleLike[];
    at(s: number): CorridorSampleLike;
    distanceToEdge?(x: number, z: number): number;
    intersects?(polygon: readonly (readonly [number, number])[], setback?: number): boolean;
}

export interface CorridorJunctionLike {
    readonly center?: readonly [number, number, number];
    readonly link?: {
        readonly host: CorridorSegmentLike;
        readonly branch: CorridorSegmentLike;
        readonly hostS: number;
        readonly branchS: number;
    };
}

/** Accepts a `@khr3/roads` `RoadNetwork`, single `Road`, `River`, segment array, or custom corridor container. */
export type CorridorInput =
    | CorridorSegmentLike
    | readonly CorridorSegmentLike[]
    | {
        readonly neighbors: ReadonlyMap<CorridorSegmentLike, unknown>;
        readonly junctions?: readonly CorridorJunctionLike[];
        distanceToEdge?(x: number, z: number): number;
        intersects?(polygon: readonly (readonly [number, number])[], setback?: number): boolean;
    }
    | {
        readonly segments: readonly CorridorSegmentLike[];
        readonly junctions?: readonly CorridorJunctionLike[];
        distanceToEdge?(x: number, z: number): number;
        intersects?(polygon: readonly (readonly [number, number])[], setback?: number): boolean;
    };

/**
 * Physical grounding contract matching a `KHR_physics_rigid_bodies` GLB asset.
 * Guarantees zero floating perimeter rims on sloped heightfield triangles without mutating terrain.
 */
export interface GroundingSpec {
    /** Horizontal footprint radius of the asset's base in meters (at scale = 1). */
    baseRadius: number;
    /** Vertical depth in meters that the asset's root/base skirt extends below local `y = 0` (at scale = 1). */
    skirtDepth: number;
    /** Maximum uphill embed depth above `yPlace` in meters (defaults to `skirtDepth`). */
    maxEmbedDepth?: number;
    /** Maximum triangle slope angle in radians permitted under the base disk. */
    maxSlopeRad?: number;
    /** `0` = upright `+Y` (trees), `1` = full surface normal (ground clutter), `0..1` = partial tilt (boulders). */
    alignToNormal?: number;
    /** Hard cap on tilt angle from `+Y` in radians (default `Math.PI / 6`). */
    maxTiltRad?: number;
    /** Scalar-uniform scale range `[min, max]` (uniform preserves analytical KHR implicit colliders). */
    scaleRange?: readonly [min: number, max: number];
}

export interface GroundedPose {
    readonly position: [number, number, number];
    readonly quaternion: [number, number, number, number];
    readonly minY: number;
    readonly maxY: number;
    /** Exposed skirt height at the lowest perimeter point (`yPlace - minY`, in `[0, skirtDepth * scale]`). */
    readonly maxReveal: number;
}

export interface ZoneRule<
    BiomeId extends string = string,
    ZoneId extends string = string,
    CorridorId extends string = string,
> {
    /** Engine-defined zone identifier (e.g. `"residential"`, `"shopfront"`, `"river_dock"`). */
    zone: ZoneId;
    /** Named corridor whose banks/edges host these lots (e.g. `"road"` or `"river"`). */
    corridor: CorridorId;
    /** Relative selection weights per biome (omitted or `<= 0` biomes do not host this zone). */
    biomes: Partial<Record<BiomeId, number>>;
    /** Lot width along the corridor edge in meters `[min, max]`. */
    frontage: readonly [min: number, max: number];
    /** Lot depth perpendicular to the corridor edge in meters `[min, max]`. */
    depth: readonly [min: number, max: number];
    /** Setback from the host corridor edge to the front of `buildPad` in meters (default `2`). */
    corridorSetback?: number;
    /** Minimum setback from any other corridor in meters (default `2`). */
    otherCorridorSetback?: number;
    /** Minimum lateral spacing between adjacent zoned lots in meters (default `2`). */
    sideMargin?: number;
    /** Minimum distance from corridor junctions in meters (default `8`). */
    junctionClearance?: number;
    /** Optional grid module snap for `buildPad` width and depth in meters (e.g. `3` for `@khr3/c12`). */
    moduleSnap?: number;
    /** Foundation skirt depth in meters used to solve `buildPad.origin[1]` in `[minY, minY + skirt]` (default `3`). */
    foundationSkirtDepth?: number;
    /** Maximum terrain triangle slope under `buildPad` in radians (default `Math.PI / 7`). */
    maxSlopeRad?: number;
    /** Maximum elevation relief across `buildPad` in meters (default `3`). */
    maxElevationDifference?: number;
}

export interface ZonedLot<
    BiomeId extends string = string,
    ZoneId extends string = string,
    CorridorId extends string = string,
> {
    readonly id: string;
    readonly zone: ZoneId;
    readonly biome: BiomeId;
    readonly corridor: CorridorId;
    readonly segmentIndex: number;
    readonly station: number;
    readonly side: "left" | "right";
    /** Outer parcel boundary in XZ (automatically blocks Stage 2 rocks/trees/junk inside the lot). */
    readonly lotPolygon: [number, number][];
    /** Inner setback-cleared buildable rectangle — plugs 1:1 into `C12Site.plantBuilding` and `gradeTerrainUnderFootprint`. */
    readonly buildPad: {
        readonly origin: [number, number, number];
        /** Continuous SE(3) yaw in radians with local `+Z` facing toward the corridor frontage. */
        readonly yawRad: number;
        readonly width: number;
        readonly depth: number;
        readonly polygon: [number, number][];
        readonly minY: number;
        readonly maxY: number;
    };
}

export type PlacementDomain<CorridorId extends string = string> =
    | {
        readonly mode: "wilderness";
        /** Minimum clearance from all corridors in meters (default `4`). */
        readonly corridorSetback?: number;
        /** Minimum clearance from zoned lot boundaries in meters (default `2`). */
        readonly lotSetback?: number;
        /** Minimum center-to-center spacing between anchors of this archetype in meters. */
        readonly minSpacing: number;
    }
    | {
        readonly mode: "corridor";
        /** Target corridor name (e.g. `"road"` for roadside junk, `"river"` for riverside clay/reeds). */
        readonly corridor: CorridorId;
        /** Signed outward offset range `[min, max]` in meters from corridor edge (negative = shallow water/edge interior). */
        readonly edgeBand: readonly [minOutward: number, maxOutward: number];
        /** Optional allowed `[min, max]` terrain height relative to the corridor section elevation (`terrainY - corridorY`). */
        readonly heightAboveCorridor?: readonly [min: number, max: number];
        /** Minimum clearance from other non-host corridors in meters (default `2`). */
        readonly otherCorridorSetback?: number;
        /** Minimum distance from host corridor junctions in meters (default `6`). */
        readonly junctionClearance?: number;
        /** Minimum clearance from zoned lot boundaries in meters (default `1.5`). */
        readonly lotSetback?: number;
        /** Minimum center-to-center spacing between anchors of this archetype in meters. */
        readonly minSpacing: number;
        /** Yaw alignment relative to the corridor (default `"random"`). */
        readonly facing?: "along" | "toward" | "away" | "random";
    };

export interface BiomeSpawnRule {
    /**
     * Target active anchor density:
     * - `wilderness`: active anchors per hectare (`10,000 m^2` = `100 x 100 m`).
     * - `corridor`: active anchors per `100 m` of corridor length.
     */
    readonly density: number;
    /** Optional hard cap on initial active anchors in this biome. */
    readonly maxActive?: number;
    /** Total candidate multiplier (`active + reserve`, default `2.5`) pre-grounded for runtime respawn rotation. */
    readonly reserveMultiplier?: number;
    /** Allowed terrain slope range `[minRad, maxRad]`. */
    readonly slopeRad?: readonly [min: number, max: number];
    /** Allowed terrain elevation range `[minY, maxY]`. */
    readonly elevation?: readonly [minY: number, maxY: number];
}

export interface SpawnArchetype<
    BiomeId extends string = string,
    ArchetypeId extends string = string,
    CorridorId extends string = string,
> {
    readonly archetype: ArchetypeId;
    readonly grounding: GroundingSpec;
    /** Mutual horizontal collision/exclusion radius in meters (at scale = 1). */
    readonly clearanceRadius: number;
    readonly placement: PlacementDomain<CorridorId>;
    /** Optional satellite cluster around each anchor (e.g. junkpile + barrels, or multi-boulder ore vein). */
    readonly cluster?: {
        readonly count: readonly [minSatellites: number, maxSatellites: number];
        readonly radius: readonly [minOffset: number, maxOffset: number];
    };
    readonly biomes: Partial<Record<BiomeId, BiomeSpawnRule>>;
}

export interface SpawnSlot<
    BiomeId extends string = string,
    ArchetypeId extends string = string,
> {
    readonly slotId: string;
    readonly clusterId: string;
    readonly archetype: ArchetypeId;
    readonly biome: BiomeId;
    /** `true` for initial world population; `false` for pre-grounded reserve respawn candidates. */
    readonly initialActive: boolean;
    readonly position: [number, number, number];
    readonly quaternion: [number, number, number, number];
    readonly scale: number;
    readonly clearanceRadius: number;
    readonly footprintRadius: number;
}

export type BiomeChannel = "x" | "z" | "elevation" | "slopeRad" | readonly number[] | Float32Array;

export interface BiomeRule<Id extends string = string> {
    readonly id: Id;
    /** Inclusive channel ranges. A null endpoint is unbounded. */
    readonly when?: Readonly<Record<string, readonly [number | null, number | null]>>;
}

function slopeOf({ normal: [a, b, c] }: ReturnType<typeof terrainSurface>) {
    return Math.atan2(Math.hypot(a, c), b);
}

function acceptsSurface(rule: BiomeSpawnRule, surface: ReturnType<typeof terrainSurface>) {
    const { height } = surface;
    if (rule.elevation && (height < rule.elevation[0] || height > rule.elevation[1])) return false;
    if (!rule.slopeRad) return true;
    const slope = slopeOf(surface);
    return slope >= rule.slopeRad[0] && slope <= rule.slopeRad[1];
}

function classifier<Id extends string>(terrain: Heightfield, channels: Readonly<Record<string, BiomeChannel>>, rules: readonly BiomeRule<Id>[]) {
    if (!Array.isArray(rules) || !rules.length) throw new RangeError("Expected biome rules");
    const fields = new Map<string, (x: number, z: number) => number>();
    for (const [name, source] of Object.entries(channels)) {
        switch (source) {
            case "x": fields.set(name, x => x); break;
            case "z": fields.set(name, (_, z) => z); break;
            case "elevation": fields.set(name, (x, z) => terrainSurface(terrain, x, z).height); break;
            case "slopeRad": fields.set(name, (x, z) => slopeOf(terrainSurface(terrain, x, z))); break;
            default: {
                if (!(Array.isArray(source) || source instanceof Float32Array) ||
                    source.length !== terrain.heights.length || !source.every(Number.isFinite))
                    throw new RangeError(`Invalid biome channel ${name}`);
                fields.set(name, (x, z) => sampleField(terrain, source, x, z));
            }
        }
    }
    const compiled = rules.map((rule: BiomeRule<Id>, i) => {
        const { id, when = {} } = rule ?? {};
        if (typeof id !== "string" || !id || !when || typeof when !== "object" || Array.isArray(when))
            throw new RangeError("Invalid biome rule");
        const tests = Object.entries(when).map(([name, range]) => {
            const read = fields.get(name);
            if (!read) throw new RangeError(`Unknown biome channel ${name}`);
            if (!Array.isArray(range) || range.length !== 2 || !range.every(v => v === null || Number.isFinite(v)))
                throw new RangeError(`Invalid biome range for ${name}`);
            const lo = range[0] ?? -Infinity, hi = range[1] ?? Infinity;
            if (lo > hi) throw new RangeError(`Reversed biome range for ${name}`);
            return { read, lo, hi };
        });
        if ((!tests.length) !== (i === rules.length - 1)) throw new RangeError("End biome rules with one unconditional rule");
        return { id, tests };
    });
    return (x: number, z: number): Id => {
        next: for (const rule of compiled) {
            for (const { read, lo, hi } of rule.tests) {
                const value = read(x, z);
                if (value < lo || value > hi) continue next;
            }
            return rule.id;
        }
        throw new RangeError("Missing default biome");
    };
}

export interface WorldGenSchema<
    BiomeId extends string = string,
    ZoneId extends string = string,
    ArchetypeId extends string = string,
    CorridorId extends string = string,
> {
    readonly seed: number;
    readonly channels?: Readonly<Record<string, BiomeChannel>>;
    readonly biomeRules: readonly BiomeRule<BiomeId>[];
    /** Named ribbon corridors such as `{ road: roadNetwork, river: carvedRiver }`. */
    readonly corridors?: Partial<Record<CorridorId, CorridorInput>>;
    /** Stage 1 corridor parcel zoning rules. */
    readonly zones?: readonly ZoneRule<BiomeId, ZoneId, CorridorId>[];
    /** Stage 2 wilderness & corridor spawn rules (rocks, ore nodes, trees, roadside junk, riverside resources). */
    readonly archetypes?: readonly SpawnArchetype<BiomeId, ArchetypeId, CorridorId>[];
    /** Pre-existing static exclusion polygons (monuments, lakes, safe zones). */
    readonly staticExclusions?: readonly (readonly (readonly [number, number])[])[];
}

export interface DynamicExclusions {
    /** Dynamic world footprints (e.g. player-built `@khr3/c12` `C12Site` building polygons). */
    readonly polygons?: readonly (readonly (readonly [number, number])[])[];
    /** Extra clearance margin around `polygons` in meters (default `0.5`). */
    readonly polygonMargin?: number;
    /** Dynamic exclusion circles (build-privilege / tool-cupboard radii, player anti-pop-in radii, vehicles). */
    readonly circles?: readonly { readonly x: number; readonly z: number; readonly radius: number }[];
}

export interface SelectRespawnsRequest<
    BiomeId extends string = string,
    ArchetypeId extends string = string,
> {
    readonly archetype?: ArchetypeId;
    readonly biome?: BiomeId;
    readonly bounds?: readonly [minX: number, minZ: number, maxX: number, maxZ: number];
    /** Currently alive/spawned `slotId`s in the game world. */
    readonly activeSlotIds: ReadonlySet<string>;
    /** Maximum number of grounded respawn slots to return. */
    readonly count: number;
    /** Deterministic selection seed (e.g. server tick or respawn wave counter). */
    readonly seed: number;
}

export interface WorldPopulation<
    BiomeId extends string = string,
    ZoneId extends string = string,
    ArchetypeId extends string = string,
    CorridorId extends string = string,
> {
    readonly lots: readonly ZonedLot<BiomeId, ZoneId, CorridorId>[];
    readonly slots: readonly SpawnSlot<BiomeId, ArchetypeId>[];
    queryLotsInAABB(minX: number, minZ: number, maxX: number, maxZ: number): ZonedLot<BiomeId, ZoneId, CorridorId>[];
    querySlotsInAABB(minX: number, minZ: number, maxX: number, maxZ: number): SpawnSlot<BiomeId, ArchetypeId>[];
    canRespawnSlot(
        slotId: string,
        activeSlotIds: ReadonlySet<string>,
        exclusions?: DynamicExclusions,
    ): { ok: boolean; reason?: string };
    selectRespawns(
        request: SelectRespawnsRequest<BiomeId, ArchetypeId>,
        exclusions?: DynamicExclusions,
    ): SpawnSlot<BiomeId, ArchetypeId>[];
    groundPoint(x: number, z: number, yawRad: number, spec: GroundingSpec, scale?: number): GroundedPose | null;
}

const coordinate = (origin: number, step: number, i: number) => Math.fround(origin + i * step);
const clamp = (v: number, lo: number, hi: number): number => (v < lo ? lo : v > hi ? hi : v);

interface NormalizedCorridor {
    readonly segments: readonly CorridorSegmentLike[];
    readonly junctionPoints: readonly Vec2[];
    readonly segmentJunctionStations: ReadonlyMap<CorridorSegmentLike, readonly number[]>;
    distanceToEdge(x: number, z: number): number;
    intersects(polygon: readonly (readonly [number, number])[], setback: number): boolean;
}

function sampleHalfWidth(seg: CorridorSegmentLike, sec: CorridorSampleLike): number {
    if (sec.halfWidth !== undefined) return sec.halfWidth;
    if (seg.halfWidth !== undefined) return seg.halfWidth;
    if (sec.edges) {
        return 0.5 * Math.hypot(sec.edges[1][0] - sec.edges[0][0], sec.edges[1][2] - sec.edges[0][2]);
    }
    return 0;
}

function sampleEdges(
    seg: CorridorSegmentLike,
    sec: CorridorSampleLike,
): readonly [readonly [number, number, number], readonly [number, number, number]] {
    if (sec.edges) return sec.edges;
    const hw = sampleHalfWidth(seg, sec);
    return [
        [sec.pos[0] - sec.left[0] * hw, sec.pos[1], sec.pos[2] - sec.left[2] * hw],
        [sec.pos[0] + sec.left[0] * hw, sec.pos[1], sec.pos[2] + sec.left[2] * hw],
    ];
}

function fallbackSegmentDistToEdge(seg: CorridorSegmentLike, x: number, z: number): number {
    if (typeof seg.distanceToEdge === "function") return seg.distanceToEdge(x, z);
    const samples = seg.samples;
    if (samples.length === 0) return Infinity;
    if (samples.length === 1) {
        const s0 = samples[0]!;
        return Math.hypot(x - s0.pos[0], z - s0.pos[2]) - sampleHalfWidth(seg, s0);
    }
    let best = Infinity;
    for (let i = 1; i < samples.length; i++) {
        const a = samples[i - 1]!, b = samples[i]!;
        const ux = b.pos[0] - a.pos[0], uz = b.pos[2] - a.pos[2];
        const lenSq = ux * ux + uz * uz;
        const t = lenSq > 1e-12 ? clamp(((x - a.pos[0]) * ux + (z - a.pos[2]) * uz) / lenSq, 0, 1) : 0;
        const px = a.pos[0] + ux * t, pz = a.pos[2] + uz * t;
        const hw = sampleHalfWidth(seg, a) * (1 - t) + sampleHalfWidth(seg, b) * t;
        const d = Math.hypot(x - px, z - pz) - hw;
        if (d < best) best = d;
    }
    return best;
}

function fallbackSegmentIntersects(
    seg: CorridorSegmentLike,
    polygon: readonly (readonly [number, number])[],
    setback: number,
): boolean {
    if (typeof seg.intersects === "function") return seg.intersects(polygon, setback);
    for (const [px, pz] of polygon) {
        if (fallbackSegmentDistToEdge(seg, px, pz) <= setback + 1e-7) return true;
    }
    for (const sec of seg.samples) {
        const hw = sampleHalfWidth(seg, sec);
        if (pointToPolygonSignedDist2(sec.pos[0], sec.pos[2], polygon) <= hw + setback + 1e-7) {
            return true;
        }
    }
    for (let i = 1; i < seg.samples.length; i++) {
        const a: Vec2 = [seg.samples[i - 1]!.pos[0], seg.samples[i - 1]!.pos[2]];
        const b: Vec2 = [seg.samples[i]!.pos[0], seg.samples[i]!.pos[2]];
        for (let j = 0; j < polygon.length; j++) {
            const c: Vec2 = [polygon[j]![0], polygon[j]![1]];
            const d: Vec2 = [polygon[(j + 1) % polygon.length]![0], polygon[(j + 1) % polygon.length]![1]];
            if (segmentsIntersect2(a, b, c, d)) return true;
        }
    }
    return false;
}

function normalizeCorridor(input: CorridorInput): NormalizedCorridor {
    let segments: readonly CorridorSegmentLike[];
    let rawJunctions: readonly CorridorJunctionLike[] = [];
    let customDist: ((x: number, z: number) => number) | undefined;
    let customIntersects: ((poly: readonly (readonly [number, number])[], setback?: number) => boolean) | undefined;

    if (Array.isArray(input)) {
        segments = input;
    } else if ("neighbors" in input && input.neighbors instanceof Map) {
        segments = Array.from(input.neighbors.keys());
        rawJunctions = input.junctions ?? [];
        if (typeof input.distanceToEdge === "function") customDist = input.distanceToEdge.bind(input);
        if (typeof input.intersects === "function") customIntersects = input.intersects.bind(input);
    } else if ("segments" in input && Array.isArray(input.segments)) {
        segments = input.segments;
        rawJunctions = input.junctions ?? [];
        if (typeof input.distanceToEdge === "function") customDist = input.distanceToEdge.bind(input);
        if (typeof input.intersects === "function") customIntersects = input.intersects.bind(input);
    } else {
        const single = input as CorridorSegmentLike;
        segments = [single];
        if (typeof single.distanceToEdge === "function") customDist = single.distanceToEdge.bind(single);
        if (typeof single.intersects === "function") customIntersects = single.intersects.bind(single);
    }

    const junctionPoints: Vec2[] = [];
    const stationMap = new Map<CorridorSegmentLike, number[]>();
    const pushStation = (seg: CorridorSegmentLike, s: number) => {
        const arr = stationMap.get(seg);
        if (arr) arr.push(s);
        else stationMap.set(seg, [s]);
    };

    for (const j of rawJunctions) {
        if (j.center) junctionPoints.push([j.center[0], j.center[2]]);
        if (j.link) {
            pushStation(j.link.host, j.link.hostS);
            pushStation(j.link.branch, j.link.branchS);
            const hp = j.link.host.at(j.link.hostS).pos;
            junctionPoints.push([hp[0], hp[2]]);
        }
    }

    return {
        segments,
        junctionPoints,
        segmentJunctionStations: stationMap,
        distanceToEdge(x: number, z: number): number {
            if (customDist) return customDist(x, z);
            let best = Infinity;
            for (const seg of segments) {
                const d = fallbackSegmentDistToEdge(seg, x, z);
                if (d < best) best = d;
            }
            return best;
        },
        intersects(polygon: readonly (readonly [number, number])[], setback: number): boolean {
            if (customIntersects) return customIntersects(polygon, setback);
            return segments.some(seg => fallbackSegmentIntersects(seg, polygon, setback));
        },
    };
}

function tileBounds(m: Heightfield) {
    if (!validDimensions(m.columns, m.rows) || m.heights.length !== m.columns * m.rows) {
        throw new RangeError("Invalid terrain dimensions");
    }
    const minX = Math.fround(m.originX);
    const minZ = Math.fround(m.originZ);
    const maxX = coordinate(m.originX, m.spacing, m.columns - 1);
    const maxZ = coordinate(m.originZ, m.spacing, m.rows - 1);
    if (!(maxX > minX) || !(maxZ > minZ) || ![minX, minZ, maxX, maxZ].every(Number.isFinite)) {
        throw new RangeError("Terrain grid collapses or overflows in Float32");
    }
    return { minX, minZ, maxX, maxZ, width: maxX - minX, depth: maxZ - minZ };
}

function composeTiltAndYaw(
    normal: readonly [number, number, number],
    yawRad: number,
    alignToNormal: number,
    maxTiltRad: number,
): [number, number, number, number] {
    const halfYaw = yawRad * 0.5;
    const qyY = Math.sin(halfYaw);
    const qyW = Math.cos(halfYaw);

    const align = clamp(alignToNormal, 0, 1);
    if (align <= 1e-8 || maxTiltRad <= 1e-8) {
        return [0, qyY, 0, qyW];
    }

    // Rotate +Y (0, 1, 0) toward normal (nx, ny, nz): axis = (0, 1, 0) x n = (nz, 0, -nx).
    const ax = normal[2];
    const az = -normal[0];
    const axisLen = Math.hypot(ax, az);
    if (axisLen <= 1e-8) {
        return [0, qyY, 0, qyW];
    }

    const fullTilt = Math.acos(clamp(normal[1], -1, 1));
    const tilt = Math.min(maxTiltRad, fullTilt * align);
    const halfTilt = tilt * 0.5;
    const s = Math.sin(halfTilt) / axisLen;
    const qtX = ax * s;
    const qtZ = az * s;
    const qtW = Math.cos(halfTilt);

    // q = qTilt * qYaw where qTilt = (qtX, 0, qtZ, qtW), qYaw = (0, qyY, 0, qyW)
    // Applying qYaw first leaves local +Y = (0, 1, 0) invariant, then qTilt maps +Y onto the tilted normal.
    const qx = qtX * qyW - qtZ * qyY;
    const qy = qtW * qyY;
    const qz = qtZ * qyW + qtX * qyY;
    const qw = qtW * qyW;
    const n = Math.hypot(qx, qy, qz, qw) || 1;
    return [qx / n, qy / n, qz / n, qw / n];
}

/**
 * Solve a zero-floating world pose on `terrain` for an asset with `GroundingSpec`.
 * Samples center, perimeter rings, and any interior heightfield vertices inside `baseRadius * scale`,
 * enforcing `yPlace >= minY` and `yPlace - skirtDepth * scale <= minY` so no downhill rim ever floats.
 * Returns `null` if the footprint extends off-tile or exceeds `skirtDepth` / `maxEmbedDepth` / `maxSlopeRad`.
 */
export function groundTerrainPose(
    terrain: Heightfield,
    x: number,
    z: number,
    yawRad: number,
    spec: GroundingSpec,
    scale = 1,
): GroundedPose | null {
    const bounds = tileBounds(terrain);
    if (
        !Number.isFinite(x) || !Number.isFinite(z) || !Number.isFinite(yawRad) ||
        !Number.isFinite(scale) || scale <= 0 ||
        !Number.isFinite(spec.baseRadius) || spec.baseRadius < 0 ||
        !Number.isFinite(spec.skirtDepth) || spec.skirtDepth < 0
    ) {
        throw new RangeError("Invalid grounding parameters");
    }

    const r = spec.baseRadius * scale;
    const skirt = spec.skirtDepth * scale;
    const maxEmbed = (spec.maxEmbedDepth ?? spec.skirtDepth) * scale;
    if (!Number.isFinite(maxEmbed) || maxEmbed < 0) {
        throw new RangeError("Invalid maxEmbedDepth");
    }

    if (x - r < bounds.minX || x + r > bounds.maxX || z - r < bounds.minZ || z + r > bounds.maxZ) {
        return null;
    }

    const centerHit = terrainSurface(terrain, x, z);
    const quaternion = composeTiltAndYaw(
        centerHit.normal,
        yawRad,
        spec.alignToNormal ?? 0,
        spec.maxTiltRad ?? Math.PI / 6,
    );
    // Compute tilted local +Y axis in world space so collar plane & skirt clearance account for alignToNormal tilt.
    const [qx, qy, qz, qw] = quaternion;
    const upX = 2 * (qx * qy - qw * qz);
    const upY = 1 - 2 * (qx * qx + qz * qz);
    const upZ = 2 * (qy * qz + qw * qx);
    const invUpY = upY > 1e-6 ? 1 / upY : 1;
    const collarDeltaY = (sx: number, sz: number): number => -(upX * (sx - x) + upZ * (sz - z)) * invUpY;

    let minY = centerHit.height;
    let maxY = centerHit.height;
    let minRel = centerHit.height;
    let maxRel = centerHit.height;
    let maxSlope = Math.atan2(Math.hypot(centerHit.normal[0], centerHit.normal[2]), centerHit.normal[1]);

    const recordSample = (sx: number, sz: number, groundY: number) => {
        if (groundY < minY) minY = groundY;
        if (groundY > maxY) maxY = groundY;
        const rel = groundY - collarDeltaY(sx, sz);
        if (rel < minRel) minRel = rel;
        if (rel > maxRel) maxRel = rel;
    };

    if (r > 1e-6) {
        const ringCount = 12;
        for (let i = 0; i < ringCount; i++) {
            const ang = (i * 2 * Math.PI) / ringCount;
            const sx = x + Math.cos(ang) * r;
            const sz = z + Math.sin(ang) * r;
            const hit = terrainSurface(terrain, sx, sz);
            recordSample(sx, sz, hit.height);
            const slope = Math.atan2(Math.hypot(hit.normal[0], hit.normal[2]), hit.normal[1]);
            if (slope > maxSlope) maxSlope = slope;
        }
        if (r > terrain.spacing) {
            const innerR = r * 0.5;
            for (let i = 0; i < 6; i++) {
                const ang = ((i + 0.5) * 2 * Math.PI) / 6;
                const sx = x + Math.cos(ang) * innerR;
                const sz = z + Math.sin(ang) * innerR;
                const hit = terrainSurface(terrain, sx, sz);
                recordSample(sx, sz, hit.height);
                const slope = Math.atan2(Math.hypot(hit.normal[0], hit.normal[2]), hit.normal[1]);
                if (slope > maxSlope) maxSlope = slope;
            }
        }
        // Check interior heightfield grid vertices covered by disk r so local pits/spikes are never missed.
        const c0 = Math.max(0, Math.ceil((x - r - terrain.originX) / terrain.spacing));
        const c1 = Math.min(terrain.columns - 1, Math.floor((x + r - terrain.originX) / terrain.spacing));
        const r0 = Math.max(0, Math.ceil((z - r - terrain.originZ) / terrain.spacing));
        const r1 = Math.min(terrain.rows - 1, Math.floor((z + r - terrain.originZ) / terrain.spacing));
        const rSq = r * r;
        for (let row = r0; row <= r1; row++) {
            const gz = coordinate(terrain.originZ, terrain.spacing, row);
            for (let col = c0; col <= c1; col++) {
                const gx = coordinate(terrain.originX, terrain.spacing, col);
                if ((gx - x) * (gx - x) + (gz - z) * (gz - z) <= rSq) {
                    recordSample(gx, gz, terrain.heights[row * terrain.columns + col]!);
                }
            }
        }
    }

    if (spec.maxSlopeRad !== undefined && maxSlope > spec.maxSlopeRad + 1e-9) {
        return null;
    }

    // Solve yPlace in [minRel, minRel + skirt * upY] accounting for tilt:
    // 1. Every tilted perimeter skirt bottom sits at or below terrain (zero floating rim)
    // 2. Maximum uphill embed across the tilted disk stays within maxEmbed
    const effSkirt = skirt * Math.max(0, upY);
    const yPlace = clamp(centerHit.height, minRel, minRel + effSkirt);
    if (maxRel - yPlace > maxEmbed + 1e-6) {
        return null;
    }

    return {
        position: [x, yPlace, z],
        quaternion,
        minY,
        maxY,
        maxReveal: Math.max(0, yPlace - minRel),
    };
}

function polygonElevationRange(
    terrain: Heightfield,
    poly: readonly (readonly [number, number])[],
): { minY: number; maxY: number; centerY: number } {
    let cx = 0, cz = 0;
    let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;
    let minY = Infinity, maxY = -Infinity;
    for (const [px, pz] of poly) {
        cx += px;
        cz += pz;
        if (px < minX) minX = px;
        if (px > maxX) maxX = px;
        if (pz < minZ) minZ = pz;
        if (pz > maxZ) maxZ = pz;
        const y = terrainSurface(terrain, px, pz).height;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
    }
    cx /= poly.length;
    cz /= poly.length;
    const centerY = terrainSurface(terrain, cx, cz).height;
    if (centerY < minY) minY = centerY;
    if (centerY > maxY) maxY = centerY;

    // Sample edge midpoints and interior grid vertices
    for (let i = 0; i < poly.length; i++) {
        const a = poly[i]!, b = poly[(i + 1) % poly.length]!;
        const my = terrainSurface(terrain, 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])).height;
        if (my < minY) minY = my;
        if (my > maxY) maxY = my;
    }
    const c0 = Math.max(0, Math.ceil((minX - terrain.originX) / terrain.spacing));
    const c1 = Math.min(terrain.columns - 1, Math.floor((maxX - terrain.originX) / terrain.spacing));
    const r0 = Math.max(0, Math.ceil((minZ - terrain.originZ) / terrain.spacing));
    const r1 = Math.min(terrain.rows - 1, Math.floor((maxZ - terrain.originZ) / terrain.spacing));
    for (let row = r0; row <= r1; row++) {
        const gz = coordinate(terrain.originZ, terrain.spacing, row);
        for (let col = c0; col <= c1; col++) {
            const gx = coordinate(terrain.originX, terrain.spacing, col);
            if (pointToPolygonSignedDist2(gx, gz, poly) <= 1e-6) {
                const gy = terrain.heights[row * terrain.columns + col]!;
                if (gy < minY) minY = gy;
                if (gy > maxY) maxY = gy;
            }
        }
    }
    return { minY, maxY, centerY };
}

class SpatialGrid<T> {
    private readonly buckets = new Map<string, T[]>();
    constructor(private readonly cellSize: number) {}

    private key(cx: number, cz: number): string {
        return `${cx},${cz}`;
    }

    insertAABB(item: T, minX: number, minZ: number, maxX: number, maxZ: number): void {
        const x0 = Math.floor(minX / this.cellSize);
        const x1 = Math.floor(maxX / this.cellSize);
        const z0 = Math.floor(minZ / this.cellSize);
        const z1 = Math.floor(maxZ / this.cellSize);
        for (let cz = z0; cz <= z1; cz++) {
            for (let cx = x0; cx <= x1; cx++) {
                const k = this.key(cx, cz);
                const bucket = this.buckets.get(k);
                if (bucket) bucket.push(item);
                else this.buckets.set(k, [item]);
            }
        }
    }

    queryAABB(minX: number, minZ: number, maxX: number, maxZ: number): T[] {
        const x0 = Math.floor(minX / this.cellSize);
        const x1 = Math.floor(maxX / this.cellSize);
        const z0 = Math.floor(minZ / this.cellSize);
        const z1 = Math.floor(maxZ / this.cellSize);
        const seen = new Set<T>();
        const out: T[] = [];
        for (let cz = z0; cz <= z1; cz++) {
            for (let cx = x0; cx <= x1; cx++) {
                const bucket = this.buckets.get(this.key(cx, cz));
                if (!bucket) continue;
                for (const item of bucket) {
                    if (!seen.has(item)) {
                        seen.add(item);
                        out.push(item);
                    }
                }
            }
        }
        return out;
    }
}

function polyAABB(poly: readonly (readonly [number, number])[]): [number, number, number, number] {
    let minX = Infinity, minZ = Infinity, maxX = -Infinity, maxZ = -Infinity;
    for (const [x, z] of poly) {
        if (x < minX) minX = x;
        if (z < minZ) minZ = z;
        if (x > maxX) maxX = x;
        if (z > maxZ) maxZ = z;
    }
    return [minX, minZ, maxX, maxZ];
}

function nearJunction(
    corridor: NormalizedCorridor,
    seg: CorridorSegmentLike,
    s: number,
    x: number,
    z: number,
    clearance: number,
): boolean {
    if (clearance <= 0) return false;
    const stations = corridor.segmentJunctionStations.get(seg);
    if (stations) {
        for (const js of stations) {
            if (Math.abs(js - s) < clearance) return true;
        }
    }
    const cSq = clearance * clearance;
    for (const [jx, jz] of corridor.junctionPoints) {
        if ((x - jx) * (x - jx) + (z - jz) * (z - jz) < cSq) return true;
    }
    return false;
}

function shuffleInPlace<T>(arr: T[], rng: () => number): void {
    for (let i = arr.length - 1; i > 0; i--) {
        const j = Math.floor(rng() * (i + 1));
        const tmp = arr[i]!;
        arr[i] = arr[j]!;
        arr[j] = tmp;
    }
}

/**
 * Deterministically subdivide corridor lots (Stage 1), populate grounded wilderness & corridor
 * spawn slots (Stage 2), and return a spatially indexed `WorldPopulation` supporting runtime
 * respawn & exclusion queries (Stage 3).
 */
export function populateWorld<
    BiomeId extends string = string,
    ZoneId extends string = string,
    ArchetypeId extends string = string,
    CorridorId extends string = string,
>(
    terrain: Heightfield,
    schema: WorldGenSchema<BiomeId, ZoneId, ArchetypeId, CorridorId>,
): WorldPopulation<BiomeId, ZoneId, ArchetypeId, CorridorId> {
    const bounds = tileBounds(terrain);
    if (!Number.isFinite(schema.seed)) throw new RangeError("Expected a finite seed");
    const sampleBiome = classifier(terrain, schema.channels ?? {}, schema.biomeRules);

    const corridors = new Map<CorridorId, NormalizedCorridor>();
    if (schema.corridors) {
        const sortedCorridors = (Object.entries(schema.corridors) as [CorridorId, CorridorInput | undefined][])
            .sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0));
        for (const [id, input] of sortedCorridors) {
            if (input !== undefined) {
                corridors.set(id, normalizeCorridor(input));
            }
        }
    }

    const staticExclusions = schema.staticExclusions ?? [];
    for (const poly of staticExclusions) {
        if (poly.length < 3 || poly.some(p => p.length !== 2 || !p.every(Number.isFinite))) {
            throw new RangeError("Invalid staticExclusions polygon");
        }
    }

    const cellSize = Math.max(16, Math.min(bounds.width, bounds.depth) / 16);
    const lotGrid = new SpatialGrid<{ lot: ZonedLot<BiomeId, ZoneId, CorridorId>; margin: number; aabb: [number, number, number, number] }>(cellSize);
    const lots: ZonedLot<BiomeId, ZoneId, CorridorId>[] = [];

    // =========================================================================
    // Stage 1: Agnostic Corridor Parcel Zoning
    // =========================================================================
    const zoneRules = schema.zones ?? [];
    const corridorsWithZones = new Map<CorridorId, ZoneRule<BiomeId, ZoneId, CorridorId>[]>();
    for (const rule of zoneRules) {
        if (
            rule.frontage[0] <= 0 || rule.frontage[1] < rule.frontage[0] ||
            rule.depth[0] <= 0 || rule.depth[1] < rule.depth[0]
        ) {
            throw new RangeError(`Invalid frontage or depth range in zone "${rule.zone}"`);
        }
        const list = corridorsWithZones.get(rule.corridor);
        if (list) list.push(rule);
        else corridorsWithZones.set(rule.corridor, [rule]);
    }

    const sortedZoneCorridors = Array.from(corridorsWithZones.entries())
        .sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0));
    for (const [corridorId, rules] of sortedZoneCorridors) {
        const hostCorridor = corridors.get(corridorId);
        if (!hostCorridor) continue;
        const rng = createMulberry32(deriveSeed(schema.seed, `zone:${corridorId}`));

        hostCorridor.segments.forEach((seg, segmentIndex) => {
            if (!(seg.length > 0)) return;
            for (const side of ["left", "right"] as const) {
                const sideSign = side === "left" ? 1 : -1;
                let sCursor = 2;

                while (sCursor < seg.length - 2) {
                    const probeSec = seg.at(sCursor);
                    const probeHw = sampleHalfWidth(seg, probeSec);
                    const outX = probeSec.left[0] * sideSign;
                    const outZ = probeSec.left[2] * sideSign;
                    const probeBiome = sampleBiome(
                        clamp(probeSec.pos[0] + outX * (probeHw + 6), bounds.minX, bounds.maxX),
                        clamp(probeSec.pos[2] + outZ * (probeHw + 6), bounds.minZ, bounds.maxZ),
                    );

                    const eligible: { rule: ZoneRule<BiomeId, ZoneId, CorridorId>; weight: number }[] = [];
                    let totalWeight = 0;
                    for (const rule of rules) {
                        const w = rule.biomes[probeBiome] ?? 0;
                        if (w > 0) {
                            eligible.push({ rule, weight: w });
                            totalWeight += w;
                        }
                    }
                    if (eligible.length === 0) {
                        sCursor += 4;
                        continue;
                    }

                    let pick = rng() * totalWeight;
                    let rule = eligible[eligible.length - 1]!.rule;
                    for (const item of eligible) {
                        pick -= item.weight;
                        if (pick <= 0) {
                            rule = item.rule;
                            break;
                        }
                    }

                    const rawFrontage = rule.frontage[0] + rng() * (rule.frontage[1] - rule.frontage[0]);
                    const rawDepth = rule.depth[0] + rng() * (rule.depth[1] - rule.depth[0]);
                    const snap = rule.moduleSnap ?? 0;
                    const sideMargin = rule.sideMargin ?? 2;
                    const setback = rule.corridorSetback ?? 2;
                    const otherSetback = rule.otherCorridorSetback ?? 2;
                    const junctionClearance = rule.junctionClearance ?? 8;
                    const maxSlopeRad = rule.maxSlopeRad ?? Math.PI / 7;
                    const maxElevDiff = rule.maxElevationDifference ?? 3;
                    const skirtDepth = rule.foundationSkirtDepth ?? 3;

                    const padW = snap > 0 ? Math.floor(rawFrontage / snap) * snap : rawFrontage;
                    const padD = snap > 0 ? Math.floor(rawDepth / snap) * snap : rawDepth;
                    if (!(padW > 0) || !(padD > 0)) {
                        sCursor += 4;
                        continue;
                    }

                    const frontage = Math.max(rawFrontage, padW);
                    const lotDepth = setback + padD;
                    const centerS = sCursor + frontage * 0.5;
                    if (centerS + frontage * 0.5 > seg.length - 1) break;

                    const sec = seg.at(centerS);
                    if (nearJunction(hostCorridor, seg, centerS, sec.pos[0], sec.pos[2], junctionClearance + frontage * 0.5)) {
                        sCursor += 4;
                        continue;
                    }

                    const hw = sampleHalfWidth(seg, sec);
                    const ox = sec.left[0] * sideSign;
                    const oz = sec.left[2] * sideSign;
                    // Tangent along the road; keep polygon counter-clockwise in XZ.
                    const tx = sec.tangent[0];
                    const tz = sec.tangent[2];
                    const edgeX = sec.pos[0] + ox * hw;
                    const edgeZ = sec.pos[2] + oz * hw;

                    const makeRect = (d0: number, d1: number, halfW: number): [number, number][] => {
                        const p0: [number, number] = [edgeX + ox * d0 - tx * halfW, edgeZ + oz * d0 - tz * halfW];
                        const p1: [number, number] = [edgeX + ox * d0 + tx * halfW, edgeZ + oz * d0 + tz * halfW];
                        const p2: [number, number] = [edgeX + ox * d1 + tx * halfW, edgeZ + oz * d1 + tz * halfW];
                        const p3: [number, number] = [edgeX + ox * d1 - tx * halfW, edgeZ + oz * d1 - tz * halfW];
                        return sideSign > 0 ? [p0, p1, p2, p3] : [p1, p0, p3, p2];
                    };

                    // Measure concave curve sagitta across the frontage chord so lotPolygon never clips into curved asphalt or water.
                    let minFrontDist = hostCorridor.distanceToEdge(edgeX, edgeZ);
                    for (const f of [-1, -0.5, 0.5, 1]) {
                        const fx = edgeX + tx * frontage * 0.5 * f;
                        const fz = edgeZ + tz * frontage * 0.5 * f;
                        minFrontDist = Math.min(minFrontDist, hostCorridor.distanceToEdge(fx, fz));
                    }
                    const frontOffset = Math.max(0.05, -minFrontDist + 0.05);
                    if (frontOffset > Math.max(2, setback)) {
                        sCursor += 3;
                        continue;
                    }

                    const lotPolygon = makeRect(frontOffset, frontOffset + lotDepth, frontage * 0.5);
                    const padPolygon = makeRect(frontOffset + setback, frontOffset + setback + padD, padW * 0.5);

                    const inBounds = lotPolygon.every(
                        ([px, pz]) => px >= bounds.minX && px <= bounds.maxX && pz >= bounds.minZ && pz <= bounds.maxZ,
                    );
                    if (!inBounds) {
                        sCursor += 4;
                        continue;
                    }

                    const padCenterX = edgeX + ox * (frontOffset + setback + padD * 0.5);
                    const padCenterZ = edgeZ + oz * (frontOffset + setback + padD * 0.5);
                    const biome = sampleBiome(padCenterX, padCenterZ);
                    if (!((rule.biomes[biome] ?? 0) > 0)) {
                        sCursor += 4;
                        continue;
                    }

                    if (!canPlaceOnTerrain(terrain, padPolygon, { maxSlope: maxSlopeRad, maxElevationDifference: maxElevDiff })) {
                        sCursor += 3;
                        continue;
                    }

                    // Ensure outer lot and inner buildPad strictly clear host corridor pavement/water even on curved bends
                    if (hostCorridor.intersects(lotPolygon, 0) || hostCorridor.intersects(padPolygon, Math.max(0, setback - 0.15))) {
                        sCursor += 3;
                        continue;
                    }

                    // Ensure outer lot clears all other corridors (e.g. a road lot never overlaps a river)
                    let hitsOtherCorridor = false;
                    for (const [otherId, otherCorridor] of corridors) {
                        if (otherId === corridorId) continue;
                        if (otherCorridor.intersects(lotPolygon, otherSetback)) {
                            hitsOtherCorridor = true;
                            break;
                        }
                    }
                    if (hitsOtherCorridor) {
                        sCursor += 3;
                        continue;
                    }

                    if (staticExclusions.some(ex => polygonsClearance2(lotPolygon, ex) <= 0)) {
                        sCursor += 3;
                        continue;
                    }

                    const aabb = polyAABB(lotPolygon);
                    const padMargin = sideMargin;
                    const nearbyLots = lotGrid.queryAABB(aabb[0] - padMargin - 8, aabb[1] - padMargin - 8, aabb[2] + padMargin + 8, aabb[3] + padMargin + 8);
                    let overlapsLot = false;
                    for (const prev of nearbyLots) {
                        const reqGap = Math.max(sideMargin, prev.margin);
                        if (polygonsClearance2(lotPolygon, prev.lot.lotPolygon) < reqGap - 1e-4) {
                            overlapsLot = true;
                            break;
                        }
                    }
                    if (overlapsLot) {
                        sCursor += 3;
                        continue;
                    }

                    const { minY, maxY } = polygonElevationRange(terrain, padPolygon);
                    // Setting deckY = min(maxY, minY + skirtDepth) guarantees every cell across a full w x d
                    // building on buildPad sits cleanly above terrain (no dirt poking through uphill floors)
                    // while every downhill foundation skirt corner remains buried (deckY - skirtDepth <= minY).
                    const deckY = Math.min(maxY, minY + skirtDepth);
                    // Local +Z faces inward toward corridor frontage (-ox, -oz).
                    const yawRad = Math.atan2(-ox, -oz);

                    const lot: ZonedLot<BiomeId, ZoneId, CorridorId> = {
                        id: `lot:${corridorId}:${lots.length}`,
                        zone: rule.zone,
                        biome,
                        corridor: corridorId,
                        segmentIndex,
                        station: centerS,
                        side,
                        lotPolygon,
                        buildPad: {
                            origin: [padCenterX, deckY, padCenterZ],
                            yawRad,
                            width: padW,
                            depth: padD,
                            polygon: padPolygon,
                            minY,
                            maxY,
                        },
                    };
                    lots.push(lot);
                    lotGrid.insertAABB({ lot, margin: sideMargin, aabb }, aabb[0], aabb[1], aabb[2], aabb[3]);
                    sCursor += frontage + sideMargin;
                }
            }
        });
    }

    // =========================================================================
    // Stage 2: Grounded Wilderness & Corridor Spawns (Active + Reserve Pool)
    // =========================================================================
    const slots: SpawnSlot<BiomeId, ArchetypeId>[] = [];
    const slotById = new Map<string, SpawnSlot<BiomeId, ArchetypeId>>();
    const allSlotsGrid = new SpatialGrid<SpawnSlot<BiomeId, ArchetypeId>>(cellSize);
    const activeSlotsGrid = new SpatialGrid<SpawnSlot<BiomeId, ArchetypeId>>(cellSize);

    const registerSlot = (slot: SpawnSlot<BiomeId, ArchetypeId>) => {
        slots.push(slot);
        slotById.set(slot.slotId, slot);
        const r = Math.max(slot.clearanceRadius, slot.footprintRadius);
        allSlotsGrid.insertAABB(slot, slot.position[0] - r, slot.position[2] - r, slot.position[0] + r, slot.position[2] + r);
        if (slot.initialActive) {
            activeSlotsGrid.insertAABB(slot, slot.position[0] - r, slot.position[2] - r, slot.position[0] + r, slot.position[2] + r);
        }
    };

    const clearsStaticWorld = (
        x: number,
        z: number,
        footR: number,
        lotSetback: number,
        hostCorridorId: CorridorId | null,
        corridorSetback: number,
    ): boolean => {
        // Check static exclusion polygons
        for (const poly of staticExclusions) {
            if (pointToPolygonSignedDist2(x, z, poly) < footR) return false;
        }
        // Check zoned lots
        const lotReach = footR + lotSetback;
        const nearLots = lotGrid.queryAABB(x - lotReach, z - lotReach, x + lotReach, z + lotReach);
        for (const item of nearLots) {
            if (pointToPolygonSignedDist2(x, z, item.lot.lotPolygon) < lotReach) return false;
        }
        // Check corridors
        if (corridorSetback > -Infinity) {
            for (const [cid, corr] of corridors) {
                if (cid === hostCorridorId) continue;
                if (corr.distanceToEdge(x, z) < footR + corridorSetback) return false;
            }
        }
        return true;
    };

    const maxGlobalClearance = Math.max(
        4,
        ...(schema.archetypes ?? []).map(a => a.clearanceRadius * (a.grounding.scaleRange?.[1] ?? 1)),
    );

    const clearsActiveSlots = (x: number, z: number, clearR: number): boolean => {
        const reach = clearR + maxGlobalClearance;
        const near = activeSlotsGrid.queryAABB(x - reach, z - reach, x + reach, z + reach);
        for (const other of near) {
            const dx = x - other.position[0], dz = z - other.position[2];
            const minD = clearR + other.clearanceRadius;
            if (dx * dx + dz * dz < minD * minD) return false;
        }
        return true;
    };

    const archetypes = schema.archetypes ?? [];
    for (const arch of archetypes) {
        if (!(arch.clearanceRadius >= 0) || !Number.isFinite(arch.clearanceRadius)) {
            throw new RangeError(`Invalid clearanceRadius on archetype "${arch.archetype}"`);
        }
        const rng = createMulberry32(deriveSeed(schema.seed, `arch:${arch.archetype}`));
        const scaleMin = arch.grounding.scaleRange?.[0] ?? 1;
        const scaleMax = arch.grounding.scaleRange?.[1] ?? 1;
        if (!(scaleMin > 0) || scaleMax < scaleMin || !Number.isFinite(scaleMin) || !Number.isFinite(scaleMax)) {
            throw new RangeError(`Invalid scaleRange on archetype "${arch.archetype}"`);
        }

        const anchorGrid = new SpatialGrid<{ x: number; z: number; active: boolean }>(cellSize);

        interface RawCandidate {
            x: number;
            z: number;
            yawRad: number;
            corridorY?: number;
            biome?: BiomeId;
        }
        const candidates: RawCandidate[] = [];

        if (arch.placement.mode === "wilderness") {
            const minSpacing = arch.placement.minSpacing;
            if (!(minSpacing > 0) || !Number.isFinite(minSpacing)) {
                throw new RangeError(`Invalid minSpacing on archetype "${arch.archetype}"`);
            }
            const step = Math.max(terrain.spacing, Math.min(minSpacing * 0.65, Math.min(bounds.width, bounds.depth) / 6));
            const cols = Math.max(1, Math.floor(bounds.width / step));
            const rows = Math.max(1, Math.floor(bounds.depth / step));
            const cellW = bounds.width / cols;
            const cellD = bounds.depth / rows;
            for (let r = 0; r < rows; r++) {
                for (let c = 0; c < cols; c++) {
                    candidates.push({
                        x: bounds.minX + (c + rng()) * cellW,
                        z: bounds.minZ + (r + rng()) * cellD,
                        yawRad: rng() * Math.PI * 2,
                    });
                }
            }
        } else {
            const p = arch.placement;
            if (!(p.minSpacing > 0) || !Number.isFinite(p.minSpacing) || p.edgeBand[1] < p.edgeBand[0]) {
                throw new RangeError(`Invalid corridor placement on archetype "${arch.archetype}"`);
            }
            const host = corridors.get(p.corridor);
            if (!host) continue;
            const step = Math.max(1, p.minSpacing * 0.5);
            const jClear = p.junctionClearance ?? 6;

            for (const seg of host.segments) {
                if (!(seg.length > 0)) continue;
                const steps = Math.max(1, Math.floor(seg.length / step));
                const ds = seg.length / steps;
                for (const sideSign of [1, -1] as const) {
                    for (let i = 0; i < steps; i++) {
                        const s = clamp((i + rng()) * ds, 0, seg.length);
                        const sec = seg.at(s);
                        if (nearJunction(host, seg, s, sec.pos[0], sec.pos[2], jClear)) continue;
                        const edges = sampleEdges(seg, sec);
                        const edgePt = sideSign > 0 ? edges[1] : edges[0];
                        const outward = p.edgeBand[0] + rng() * (p.edgeBand[1] - p.edgeBand[0]);
                        const ox = sec.left[0] * sideSign;
                        const oz = sec.left[2] * sideSign;
                        const cx = edgePt[0] + ox * outward;
                        const cz = edgePt[2] + oz * outward;

                        let yawRad: number;
                        switch (p.facing ?? "random") {
                            case "along":
                                yawRad = Math.atan2(sec.tangent[0] * sideSign, sec.tangent[2] * sideSign);
                                break;
                            case "toward":
                                yawRad = Math.atan2(-ox, -oz);
                                break;
                            case "away":
                                yawRad = Math.atan2(ox, oz);
                                break;
                            default:
                                yawRad = rng() * Math.PI * 2;
                                break;
                        }
                        candidates.push({ x: cx, z: cz, yawRad, corridorY: sec.pos[1] });
                    }
                }
            }
        }

        shuffleInPlace(candidates, rng);

        // Compute per-biome target active & total (active + reserve) anchor budgets.
        const areaHectares = (bounds.width * bounds.depth) / 10_000;
        let corridorHectoMeters = 0;
        if (arch.placement.mode === "corridor") {
            const host = corridors.get(arch.placement.corridor);
            if (host) {
                for (const seg of host.segments) corridorHectoMeters += seg.length / 100;
            }
        }

        const biomeCandCounts = new Map<BiomeId, number>();
        let inBoundsCandCount = 0;
        for (const cand of candidates) {
            if (cand.x < bounds.minX || cand.x > bounds.maxX || cand.z < bounds.minZ || cand.z > bounds.maxZ) {
                continue;
            }
            cand.biome = sampleBiome(cand.x, cand.z);
            biomeCandCounts.set(cand.biome, (biomeCandCounts.get(cand.biome) ?? 0) + 1);
            inBoundsCandCount++;
        }

        const biomeBudgets = new Map<BiomeId, { activeTarget: number; totalTarget: number; activeCount: number; totalCount: number; rule: BiomeSpawnRule }>();
        const sortedBiomes = (Object.entries(arch.biomes) as [BiomeId, BiomeSpawnRule | undefined][])
            .sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0));
        for (const [bId, rule] of sortedBiomes) {
            if (!rule || !(rule.density > 0)) continue;
            const totalMeasure = arch.placement.mode === "wilderness" ? areaHectares : corridorHectoMeters;
            const share = inBoundsCandCount > 0 ? (biomeCandCounts.get(bId) ?? 0) / inBoundsCandCount : 0;
            const unitMeasure = totalMeasure * share;
            const expected = rule.density * unitMeasure;
            const baseCount = Math.floor(expected) + (rng() < expected - Math.floor(expected) ? 1 : 0);
            const activeTarget = rule.maxActive !== undefined ? Math.min(rule.maxActive, baseCount) : baseCount;
            const mult = Math.max(1, rule.reserveMultiplier ?? 2.5);
            const totalTarget = Math.max(activeTarget, Math.ceil(activeTarget * mult));
            biomeBudgets.set(bId, { activeTarget, totalTarget, activeCount: 0, totalCount: 0, rule });
        }

        let clusterSeq = 0;
        for (const cand of candidates) {
            const biome = cand.biome;
            if (biome === undefined) continue;
            const budget = biomeBudgets.get(biome);
            if (!budget || budget.totalCount >= budget.totalTarget) continue;

            const { rule } = budget;
            const surfHit = terrainSurface(terrain, cand.x, cand.z);
            if (!acceptsSurface(rule, surfHit)) continue;
            if (arch.placement.mode === "corridor" && arch.placement.heightAboveCorridor && cand.corridorY !== undefined) {
                const relY = surfHit.height - cand.corridorY;
                if (relY < arch.placement.heightAboveCorridor[0] || relY > arch.placement.heightAboveCorridor[1]) {
                    continue;
                }
            }

            const scale = scaleMin + rng() * (scaleMax - scaleMin);
            const footR = arch.grounding.baseRadius * scale;
            const clearR = arch.clearanceRadius * scale;
            const minSpacing = arch.placement.minSpacing;

            const wantActive = budget.activeCount < budget.activeTarget;
            // Enforce minSpacing against active anchors for active slots, and 0.65 * minSpacing among reserve anchors.
            const spacingReq = wantActive ? minSpacing : minSpacing * 0.65;
            const nearSame = anchorGrid.queryAABB(cand.x - minSpacing, cand.z - minSpacing, cand.x + minSpacing, cand.z + minSpacing);
            let tooCloseSame = false;
            for (const other of nearSame) {
                const req = wantActive && other.active ? minSpacing : spacingReq;
                const dx = cand.x - other.x, dz = cand.z - other.z;
                if (dx * dx + dz * dz < req * req) {
                    tooCloseSame = true;
                    break;
                }
            }
            if (tooCloseSame) continue;

            const lotSetback = arch.placement.lotSetback ?? (arch.placement.mode === "wilderness" ? 2 : 1.5);
            const hostCorr = arch.placement.mode === "corridor" ? arch.placement.corridor : null;
            const corrSetback = arch.placement.mode === "wilderness"
                ? (arch.placement.corridorSetback ?? 4)
                : (arch.placement.otherCorridorSetback ?? 2);

            if (!clearsStaticWorld(cand.x, cand.z, footR, lotSetback, hostCorr, corrSetback)) {
                continue;
            }
            // If corridor mode has positive edgeBand, ensure anchor footprint clears both edgeBand[0] and footR.
            if (arch.placement.mode === "corridor" && arch.placement.edgeBand[0] >= 0) {
                const host = corridors.get(arch.placement.corridor)!;
                if (host.distanceToEdge(cand.x, cand.z) < Math.max(arch.placement.edgeBand[0], footR) - 1e-4) {
                    continue;
                }
            }

            const isActive = wantActive && clearsActiveSlots(cand.x, cand.z, clearR);
            if (wantActive && !isActive && budget.totalCount - budget.activeCount >= budget.totalTarget - budget.activeTarget) {
                continue;
            }

            const grounded = groundTerrainPose(terrain, cand.x, cand.z, cand.yawRad, arch.grounding, scale);
            if (!grounded) continue;

            const clusterId = `cluster:${arch.archetype}:${clusterSeq++}`;
            const anchorSlot: SpawnSlot<BiomeId, ArchetypeId> = {
                slotId: `slot:${arch.archetype}:${slots.length}`,
                clusterId,
                archetype: arch.archetype,
                biome,
                initialActive: isActive,
                position: grounded.position,
                quaternion: grounded.quaternion,
                scale,
                clearanceRadius: clearR,
                footprintRadius: footR,
            };
            registerSlot(anchorSlot);
            anchorGrid.insertAABB({ x: cand.x, z: cand.z, active: isActive }, cand.x, cand.z, cand.x, cand.z);

            if (isActive) budget.activeCount++;
            budget.totalCount++;

            // Optional cluster satellites around this anchor
            if (arch.cluster) {
                const [cMin, cMax] = arch.cluster.count;
                const [rMin, rMax] = arch.cluster.radius;
                const satCount = Math.max(0, Math.floor(cMin + rng() * (cMax - cMin + 1)));
                const placedSats: { x: number; z: number; clearR: number }[] = [{ x: cand.x, z: cand.z, clearR }];
                for (let sIdx = 0; sIdx < satCount; sIdx++) {
                    for (let attempt = 0; attempt < 6; attempt++) {
                        const ang = rng() * Math.PI * 2;
                        const rad = rMin + rng() * (rMax - rMin);
                        const sx = cand.x + Math.cos(ang) * rad;
                        const sz = cand.z + Math.sin(ang) * rad;
                        const sScale = scaleMin + rng() * (scaleMax - scaleMin);
                        const sFootR = arch.grounding.baseRadius * sScale;
                        const sClearR = arch.clearanceRadius * sScale;

                        if (placedSats.some(p => (sx - p.x) ** 2 + (sz - p.z) ** 2 < (sClearR + p.clearR) ** 2)) {
                            continue;
                        }
                        if (!clearsStaticWorld(sx, sz, sFootR, lotSetback, hostCorr, corrSetback)) {
                            continue;
                        }
                        if (arch.placement.mode === "corridor" && arch.placement.edgeBand[0] >= 0) {
                            const host = corridors.get(arch.placement.corridor)!;
                            if (host.distanceToEdge(sx, sz) < Math.max(arch.placement.edgeBand[0], sFootR) - 1e-4) {
                                continue;
                            }
                        }
                        if (isActive && !clearsActiveSlots(sx, sz, sClearR)) {
                            continue;
                        }
                        const sGrounded = groundTerrainPose(terrain, sx, sz, rng() * Math.PI * 2, arch.grounding, sScale);
                        if (!sGrounded || sampleBiome(sx, sz) !== biome) continue;
                        if ((rule.slopeRad || rule.elevation) && !acceptsSurface(rule, terrainSurface(terrain, sx, sz))) continue;

                        registerSlot({
                            slotId: `slot:${arch.archetype}:${slots.length}`,
                            clusterId,
                            archetype: arch.archetype,
                            biome,
                            initialActive: isActive,
                            position: sGrounded.position,
                            quaternion: sGrounded.quaternion,
                            scale: sScale,
                            clearanceRadius: sClearR,
                            footprintRadius: sFootR,
                        });
                        placedSats.push({ x: sx, z: sz, clearR: sClearR });
                        break;
                    }
                }
            }
        }
    }

    // =========================================================================
    // Stage 3: Runtime Spatial & Respawn Queries
    // =========================================================================
    function queryLotsInAABB(minX: number, minZ: number, maxX: number, maxZ: number): ZonedLot<BiomeId, ZoneId, CorridorId>[] {
        return lotGrid
            .queryAABB(minX, minZ, maxX, maxZ)
            .filter(item => item.aabb[2] >= minX && item.aabb[0] <= maxX && item.aabb[3] >= minZ && item.aabb[1] <= maxZ)
            .map(item => item.lot);
    }

    function querySlotsInAABB(minX: number, minZ: number, maxX: number, maxZ: number): SpawnSlot<BiomeId, ArchetypeId>[] {
        return allSlotsGrid.queryAABB(minX, minZ, maxX, maxZ).filter((s) => {
            const r = Math.max(s.clearanceRadius, s.footprintRadius);
            return s.position[0] + r >= minX && s.position[0] - r <= maxX && s.position[2] + r >= minZ && s.position[2] - r <= maxZ;
        });
    }

    function checkSlotClearance(
        slot: SpawnSlot<BiomeId, ArchetypeId>,
        activeSlotIds: ReadonlySet<string>,
        exclusions?: DynamicExclusions,
        batchPicked?: readonly SpawnSlot<BiomeId, ArchetypeId>[],
    ): { ok: boolean; reason?: string } {
        if (activeSlotIds.has(slot.slotId)) {
            return { ok: false, reason: "Slot is already active" };
        }
        const x = slot.position[0];
        const z = slot.position[2];

        if (exclusions?.circles) {
            for (const c of exclusions.circles) {
                const minD = slot.clearanceRadius + c.radius;
                if ((x - c.x) * (x - c.x) + (z - c.z) * (z - c.z) < minD * minD) {
                    return { ok: false, reason: "Blocked by dynamic exclusion circle" };
                }
            }
        }
        if (exclusions?.polygons) {
            const margin = exclusions.polygonMargin ?? 0.5;
            for (const poly of exclusions.polygons) {
                if (poly.length >= 3 && pointToPolygonSignedDist2(x, z, poly) < slot.footprintRadius + margin) {
                    return { ok: false, reason: "Blocked by dynamic exclusion footprint" };
                }
            }
        }

        const reach = slot.clearanceRadius + maxGlobalClearance;
        const nearSlots = allSlotsGrid.queryAABB(x - reach, z - reach, x + reach, z + reach);
        for (const other of nearSlots) {
            if (other.slotId === slot.slotId || !activeSlotIds.has(other.slotId)) continue;
            const minD = slot.clearanceRadius + other.clearanceRadius;
            const dx = x - other.position[0], dz = z - other.position[2];
            if (dx * dx + dz * dz < minD * minD) {
                return { ok: false, reason: `Overlaps active slot ${other.slotId}` };
            }
        }
        if (batchPicked) {
            for (const other of batchPicked) {
                const minD = slot.clearanceRadius + other.clearanceRadius;
                const dx = x - other.position[0], dz = z - other.position[2];
                if (dx * dx + dz * dz < minD * minD) {
                    return { ok: false, reason: `Overlaps newly selected slot ${other.slotId}` };
                }
            }
        }
        return { ok: true };
    }

    function canRespawnSlot(
        slotId: string,
        activeSlotIds: ReadonlySet<string>,
        exclusions?: DynamicExclusions,
    ): { ok: boolean; reason?: string } {
        const slot = slotById.get(slotId);
        if (!slot) return { ok: false, reason: "Unknown slotId" };
        return checkSlotClearance(slot, activeSlotIds, exclusions);
    }

    function selectRespawns(
        request: SelectRespawnsRequest<BiomeId, ArchetypeId>,
        exclusions?: DynamicExclusions,
    ): SpawnSlot<BiomeId, ArchetypeId>[] {
        if (!Number.isFinite(request.count) || request.count <= 0) return [];
        const pool = request.bounds
            ? querySlotsInAABB(request.bounds[0], request.bounds[1], request.bounds[2], request.bounds[3])
            : slots.slice();

        const filtered = pool.filter((s) => {
            if (request.archetype !== undefined && s.archetype !== request.archetype) return false;
            if (request.biome !== undefined && s.biome !== request.biome) return false;
            if (request.activeSlotIds.has(s.slotId)) return false;
            return true;
        });

        const rng = createMulberry32(deriveSeed(request.seed, `respawn:${request.archetype ?? "*"}:${request.biome ?? "*"}`));
        shuffleInPlace(filtered, rng);

        const selected: SpawnSlot<BiomeId, ArchetypeId>[] = [];
        for (const cand of filtered) {
            if (checkSlotClearance(cand, request.activeSlotIds, exclusions, selected).ok) {
                selected.push(cand);
                if (selected.length >= request.count) break;
            }
        }
        return selected;
    }

    return {
        lots,
        slots,
        queryLotsInAABB,
        querySlotsInAABB,
        canRespawnSlot,
        selectRespawns,
        groundPoint: (x, z, yawRad, spec, scale = 1) => groundTerrainPose(terrain, x, z, yawRad, spec, scale),
    };
}

/**
 * Pure 20-byte (`5 x Uint32 = 160 bits`) vehicle damage state codec, monotonic plastic bit-ratchet,
 * deterministic roadside salvage wreck generator, dyadic `2^-7 Z^3` (`1/128 m = 7.8125 mm`)
 * Yoshimura origami sheet-metal deformer, and post-crumple barycentric decal refitter.
 *
 * Frame convention: Right-handed SI meters (`+X` left, `+Y` up, `+Z` forward, `[1, 1, 1]` scale).
 * Zero React/DOM dependencies so Koota ECS, WebWorkers, Cloudflare Durable Objects, and R3F share one kernel.
 */

export const VEHICLE_DAMAGE_BYTE_LENGTH = 20;
export const DYADIC_MESH_STEPS_PER_M = 128; // 2^7
export const DYADIC_MESH_QUANTUM_M = 1 / DYADIC_MESH_STEPS_PER_M; // 0.0078125 m (exact IEEE-754 float)
export const DYADIC_ZONE_STEPS_PER_M = 32; // 2^5
export const DYADIC_ZONE_QUANTUM_M = 1 / DYADIC_ZONE_STEPS_PER_M; // 0.03125 m (max 15 * 31.25 mm = 0.46875 m)

/**
 * Flat 20-byte (`5 x uint32`) vehicle damage state matching Koota SoA `trait({ w0: 0, w1: 0, w2: 0, w3: 0, w4: 0 })`.
 *
 * Bit layout (`160` bits):
 * - `w0`: 8 lower-hull crumple zones (`4 bits x 8`, `q in 0..15`):
 *   `[RearR:4][RearL:4][SideRR:4][SideRL:4][SideFR:4][SideFL:4][FrontR:4][FrontL:4]`
 * - `w1`: `[31:16]` 4 roof/pillar crumple zones (`[RoofRR:4][RoofRL:4][RoofFR:4][RoofFL:4]`)
 *         `[15:0]`  8 glass pane 2-bit states (`0=intact, 1=web1, 2=web2, 3=shattered`):
 *         `[QtrR:2][QtrL:2][DRR:2][DRL:2][DFR:2][DFL:2][Backlight:2][Windshield:2]`
 * - `w2`: `[31:8]`  24-bit detached/unbolted part mask
 *         `[7:0]`   8-bit deterministic origami & Voronoi fracture seed
 * - `w3`: `[31:0]`  4 packed 8-bit principal impact direction codes (`[DirRight:8][DirLeft:8][DirRear:8][DirFront:8]`)
 * - `w4`: `[31:16]` 4 wheel condition nibbles (`[WhlRR:4][WhlRL:4][WhlFR:4][WhlFL:4]`, `0=pristine, 1..14=bent/flat, 15=missing`)
 *         `[15:12]` engine health (`0..15`)
 *         `[11:8]`  radiator health (`0..15`)
 *         `[7:4]`   rust/scorch patina (`0..15`)
 *         `[3:0]`   wreck flags / unlatched door nibble (`0..15`)
 */
export interface VehicleDamageWords {
    readonly w0: number;
    readonly w1: number;
    readonly w2: number;
    readonly w3: number;
    readonly w4: number;
}

export const CRUMPLE_ZONE = {
    FrontL: 0,
    FrontR: 1,
    SideFL: 2,
    SideFR: 3,
    SideRL: 4,
    SideRR: 5,
    RearL: 6,
    RearR: 7,
    RoofFL: 8,
    RoofFR: 9,
    RoofRL: 10,
    RoofRR: 11,
} as const;

export type CrumpleZoneIndex = (typeof CRUMPLE_ZONE)[keyof typeof CRUMPLE_ZONE];

export const GLASS_PANE = {
    Windshield: 0,
    Backlight: 1,
    DoorFL: 2,
    DoorFR: 3,
    DoorRL: 4,
    DoorRR: 5,
    QuarterL: 6,
    QuarterR: 7,
} as const;

export type GlassPaneIndex = (typeof GLASS_PANE)[keyof typeof GLASS_PANE];
export type GlassPaneState = 0 | 1 | 2 | 3;

export const DETACHED_PART_BIT = {
    WheelFL: 0,
    WheelFR: 1,
    WheelRL: 2,
    WheelRR: 3,
    DoorFL: 4,
    DoorFR: 5,
    DoorRL: 6,
    DoorRR: 7,
    WindowFL: 8,
    WindowFR: 9,
    WindowRL: 10,
    WindowRR: 11,
    Hood: 12,
    Tailgate: 13,
    BumperFront: 14,
    BumperRear: 15,
    FenderFL: 16,
    FenderFR: 17,
    MirrorL: 18,
    MirrorR: 19,
    Engine: 20,
    Radiator: 21,
    HeadlightL: 22,
    HeadlightR: 23,
} as const;

export const IMPACT_SECTOR = {
    Front: 0,
    Rear: 1,
    Left: 2,
    Right: 3,
} as const;

export type ImpactSectorIndex = (typeof IMPACT_SECTOR)[keyof typeof IMPACT_SECTOR];

export interface CrumpleZoneAnchor {
    readonly zone: CrumpleZoneIndex;
    readonly sector: ImpactSectorIndex;
    readonly center: readonly [number, number, number];
    readonly radiusM: number;
    readonly crushDir: readonly [number, number, number];
    readonly foldTangent: readonly [number, number, number];
    readonly wavelengthM: number;
}

export interface Aabb3 {
    readonly min: readonly [number, number, number];
    readonly max: readonly [number, number, number];
}

/** Normalized default 12-zone layout for a ~4.5 m x 1.8 m right-handed SI vehicle (`y = 0` at tire crown). */
export const DEFAULT_CRUMPLE_ZONES: readonly CrumpleZoneAnchor[] = Object.freeze([
    { zone: 0, sector: 0, center: [0.58, 0.08, 2.05], radiusM: 1.05, crushDir: [-0.18, -0.05, -0.98], foldTangent: [1, 0, 0], wavelengthM: 0.28 },
    { zone: 1, sector: 0, center: [-0.58, 0.08, 2.05], radiusM: 1.05, crushDir: [0.18, -0.05, -0.98], foldTangent: [1, 0, 0], wavelengthM: 0.28 },
    { zone: 2, sector: 2, center: [0.88, 0.06, 0.52], radiusM: 0.95, crushDir: [-0.98, 0.06, 0.0], foldTangent: [0, 0, 1], wavelengthM: 0.32 },
    { zone: 3, sector: 3, center: [-0.88, 0.06, 0.52], radiusM: 0.95, crushDir: [0.98, 0.06, 0.0], foldTangent: [0, 0, 1], wavelengthM: 0.32 },
    { zone: 4, sector: 2, center: [0.88, 0.08, -0.58], radiusM: 0.95, crushDir: [-0.98, 0.06, 0.0], foldTangent: [0, 0, 1], wavelengthM: 0.32 },
    { zone: 5, sector: 3, center: [-0.88, 0.08, -0.58], radiusM: 0.95, crushDir: [0.98, 0.06, 0.0], foldTangent: [0, 0, 1], wavelengthM: 0.32 },
    { zone: 6, sector: 1, center: [0.58, 0.10, -2.05], radiusM: 1.05, crushDir: [-0.16, 0.05, 0.98], foldTangent: [1, 0, 0], wavelengthM: 0.30 },
    { zone: 7, sector: 1, center: [-0.58, 0.10, -2.05], radiusM: 1.05, crushDir: [0.16, 0.05, 0.98], foldTangent: [1, 0, 0], wavelengthM: 0.30 },
    { zone: 8, sector: 0, center: [0.52, 0.74, 0.38], radiusM: 0.85, crushDir: [-0.22, -0.95, -0.18], foldTangent: [1, 0, 0], wavelengthM: 0.34 },
    { zone: 9, sector: 0, center: [-0.52, 0.74, 0.38], radiusM: 0.85, crushDir: [0.22, -0.95, -0.18], foldTangent: [1, 0, 0], wavelengthM: 0.34 },
    { zone: 10, sector: 1, center: [0.52, 0.74, -0.45], radiusM: 0.85, crushDir: [-0.22, -0.95, 0.18], foldTangent: [1, 0, 0], wavelengthM: 0.34 },
    { zone: 11, sector: 1, center: [-0.52, 0.74, -0.45], radiusM: 0.85, crushDir: [0.22, -0.95, 0.18], foldTangent: [1, 0, 0], wavelengthM: 0.34 },
]);

function clampInt(v: number, lo: number, hi: number): number {
    const n = Math.trunc(v);
    return n < lo ? lo : n > hi ? hi : n;
}

function smoothstep(edge0: number, edge1: number, x: number): number {
    const span = edge1 - edge0;
    if (Math.abs(span) < 1e-9) return x >= edge1 ? 1 : 0;
    const t = Math.min(1, Math.max(0, (x - edge0) / span));
    return t * t * (3 - 2 * t);
}

/** Creates a factory-fresh 20-byte vehicle damage record (`EngHP = 15`, `RadHP = 15`). */
export function createPristineVehicleDamage(seed = 0x5a): VehicleDamageWords {
    return {
        w0: 0,
        w1: 0,
        w2: (seed & 0xff) >>> 0,
        w3: 0,
        w4: ((15 << 12) | (15 << 8)) >>> 0,
    };
}

export function vehicleDamageEquals(a: VehicleDamageWords, b: VehicleDamageWords): boolean {
    return (
        a.w0 >>> 0 === b.w0 >>> 0 &&
        a.w1 >>> 0 === b.w1 >>> 0 &&
        a.w2 >>> 0 === b.w2 >>> 0 &&
        a.w3 >>> 0 === b.w3 >>> 0 &&
        a.w4 >>> 0 === b.w4 >>> 0
    );
}

export function getZoneCrushStep(dmg: VehicleDamageWords, zoneIdx: number): number {
    if (zoneIdx >= 0 && zoneIdx < 8) {
        return ((dmg.w0 >>> (zoneIdx * 4)) & 0x0f) >>> 0;
    }
    if (zoneIdx >= 8 && zoneIdx < 12) {
        return ((dmg.w1 >>> (16 + (zoneIdx - 8) * 4)) & 0x0f) >>> 0;
    }
    return 0;
}

export function setZoneCrushStep(dmg: VehicleDamageWords, zoneIdx: number, step: number): VehicleDamageWords {
    const q = clampInt(step, 0, 15);
    if (zoneIdx >= 0 && zoneIdx < 8) {
        const shift = zoneIdx * 4;
        const mask = ~(0x0f << shift);
        const w0 = ((dmg.w0 & mask) | (q << shift)) >>> 0;
        return w0 === dmg.w0 >>> 0 ? dmg : { ...dmg, w0 };
    }
    if (zoneIdx >= 8 && zoneIdx < 12) {
        const shift = 16 + (zoneIdx - 8) * 4;
        const mask = ~(0x0f << shift);
        const w1 = ((dmg.w1 & mask) | (q << shift)) >>> 0;
        return w1 === dmg.w1 >>> 0 ? dmg : { ...dmg, w1 };
    }
    return dmg;
}

export function getGlassPaneState(dmg: VehicleDamageWords, paneIdx: GlassPaneIndex): GlassPaneState {
    const shift = clampInt(paneIdx, 0, 7) * 2;
    return (((dmg.w1 >>> shift) & 0x03) >>> 0) as GlassPaneState;
}

export function setGlassPaneState(
    dmg: VehicleDamageWords,
    paneIdx: GlassPaneIndex,
    state: GlassPaneState,
): VehicleDamageWords {
    const shift = clampInt(paneIdx, 0, 7) * 2;
    const s = clampInt(state, 0, 3);
    const mask = ~(0x03 << shift);
    const w1 = ((dmg.w1 & mask) | (s << shift)) >>> 0;
    return w1 === dmg.w1 >>> 0 ? dmg : { ...dmg, w1 };
}

export function getFractureSeed(dmg: VehicleDamageWords): number {
    return (dmg.w2 & 0xff) >>> 0;
}

export function isPartDetachedBit(dmg: VehicleDamageWords, partBit: number): boolean {
    if (partBit < 0 || partBit >= 24) return false;
    return ((dmg.w2 >>> (8 + partBit)) & 1) === 1;
}

export function setPartDetachedBit(dmg: VehicleDamageWords, partBit: number, detached: boolean): VehicleDamageWords {
    if (partBit < 0 || partBit >= 24) return dmg;
    const bit = 1 << (8 + partBit);
    const w2 = (detached ? dmg.w2 | bit : dmg.w2 & ~bit) >>> 0;
    return w2 === dmg.w2 >>> 0 ? dmg : { ...dmg, w2 };
}

export function getWheelConditionNibble(dmg: VehicleDamageWords, wheelIdx: 0 | 1 | 2 | 3): number {
    const shift = 16 + wheelIdx * 4;
    return ((dmg.w4 >>> shift) & 0x0f) >>> 0;
}

export function setWheelConditionNibble(
    dmg: VehicleDamageWords,
    wheelIdx: 0 | 1 | 2 | 3,
    nibble: number,
): VehicleDamageWords {
    const shift = 16 + wheelIdx * 4;
    const q = clampInt(nibble, 0, 15);
    const mask = ~(0x0f << shift);
    let w4 = ((dmg.w4 & mask) | (q << shift)) >>> 0;
    let w2 = dmg.w2 >>> 0;
    const wheelBit = 1 << (8 + wheelIdx);
    w2 = (q === 15 ? w2 | wheelBit : w2 & ~wheelBit) >>> 0;
    return w4 === dmg.w4 >>> 0 && w2 === dmg.w2 >>> 0 ? dmg : { ...dmg, w2, w4 };
}

export function getEngineHealthNibble(dmg: VehicleDamageWords): number {
    return ((dmg.w4 >>> 12) & 0x0f) >>> 0;
}

export function getRadiatorHealthNibble(dmg: VehicleDamageWords): number {
    return ((dmg.w4 >>> 8) & 0x0f) >>> 0;
}

/** Packs a 3D inward impact direction into 8 bits (`5` bits azimuth `[0..31]`, `3` bits elevation `[0..7]`). */
export function packDirectionByte(dx: number, dy: number, dz: number): number {
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-8) return 0;
    const nx = dx / len;
    const ny = Math.min(1, Math.max(-1, dy / len));
    const nz = dz / len;
    const az = (Math.atan2(nx, nz) + Math.PI) / (2 * Math.PI); // [0, 1]
    const el = (Math.asin(ny) + Math.PI * 0.5) / Math.PI; // [0, 1]
    const az5 = clampInt(Math.round(az * 31) % 32, 0, 31);
    const el3 = clampInt(Math.round(el * 7), 0, 7);
    return ((el3 << 5) | az5) & 0xff;
}

export function unpackDirectionByte(byte: number, out: [number, number, number] = [0, 0, 0]): [number, number, number] {
    const b = byte & 0xff;
    const az5 = b & 0x1f;
    const el3 = (b >>> 5) & 0x07;
    const az = (az5 / 31) * 2 * Math.PI - Math.PI;
    const el = (el3 / 7) * Math.PI - Math.PI * 0.5;
    const cosEl = Math.cos(el);
    out[0] = Math.sin(az) * cosEl;
    out[1] = Math.sin(el);
    out[2] = Math.cos(az) * cosEl;
    return out;
}

/** Packs `VehicleDamageWords` into an exact 20-byte little-endian buffer for PartyServer / DO SQLite. */
export function packVehicleDamageBytes(
    dmg: VehicleDamageWords,
    out: Uint8Array = new Uint8Array(VEHICLE_DAMAGE_BYTE_LENGTH),
    byteOffset = 0,
): Uint8Array {
    if (out.byteLength - byteOffset < VEHICLE_DAMAGE_BYTE_LENGTH) {
        throw new RangeError(`packVehicleDamageBytes requires ${VEHICLE_DAMAGE_BYTE_LENGTH} bytes`);
    }
    const dv = new DataView(out.buffer, out.byteOffset + byteOffset, VEHICLE_DAMAGE_BYTE_LENGTH);
    dv.setUint32(0, dmg.w0 >>> 0, true);
    dv.setUint32(4, dmg.w1 >>> 0, true);
    dv.setUint32(8, dmg.w2 >>> 0, true);
    dv.setUint32(12, dmg.w3 >>> 0, true);
    dv.setUint32(16, dmg.w4 >>> 0, true);
    return out;
}

/** Unpacks an exact 20-byte little-endian buffer back into `VehicleDamageWords`. */
export function unpackVehicleDamageBytes(view: ArrayBufferView, byteOffset = 0): VehicleDamageWords {
    if (view.byteLength - byteOffset < VEHICLE_DAMAGE_BYTE_LENGTH) {
        throw new RangeError(`unpackVehicleDamageBytes requires ${VEHICLE_DAMAGE_BYTE_LENGTH} bytes`);
    }
    const dv = new DataView(view.buffer, view.byteOffset + byteOffset, VEHICLE_DAMAGE_BYTE_LENGTH);
    return {
        w0: dv.getUint32(0, true),
        w1: dv.getUint32(4, true),
        w2: dv.getUint32(8, true),
        w3: dv.getUint32(12, true),
        w4: dv.getUint32(16, true),
    };
}

/**
 * Pure monotonic plastic bit-ratchet safe to execute inside Rapier's `onContactForce` callback.
 * Returns the exact `prev` reference when no bit changes (`next === prev`), enabling O(1) dirty-tag gating.
 */
export function ratchetVehicleImpact(
    prev: VehicleDamageWords,
    hitLocalPos: readonly [number, number, number],
    hitInwardNormal: readonly [number, number, number],
    impulseNs: number,
    options: {
        readonly zones?: readonly CrumpleZoneAnchor[];
        readonly yieldImpulseNs?: number;
        readonly quantumImpulseNs?: number;
    } = {},
): VehicleDamageWords {
    const yieldImpulse = options.yieldImpulseNs ?? 950;
    const quantumImpulse = Math.max(1, options.quantumImpulseNs ?? 750);
    if (!(impulseNs > yieldImpulse)) return prev;

    const zones = options.zones ?? DEFAULT_CRUMPLE_ZONES;
    const nLen = Math.hypot(hitInwardNormal[0], hitInwardNormal[1], hitInwardNormal[2]);
    const nx = nLen > 1e-8 ? hitInwardNormal[0] / nLen : 0;
    const ny = nLen > 1e-8 ? hitInwardNormal[1] / nLen : 0;
    const nz = nLen > 1e-8 ? hitInwardNormal[2] / nLen : -1;

    let w0 = prev.w0 >>> 0;
    let w1 = prev.w1 >>> 0;
    let w3 = prev.w3 >>> 0;
    let w4 = prev.w4 >>> 0;
    let changed = false;

    for (let i = 0; i < zones.length; i++) {
        const z = zones[i]!;
        const dx = hitLocalPos[0] - z.center[0];
        const dy = hitLocalPos[1] - z.center[1];
        const dz = hitLocalPos[2] - z.center[2];
        const dist = Math.hypot(dx, dy, dz);
        const spatialWeight = smoothstep(z.radiusM * 1.35, 0, dist);
        if (spatialWeight <= 0.02) continue;

        const dirAlign = Math.max(0.15, nx * z.crushDir[0] + ny * z.crushDir[1] + nz * z.crushDir[2]);
        const effImpulse = impulseNs * spatialWeight * dirAlign;
        if (effImpulse <= yieldImpulse) continue;

        const deltaSteps = Math.floor((effImpulse - yieldImpulse) / quantumImpulse) + 1;
        if (deltaSteps <= 0) continue;

        const curQ = z.zone < 8 ? (w0 >>> (z.zone * 4)) & 0x0f : (w1 >>> (16 + (z.zone - 8) * 4)) & 0x0f;
        const nextQ = Math.min(15, Math.max(curQ, curQ + deltaSteps));
        if (nextQ > curQ) {
            if (z.zone < 8) {
                const shift = z.zone * 4;
                w0 = ((w0 & ~(0x0f << shift)) | (nextQ << shift)) >>> 0;
            } else {
                const shift = 16 + (z.zone - 8) * 4;
                w1 = ((w1 & ~(0x0f << shift)) | (nextQ << shift)) >>> 0;
            }
            const dirShift = z.sector * 8;
            const packedDir = packDirectionByte(nx, ny, nz);
            w3 = ((w3 & ~(0xff << dirShift)) | (packedDir << dirShift)) >>> 0;
            changed = true;

            // Front impact degrades radiator then engine health monotonically
            if ((z.zone === 0 || z.zone === 1) && nextQ >= 4) {
                const curRad = (w4 >>> 8) & 0x0f;
                const nextRad = Math.max(0, Math.min(curRad, 15 - nextQ));
                const curEng = (w4 >>> 12) & 0x0f;
                const nextEng = nextQ >= 7 ? Math.max(0, Math.min(curEng, 17 - nextQ)) : curEng;
                w4 = ((w4 & ~0xff00) | (nextEng << 12) | (nextRad << 8)) >>> 0;
            }
            // Heavy side/roof impact pops adjacent door latch flag in w4[3:0]
            if (nextQ >= 3 && z.zone >= 2 && z.zone <= 5) {
                const doorFlagBit = 1 << (z.zone - 2);
                w4 = (w4 | doorFlagBit) >>> 0;
            }
        }
    }

    if (!changed) return prev;
    return { w0, w1, w2: prev.w2 >>> 0, w3, w4 };
}

/**
 * Advances a glass pane (`0=intact -> 1=web1 -> 2=web2 -> 3=shattered` for laminated windshield;
 * `0 -> 3` instant shatter for tempered panes at `energyJoules >= 45`).
 */
export function ratchetGlassHit(
    prev: VehicleDamageWords,
    paneIdx: GlassPaneIndex,
    energyJoules: number,
    laminated = paneIdx === GLASS_PANE.Windshield,
): VehicleDamageWords {
    const cur = getGlassPaneState(prev, paneIdx);
    if (cur === 3) return prev;
    if (laminated) {
        if (energyJoules < 15) return prev;
        const jump = energyJoules >= 180 ? 3 : energyJoules >= 95 ? 2 : 1;
        const next = Math.min(3, cur + jump) as GlassPaneState;
        return setGlassPaneState(prev, paneIdx, next);
    }
    if (energyJoules < 45) return prev;
    return setGlassPaneState(prev, paneIdx, 3);
}

/** Decrements a crumple zone by `steps` integer ticks (e.g., Robo-Builder body hammer / repair torch). */
export function repairVehicleZoneStep(prev: VehicleDamageWords, zoneIdx: number, steps = 1): VehicleDamageWords {
    const cur = getZoneCrushStep(prev, zoneIdx);
    if (cur === 0 || steps <= 0) return prev;
    return setZoneCrushStep(prev, zoneIdx, Math.max(0, cur - Math.trunc(steps)));
}

/**
 * Deterministically rolls a 20-byte roadside salvage/junk wreck state from `seed`
 * (2..4 crumpled zones, cracked/shattered glass, 1..2 bent or missing wheels, weathered patina).
 */
export function rollDeterministicJunkWreck(seed: number): VehicleDamageWords {
    let s = (seed >>> 0) || 0x9e3779b9;
    const nextRand = (): number => {
        s ^= s << 13;
        s ^= s >>> 17;
        s ^= s << 5;
        return s >>> 0;
    };

    let dmg = createPristineVehicleDamage(nextRand() & 0xff);
    const zoneCount = 2 + (nextRand() % 3); // 2..4 zones
    for (let i = 0; i < zoneCount; i++) {
        const z = nextRand() % 12;
        const q = 3 + (nextRand() % 9); // 3..11
        dmg = setZoneCrushStep(dmg, z, Math.max(getZoneCrushStep(dmg, z), q));
    }

    const glassHits = 2 + (nextRand() % 5);
    for (let i = 0; i < glassHits; i++) {
        const pane = (nextRand() % 8) as GlassPaneIndex;
        const st = (pane === GLASS_PANE.Windshield ? 1 + (nextRand() % 3) : 3) as GlassPaneState;
        dmg = setGlassPaneState(dmg, pane, st);
    }

    const badWheels = 1 + (nextRand() % 2);
    for (let i = 0; i < badWheels; i++) {
        const wIdx = (nextRand() % 4) as 0 | 1 | 2 | 3;
        const missing = (nextRand() & 1) === 1;
        dmg = setWheelConditionNibble(dmg, wIdx, missing ? 15 : 4 + (nextRand() % 7));
    }

    const engHp = 2 + (nextRand() % 8);
    const radHp = 1 + (nextRand() % 7);
    const patina = 6 + (nextRand() % 10);
    const w4 = ((dmg.w4 & 0xffff000f) | (engHp << 12) | (radHp << 8) | (patina << 4)) >>> 0;
    return { ...dmg, w4 };
}

/** Exact IEEE-754 dyadic `2^-7 m` (`7.8125 mm`) quantizer (`0` mantissa drift across shared seam vertices). */
export function snapToDyadicMeshGrid(meters: number): number {
    return Math.round(meters * DYADIC_MESH_STEPS_PER_M) * DYADIC_MESH_QUANTUM_M;
}

/** Piecewise-linear triangle wave `Lambda(x) = 2 * |x - floor(x + 0.5)| - 0.5` in `[-0.5, +0.5]`. */
export function yoshimuraTriangleWave(x: number): number {
    return 2 * Math.abs(x - Math.floor(x + 0.5)) - 0.5;
}

function phaseFromSeed(seed: number, zone: number): number {
    const h = Math.imul((seed & 0xff) ^ Math.imul(zone + 1, 0x45d9f3b), 0x27d4eb2d) >>> 0;
    return (h & 0x3ff) / 1024;
}

function clampOutsideCabinBox(
    x: number,
    y: number,
    z: number,
    box: Aabb3,
    out: [number, number, number],
): void {
    out[0] = x;
    out[1] = y;
    out[2] = z;
    if (
        x <= box.min[0] || x >= box.max[0] ||
        y <= box.min[1] || y >= box.max[1] ||
        z <= box.min[2] || z >= box.max[2]
    ) {
        return;
    }
    const dxMin = x - box.min[0];
    const dxMax = box.max[0] - x;
    const dyMin = y - box.min[1];
    const dyMax = box.max[1] - y;
    const dzMin = z - box.min[2];
    const dzMax = box.max[2] - z;
    const minPen = Math.min(dxMin, dxMax, dyMin, dyMax, dzMin, dzMax);
    if (minPen === dxMin) out[0] = box.min[0];
    else if (minPen === dxMax) out[0] = box.max[0];
    else if (minPen === dyMin) out[1] = box.min[1];
    else if (minPen === dyMax) out[1] = box.max[1];
    else if (minPen === dzMin) out[2] = box.min[2];
    else out[2] = box.max[2];
}

const _clampedPt: [number, number, number] = [0, 0, 0];

/**
 * Deforms `restPositions` into `outPositions` on the exact `2^-7 Z^3` (`7.8125 mm`) dyadic lattice.
 *
 * Displacement is evaluated strictly from rest position `v0` (computing radial outward normal from `v0`
 * rather than per-face split normals) so flat-shaded CAD panels with duplicated edge vertices stay
 * 100% welded and crack-free across folded creases.
 *
 * Returns the number of vertices displaced from rest.
 */
export function deformMeshPositionsDyadic(
    restPositions: Float32Array,
    outPositions: Float32Array,
    dmg: VehicleDamageWords,
    options: {
        readonly zones?: readonly CrumpleZoneAnchor[];
        readonly cabinSafeBox?: Aabb3;
        /** Optional translation offset `[ox, oy, oz]` from mesh-local frame to vehicle rest frame (e.g. door hinge pivot). */
        readonly partPivotInVehicle?: readonly [number, number, number];
    } = {},
): number {
    const zones = options.zones ?? DEFAULT_CRUMPLE_ZONES;
    const pivot = options.partPivotInVehicle ?? [0, 0, 0];
    const safeBox = options.cabinSafeBox;
    const seed = getFractureSeed(dmg);
    const vertCount = Math.floor(Math.min(restPositions.length, outPositions.length) / 3);

    if ((dmg.w0 >>> 0) === 0 && ((dmg.w1 >>> 16) & 0xffff) === 0) {
        if (outPositions !== restPositions) {
            outPositions.set(restPositions.subarray(0, vertCount * 3));
        }
        return 0;
    }

    let movedCount = 0;
    for (let i = 0; i < vertCount; i++) {
        const idx = i * 3;
        const lx0 = restPositions[idx]!;
        const ly0 = restPositions[idx + 1]!;
        const lz0 = restPositions[idx + 2]!;
        const vx0 = lx0 + pivot[0];
        const vy0 = ly0 + pivot[1];
        const vz0 = lz0 + pivot[2];

        // Continuous spatial outward unit vector (guarantees split flat-shaded vertices share identical fold displacement)
        const rLen = Math.hypot(vx0, vy0 + 0.25, vz0 * 0.45);
        const onx = rLen > 1e-6 ? vx0 / rLen : 0;
        const ony = rLen > 1e-6 ? (vy0 + 0.25) / rLen : 1;
        const onz = rLen > 1e-6 ? (vz0 * 0.45) / rLen : 0;

        let dx = 0;
        let dy = 0;
        let dz = 0;
        let touched = false;

        for (let zi = 0; zi < zones.length; zi++) {
            const z = zones[zi]!;
            const q = getZoneCrushStep(dmg, z.zone);
            if (q === 0) continue;

            const rx = vx0 - z.center[0];
            const ry = vy0 - z.center[1];
            const rz = vz0 - z.center[2];
            const dist = Math.hypot(rx, ry, rz);
            const w = smoothstep(z.radiusM, 0, dist);
            if (w <= 1e-5) continue;

            touched = true;
            const crushDepth = q * DYADIC_ZONE_QUANTUM_M;
            dx += w * crushDepth * z.crushDir[0];
            dy += w * crushDepth * z.crushDir[1];
            dz += w * crushDepth * z.crushDir[2];

            const sPar = rx * z.crushDir[0] + ry * z.crushDir[1] + rz * z.crushDir[2];
            const sPerp = rx * z.foldTangent[0] + ry * z.foldTangent[1] + rz * z.foldTangent[2];
            const wave =
                yoshimuraTriangleWave(sPar / z.wavelengthM + phaseFromSeed(seed, z.zone)) *
                yoshimuraTriangleWave(sPerp / (1.6 * z.wavelengthM));
            const foldAmp = w * (0.28 * crushDepth) * wave;
            dx += foldAmp * onx;
            dy += foldAmp * ony;
            dz += foldAmp * onz;
        }

        if (!touched) {
            outPositions[idx] = lx0;
            outPositions[idx + 1] = ly0;
            outPositions[idx + 2] = lz0;
            continue;
        }

        let wx = vx0 + dx;
        let wy = vy0 + dy;
        let wz = vz0 + dz;
        if (safeBox) {
            clampOutsideCabinBox(wx, wy, wz, safeBox, _clampedPt);
            wx = _clampedPt[0];
            wy = _clampedPt[1];
            wz = _clampedPt[2];
        }

        const sx = snapToDyadicMeshGrid(wx) - pivot[0];
        const sy = snapToDyadicMeshGrid(wy) - pivot[1];
        const sz = snapToDyadicMeshGrid(wz) - pivot[2];
        outPositions[idx] = sx;
        outPositions[idx + 1] = sy;
        outPositions[idx + 2] = sz;
        if (Math.abs(sx - lx0) > 1e-7 || Math.abs(sy - ly0) > 1e-7 || Math.abs(sz - lz0) > 1e-7) {
            movedCount++;
        }
    }
    return movedCount;
}

/**
 * Re-projects barycentrically anchored decal vertices `(srcTriIdx, lambda0, lambda1, lambda2)`
 * onto `deformedMeshPositions` and recomputes each source triangle's post-crumple face normal `n'_T`
 * so bullet holes fold cleanly across origami sheet-metal creases without sinking or floating.
 */
export function refitBarycentricDecals(
    deformedMeshPositions: Float32Array,
    meshIndex: ArrayLike<number> | null,
    decalPositions: Float32Array,
    decalNormals: Float32Array | null,
    srcTriIndices: Uint32Array,
    srcBarycentrics: Float32Array,
    activeVertexCount: number,
    normalBiasM = 0.0018,
): void {
    const triCount = meshIndex ? Math.floor(meshIndex.length / 3) : Math.floor(deformedMeshPositions.length / 9);
    const n = Math.min(
        activeVertexCount,
        srcTriIndices.length,
        Math.floor(srcBarycentrics.length / 3),
        Math.floor(decalPositions.length / 3),
    );

    for (let j = 0; j < n; j++) {
        const triIdx = srcTriIndices[j]!;
        if (triIdx >= triCount) continue;

        const i0 = (meshIndex ? meshIndex[triIdx * 3]! : triIdx * 3) * 3;
        const i1 = (meshIndex ? meshIndex[triIdx * 3 + 1]! : triIdx * 3 + 1) * 3;
        const i2 = (meshIndex ? meshIndex[triIdx * 3 + 2]! : triIdx * 3 + 2) * 3;

        const ax = deformedMeshPositions[i0]!, ay = deformedMeshPositions[i0 + 1]!, az = deformedMeshPositions[i0 + 2]!;
        const bx = deformedMeshPositions[i1]!, by = deformedMeshPositions[i1 + 1]!, bz = deformedMeshPositions[i1 + 2]!;
        const cx = deformedMeshPositions[i2]!, cy = deformedMeshPositions[i2 + 1]!, cz = deformedMeshPositions[i2 + 2]!;

        const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
        const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
        let nx = e1y * e2z - e1z * e2y;
        let ny = e1z * e2x - e1x * e2z;
        let nz = e1x * e2y - e1y * e2x;
        const nLen = Math.hypot(nx, ny, nz);
        if (nLen > 1e-11) {
            nx /= nLen;
            ny /= nLen;
            nz /= nLen;
        } else {
            nx = 0;
            ny = 1;
            nz = 0;
        }

        const bOff = j * 3;
        const l0 = srcBarycentrics[bOff]!;
        const l1 = srcBarycentrics[bOff + 1]!;
        const l2 = srcBarycentrics[bOff + 2]!;

        decalPositions[bOff] = l0 * ax + l1 * bx + l2 * cx + normalBiasM * nx;
        decalPositions[bOff + 1] = l0 * ay + l1 * by + l2 * cy + normalBiasM * ny;
        decalPositions[bOff + 2] = l0 * az + l1 * bz + l2 * cz + normalBiasM * nz;

        if (decalNormals && decalNormals.length >= bOff + 3) {
            decalNormals[bOff] = nx;
            decalNormals[bOff + 1] = ny;
            decalNormals[bOff + 2] = nz;
        }
    }
}

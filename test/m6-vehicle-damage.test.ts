import assert from "node:assert/strict";
import { describe, it } from "node:test";
import {
    CRUMPLE_ZONE,
    DYADIC_MESH_QUANTUM_M,
    DYADIC_MESH_STEPS_PER_M,
    GLASS_PANE,
    VEHICLE_DAMAGE_BYTE_LENGTH,
    createPristineVehicleDamage,
    deformMeshPositionsDyadic,
    getEngineHealthNibble,
    getGlassPaneState,
    getRadiatorHealthNibble,
    getWheelConditionNibble,
    getZoneCrushStep,
    isPartDetachedBit,
    packVehicleDamageBytes,
    ratchetGlassHit,
    ratchetVehicleImpact,
    refitBarycentricDecals,
    repairVehicleZoneStep,
    rollDeterministicJunkWreck,
    setWheelConditionNibble,
    unpackVehicleDamageBytes,
    vehicleDamageEquals,
} from "../src/index.js";

describe("20-byte dyadic 2^-7 Z^3 vehicleDamage kernel", () => {
    it("round-trips 20-byte binary packets bit-identically and links wheel nibble 15 to detached mask", () => {
        for (const seed of [1, 42, 1337, 0xdeadbeef]) {
            let wreck = rollDeterministicJunkWreck(seed);
            wreck = setWheelConditionNibble(wreck, 2, 15);
            assert.equal(getWheelConditionNibble(wreck, 2), 15);
            assert.equal(isPartDetachedBit(wreck, 2), true);

            const buf = packVehicleDamageBytes(wreck);
            assert.equal(buf.byteLength, VEHICLE_DAMAGE_BYTE_LENGTH);
            const restored = unpackVehicleDamageBytes(buf);
            assert.equal(vehicleDamageEquals(wreck, restored), true);
        }
    });

    it("enforces monotonic plastic impact ratchet and discrete integer hammer repair", () => {
        const pristine = createPristineVehicleDamage(0x33);
        assert.equal(getEngineHealthNibble(pristine), 15);
        assert.equal(getRadiatorHealthNibble(pristine), 15);

        // Sub-yield bumper tap returns exact same reference (O(1) skip)
        const tap = ratchetVehicleImpact(pristine, [0.55, 0.1, 2.05], [0, 0, -1], 400);
        assert.strictEqual(tap, pristine);

        // Hard front-left slam ratchets FrontL monotonically and degrades radiator
        const hit1 = ratchetVehicleImpact(pristine, [0.55, 0.1, 2.05], [0, 0, -1], 5200);
        const q1 = getZoneCrushStep(hit1, CRUMPLE_ZONE.FrontL);
        assert.ok(q1 >= 4, `expected FrontL crush >= 4, got ${q1}`);
        assert.ok(getRadiatorHealthNibble(hit1) < 15);

        const hit2 = ratchetVehicleImpact(hit1, [0.55, 0.1, 2.05], [0, 0, -1], 2400);
        const q2 = getZoneCrushStep(hit2, CRUMPLE_ZONE.FrontL);
        assert.ok(q2 >= q1, "plastic ratchet must never spring backward on impact");

        // Robo-Builder hammer repair decrements one integer step at a time back to 0
        let repaired = hit2;
        for (let s = 0; s < q2; s++) {
            repaired = repairVehicleZoneStep(repaired, CRUMPLE_ZONE.FrontL, 1);
        }
        assert.equal(getZoneCrushStep(repaired, CRUMPLE_ZONE.FrontL), 0);
    });

    it("stages laminated windshield spiderwebs (0->1->2->3) while shattering tempered side glass in 1 hit", () => {
        let dmg = createPristineVehicleDamage(7);
        dmg = ratchetGlassHit(dmg, GLASS_PANE.Windshield, 35);
        assert.equal(getGlassPaneState(dmg, GLASS_PANE.Windshield), 1);
        dmg = ratchetGlassHit(dmg, GLASS_PANE.Windshield, 40);
        assert.equal(getGlassPaneState(dmg, GLASS_PANE.Windshield), 2);
        dmg = ratchetGlassHit(dmg, GLASS_PANE.Windshield, 120);
        assert.equal(getGlassPaneState(dmg, GLASS_PANE.Windshield), 3);

        dmg = ratchetGlassHit(dmg, GLASS_PANE.DoorFL, 55);
        assert.equal(getGlassPaneState(dmg, GLASS_PANE.DoorFL), 3);
    });

    it("snaps deformed vertices strictly onto 2^-7 Z^3, keeps split flat-shaded seam vertices welded, clamps cabin box, and refits barycentric decals", () => {
        // Two triangles sharing an edge `[0.50, 0.12, 1.95] -> [0.62, 0.12, 1.95]` with duplicated non-indexed vertices
        const rest = new Float32Array([
            0.50, 0.12, 1.95,  0.62, 0.12, 1.95,  0.56, 0.24, 2.02,
            0.62, 0.12, 1.95,  0.50, 0.12, 1.95,  0.56, 0.02, 1.88,
        ]);
        const out = new Float32Array(rest.length);
        const cabinBox = { min: [-0.65, -0.25, -0.60] as const, max: [0.65, 0.85, 1.75] as const };

        const dmg = ratchetVehicleImpact(createPristineVehicleDamage(0x77), [0.56, 0.12, 2.02], [0, 0, -1], 8500);
        const moved = deformMeshPositionsDyadic(rest, out, dmg, { cabinSafeBox: cabinBox });
        assert.ok(moved > 0);

        // 1. Every single deformed coordinate lies strictly on 2^-7 m (`1/128 m`) integer lattice
        for (let i = 0; i < out.length; i++) {
            const ticks = out[i]! * DYADIC_MESH_STEPS_PER_M;
            assert.equal(Math.abs(ticks - Math.round(ticks)), 0, `coord ${out[i]} off 2^-7 m lattice`);
        }

        // 2. Duplicated flat-shaded seam vertices (`v0 == v4` and `v1 == v3`) deform to bit-identical floats (0 cracks)
        assert.equal(out[0], out[12]);
        assert.equal(out[1], out[13]);
        assert.equal(out[2], out[14]);
        assert.equal(out[3], out[9]);
        assert.equal(out[4], out[10]);
        assert.equal(out[5], out[11]);

        // 3. Survival cell invariant: 0 vertices inside `cabinBox` interior
        for (let v = 0; v < out.length; v += 3) {
            const inside =
                out[v]! > cabinBox.min[0] + DYADIC_MESH_QUANTUM_M &&
                out[v]! < cabinBox.max[0] - DYADIC_MESH_QUANTUM_M &&
                out[v + 1]! > cabinBox.min[1] + DYADIC_MESH_QUANTUM_M &&
                out[v + 1]! < cabinBox.max[1] - DYADIC_MESH_QUANTUM_M &&
                out[v + 2]! > cabinBox.min[2] + DYADIC_MESH_QUANTUM_M &&
                out[v + 2]! < cabinBox.max[2] - DYADIC_MESH_QUANTUM_M;
            assert.equal(inside, false, "deformed vertex intruded into cabin survival cell");
        }

        // 4. Barycentric decal refit tracks deformed triangle + updated face normal within 1e-6 m
        const decalPos = new Float32Array(3);
        const decalNrm = new Float32Array(3);
        const srcTri = new Uint32Array([0]);
        const srcBary = new Float32Array([0.25, 0.25, 0.5]);
        refitBarycentricDecals(out, null, decalPos, decalNrm, srcTri, srcBary, 1, 0.002);

        const nMag = Math.hypot(decalNrm[0]!, decalNrm[1]!, decalNrm[2]!);
        assert.ok(Math.abs(nMag - 1) < 1e-6);
        const expectedX = 0.25 * out[0]! + 0.25 * out[3]! + 0.5 * out[6]! + 0.002 * decalNrm[0]!;
        assert.ok(Math.abs(decalPos[0]! - expectedX) < 1e-6);
    });
});

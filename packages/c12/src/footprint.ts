/**
 * Rectangular and multi-room C12 building generators.
 * Static structural shell pieces live in `pieces`; operable aperture leaves (`DoorLeaf`, `WindowLeaf`, etc.)
 * are emitted strictly separately in `apertures` so they never merge into static house `InstancedMesh`es.
 */
import { type ExactVec3, mApply, rotY, vAdd, vec, wrapYaw } from "./rotation.js";
import { MODULE_STEPS, steps } from "./transform.js";
import { type AperturePieceKind, type PieceKind, type PiecePose, type PlacedPiece, worldSockets } from "./pieces.js";

export interface PlacedAperture {
    id: string;
    kind: AperturePieceKind;
    framePieceId: string;
    pose: PiecePose;
}

export interface Building {
    id: string;
    pose: PiecePose;
    width: number;
    depth: number;
    stories: number;
    /** @deprecated Use `stories`. */
    storeys: number;
    stairCellIndex: number | null;
    doorPose: PiecePose;
    /** Static structural shell pieces ONLY (never includes `DoorLeaf` or other operable leaves). */
    pieces: PlacedPiece[];
    /** Separate operable aperture entities (e.g. front `DoorLeaf`) mounted into structural frames. */
    apertures: PlacedAperture[];
}

export interface HouseBlueprintOptions {
    /** Number of stories (default `1`). */
    stories?: number;
    /** Roof style: `"flat"` (`Roof`) or `"gable"` (full-story `RoofSlope` pairs, auto-closed by conditional `RoofSideLeft`/`RoofSideRight` gables for even `width >= 2`; default `"flat"`). */
    roof?: "flat" | "gable";
    /** Place `WindowWall` modules on non-door exterior walls (default `true`). */
    windows?: boolean;
    /** Partition multi-module footprints (`width >= 2` or `depth >= 3`) into rooms connected by interior `Doorway`s (default `true`). */
    partitionRooms?: boolean;
    /** Emit separate `DoorLeaf` (and optional `WindowLeaf`) mounts in `apertures` (default `true`). */
    populateApertures?: boolean;
    /** Emit `WindowLeaf` shutters in `apertures` for generated `WindowWall`s (default `false`). */
    windowShutters?: boolean;
}

const exactKey = (v: ExactVec3): string => `${v.x.a}/${v.x.b}/${v.x.k}|${v.y.a}/${v.y.b}/${v.y.k}|${v.z.a}/${v.z.b}/${v.z.k}`;

/**
 * Build one `w x d` square-module structural building shell at an exact pose, `stories` tall.
 * `pieces` contains only the static structural shell; `apertures` contains the separate front `DoorLeaf`.
 */
export function buildFootprint(id: string, rawPose: PiecePose, w: number, d: number, stories: number): Building {
    if (!Number.isSafeInteger(w) || w < 1 || !Number.isSafeInteger(d) || d < 1 || !Number.isSafeInteger(stories) || stories < 1) {
        throw new RangeError(`buildFootprint: w, d, stories must be positive integers, got ${w}x${d}x${stories}`);
    }
    const yaw = wrapYaw(rawPose.yaw);
    const pose: PiecePose = { pos: rawPose.pos, yaw };
    const pieces: PlacedPiece[] = [];
    const apertures: PlacedAperture[] = [];
    const add = (kind: PieceKind, p: PiecePose): PlacedPiece => {
        const piece: PlacedPiece = { id: `${id}/${kind}${pieces.length}`, kind, pose: p };
        pieces.push(piece);
        return piece;
    };
    const rot = rotY(yaw);
    const cells: PiecePose[] = [];
    for (let i = 0; i < w; i++) {
        for (let j = 0; j < d; j++) {
            const local = vec(steps((2 * i - (w - 1)) * (MODULE_STEPS / 2)), steps(0), steps((2 * j - (d - 1)) * (MODULE_STEPS / 2)));
            cells.push({ pos: vAdd(pose.pos, mApply(rot, local)), yaw });
        }
    }
    const baseEdges = cells.flatMap((c) => worldSockets("FoundationSquare", c).filter((s) => s.kind === "edge"));
    const edgeCounts = new Map<string, number>();
    for (const e of baseEdges)
        edgeCounts.set(exactKey(e.mid), (edgeCounts.get(exactKey(e.mid)) ?? 0) + 1);
    const baseOuter = baseEdges.filter((e) => edgeCounts.get(exactKey(e.mid)) === 1);
    const frontOuter = baseOuter.filter((e) => e.yaw === yaw);
    const doorBase = frontOuter[Math.floor(frontOuter.length / 2)];
    const stairCellIndex = stories > 1 ? 0 : null;
    const baseStairYaw = d === 1 && w >= 2 ? wrapYaw(yaw + 3) : yaw;
    let doorPose = pose;
    for (let k = 0; k < stories; k++) {
        const lift = vec(steps(0), steps(k * MODULE_STEPS), steps(0));
        for (let idx = 0; idx < cells.length; idx++) {
            if (k === 0)
                add("FoundationSquare", cells[idx]!);
            else if (idx !== stairCellIndex)
                add("Floor", { pos: vAdd(cells[idx]!.pos, lift), yaw });
        }
        for (const e of baseOuter) {
            const edgePose: PiecePose = { pos: vAdd(e.mid, lift), yaw: e.yaw };
            if (k === 0 && e === doorBase) {
                doorPose = edgePose;
                const frame = add("Doorway", edgePose);
                apertures.push({
                    id: `${id}/DoorLeaf${apertures.length}`,
                    kind: "DoorLeaf",
                    framePieceId: frame.id,
                    pose: edgePose,
                });
            }
            else {
                add("Wall", edgePose);
            }
        }
        if (stairCellIndex !== null && k < stories - 1) {
            const flightYaw = k % 2 === 1 ? wrapYaw(baseStairYaw + 6) : baseStairYaw;
            add("Stairs", { pos: vAdd(cells[stairCellIndex]!.pos, lift), yaw: flightYaw });
        }
    }
    const roofLift = vec(steps(0), steps(stories * MODULE_STEPS), steps(0));
    for (let idx = 0; idx < cells.length; idx++) {
        add("Roof", { pos: vAdd(cells[idx]!.pos, roofLift), yaw });
    }
    return { id, pose, width: w, depth: d, stories, storeys: stories, stairCellIndex, doorPose, pieces, apertures };
}

/**
 * Generate a multi-room C12 house shell with exterior windows, interior room partition walls + doorways,
 * optional 2-slope gabled roof (`w === 2`), and strictly separated `apertures` (`DoorLeaf` / `WindowLeaf`).
 */
export function buildHouseBlueprint(
    id: string,
    rawPose: PiecePose,
    w: number,
    d: number,
    options: HouseBlueprintOptions = {},
): Building {
    const stories = options.stories ?? 1;
    if (!Number.isSafeInteger(w) || w < 1 || !Number.isSafeInteger(d) || d < 1 || !Number.isSafeInteger(stories) || stories < 1) {
        throw new RangeError(`buildHouseBlueprint: w, d, stories must be positive integers, got ${w}x${d}x${stories}`);
    }
    const useWindows = options.windows ?? true;
    const usePartitions = options.partitionRooms ?? true;
    const populateApertures = options.populateApertures ?? true;
    const windowShutters = options.windowShutters ?? false;
    const roofStyle = options.roof ?? "flat";

    const yaw = wrapYaw(rawPose.yaw);
    const pose: PiecePose = { pos: rawPose.pos, yaw };
    const pieces: PlacedPiece[] = [];
    const apertures: PlacedAperture[] = [];
    const add = (kind: PieceKind, p: PiecePose): PlacedPiece => {
        const piece: PlacedPiece = { id: `${id}/${kind}${pieces.length}`, kind, pose: p };
        pieces.push(piece);
        return piece;
    };

    const rot = rotY(yaw);
    const gridCells: PiecePose[][] = [];
    const cells: PiecePose[] = [];
    for (let i = 0; i < w; i++) {
        const col: PiecePose[] = [];
        for (let j = 0; j < d; j++) {
            const local = vec(steps((2 * i - (w - 1)) * (MODULE_STEPS / 2)), steps(0), steps((2 * j - (d - 1)) * (MODULE_STEPS / 2)));
            const cp: PiecePose = { pos: vAdd(pose.pos, mApply(rot, local)), yaw };
            col.push(cp);
            cells.push(cp);
        }
        gridCells.push(col);
    }

    const baseEdges = cells.flatMap((c) => worldSockets("FoundationSquare", c).filter((s) => s.kind === "edge"));
    const edgeCounts = new Map<string, number>();
    for (const e of baseEdges) {
        edgeCounts.set(exactKey(e.mid), (edgeCounts.get(exactKey(e.mid)) ?? 0) + 1);
    }
    const baseOuter = baseEdges.filter((e) => edgeCounts.get(exactKey(e.mid)) === 1);
    const frontOuter = baseOuter.filter((e) => e.yaw === yaw);
    const doorBase = frontOuter[Math.floor(frontOuter.length / 2)];
    const stairCellIndex = stories > 1 ? 0 : null;
    const baseStairYaw = d === 1 && w >= 2 ? wrapYaw(yaw + 3) : yaw;
    let doorPose = pose;

    const partitionEdges: { mid: ExactVec3; yaw: number; isDoor: boolean }[] = [];
    if (usePartitions) {
        if (w >= 2) {
            const splitCol = Math.floor(w / 2) - 1;
            const doorRow = d - 1;
            for (let j = 0; j < d; j++) {
                const cellPos = gridCells[splitCol]![j]!;
                const rightEdge = worldSockets("FoundationSquare", cellPos).find((s) => s.kind === "edge" && s.yaw === wrapYaw(yaw + 3))!;
                partitionEdges.push({ mid: rightEdge.mid, yaw: rightEdge.yaw, isDoor: j === doorRow });
            }
        }
        if (d >= 3) {
            const splitRow = Math.floor(d / 2) - 1;
            for (let i = 0; i < w; i++) {
                const cellPos = gridCells[i]![splitRow]!;
                const fwdEdge = worldSockets("FoundationSquare", cellPos).find((s) => s.kind === "edge" && s.yaw === yaw)!;
                partitionEdges.push({ mid: fwdEdge.mid, yaw: fwdEdge.yaw, isDoor: i === w - 1 });
            }
        }
    }

    for (let k = 0; k < stories; k++) {
        const lift = vec(steps(0), steps(k * MODULE_STEPS), steps(0));
        for (let idx = 0; idx < cells.length; idx++) {
            if (k === 0) add("FoundationSquare", cells[idx]!);
            else if (idx !== stairCellIndex) add("Floor", { pos: vAdd(cells[idx]!.pos, lift), yaw });
        }

        baseOuter.forEach((e, eIdx) => {
            const edgePose: PiecePose = { pos: vAdd(e.mid, lift), yaw: e.yaw };
            if (k === 0 && e === doorBase) {
                doorPose = edgePose;
                const frame = add("Doorway", edgePose);
                if (populateApertures) {
                    apertures.push({
                        id: `${id}/DoorLeaf${apertures.length}`,
                        kind: "DoorLeaf",
                        framePieceId: frame.id,
                        pose: edgePose,
                    });
                }
            } else if (useWindows && eIdx % 2 === 1) {
                const frame = add("WindowWall", edgePose);
                if (populateApertures && windowShutters) {
                    apertures.push({
                        id: `${id}/WindowLeaf${apertures.length}`,
                        kind: "WindowLeaf",
                        framePieceId: frame.id,
                        pose: edgePose,
                    });
                }
            } else {
                add("Wall", edgePose);
            }
        });

        for (const pe of partitionEdges) {
            const pPose: PiecePose = { pos: vAdd(pe.mid, lift), yaw: wrapYaw(pe.yaw) };
            if (pe.isDoor) {
                const frame = add("Doorway", pPose);
                if (populateApertures) {
                    apertures.push({
                        id: `${id}/DoorLeaf${apertures.length}`,
                        kind: "DoorLeaf",
                        framePieceId: frame.id,
                        pose: pPose,
                    });
                }
            } else {
                add("Wall", pPose);
            }
        }

        if (stairCellIndex !== null && k < stories - 1) {
            const flightYaw = k % 2 === 1 ? wrapYaw(baseStairYaw + 6) : baseStairYaw;
            add("Stairs", { pos: vAdd(cells[stairCellIndex]!.pos, lift), yaw: flightYaw });
        }
    }

    const roofLift = vec(steps(0), steps(stories * MODULE_STEPS), steps(0));
    if (roofStyle === "gable" && w >= 2 && w % 2 === 0) {
        const halfW = w / 2;
        for (let tier = 0; tier < halfW; tier++) {
            const tierLift = vec(steps(0), steps((stories + tier) * MODULE_STEPS), steps(0));
            for (let j = 0; j < d; j++) {
                const leftCell = gridCells[tier]![j]!;
                const rightCell = gridCells[w - 1 - tier]![j]!;
                add("RoofSlope", { pos: vAdd(leftCell.pos, tierLift), yaw: wrapYaw(yaw + 3) });
                add("RoofSlope", { pos: vAdd(rightCell.pos, tierLift), yaw: wrapYaw(yaw + 9) });
            }
        }
    } else {
        for (let idx = 0; idx < cells.length; idx++) {
            add("Roof", { pos: vAdd(cells[idx]!.pos, roofLift), yaw });
        }
    }

    return { id, pose, width: w, depth: d, stories, storeys: stories, stairCellIndex, doorPose, pieces, apertures };
}

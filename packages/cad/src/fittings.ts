import {
    type Vec3,
    qMm,
    type SharedCadOptions,
    finalizeGeometry,
    finalizeCadGeometry,
    mergeOwnedGeometries,
    makePlaneBasis3D,
    makeChamferBox,
    makeTaperedStrut,
    makeLathe,
    makeSweptTube,
    makeNacaFoil,
    makeSocket,
    extrudeProfile,
} from "./mesh.js";
import * as THREE from "three";
export function makeCleatGeometry(lengthM = 0.18, options?: SharedCadOptions): THREE.BufferGeometry {
    const s = lengthM / 0.18;
    const subOpts: SharedCadOptions = { skipFinalize: true, snapToLattice: options?.snapToLattice };
    const base = makeChamferBox([0.042 * s, 0.012 * s, 0.078 * s], 0.003 * s, { ...subOpts, translate: [0, 0.006 * s, 0] });
    const legF = makeTaperedStrut([0, 0.011 * s, 0.023 * s], [0, 0.034 * s, 0.027 * s], 0.0095 * s, 0.0085 * s, 8, subOpts);
    const legR = makeTaperedStrut([0, 0.011 * s, -0.023 * s], [0, 0.034 * s, -0.027 * s], 0.0095 * s, 0.0085 * s, 8, subOpts);
    const hornAft = makeTaperedStrut([0, 0.036 * s, -0.09 * s], [0, 0.036 * s, -0.001 * s], 0.006 * s, 0.0125 * s, 8, subOpts);
    const hornFwd = makeTaperedStrut([0, 0.036 * s, 0.001 * s], [0, 0.036 * s, 0.09 * s], 0.0125 * s, 0.006 * s, 8, subOpts);
    return finalizeCadGeometry(mergeOwnedGeometries([base, legF, legR, hornAft, hornFwd]), options);
}

export function makeHelmWheelGeometry(
    radiusM = 0.22,
    spokes = 5,
    woodenHandles = false,
    options?: SharedCadOptions,
): THREE.BufferGeometry {
    const rawRim = new THREE.TorusGeometry(radiusM, Math.max(0.011, radiusM * 0.075), 8, 22);
    const rim = rawRim.toNonIndexed();
    rawRim.dispose();
    const rawHub = new THREE.CylinderGeometry(radiusM * 0.17, radiusM * 0.2, radiusM * 0.22, 12);
    rawHub.rotateX(Math.PI / 2);
    const hub = rawHub.toNonIndexed();
    rawHub.dispose();
    const subOpts: SharedCadOptions = { skipFinalize: true, snapToLattice: options?.snapToLattice };
    const pieces: THREE.BufferGeometry[] = [rim, hub];
    for (let i = 0; i < spokes; i += 1) {
        const a = (i / spokes) * Math.PI * 2;
        const outerR = woodenHandles ? radiusM * 1.24 : radiusM * 0.96;
        pieces.push(
            makeTaperedStrut(
                [Math.cos(a) * radiusM * 0.14, Math.sin(a) * radiusM * 0.14, 0],
                [Math.cos(a) * outerR, Math.sin(a) * outerR, 0],
                radiusM * 0.045,
                woodenHandles ? radiusM * 0.055 : radiusM * 0.034,
                8,
                subOpts,
            ),
        );
    }
    const merged = mergeOwnedGeometries(pieces, {
        prepare(g) {
            const ni = g.index ? g.toNonIndexed() : g;
            ni.computeVertexNormals();
            ni.deleteAttribute("uv");
            ni.deleteAttribute("_cadBary");
            ni.deleteAttribute("_cadEdge");
            return ni;
        },
    });
    return finalizeCadGeometry(merged, options);
}

export type CadSeatKind = "bucket" | "bench" | "saddle" | "chair";

export interface CadSeatOptions {
    kind: CadSeatKind;
    name?: string;
    socketName?: string;
    width?: number;
    depth?: number;
    backHeight?: number;
    bolster?: boolean;
    headrest?: boolean;
    legs?: number;
    material: THREE.Material;
    frameMaterial?: THREE.Material;
    bolsterMaterial?: THREE.Material;
}

export interface CadSeatResult {
    group: THREE.Group;
    seatSocketLocal: Vec3;
}

function makeCadSeatMesh(name: string, geo: THREE.BufferGeometry, mat: THREE.Material, pos?: Vec3, rot?: Vec3): THREE.Mesh {
    const alreadyFinalized = Boolean(geo.getAttribute("_cadBary") && geo.getAttribute("_cadEdge"));
    const finalized = alreadyFinalized ? geo : finalizeGeometry(geo, { flatShading: true, forceBoxUVs: true, creaseDeg: 23 });
    const mesh = new THREE.Mesh(finalized, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    if (pos) mesh.position.set(qMm(pos[0]), qMm(pos[1]), qMm(pos[2]));
    if (rot) mesh.rotation.set(rot[0], rot[1], rot[2]);
    return mesh;
}

export function buildCadSeat(opts: CadSeatOptions): CadSeatResult {
    const { kind, material } = opts;
    const frameMat = opts.frameMaterial ?? material;
    const bolsterMat = opts.bolsterMaterial ?? material;
    const name = opts.name ?? `seat_${kind}`;
    const group = new THREE.Group();
    group.name = name;

    const width = opts.width ?? (kind === "bench" ? 1.1 : kind === "saddle" ? 0.34 : 0.44);
    const depth = opts.depth ?? (kind === "saddle" ? 0.62 : 0.44);
    const backHeight = opts.backHeight ?? (kind === "saddle" ? 0.14 : kind === "chair" ? 0.46 : 0.54);
    const panThick = kind === "saddle" ? 0.1 : 0.08;
    const legH = opts.legs && opts.legs > 0 ? opts.legs : 0;
    const panY = qMm(legH + panThick * 0.5 + 0.01);

    if (legH > 0.02) {
        const lx = qMm(width * 0.4), lz = qMm(depth * 0.38);
        for (const sx of [-1, 1] as const) {
            for (const sz of [-1, 1] as const) {
                group.add(
                    makeCadSeatMesh(
                        `${name}_leg_${sx > 0 ? "l" : "r"}_${sz > 0 ? "f" : "b"}`,
                        makeTaperedStrut([sx * lx, 0, sz * lz], [sx * lx * 0.9, legH, sz * lz * 0.9], 0.018, 0.015, 6),
                        frameMat,
                    ),
                );
            }
        }
    }
    group.add(
        extrudeProfile(
            `${name}_pan`,
            [[-depth * 0.5, -panThick * 0.5], [depth * 0.5, -panThick * 0.42], [depth * 0.5, panThick * 0.52], [-depth * 0.5, panThick * 0.42]],
            [],
            makePlaneBasis3D([-width * 0.5, panY, kind === "saddle" ? 0 : 0.02], [0, 0, 1], [0, 1, 0]),
            width,
            material,
            { cornerRadiusM: Math.min(0.022, panThick * 0.35), cornerSegs: 2, flatShading: true },
        ),
    );
    if (kind !== "saddle" && backHeight > 0.05) {
        const backY = qMm(panY + panThick * 0.4), backZ = qMm(-depth * 0.38);
        group.add(
            extrudeProfile(
                `${name}_back`,
                [[-0.046, 0], [0.052, 0], [0.012, backHeight * 0.58], [-0.014, backHeight], [-0.072, backHeight * 0.96], [-0.064, backHeight * 0.42]],
                [],
                makePlaneBasis3D([-(width * 0.94) * 0.5, backY, backZ], [0, 0, 1], [0, 1, 0]),
                width * 0.94,
                material,
                { cornerRadiusM: 0.022, cornerSegs: 2, flatShading: true },
            ),
        );
    } else if (kind === "saddle" && backHeight > 0.05) {
        group.add(
            makeCadSeatMesh(`${name}_lumbar`, makeChamferBox([width * 0.88, backHeight, 0.12], 0.02), bolsterMat, [0, qMm(panY + panThick * 0.45), qMm(-depth * 0.36)], [-0.22, 0, 0]),
        );
    }
    if (opts.headrest && kind !== "saddle") {
        const yBackTop = qMm(panY + panThick * 0.4 + backHeight), zBackTop = qMm(-depth * 0.38 - 0.04);
        const hw = Math.min(0.22, width * 0.54), postGap = 0.022;
        for (const ps of [-1, 1] as const) {
            group.add(
                makeCadSeatMesh(
                    `${name}_headrest_post_${ps > 0 ? "l" : "r"}`,
                    new THREE.CylinderGeometry(0.006, 0.006, postGap + 0.028, 6),
                    frameMat,
                    [ps * hw * 0.28, qMm(yBackTop + postGap * 0.5), zBackTop],
                    [-0.14, 0, 0],
                ),
            );
        }
        group.add(
            extrudeProfile(
                `${name}_headrest`,
                [[-0.034, 0], [0.038, 0.006], [0.03, 0.11], [-0.038, 0.1]],
                [],
                makePlaneBasis3D([-hw * 0.5, qMm(yBackTop + postGap), zBackTop], [0, 0, 1], [0, 1, 0]),
                hw,
                bolsterMat,
                { cornerRadiusM: 0.018, cornerSegs: 2, flatShading: true },
            ),
        );
    }
    if ((opts.bolster ?? kind === "bucket") && kind !== "saddle") {
        for (const bs of [1, -1] as const) {
            group.add(
                makeCadSeatMesh(
                    `${name}_bolster_${bs > 0 ? "l" : "r"}`,
                    makeChamferBox([0.055, 0.12, depth * 0.9], 0.014),
                    bolsterMat,
                    [bs * (width * 0.5 - 0.01), qMm(panY + 0.05), 0.02],
                ),
            );
        }
    }
    const seatSocketLocal: Vec3 = [0, qMm(panY + panThick * 0.5 + 0.03), 0];
    const socketName = opts.socketName ?? (opts.name ? `Socket_Seat_${opts.name}` : "Socket_Seat");
    group.add(makeSocket(socketName, seatSocketLocal));
    return { group, seatSocketLocal };
}

export type CadHelmKind = "wheel" | "yoke" | "stick" | "handlebar";

export interface CadHelmControlsOptions {
    kind: CadHelmKind;
    name?: string;
    radius?: number;
    span?: number;
    columnLength?: number;
    pedals?: boolean;
    material: THREE.Material;
    accentMaterial?: THREE.Material;
    gripMaterial?: THREE.Material;
}

export interface CadHelmControlsResult {
    group: THREE.Group;
    handLLocal: Vec3;
    handRLocal: Vec3;
}

export function buildCadHelmControls(opts: CadHelmControlsOptions): CadHelmControlsResult {
    const { kind, material } = opts;
    const accentMat = opts.accentMaterial ?? material;
    const gripMat = opts.gripMaterial ?? material;
    const name = opts.name ?? `helm_${kind}`;
    const group = new THREE.Group();
    group.name = name;
    let handLLocal: Vec3 = [0.16, 0, 0];
    let handRLocal: Vec3 = [-0.16, 0, 0];

    if (kind === "wheel" || kind === "yoke") {
        const r = opts.radius ?? 0.16;
        const colLen = opts.columnLength ?? 0.22;
        group.add(
            makeCadSeatMesh(`${name}_rim`, new THREE.TorusGeometry(r, 0.022, 6, kind === "yoke" ? 8 : 14), gripMat),
            makeCadSeatMesh(`${name}_hub`, makeChamferBox([r * 0.55, r * 0.34, 0.04], 0.008), accentMat),
            makeCadSeatMesh(`${name}_column`, makeTaperedStrut([0, 0, 0], [0, 0, colLen], 0.02, 0.024, 6), material),
        );
        handLLocal = [qMm(r * 0.92), 0, 0];
        handRLocal = [qMm(-r * 0.92), 0, 0];
    } else if (kind === "handlebar") {
        const halfSpan = (opts.span ?? 0.92) * 0.5;
        group.add(
            makeCadSeatMesh(
                name,
                makeSweptTube(
                    [[-halfSpan, 0.03, -0.08], [-halfSpan * 0.54, 0.02, 0.01], [0, 0, 0.03], [halfSpan * 0.54, 0.02, 0.01], [halfSpan, 0.03, -0.08]],
                    0.02,
                    { tubularSegments: 16, radialSegments: 8 },
                ),
                material,
            ),
            makeCadSeatMesh(`${name}_clamp`, makeChamferBox([0.16, 0.07, 0.09], 0.014), accentMat, [0, 0.02, 0.03]),
        );
        for (const side of [-1, 1] as const) {
            group.add(
                makeCadSeatMesh(
                    `${name}_grip_${side > 0 ? "l" : "r"}`,
                    makeTaperedStrut([side * halfSpan * 0.67, 0.024, -0.015], [side * (halfSpan + 0.02), 0.032, -0.09], 0.029, 0.031, 8),
                    gripMat,
                ),
            );
        }
        handLLocal = [qMm(halfSpan * 0.85), 0.03, -0.06];
        handRLocal = [qMm(-halfSpan * 0.85), 0.03, -0.06];
    } else {
        const colLen = opts.columnLength ?? 0.31;
        group.add(
            makeCadSeatMesh(`${name}_boot`, makeChamferBox([0.1, 0.05, 0.1], 0.015), material),
            makeCadSeatMesh(
                `${name}_column`,
                makeSweptTube([[0, 0.02, 0], [0, qMm(colLen * 0.56), -0.02], [0, colLen, 0.015]], 0.018, { tubularSegments: 6, radialSegments: 7 }),
                accentMat,
            ),
            makeCadSeatMesh(`${name}_grip`, makeChamferBox([0.055, 0.075, 0.065], 0.014), gripMat, [0, qMm(colLen + 0.02), 0.02], [0.18, 0, 0]),
        );
        handRLocal = [0, qMm(colLen + 0.02), 0.02];
        handLLocal = [0.24, qMm(colLen * 0.65), -0.14];
    }
    if (opts.pedals) {
        for (const side of [-1, 1] as const) {
            group.add(
                makeCadSeatMesh(`${name}_pedal_${side > 0 ? "l" : "r"}`, makeChamferBox([0.07, 0.09, 0.02], 0.004), material, [side * 0.11, -0.28, 0.12], [-0.35, 0, 0]),
            );
        }
    }
    group.add(makeSocket("Socket_Hand_L", handLLocal), makeSocket("Socket_Hand_R", handRLocal));
    return { group, handLLocal, handRLocal };
}

export interface CadPropellerOptions {
    blades: number;
    radiusM: number;
    hubRadiusM?: number;
    rootChordM?: number;
    tipChordM?: number;
    pitchRad?: number;
    sweepM?: number;
}

export function buildCadPropellerGeometry(opts: CadPropellerOptions): THREE.BufferGeometry {
    const blades = Math.max(2, Math.round(opts.blades));
    const radiusM = opts.radiusM;
    const hubRadiusM = opts.hubRadiusM ?? radiusM * 0.28;
    const hubLen = Math.max(0.08, radiusM * 0.46);
    const hub = makeLathe(
        [
            [0, -hubLen * 0.55],
            [hubRadiusM, -hubLen * 0.48],
            [hubRadiusM, hubLen * 0.36],
            [hubRadiusM * 0.45, hubLen * 0.62],
            [0, hubLen * 0.68],
        ],
        12,
        { skipFinalize: true },
    );
    hub.rotateX(Math.PI / 2);
    const pieces: THREE.BufferGeometry[] = [hub];
    const bladeSpan = Math.max(0.06, radiusM - hubRadiusM * 0.55);
    const rootChord = opts.rootChordM ?? radiusM * (blades >= 4 ? 0.54 : 0.46);
    const tipChord = opts.tipChordM ?? radiusM * (blades >= 4 ? 0.36 : 0.28);
    const pitchRad = opts.pitchRad ?? 0.47;
    const sweepM = opts.sweepM ?? radiusM * 0.15;
    for (let i = 0; i < blades; i += 1) {
        const angle = (i / blades) * Math.PI * 2;
        const blade = makeNacaFoil({
            rootChord,
            tipChord,
            span: bladeSpan,
            thicknessRatio: 0.11,
            sweepM,
            spanSteps: 3,
            chordSamples: 6,
            upward: true,
            cad: { skipFinalize: true },
        });
        blade.rotateY(pitchRad);
        blade.translate(0, hubRadiusM * 0.62, 0);
        blade.rotateZ(angle);
        pieces.push(blade);
    }
    return finalizeCadGeometry(mergeOwnedGeometries(pieces));
}

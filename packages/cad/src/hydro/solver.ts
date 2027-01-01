/**
 * Buoyancy, drag and added mass for a rigid body in water, applied as a force over the physics step.
 *
 * Each cell of the body is clipped by the water plane under it (exact submerged volume, center of buoyancy and
 * waterplane, see hydro.ts). The hydrostatic force is F = rho V g_local, applied at the center of buoyancy, with the
 * gravity read from a function so planar oceans, rivers and spherical shells share one law.
 *
 * Stability. A thin light plate has a hydrostatic stiffness k = rho g A far larger than its mass can follow at 60 Hz
 * (omega * dt > 2 explodes an explicit step), so the step is linearly implicit in the 6 rigid-body velocities. The
 * engine advances a body in n substeps under a force that is constant over the step, which puts it at
 * x1 = x0 + dt (a V0 + b V1) with b = (n + 1) / 2n and a = 1 - b (n = 4: b = 5/8). With the damping D (drag,
 * slamming) and the stiffness K (heave and waterplane inertia, both positive semidefinite) linearized at the current
 * pose, the velocity V1 at the end of the step solves
 *
 *     (M + Ma + dt D + b dt^2 K) V1 = (M + Ma) V0 + dt (Wg + Wb + Wc) - a dt^2 K V0
 *
 * and the force the fluid holds over the step is the part of that balance the fluid is responsible for:
 *
 *     F dt = dt (Wb + Wc) - dt D V1 - dt^2 K (a V0 + b V1) - Ma (V1 - V0)
 *
 * Gravity is left to the physics world. If the body is in equilibrium (Wg + Wb = 0, V0 = 0) then V1 = 0 and F = Wb
 * exactly, so a floating body does not creep. The matrix is symmetric positive definite: one 6x6 Cholesky solve per
 * body per step, with no iteration and nothing to tune.
 *
 * Numerical damping. The implicit step is what keeps a stiff body stable, and it is not free: a body that heaves at
 * omega loses amplitude as if it had the damping ratio zeta = b omega dt / 2, which is 1 - exp(-pi b omega dt) of its
 * amplitude per cycle. A 2 x 0.5 x 1 m barge at 500 kg/m3 (heave period 1.23 s) with drag and slamming off loses
 * 15.2 % per cycle at 60 Hz and 7.9 % at 120 Hz (15.4 % and 8.0 % predicted); the default drag and slamming come on
 * top of that. So a floating body settles faster than the physics alone would, and less so the shorter the step.
 *
 * Custom gravity. With `applyWeight` the solver adds the weight m g(com) to the force it holds over the step, for a
 * world whose own gravity is zero and whose field comes from a function (ecctrl's `useCustomGravity`). That is the
 * same kind of force the engine's own gravity is, so the equations above still hold. ecctrl's `applyGravityField` is
 * not: it applies an impulse before the step, which overshoots by (n - 1)/2n dt^2 g like any impulse (see below).
 *
 * Why a force and not an impulse. The engine spreads gravity over the substeps of a step. An impulse that cancels the
 * weight over the whole step, applied at its start, sends the body off by (n - 1)/2n dt^2 g before gravity catches
 * up, and a floating body then hovers off its draft with step velocities that are never quite zero. A force held over
 * the step cancels gravity at every substep. The engine keeps a user force until it is subtracted, so `release` takes
 * it back after the world has stepped.
 *
 * The core has no React, Rapier or ecctrl imports: the body is a small structural interface that Rapier's RigidBody
 * satisfies, so the tests run it against a real Rapier world and against plain objects under Node.
 */
import { ClipScratch, Submerged, buildCells, cellSubmerged, type BuildCellsOptions, type HydroCell, type HydroShapeEntry } from "./hydro.js";
import { mat3Mul, quatToMat3, type QuatLike, type Vec3Like } from "./math.js";
import { WaterSurfaceSample, type WaterSurface } from "./surface.js";

/** Gravitational acceleration at a world point, written into `out`: it points down and its length is g. */
export type GravityFn = (x: number, y: number, z: number, out: Vec3Like) => void;

/** The same gravity everywhere, e.g. `uniformGravity(0, -9.81, 0)`. */
export function uniformGravity(x: number, y: number, z: number): GravityFn {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
        throw new RangeError(`gravity must be finite, got (${x}, ${y}, ${z})`);
    }
    return (_x, _y, _z, out) => {
        out.x = x;
        out.y = y;
        out.z = z;
    };
}

/** The part of Rapier's `RigidBody` the solver reads and writes. */
export interface BuoyancyBody {
    mass(): number;
    /** Origin of the body frame; cells are placed relative to it. */
    translation(): Vec3Like;
    rotation(): QuatLike;
    linvel(): Vec3Like;
    angvel(): Vec3Like;
    worldCom(): Vec3Like;
    /** World-frame angular inertia as Rapier's SdpMatrix3: elements m11 m12 m13 m22 m23 m33. Zero on locked axes. */
    effectiveAngularInertia(): { elements: ArrayLike<number> };
    gravityScale(): number;
    /** Adds a force that stays on the body until it is subtracted again, as Rapier's `addForce` does. */
    addForce(force: Vec3Like, wakeUp: boolean): void;
    addTorque(torque: Vec3Like, wakeUp: boolean): void;
}

export interface BuoyancyDrag {
    /** Decay rate (1/s) of velocity relative to the water: the drag force is rho V cLin u. Default 0.4. */
    linear?: number;
    /** Quadratic term (1/m): the drag force is rho V cQuad |u| u. A sphere of radius r with a drag coefficient of 0.47 has 0.18 / r. Default 0.5. */
    quadratic?: number;
    /** Decay rate (1/s) of the spin of the displaced water. Default 0.3. */
    angular?: number;
}

export interface BuoyancyOptions {
    /** kg/m^3. Default 1000. */
    fluidDensity?: number;
    drag?: BuoyancyDrag;
    /** Flat-plate drag coefficient of the waterplane, F = 1/2 rho C A |u_n| u_n: the impact force of entering the water. Default 1. */
    slamming?: number;
    /** Added mass, as a fraction of the displaced fluid's mass, resisting every translation of the submerged volume. A
     *  sphere has 0.5. It is what makes a light body bob at a believable pace. 0 turns it off. Default 0.5. */
    addedMass?: number;
    /** "up" applies buoyancy against gravity. "normal" applies it along the water-surface normal, which is what the
     *  pressure does under a Gerstner wave: a neutrally buoyant body then follows the orbit of the water. Default "up". */
    buoyancyDirection?: "up" | "normal";
    /** false takes a plain explicit step: no added mass, and unstable for light thin bodies (kept to show why). Default true. */
    implicit?: boolean;
    /** Substeps the physics engine takes inside one step: Rapier's `integrationParameters.numSolverIterations`, 4 by
     *  default. Under a force held over the step the position advances by dt (V0 + (n + 1)/2n (V1 - V0)), and the
     *  implicit solve has to predict that. Set `solver.substeps` if the world's value changes later. */
    substeps?: number;
    /** true: the solver adds the body's weight m g(center of mass), with its gravity scale, to the force it holds
     *  over the step. For a world whose own gravity is zero and whose gravity comes from the `gravity` function
     *  (planets, tilted fields). It reaches the body as a force over the substeps, exactly as the engine's gravity
     *  does, which an impulse applied before the step (ecctrl's `applyGravityField`) does not. Never combine it
     *  with a world gravity or with `applyGravityField` on the same body: the weight would act twice.
     *  Default false: the physics world applies gravity. */
    applyWeight?: boolean;
}

export interface ResolvedBuoyancyOptions {
    readonly fluidDensity: number;
    readonly drag: { readonly linear: number; readonly quadratic: number; readonly angular: number };
    readonly slamming: number;
    readonly addedMass: number;
    readonly buoyancyDirection: "up" | "normal";
    readonly implicit: boolean;
    readonly substeps: number;
    readonly applyWeight: boolean;
}

function nonNegative(v: number | undefined, fallback: number, what: string): number {
    const x = v ?? fallback;
    if (!(x >= 0) || !Number.isFinite(x)) throw new RangeError(`${what} must be a finite number >= 0, got ${x}`);
    return x;
}

export function resolveBuoyancyOptions(options: BuoyancyOptions = {}): ResolvedBuoyancyOptions {
    const density = options.fluidDensity ?? 1000;
    if (!(density > 0) || !Number.isFinite(density)) throw new RangeError(`fluidDensity must be a positive finite number, got ${density}`);
    const direction = options.buoyancyDirection ?? "up";
    if (direction !== "up" && direction !== "normal") throw new RangeError(`buoyancyDirection must be "up" or "normal", got ${String(direction)}`);
    const substeps = options.substeps ?? 4;
    if (!Number.isInteger(substeps) || substeps < 1) throw new RangeError(`substeps must be an integer >= 1, got ${substeps}`);
    const applyWeight = options.applyWeight ?? false;
    if (typeof applyWeight !== "boolean") throw new RangeError(`applyWeight must be a boolean, got ${String(applyWeight)}`);
    return {
        fluidDensity: density,
        drag: {
            linear: nonNegative(options.drag?.linear, 0.4, "drag.linear"),
            quadratic: nonNegative(options.drag?.quadratic, 0.5, "drag.quadratic"),
            angular: nonNegative(options.drag?.angular, 0.3, "drag.angular"),
        },
        slamming: nonNegative(options.slamming, 1, "slamming"),
        addedMass: nonNegative(options.addedMass, 0.5, "addedMass"),
        buoyancyDirection: direction,
        implicit: options.implicit ?? true,
        substeps,
        applyWeight,
    };
}

/** What the last step found, for splash effects and debugging. Read it, never wrap it in React state. */
export class BuoyancyStats {
    submergedVolume = 0;
    /** submergedVolume / the body's total volume. */
    submergedFraction = 0;
    submergedCells = 0;
    /** Sum of the waterplane areas of the cells. */
    waterplaneArea = 0;
    /** Net hydrostatic force on the body, world frame. */
    fx = 0;
    fy = 0;
    fz = 0;
    /** Center of buoyancy of the whole body, world frame (zero when nothing is submerged). */
    bx = 0;
    by = 0;
    bz = 0;
    /** Largest speed of a submerged cell relative to the water. */
    maxRelativeSpeed = 0;

    reset(): void {
        this.submergedVolume = 0;
        this.submergedFraction = 0;
        this.submergedCells = 0;
        this.waterplaneArea = 0;
        this.fx = this.fy = this.fz = 0;
        this.bx = this.by = this.bz = 0;
        this.maxRelativeSpeed = 0;
    }

    copyFrom(o: BuoyancyStats): void {
        this.submergedVolume = o.submergedVolume;
        this.submergedFraction = o.submergedFraction;
        this.submergedCells = o.submergedCells;
        this.waterplaneArea = o.waterplaneArea;
        this.fx = o.fx;
        this.fy = o.fy;
        this.fz = o.fz;
        this.bx = o.bx;
        this.by = o.by;
        this.bz = o.bz;
        this.maxRelativeSpeed = o.maxRelativeSpeed;
    }
}

// ---------------------------------------------------------------------------------------------------------------
// 6x6 helpers. State order is [vx vy vz wx wy wz]; matrices are row-major Float64Array(36).
// ---------------------------------------------------------------------------------------------------------------

/** M += s * a aT for a 6-vector a. */
export function addOuter6(M: Float64Array, a: ArrayLike<number>, s: number): void {
    for (let i = 0; i < 6; i++) {
        const ai = a[i]! * s;
        if (ai === 0) continue;
        for (let j = 0; j < 6; j++) M[i * 6 + j]! += ai * a[j]!;
    }
}

/**
 * M += k Jt J, with J = [I, -[r]x] the 3x6 Jacobian of the velocity of a point at offset r from the center of mass
 * (v_point = v + w x r) with respect to [v, w]. This is the damping matrix of a drag force -k (v_point - u).
 */
export function addJtJ(M: Float64Array, k: number, rx: number, ry: number, rz: number): void {
    M[0]! += k;
    M[7]! += k;
    M[14]! += k;
    // top right: -k [r]x
    M[4]! += k * rz;
    M[5]! -= k * ry;
    M[6 + 3]! -= k * rz;
    M[6 + 5]! += k * rx;
    M[12 + 3]! += k * ry;
    M[12 + 4]! -= k * rx;
    // bottom left: +k [r]x
    M[24 + 0]! += k * rz;
    M[30 + 0]! -= k * ry;
    M[18 + 1]! -= k * rz;
    M[30 + 1]! += k * rx;
    M[18 + 2]! += k * ry;
    M[24 + 2]! -= k * rx;
    // bottom right: k (|r|^2 I - r rT)
    const r2 = rx * rx + ry * ry + rz * rz;
    M[18 + 3]! += k * (r2 - rx * rx);
    M[18 + 4]! -= k * rx * ry;
    M[18 + 5]! -= k * rx * rz;
    M[24 + 3]! -= k * ry * rx;
    M[24 + 4]! += k * (r2 - ry * ry);
    M[24 + 5]! -= k * ry * rz;
    M[30 + 3]! -= k * rz * rx;
    M[30 + 4]! -= k * rz * ry;
    M[30 + 5]! += k * (r2 - rz * rz);
}

/** out = [e]x S [e]xT for a row-major 3x3 S: the restoring torque matrix of a waterplane with second moment S. */
export function waterplaneInertia(ex: number, ey: number, ez: number, S: Float64Array, out: Float64Array, tmp: Float64Array): void {
    const E = WP_E;
    E[0] = 0;
    E[1] = -ez;
    E[2] = ey;
    E[3] = ez;
    E[4] = 0;
    E[5] = -ex;
    E[6] = -ey;
    E[7] = ex;
    E[8] = 0;
    const Et = WP_ET;
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) Et[r * 3 + c] = E[c * 3 + r]!;
    mat3Mul(E, S, tmp);
    mat3Mul(tmp, Et, out);
}
const WP_E = new Float64Array(9);
const WP_ET = new Float64Array(9);

/** Solves A x = b for a symmetric positive definite 6x6 A by Cholesky. `L` is scratch. Returns false if A is not SPD. */
export function solveSpd6(A: Float64Array, b: ArrayLike<number>, x: Float64Array, L: Float64Array): boolean {
    for (let i = 0; i < 6; i++) {
        for (let j = 0; j <= i; j++) {
            let sum = A[i * 6 + j]!;
            for (let k = 0; k < j; k++) sum -= L[i * 6 + k]! * L[j * 6 + k]!;
            if (i === j) {
                if (!(sum > 0)) return false;
                L[i * 6 + i] = Math.sqrt(sum);
            } else {
                L[i * 6 + j] = sum / L[j * 6 + j]!;
            }
        }
    }
    for (let i = 0; i < 6; i++) {
        let sum = b[i]!;
        for (let k = 0; k < i; k++) sum -= L[i * 6 + k]! * x[k]!;
        x[i] = sum / L[i * 6 + i]!;
    }
    for (let i = 5; i >= 0; i--) {
        let sum = x[i]!;
        for (let k = i + 1; k < 6; k++) sum -= L[k * 6 + i]! * x[k]!;
        x[i] = sum / L[i * 6 + i]!;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------------------------------------------

const FOUR_THIRDS_PI = (4 / 3) * Math.PI;

export class BuoyancySolver {
    readonly cells: readonly HydroCell[];
    readonly options: ResolvedBuoyancyOptions;
    readonly stats = new BuoyancyStats();
    /** Volume of all cells. */
    readonly volume: number;

    private readonly scr = new ClipScratch();
    private readonly sub = new Submerged();
    private readonly ws = new WaterSurfaceSample();
    private readonly gi: Vec3Like = { x: 0, y: 0, z: 0 };
    private readonly vec: Vec3Like = { x: 0, y: 0, z: 0 };
    private readonly Rb = new Float64Array(9);
    private readonly Rc = new Float64Array(9);
    private readonly RcT = new Float64Array(9);
    private readonly Sl = new Float64Array(9);
    private readonly Sw = new Float64Array(9);
    private readonly T = new Float64Array(9);
    private readonly tmp = new Float64Array(9);
    private readonly tmp2 = new Float64Array(9);
    private readonly D = new Float64Array(36);
    private readonly K = new Float64Array(36);
    private readonly A = new Float64Array(36);
    private readonly L = new Float64Array(36);
    private readonly sv = new Float64Array(6);
    private readonly Wb = new Float64Array(6);
    private readonly Wc = new Float64Array(6);
    private readonly V0 = new Float64Array(6);
    private readonly V1 = new Float64Array(6);
    private readonly rhs = new Float64Array(6);
    private readonly J = new Float64Array(6);
    private readonly KV0 = new Float64Array(6);
    private readonly applied = new Float64Array(6);
    private hasApplied = false;
    private substepCount = 4;
    /** b = (n + 1) / 2n: the share of the end-of-step velocity in the position the engine reaches. */
    private positionWeight = 0.625;
    private readonly inertia = new Float64Array(9);
    private readonly free: [boolean, boolean, boolean] = [false, false, false];

    constructor(cells: readonly HydroCell[], options: BuoyancyOptions = {}) {
        if (cells.length === 0) throw new RangeError("BuoyancySolver needs at least one cell");
        this.cells = cells;
        this.options = resolveBuoyancyOptions(options);
        this.substeps = this.options.substeps;
        let v = 0;
        for (const c of cells) v += c.volume;
        this.volume = v;
    }

    /** Substeps the engine takes inside one step (see BuoyancyOptions.substeps). */
    get substeps(): number {
        return this.substepCount;
    }

    set substeps(n: number) {
        if (!Number.isInteger(n) || n < 1) throw new RangeError(`substeps must be an integer >= 1, got ${n}`);
        this.substepCount = n;
        this.positionWeight = (n + 1) / (2 * n);
    }

    /** A solver whose cells follow the non-sensor colliders of a Rapier body. */
    static fromBody(body: RapierBodyShapes, options: BuoyancyOptions = {}, build: BuildCellsOptions = {}): BuoyancySolver {
        return new BuoyancySolver(cellsFromRapierBody(body, build), options);
    }

    /**
     * Adds the fluid force and torque for one physics step of length `dt` that starts at water time `time`. Call it
     * right before the world steps, and `release` right after: the engine keeps a user force until it is subtracted.
     */
    step(body: BuoyancyBody, surface: WaterSurface, gravity: GravityFn, time: number, dt: number): BuoyancyStats {
        if (this.hasApplied) this.release(body);
        if (!(dt > 0) || !Number.isFinite(dt)) throw new RangeError(`dt must be a positive finite number, got ${dt}`);
        if (!Number.isFinite(time)) throw new RangeError(`time must be finite, got ${time}`);
        const stats = this.stats;
        stats.reset();

        const m = body.mass();
        if (!(m > 0) || !Number.isFinite(m)) throw new RangeError(`BuoyancySolver needs a dynamic body with positive mass, got ${m}`);
        const p = body.translation();
        const q = body.rotation();
        const v = body.linvel();
        const w = body.angvel();
        const com = body.worldCom();
        const gs = body.gravityScale();
        if (
            !(
                Number.isFinite(p.x) &&
                Number.isFinite(p.y) &&
                Number.isFinite(p.z) &&
                Number.isFinite(q.x) &&
                Number.isFinite(q.y) &&
                Number.isFinite(q.z) &&
                Number.isFinite(q.w) &&
                Number.isFinite(v.x) &&
                Number.isFinite(v.y) &&
                Number.isFinite(v.z) &&
                Number.isFinite(w.x) &&
                Number.isFinite(w.y) &&
                Number.isFinite(w.z) &&
                Number.isFinite(com.x) &&
                Number.isFinite(com.y) &&
                Number.isFinite(com.z) &&
                Number.isFinite(gs)
            ) ||
            !(Math.hypot(q.x, q.y, q.z, q.w) > 0)
        ) {
            throw new RangeError("the body state is not finite (position, rotation, velocity, center of mass or gravity scale)");
        }

        const o = this.options;
        const rho = o.fluidDensity;
        const Rb = this.Rb;
        quatToMat3(q, Rb);
        const { D, K, Wb, Wc, sv, Rc, RcT, Sl, Sw, T, tmp, tmp2, gi, ws, sub, scr } = this;
        D.fill(0);
        K.fill(0);
        Wb.fill(0);
        Wc.fill(0);
        let addedMass = 0;
        let volume = 0;
        let area = 0;
        let fx = 0;
        let fy = 0;
        let fz = 0;
        let bx = 0;
        let by = 0;
        let bz = 0;
        let maxSpeed = 0;
        let cellCount = 0;

        for (let ci = 0; ci < this.cells.length; ci++) {
            const cell = this.cells[ci]!;
            const ox = cell.offset[0]!;
            const oy = cell.offset[1]!;
            const oz = cell.offset[2]!;
            const Px = p.x + Rb[0]! * ox + Rb[1]! * oy + Rb[2]! * oz;
            const Py = p.y + Rb[3]! * ox + Rb[4]! * oy + Rb[5]! * oz;
            const Pz = p.z + Rb[6]! * ox + Rb[7]! * oy + Rb[8]! * oz;
            if (!surface.sample(Px, Py, Pz, time, ws)) continue;
            const nx = ws.nx;
            const ny = ws.ny;
            const nz = ws.nz;
            // distance of the cell origin above the water plane
            const dist = nx * Px + ny * Py + nz * Pz - ws.offset;
            if (!(dist < cell.radius)) {
                if (Number.isNaN(dist)) throw new RangeError(`the water surface returned a non-finite plane at (${Px}, ${Py}, ${Pz}), t = ${time}`);
                continue;
            }
            mat3Mul(Rb, cell.rotation, Rc);
            const s = cellSubmerged(
                cell,
                Rc[0]! * nx + Rc[3]! * ny + Rc[6]! * nz,
                Rc[1]! * nx + Rc[4]! * ny + Rc[7]! * nz,
                Rc[2]! * nx + Rc[5]! * ny + Rc[8]! * nz,
                -dist,
                sub,
                scr,
            );
            const V = s.volume;
            if (!(V > 0)) continue;
            cellCount++;
            volume += V;

            // center of buoyancy and its arm from the center of mass
            const Bx = Px + Rc[0]! * s.cx + Rc[1]! * s.cy + Rc[2]! * s.cz;
            const By = Py + Rc[3]! * s.cx + Rc[4]! * s.cy + Rc[5]! * s.cz;
            const Bz = Pz + Rc[6]! * s.cx + Rc[7]! * s.cy + Rc[8]! * s.cz;
            const rx = Bx - com.x;
            const ry = By - com.y;
            const rz = Bz - com.z;

            gravity(Bx, By, Bz, gi);
            const g = Math.hypot(gi.x, gi.y, gi.z);
            if (!Number.isFinite(g)) throw new RangeError(`the gravity function returned (${gi.x}, ${gi.y}, ${gi.z}) at (${Bx}, ${By}, ${Bz})`);
            let ex = 0;
            let ey = 0;
            let ez = 0;
            if (g > 0) {
                if (o.buoyancyDirection === "up") {
                    ex = -gi.x / g;
                    ey = -gi.y / g;
                    ez = -gi.z / g;
                } else {
                    ex = nx;
                    ey = ny;
                    ez = nz;
                }
                const F = rho * g * V;
                const Fx = F * ex;
                const Fy = F * ey;
                const Fz = F * ez;
                Wb[0]! += Fx;
                Wb[1]! += Fy;
                Wb[2]! += Fz;
                Wb[3]! += ry * Fz - rz * Fy;
                Wb[4]! += rz * Fx - rx * Fz;
                Wb[5]! += rx * Fy - ry * Fx;
                fx += Fx;
                fy += Fy;
                fz += Fz;
            }
            bx += V * Bx;
            by += V * By;
            bz += V * Bz;

            // waterplane: hydrostatic stiffness of heave and waterplane inertia, and slamming
            const A = s.capArea;
            let crx = 0;
            let cry = 0;
            let crz = 0;
            if (A > 0) {
                area += A;
                const Cx = Px + Rc[0]! * s.capX + Rc[1]! * s.capY + Rc[2]! * s.capZ;
                const Cy = Py + Rc[3]! * s.capX + Rc[4]! * s.capY + Rc[5]! * s.capZ;
                const Cz = Pz + Rc[6]! * s.capX + Rc[7]! * s.capY + Rc[8]! * s.capZ;
                crx = Cx - com.x;
                cry = Cy - com.y;
                crz = Cz - com.z;
                const ne = nx * ex + ny * ey + nz * ez;
                if (g > 0 && ne > 0) {
                    const kappa = rho * g * ne;
                    sv[0] = ex;
                    sv[1] = ey;
                    sv[2] = ez;
                    sv[3] = cry * ez - crz * ey;
                    sv[4] = crz * ex - crx * ez;
                    sv[5] = crx * ey - cry * ex;
                    addOuter6(K, sv, kappa * A);
                    // second moment of the waterplane in the world frame: Rc S RcT
                    Sl[0] = s.s11;
                    Sl[1] = s.s12;
                    Sl[2] = s.s13;
                    Sl[3] = s.s12;
                    Sl[4] = s.s22;
                    Sl[5] = s.s23;
                    Sl[6] = s.s13;
                    Sl[7] = s.s23;
                    Sl[8] = s.s33;
                    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) RcT[r * 3 + c] = Rc[c * 3 + r]!;
                    mat3Mul(Rc, Sl, tmp);
                    mat3Mul(tmp, RcT, Sw);
                    waterplaneInertia(ex, ey, ez, Sw, T, tmp2);
                    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) K[(3 + r) * 6 + 3 + c]! += kappa * T[r * 3 + c]!;
                }
            }

            // velocity of the cell relative to the water
            const uwx = ws.vx;
            const uwy = ws.vy;
            const uwz = ws.vz;
            const urx = v.x + (w.y * rz - w.z * ry) - uwx;
            const ury = v.y + (w.z * rx - w.x * rz) - uwy;
            const urz = v.z + (w.x * ry - w.y * rx) - uwz;
            const speed = Math.hypot(urx, ury, urz);
            if (speed > maxSpeed) maxSpeed = speed;

            // drag on the displaced volume: force -k (v_point - u_water), linearized with the current speed
            const k = rho * V * (o.drag.linear + o.drag.quadratic * speed);
            if (k > 0) {
                addJtJ(D, k, rx, ry, rz);
                Wc[0]! += k * uwx;
                Wc[1]! += k * uwy;
                Wc[2]! += k * uwz;
                Wc[3]! += k * (ry * uwz - rz * uwy);
                Wc[4]! += k * (rz * uwx - rx * uwz);
                Wc[5]! += k * (rx * uwy - ry * uwx);
            }
            const req = Math.cbrt(V / FOUR_THIRDS_PI);
            const dAng = o.drag.angular * 0.4 * rho * V * req * req;
            D[21]! += dAng;
            D[28]! += dAng;
            D[35]! += dAng;
            addedMass += o.addedMass * rho * V;

            if (o.slamming > 0 && A > 0) {
                const vcx = v.x + (w.y * crz - w.z * cry) - uwx;
                const vcy = v.y + (w.z * crx - w.x * crz) - uwy;
                const vcz = v.z + (w.x * cry - w.y * crx) - uwz;
                const un = nx * vcx + ny * vcy + nz * vcz;
                const cs = 0.5 * rho * o.slamming * A * Math.abs(un);
                if (cs > 0) {
                    sv[0] = nx;
                    sv[1] = ny;
                    sv[2] = nz;
                    sv[3] = cry * nz - crz * ny;
                    sv[4] = crz * nx - crx * nz;
                    sv[5] = crx * ny - cry * nx;
                    addOuter6(D, sv, cs);
                    const nu = nx * uwx + ny * uwy + nz * uwz;
                    for (let i = 0; i < 6; i++) Wc[i]! += cs * nu * sv[i]!;
                }
            }
        }

        if (cellCount === 0) {
            if (o.applyWeight) {
                gravity(com.x, com.y, com.z, gi);
                const mg = m * gs;
                this.hold(body, mg * gi.x, mg * gi.y, mg * gi.z, 0, 0, 0);
            }
            return stats;
        }

        stats.submergedCells = cellCount;
        stats.submergedVolume = volume;
        stats.submergedFraction = volume / this.volume;
        stats.waterplaneArea = area;
        stats.fx = fx;
        stats.fy = fy;
        stats.fz = fz;
        stats.maxRelativeSpeed = maxSpeed;
        stats.bx = bx / volume;
        stats.by = by / volume;
        stats.bz = bz / volume;

        // inertia: translation m (+ added mass) and the world-frame tensor, with locked rotation axes held at rest
        const I = body.effectiveAngularInertia().elements;
        const free3 = this.free;
        free3[0] = I[0]! > 0;
        free3[1] = I[3]! > 0;
        free3[2] = I[5]! > 0;
        const inertia = this.inertia;
        inertia[0] = I[0]!;
        inertia[1] = inertia[3] = I[1]!;
        inertia[2] = inertia[6] = I[2]!;
        inertia[4] = I[3]!;
        inertia[5] = inertia[7] = I[4]!;
        inertia[8] = I[5]!;
        const V0 = this.V0;
        V0[0] = v.x;
        V0[1] = v.y;
        V0[2] = v.z;
        V0[3] = free3[0] ? w.x : 0;
        V0[4] = free3[1] ? w.y : 0;
        V0[5] = free3[2] ? w.z : 0;

        const V1 = this.V1;
        const Jv = this.J;
        const mt = m + addedMass;
        const dt2 = dt * dt;
        // the weight as the engine applies a force: part of the step being solved, not of the fluid force
        gravity(com.x, com.y, com.z, gi);
        const mg = m * gs;
        const Wgx = mg * gi.x;
        const Wgy = mg * gi.y;
        const Wgz = mg * gi.z;
        if (o.implicit) {
            const b = this.positionWeight;
            const a = 1 - b;
            const KV0 = this.KV0;
            for (let i = 0; i < 6; i++) {
                let sum = 0;
                for (let j = 0; j < 6; j++) sum += K[i * 6 + j]! * V0[j]!;
                KV0[i] = sum;
            }
            const A6 = this.A;
            for (let i = 0; i < 36; i++) A6[i] = dt * D[i]! + b * dt2 * K[i]!;
            A6[0]! += mt;
            A6[7]! += mt;
            A6[14]! += mt;
            for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) A6[(3 + r) * 6 + 3 + c]! += inertia[r * 3 + c]!;
            const rhs = this.rhs;
            rhs[0] = mt * V0[0]! + dt * (Wgx + Wb[0]! + Wc[0]!) - a * dt2 * KV0[0]!;
            rhs[1] = mt * V0[1]! + dt * (Wgy + Wb[1]! + Wc[1]!) - a * dt2 * KV0[1]!;
            rhs[2] = mt * V0[2]! + dt * (Wgz + Wb[2]! + Wc[2]!) - a * dt2 * KV0[2]!;
            for (let r = 0; r < 3; r++) {
                let sum = dt * (Wb[3 + r]! + Wc[3 + r]!) - a * dt2 * KV0[3 + r]!;
                for (let c = 0; c < 3; c++) sum += inertia[r * 3 + c]! * V0[3 + c]!;
                rhs[3 + r] = sum;
            }
            for (let ax = 0; ax < 3; ax++) {
                if (free3[ax]) continue;
                // a locked axis: V1 = 0 there, decoupled from everything else
                for (let j = 0; j < 6; j++) {
                    A6[(3 + ax) * 6 + j] = 0;
                    A6[j * 6 + 3 + ax] = 0;
                }
                A6[(3 + ax) * 6 + 3 + ax] = 1;
                rhs[3 + ax] = 0;
            }
            if (!solveSpd6(A6, rhs, V1, this.L)) {
                throw new RangeError("the buoyancy system is not positive definite (is the body's mass or inertia valid?)");
            }
            // F dt = dt (Wb + Wc) - dt D V1 - dt^2 K (a V0 + b V1) - Ma (V1 - V0)
            for (let i = 0; i < 6; i++) {
                let sum = dt * (Wb[i]! + Wc[i]!);
                for (let j = 0; j < 6; j++) sum -= dt * D[i * 6 + j]! * V1[j]! + dt2 * K[i * 6 + j]! * (a * V0[j]! + b * V1[j]!);
                if (i < 3) sum -= addedMass * (V1[i]! - V0[i]!);
                Jv[i] = sum;
            }
        } else {
            for (let i = 0; i < 6; i++) {
                let sum = dt * (Wb[i]! + Wc[i]!);
                for (let j = 0; j < 6; j++) sum -= dt * D[i * 6 + j]! * V0[j]!;
                Jv[i] = sum;
            }
        }
        for (let ax = 0; ax < 3; ax++) if (!free3[ax]) Jv[3 + ax] = 0;

        const inv = 1 / dt;
        const weight = o.applyWeight;
        this.hold(
            body,
            Jv[0]! * inv + (weight ? Wgx : 0),
            Jv[1]! * inv + (weight ? Wgy : 0),
            Jv[2]! * inv + (weight ? Wgz : 0),
            Jv[3]! * inv,
            Jv[4]! * inv,
            Jv[5]! * inv,
        );
        return stats;
    }

    /** Puts a force and a torque on the body and remembers them for `release`. */
    private hold(body: BuoyancyBody, fx: number, fy: number, fz: number, tx: number, ty: number, tz: number): void {
        if (
            !(
                Number.isFinite(fx) &&
                Number.isFinite(fy) &&
                Number.isFinite(fz) &&
                Number.isFinite(tx) &&
                Number.isFinite(ty) &&
                Number.isFinite(tz)
            )
        ) {
            throw new RangeError("the fluid force is not finite: check the water surface, the gravity function and the body state");
        }
        const applied = this.applied;
        applied[0] = fx;
        applied[1] = fy;
        applied[2] = fz;
        applied[3] = tx;
        applied[4] = ty;
        applied[5] = tz;
        const out = this.vec;
        out.x = fx;
        out.y = fy;
        out.z = fz;
        body.addForce(out, true);
        out.x = tx;
        out.y = ty;
        out.z = tz;
        body.addTorque(out, true);
        this.hasApplied = true;
    }

    /**
     * Takes back the force and torque the last `step` added. Call it after the world has stepped, every step: the
     * engine keeps a user force until it is subtracted. Does nothing when no force is applied.
     */
    release(body: BuoyancyBody): void {
        if (!this.hasApplied) return;
        const applied = this.applied;
        const out = this.vec;
        out.x = -applied[0]!;
        out.y = -applied[1]!;
        out.z = -applied[2]!;
        body.addForce(out, false);
        out.x = -applied[3]!;
        out.y = -applied[4]!;
        out.z = -applied[5]!;
        body.addTorque(out, false);
        this.hasApplied = false;
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Cells from a Rapier body
// ---------------------------------------------------------------------------------------------------------------

/** Rapier's ShapeType values, pinned by a test against the installed Rapier (they are not contiguous). */
export const RAPIER_SHAPE_TYPE = { ball: 0, cuboid: 1, capsule: 2, convexPolyhedron: 9, cylinder: 10, cone: 11, taperedCylinder: 19, taperedCapsule: 20 } as const;

export interface RapierColliderLike {
    shape: { type: number; radius?: number; radiusBottom?: number; radiusTop?: number; halfHeight?: number; halfExtents?: Vec3Like; vertices?: ArrayLike<number> };
    isSensor(): boolean;
    /** Null for a collider with no parent body, which has no place in a body's frame. */
    translationWrtParent(): Vec3Like | null;
    rotationWrtParent(): QuatLike | null;
}

export interface RapierBodyShapes {
    numColliders(): number;
    collider(i: number): RapierColliderLike;
}

/**
 * The hydrostatic cells of a body: one per non-sensor collider, in the body frame. Balls, cuboids, capsules,
 * cylinders, cones, tapered cylinders, tapered capsules and convex polyhedra are supported. Anything else (trimesh, heightfield, round shapes) has no
 * well-defined displaced volume here and throws instead of being left out.
 */
export function cellsFromRapierBody(body: RapierBodyShapes, options: BuildCellsOptions = {}): HydroCell[] {
    const entries: HydroShapeEntry[] = [];
    const n = body.numColliders();
    for (let i = 0; i < n; i++) {
        const c = body.collider(i);
        if (c.isSensor()) continue;
        const sh = c.shape;
        const pos = c.translationWrtParent();
        const rot = c.rotationWrtParent();
        if (!pos || !rot) throw new RangeError(`collider ${i} has no parent body, so it has no place in the body frame`);
        const place = {
            position: [pos.x, pos.y, pos.z] as const,
            rotation: [rot.x, rot.y, rot.z, rot.w] as const,
        };
        switch (sh.type) {
            case RAPIER_SHAPE_TYPE.ball:
                entries.push({ shape: { type: "sphere", radius: sh.radius! }, ...place });
                break;
            case RAPIER_SHAPE_TYPE.cuboid: {
                const h = sh.halfExtents!;
                entries.push({ shape: { type: "box", size: [2 * h.x, 2 * h.y, 2 * h.z] }, ...place });
                break;
            }
            case RAPIER_SHAPE_TYPE.capsule:
                entries.push({
                    shape: { type: "capsule", height: 2 * sh.halfHeight!, radiusTop: sh.radius!, radiusBottom: sh.radius! },
                    ...place,
                });
                break;
            case RAPIER_SHAPE_TYPE.cone:
            case RAPIER_SHAPE_TYPE.cylinder:
                entries.push({
                    shape: {
                        type: "cylinder",
                        height: 2 * sh.halfHeight!,
                        radiusTop: sh.type === RAPIER_SHAPE_TYPE.cone ? 0 : sh.radius!,
                        radiusBottom: sh.radius!,
                    },
                    ...place,
                });
                break;
            case RAPIER_SHAPE_TYPE.taperedCylinder:
            case RAPIER_SHAPE_TYPE.taperedCapsule:
                entries.push({
                    shape: {
                        type: sh.type === RAPIER_SHAPE_TYPE.taperedCylinder ? "cylinder" : "capsule",
                        height: 2 * sh.halfHeight!,
                        radiusTop: sh.radiusTop!,
                        radiusBottom: sh.radiusBottom!,
                    },
                    ...place,
                });
                break;
            case RAPIER_SHAPE_TYPE.convexPolyhedron:
                entries.push({ shape: { type: "convexHull", vertices: Array.from(sh.vertices!) }, ...place });
                break;
            default:
                throw new RangeError(
                    `collider ${i} has Rapier shape type ${sh.type}, which has no hydrostatic cell (supported: ball, cuboid, capsule, cylinder, cone, tapered cylinder, tapered capsule, convex polyhedron)`,
                );
        }
    }
    if (entries.length === 0) throw new RangeError("the body has no non-sensor colliders to displace water");
    return buildCells(entries, options);
}

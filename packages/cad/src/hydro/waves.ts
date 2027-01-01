/**
 * Deterministic Gerstner (trochoidal) wave field.
 *
 * Every wave component i has a Lagrangian rest position (x0, z0) and moves as
 *
 *     θ_i = k_i·(D_i · (x0, z0)) − ω_i·t + φ_i          k = 2π/λ,  ω = √(g·k)
 *     x   = x0 + Σ q_i·D_ix·cos θ_i                       q_i = s_i / k_i
 *     z   = z0 + Σ q_i·D_iz·cos θ_i
 *     y   = level + Σ A_i·sin θ_i
 *
 * where s_i = Q_i·k_i·A_i is the dimensionless steepness (Q_i is the sharpness
 * the caller picks). Σ s_i is kept ≤ `maxTotalSteepness` (< 1), which makes the
 * horizontal map (x0, z0) → (x, z) a diffeomorphism: its Jacobian
 * J = I − Σ s_i·sin θ_i·D_i·D_iᵀ has every eigenvalue ≥ 1 − Σ s_i > 0.
 *
 * The GPU draws a displaced grid (the Lagrangian form). Physics needs the
 * Eulerian form (height at a world x, z), so `sample` inverts the horizontal
 * map with Newton's method; J is symmetric positive definite, so the step is
 * always well defined. The same parameters can be uploaded to a shader with
 * `toUniforms()`, which keeps the CPU surface and the drawn surface identical.
 *
 * Deep water only (no bottom friction or shoaling).
 */

const TWO_PI = Math.PI * 2;
const NEWTON_TOLERANCE = 1e-9;
const NEWTON_MAX_ITERATIONS = 24;
const NEWTON_MAX_BACKTRACK = 6;

export interface WaveComponent {
    /** Crest height above the mean level, meters (half the crest-to-trough height). */
    amplitude: number;
    /** Wavelength λ in meters, > 0. Deep-water dispersion fixes the speed: ω = √(g·k). */
    wavelength: number;
    /** Travel heading in radians in the XZ plane: direction = (cos h, sin h) → (x, z). Default 0 (+X). */
    heading?: number;
    /** Sharpness Q ∈ [0, 1]: 0 is a plain sine, 1 is a full trochoid (cusp when k·A = 1). Default 1. */
    steepness?: number;
    /** Phase offset in radians. Default 0. */
    phase?: number;
}

export interface WaveFieldOptions {
    waves: readonly WaveComponent[];
    /** Mean water level (world y). Default 0. */
    level?: number;
    /** Gravity magnitude used by the dispersion relation, m/s². Default 9.81. */
    gravity?: number;
    /** Upper bound for Σ s_i; the requested sharpness is scaled down to fit. Default 0.95, must be in (0, 1). */
    maxTotalSteepness?: number;
}

/** Result of an Eulerian query. Reuse one instance to avoid allocation. */
export class WaveSample {
    /** World-space height of the surface above the queried (x, z). */
    height = 0;
    /** Unit surface normal (points out of the water). */
    nx = 0;
    ny = 1;
    nz = 0;
    /** Velocity of the water particle at the surface point (attenuated with depth when a query y was given). */
    vx = 0;
    vy = 0;
    vz = 0;
    /** Rest-plane (Lagrangian) coordinates of the surface point. */
    x0 = 0;
    z0 = 0;
    /** det J of the horizontal map; → 0 only as Σ s → 1 at a cusp. Always > 0. */
    jacobian = 1;
}

/** Flat parameter arrays for a GPU shader that implements the same formulas. */
export interface WaveUniforms {
    count: number;
    level: number;
    gravity: number;
    /** Per wave: (Dx, Dz, k, ω). */
    dirKW: Float32Array;
    /** Per wave: (A, s, φ, q) with q = s / k the horizontal displacement amplitude. */
    ampSteepPhase: Float32Array;
}

export class WaveField {
    readonly level: number;
    readonly gravity: number;
    readonly count: number;
    /** Σ s_i after clamping. */
    readonly totalSteepness: number;
    /** Factor applied to every requested sharpness (1 when no clamping was needed). */
    readonly steepnessScale: number;
    /** Σ A_i: the surface never leaves [level − maxCrest, level + maxCrest]. */
    readonly maxCrest: number;

    private readonly dirX: Float64Array;
    private readonly dirZ: Float64Array;
    private readonly k: Float64Array;
    private readonly omega: Float64Array;
    private readonly amp: Float64Array;
    private readonly steep: Float64Array;
    private readonly disp: Float64Array;
    private readonly dispOmega: Float64Array;
    private readonly phase: Float64Array;
    private readonly maxStep: number;

    private readonly sinT: Float64Array;
    private readonly cosT: Float64Array;
    private eFx = 0;
    private eFz = 0;
    private eA = 1;
    private eB = 1;
    private eC = 0;
    private eP = 0;
    private eQ = 0;
    private eH = 0;
    private readonly scratch = new WaveSample();

    constructor(options: WaveFieldOptions) {
        const waves = options.waves;
        const gravity = options.gravity ?? 9.81;
        if (!(gravity > 0) || !Number.isFinite(gravity)) {
            throw new RangeError(`WaveField: gravity must be a positive finite number, got ${gravity}`);
        }
        const cap = options.maxTotalSteepness ?? 0.95;
        if (!(cap > 0 && cap < 1)) {
            throw new RangeError(`WaveField: maxTotalSteepness must be in (0, 1), got ${cap}`);
        }
        const level = options.level ?? 0;
        if (!Number.isFinite(level)) throw new RangeError(`WaveField: level must be finite, got ${level}`);

        const n = waves.length;
        this.level = level;
        this.gravity = gravity;
        this.count = n;
        this.dirX = new Float64Array(n);
        this.dirZ = new Float64Array(n);
        this.k = new Float64Array(n);
        this.omega = new Float64Array(n);
        this.amp = new Float64Array(n);
        this.steep = new Float64Array(n);
        this.disp = new Float64Array(n);
        this.dispOmega = new Float64Array(n);
        this.phase = new Float64Array(n);
        this.sinT = new Float64Array(n);
        this.cosT = new Float64Array(n);

        let total = 0;
        let crest = 0;
        let minWavelength = Number.POSITIVE_INFINITY;
        for (let i = 0; i < n; i++) {
            const w = waves[i]!;
            const amplitude = w.amplitude;
            const wavelength = w.wavelength;
            const heading = w.heading ?? 0;
            const sharp = w.steepness ?? 1;
            const phase = w.phase ?? 0;
            if (!(amplitude >= 0) || !Number.isFinite(amplitude)) {
                throw new RangeError(`WaveField: waves[${i}].amplitude must be finite and >= 0, got ${amplitude}`);
            }
            if (!(wavelength > 0) || !Number.isFinite(wavelength)) {
                throw new RangeError(`WaveField: waves[${i}].wavelength must be finite and > 0, got ${wavelength}`);
            }
            if (wavelength < minWavelength) minWavelength = wavelength;
            if (!Number.isFinite(heading) || !Number.isFinite(phase)) {
                throw new RangeError(`WaveField: waves[${i}] heading and phase must be finite`);
            }
            if (!(sharp >= 0 && sharp <= 1)) {
                throw new RangeError(`WaveField: waves[${i}].steepness must be in [0, 1], got ${sharp}`);
            }
            const k = TWO_PI / wavelength;
            this.dirX[i] = Math.cos(heading);
            this.dirZ[i] = Math.sin(heading);
            this.k[i] = k;
            this.omega[i] = Math.sqrt(gravity * k);
            this.amp[i] = amplitude;
            this.phase[i] = phase;
            this.steep[i] = sharp * k * amplitude;
            total += this.steep[i]!;
            crest += amplitude;
        }
        const scale = total > cap ? cap / total : 1;
        for (let i = 0; i < n; i++) {
            this.steep[i] = this.steep[i]! * scale;
            this.disp[i] = this.steep[i]! / this.k[i]!;
            this.dispOmega[i] = this.disp[i]! * this.omega[i]!;
        }
        this.totalSteepness = total * scale;
        this.steepnessScale = scale;
        this.maxCrest = crest;
        this.maxStep = Number.isFinite(minWavelength) ? minWavelength * 0.25 : 1;
    }

    /**
     * Eulerian query: the surface above world (x, z) at time `t`.
     *
     * @param y optional query height. When it is below the surface the returned particle velocity is attenuated
     *          by exp(−k·depth) per component, the orbital-velocity decay of deep-water waves.
     */
    sample(x: number, z: number, t: number, out: WaveSample, y: number = Number.POSITIVE_INFINITY): WaveSample {
        let x0 = x;
        let z0 = z;
        const tol2 = NEWTON_TOLERANCE * NEWTON_TOLERANCE;
        this.evaluate(x0, z0, t);
        let rx = x0 + this.eFx - x;
        let rz = z0 + this.eFz - z;
        let res2 = rx * rx + rz * rz;
        for (let iter = 0; iter < NEWTON_MAX_ITERATIONS && res2 > tol2; iter++) {
            const curFx = this.eFx;
            const curFz = this.eFz;
            const det = this.eA * this.eB - this.eC * this.eC;
            let dx = 0;
            let dz = 0;
            let hasNewton = false;
            if (det > 1e-12 && Number.isFinite(det)) {
                dx = -(this.eB * rx - this.eC * rz) / det;
                dz = -(this.eA * rz - this.eC * rx) / det;
                const stepLen = Math.hypot(dx, dz);
                if (Number.isFinite(stepLen) && stepLen > 0) {
                    if (stepLen > this.maxStep) {
                        const s = this.maxStep / stepLen;
                        dx *= s;
                        dz *= s;
                    }
                    hasNewton = true;
                }
            }
            let accepted = false;
            if (hasNewton) {
                let alpha = 1;
                for (let bt = 0; bt < NEWTON_MAX_BACKTRACK; bt++) {
                    const nx0 = x0 + alpha * dx;
                    const nz0 = z0 + alpha * dz;
                    this.evaluate(nx0, nz0, t);
                    const nrx = nx0 + this.eFx - x;
                    const nrz = nz0 + this.eFz - z;
                    const nres2 = nrx * nrx + nrz * nrz;
                    if (nres2 < res2) {
                        x0 = nx0;
                        z0 = nz0;
                        rx = nrx;
                        rz = nrz;
                        res2 = nres2;
                        accepted = true;
                        break;
                    }
                    alpha *= 0.5;
                }
            }
            if (!accepted) {
                // Strict contraction fallback (Lipschitz constant <= totalSteepness < 1)
                const nx0 = x - curFx;
                const nz0 = z - curFz;
                this.evaluate(nx0, nz0, t);
                const nrx = nx0 + this.eFx - x;
                const nrz = nz0 + this.eFz - z;
                const nres2 = nrx * nrx + nrz * nrz;
                x0 = nx0;
                z0 = nz0;
                rx = nrx;
                rz = nrz;
                res2 = nres2;
            }
        }

        const a = this.eA;
        const b = this.eB;
        const c = this.eC;
        const det = a * b - c * c;
        const height = this.level + this.eH;
        // Surface normal = ∂P/∂z0 × ∂P/∂x0 with
        // ∂P/∂x0 = (a, p, c) and ∂P/∂z0 = (c, q, b).
        let nx = this.eQ * c - b * this.eP;
        let ny = det;
        let nz = c * this.eP - this.eQ * a;
        const inv = 1 / Math.hypot(nx, ny, nz);
        nx *= inv;
        ny *= inv;
        nz *= inv;

        const depth = y < height ? height - y : 0;
        let vx = 0;
        let vy = 0;
        let vz = 0;
        for (let i = 0; i < this.count; i++) {
            const f = depth > 0 ? Math.exp(-this.k[i]! * depth) : 1;
            const h = this.dispOmega[i]! * this.sinT[i]! * f;
            vx += h * this.dirX[i]!;
            vz += h * this.dirZ[i]!;
            vy -= this.amp[i]! * this.omega[i]! * this.cosT[i]! * f;
        }

        out.height = height;
        out.nx = nx;
        out.ny = ny;
        out.nz = nz;
        out.vx = vx;
        out.vy = vy;
        out.vz = vz;
        out.x0 = x0;
        out.z0 = z0;
        out.jacobian = det;
        return out;
    }

    /** Surface height above world (x, z). */
    heightAt(x: number, z: number, t: number): number {
        return this.sample(x, z, t, this.scratch).height;
    }

    /**
     * Lagrangian query: where the surface particle with rest position (x0, z0) is at time `t`.
     * Writes the world position into `out` (x, y, z) and returns it.
     */
    displace(x0: number, z0: number, t: number, out: { x: number; y: number; z: number }): { x: number; y: number; z: number } {
        this.evaluate(x0, z0, t);
        out.x = x0 + this.eFx;
        out.y = this.level + this.eH;
        out.z = z0 + this.eFz;
        return out;
    }

    toUniforms(): WaveUniforms {
        const n = this.count;
        const dirKW = new Float32Array(n * 4);
        const asp = new Float32Array(n * 4);
        this.writeUniformBuffers(dirKW, asp);
        return { count: n, level: this.level, gravity: this.gravity, dirKW, ampSteepPhase: asp };
    }

    /**
     * Fills caller-owned buffers so a GPU upload can run every frame without allocating.
     * Layout matches `toUniforms`: `dirKW` is `(Dx, Dz, k, ω)`, `ampSteepPhase` is `(A, s, φ, q)`.
     * Each buffer must be at least `count * 4` floats.
     */
    writeUniformBuffers(dirKW: Float32Array, ampSteepPhase: Float32Array): void {
        const n = this.count;
        if (dirKW.length < n * 4 || ampSteepPhase.length < n * 4) {
            throw new RangeError(`WaveField.writeUniformBuffers: need ${n * 4} floats in each buffer, got ${dirKW.length} and ${ampSteepPhase.length}`);
        }
        for (let i = 0; i < n; i++) {
            dirKW[i * 4] = this.dirX[i]!;
            dirKW[i * 4 + 1] = this.dirZ[i]!;
            dirKW[i * 4 + 2] = this.k[i]!;
            dirKW[i * 4 + 3] = this.omega[i]!;
            ampSteepPhase[i * 4] = this.amp[i]!;
            ampSteepPhase[i * 4 + 1] = this.steep[i]!;
            ampSteepPhase[i * 4 + 2] = this.phase[i]!;
            ampSteepPhase[i * 4 + 3] = this.disp[i]!;
        }
    }

    /** Wave-component parameters after validation: handy for tests and for building matching shaders. */
    component(i: number): { amplitude: number; wavelength: number; k: number; omega: number; steepness: number; displacement: number; dirX: number; dirZ: number; phase: number } {
        if (!(i >= 0 && i < this.count)) throw new RangeError(`WaveField.component: index ${i} out of range`);
        return {
            amplitude: this.amp[i]!,
            wavelength: TWO_PI / this.k[i]!,
            k: this.k[i]!,
            omega: this.omega[i]!,
            steepness: this.steep[i]!,
            displacement: this.disp[i]!,
            dirX: this.dirX[i]!,
            dirZ: this.dirZ[i]!,
            phase: this.phase[i]!,
        };
    }

    private evaluate(x0: number, z0: number, t: number): void {
        let fx = 0;
        let fz = 0;
        let a = 1;
        let b = 1;
        let c = 0;
        let p = 0;
        let q = 0;
        let h = 0;
        for (let i = 0; i < this.count; i++) {
            const dx = this.dirX[i]!;
            const dz = this.dirZ[i]!;
            const k = this.k[i]!;
            const theta = k * (dx * x0 + dz * z0) - this.omega[i]! * t + this.phase[i]!;
            const s = Math.sin(theta);
            const co = Math.cos(theta);
            this.sinT[i] = s;
            this.cosT[i] = co;
            const dq = this.disp[i]! * co;
            fx += dx * dq;
            fz += dz * dq;
            const ss = this.steep[i]! * s;
            a -= ss * dx * dx;
            b -= ss * dz * dz;
            c -= ss * dx * dz;
            const ak = this.amp[i]! * k * co;
            p += ak * dx;
            q += ak * dz;
            h += this.amp[i]! * s;
        }
        this.eFx = fx;
        this.eFz = fz;
        this.eA = a;
        this.eB = b;
        this.eC = c;
        this.eP = p;
        this.eQ = q;
        this.eH = h;
    }
}

export interface WaveSpectrumOptions {
    /** Seed for the deterministic generator. Default 1. */
    seed?: number;
    /** Number of components. Default 6. */
    count?: number;
    /** Longest (dominant) wavelength in meters. Default 24. */
    wavelength?: number;
    /** Amplitude of the longest component in meters. Default 0.6. */
    amplitude?: number;
    /** Mean travel heading in radians. Default 0. */
    heading?: number;
    /** Half-width of the directional spread in radians. Default 0.6. */
    spread?: number;
    /** Sharpness Q given to every component. Default 0.8. */
    steepness?: number;
    /** Each component is this fraction of the previous wavelength. Default 0.62. */
    wavelengthRatio?: number;
}

/** Small, deterministic generator (mulberry32). */
function rng(seed: number): () => number {
    let a = seed >>> 0;
    return () => {
        a = (a + 0x6d2b79f5) >>> 0;
        let t = a;
        t = Math.imul(t ^ (t >>> 15), t | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
}

/**
 * Builds a set of components with geometrically shrinking wavelengths, constant k·A (equal steepness per
 * component), a directional spread and random phases. The same options always give the same components.
 */
export function createWaveSpectrum(options: WaveSpectrumOptions = {}): WaveComponent[] {
    const count = options.count ?? 6;
    const wavelength = options.wavelength ?? 24;
    const amplitude = options.amplitude ?? 0.6;
    const heading = options.heading ?? 0;
    const spread = options.spread ?? 0.6;
    const steepness = options.steepness ?? 0.8;
    const ratio = options.wavelengthRatio ?? 0.62;
    if (!Number.isInteger(count) || count < 0) throw new RangeError(`createWaveSpectrum: count must be an integer >= 0, got ${count}`);
    if (!(wavelength > 0) || !(amplitude >= 0) || !(ratio > 0 && ratio < 1) || !(spread >= 0)) {
        throw new RangeError("createWaveSpectrum: wavelength > 0, amplitude >= 0, 0 < wavelengthRatio < 1 and spread >= 0 are required");
    }
    const rand = rng(options.seed ?? 1);
    const out: WaveComponent[] = [];
    let lambda = wavelength;
    for (let i = 0; i < count; i++) {
        out.push({
            amplitude: amplitude * (lambda / wavelength),
            wavelength: lambda,
            heading: heading + (rand() * 2 - 1) * spread,
            steepness,
            phase: rand() * TWO_PI,
        });
        lambda *= ratio;
    }
    return out;
}

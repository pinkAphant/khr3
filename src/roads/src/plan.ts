import { mulberry32 } from "math/random";
import type { XZ } from "./types.js";
import { add, clamp, ConstraintError, cross, dot, left, locate, mul, norm, sub, unit } from "./math.js";

// Cubic in the power basis, with t in [0,1].
export class Cubic {
    readonly b: XZ;
    readonly a: XZ;
    constructor(readonly p: XZ, readonly end: XZ, readonly v: XZ, w: XZ) {
        const delta = sub(end, p);
        this.b = sub(sub(mul(delta, 3), mul(v, 2)), w);
        this.a = add(add(v, w), delta, -2);
    }

    point(t: number): XZ {
        if (t === 1) return this.end;
        return add(this.p, add(this.v, add(this.b, this.a, t), t), t);
    }

    velocity(t: number): XZ {
        return add(this.v, add(mul(this.b, 2), this.a, 3 * t), t);
    }

    // Five-point Gauss-Legendre integration on intervals with bounded velocity variation.
    arc(lo: number, hi: number) {
        if (!this.a[0] && !this.a[1] && !this.b[0] && !this.b[1]) return (hi - lo) * norm(this.v);
        const h = (hi - lo) / 2, m = lo + h;
        const speed = (t: number) => norm(this.velocity(t));
        const pair = (x: number) => speed(m - h * x) + speed(m + h * x);
        return h * (0.5688888888888889 * speed(m) + 0.4786286704993665 * pair(0.5384693101056831)
            + 0.2369268850561891 * pair(0.906179845938664));
    }

    nearest(q: XZ) {
        // Stationary distances satisfy (P(t) - q) dot P'(t) = 0.
        const d = sub(this.p, q), { v, b, a } = this;
        return [0, 1, ...roots([dot(d, v), dot(v, v) + 2 * dot(d, b),
            3 * (dot(d, a) + dot(v, b)), 4 * dot(v, a) + 2 * dot(b, b), 5 * dot(a, b), 3 * dot(a, a)])];
    }
}

// Derivative roots partition a polynomial into monotone intervals.
function roots(c: number[]): number[] {
    while (c.length && c.at(-1) === 0) c.pop();
    if (c.length < 2) return [];
    const f = (t: number) => c.reduceRight((y, k) => y * t + k, 0);
    const result: number[] = [];
    let lo = 0;
    for (const hi of [...roots(c.slice(1).map((x, i) => x * (i + 1))), 1]) {
        let a = lo, b = hi;
        const fa = f(a), fb = f(b);
        if (fa * fb < 0) {
            for (let i = 0; i < 52; i++) {
                const mid = (a + b) / 2;
                if (fa * f(mid) > 0) a = mid;
                else b = mid;
            }
            result.push((a + b) / 2);
        }
        if (fb === 0 && hi < 1) result.push(hi);
        lo = hi;
    }
    return result;
}

interface Arc {
    curve: Cubic;
    lo: number;
    hi: number;
    start: number;
    end: number;
    curvatureBound: number;
}

export class Plan {
    readonly arcs: Arc[] = [];
    readonly length: number;
    constructor(readonly curves: Cubic[], minRadius = 0, halfWidth = 0) {
        let s = 0;
        function split(curve: Cubic, lo: number, hi: number, depth: number, arcs: Arc[]) {
            const mid = (lo + hi) / 2, vm = curve.velocity(mid);
            // The velocity lies in the convex hull of its quadratic Bernstein coefficients.
            const a = curve.velocity(lo), c = curve.velocity(hi);
            const b = add(mul(vm, 2), add(a, c), -0.5);
            const speed = norm(vm);
            const spread = Math.max(norm(sub(a, vm)), norm(sub(b, vm)), norm(sub(c, vm)));
            const lower = speed - spread;
            // Bernstein coefficients of cross(P', P'') on this subinterval.
            const numerator = Math.max(2 * Math.abs(cross(a, b)), Math.abs(cross(a, c)), 2 * Math.abs(cross(b, c))) / (hi - lo);
            const k = lower > 0 ? numerator / lower ** 3 : Infinity;
            const failed = k * minRadius > 1 ? "minRadius" : k * halfWidth >= 1 ? "folded pavement" : "";
            if (spread > speed * 0.12 || failed || !Number.isFinite(k)) {
                if (depth >= 24 || !speed)
                    throw new ConstraintError(`Failed ${failed || "curvature (singular heading)"}`);
                split(curve, lo, mid, depth + 1, arcs);
                split(curve, mid, hi, depth + 1, arcs);
                return;
            }
            const end = s + curve.arc(lo, hi);
            if (!(end > s && Number.isFinite(end))) throw new ConstraintError("Invalid horizontal arc length");
            arcs.push({ curve, lo, hi, start: s, end, curvatureBound: k });
            s = end;
        }
        for (const curve of curves) split(curve, 0, 1, 0, this.arcs);
        this.length = s;
    }

    at(s: number) {
        const { curve, lo, hi, start, end } = this.arcs[locate(this.arcs, s, a => a.end)];
        let t = lo + (hi - lo) * ((s - start) / (end - start));
        for (let i = 0; i < 5 && t > lo && t < hi; i++) {
            const error = curve.arc(lo, t) - (s - start);
            if (Math.abs(error) <= 1e-12) break;
            t = clamp(t - error / norm(curve.velocity(t)), lo, hi);
        }
        return { t, p: curve.point(t), v: curve.velocity(t) };
    }

    closest(q: XZ) {
        let best = Infinity, bestT = 0, closest = this.curves[0];
        for (const curve of this.curves) {
            for (const t of curve.nearest(q)) {
                const d = norm(sub(curve.point(t), q));
                if (d < best) { best = d; bestT = t; closest = curve; }
            }
        }
        const arc = this.arcs.find(a => a.curve === closest && a.hi >= bestT)!;
        return arc.start + closest.arc(arc.lo, bestT);
    }
}

export function* candidates(base: Cubic, seed: number, wander: number, spacing: number) {
    if (wander > 0) {
        const plan = new Plan([base]);
        const n = Math.ceil(plan.length / spacing);
        if (n > 1_000_000) throw new RangeError("Too many control stations");
        const controls = Array.from({ length: n + 1 }, (_, i) => plan.at(plan.length * (i / n)));
        const bits = new DataView(new ArrayBuffer(8));
        bits.setFloat64(0, seed);
        const state = mulberry32.create(bits.getUint32(0) ^ bits.getUint32(4));
        const random = () => 2 * mulberry32.sample(state) - 1;
        // Long waves can use the corridor without taking a sharp turn at each
        // control. Also try both sides of the corridor and progressively smaller deviations.
        for (const scale of [1, 0.9, -0.9, 0.5, -0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125]) {
            if (n < 2) break;
            const phase = random() * Math.PI;
            const cycles = Math.max(1, n / 16) * (1 + random() * 0.2);
            const offsets = controls.map(({ v }, i): XZ => {
                if (!i || i === n) return [0, 0];
                const u = i / n;
                const wave = Math.sin(phase + 2 * Math.PI * cycles * u);
                const taper = Math.sin(Math.PI * u) ** 2;
                const fraction = Math.abs(scale) === 0.9 ? 1 : taper * wave;
                return mul(left(unit(v)), fraction * scale * wander);
            });
            // Clamp offset Bezier handles to the budget disk. Convexity bounds the entire curve.
            const derivatives = controls.map(({ v, t }, i) => {
                if (!i || i === n) return v;
                const prev = controls[i - 1].t, next = controls[i + 1].t;
                const slope = mul(sub(offsets[i + 1], offsets[i - 1]), 1 / (next - prev));
                const limit = 3 * (wander - norm(offsets[i])) / Math.max(t - prev, next - t);
                return add(v, slope, norm(slope) ? Math.min(1, limit / norm(slope)) : 0);
            });
            yield controls.slice(1).map(({ p, t }, i) => {
                const dt = t - controls[i].t;
                return new Cubic(add(controls[i].p, offsets[i]), add(p, offsets[i + 1]),
                    mul(derivatives[i], dt), mul(derivatives[i + 1], dt));
            });
        }
    }
    yield [base];
}

import { add, clamp, ConstraintError, dot, left, mix, mul, norm, requireFinite, smooth, sub, unit } from "./math.js";
import { candidates, Cubic, Plan } from "./plan.js";
import { strip } from "./strip.js";
import type { Point, Road, RoadLink, RouteOptions, Section, Span, XZ } from "./types.js";


function terminal(span: Span) {
    if (!Array.isArray(span) || span.length !== 2 || !span.every(p => Array.isArray(p) && p.length === 3))
        throw new RangeError("Expected a span of two XYZ points");
    const [a, b] = span;
    requireFinite("Span coordinates", ...a, ...b);
    const dx = b[0] - a[0], dz = b[2] - a[2];
    const width = Math.hypot(dx, dz);
    if (!(width > 0)) throw new RangeError("Zero horizontal span width");
    const p: XZ = [(a[0] + b[0]) / 2, (a[2] + b[2]) / 2];
    const y = (a[1] + b[1]) / 2, bank = Math.atan2(b[1] - a[1], width);
    requireFinite("Span geometry", width, ...p, y, bank);
    const heading: XZ = [-dz / width || 0, dx / width || 0];
    const edges: Span = [[...a], [...b]];
    return { p, y, heading, bank, width, edges };
}

// A linear grade with equal ramps to horizontal at the two joins.
// Each ramp contributes half the rise of a constant-grade interval.
function elevation(length: number, start: number, end: number, limit: number) {
    if (start === end) return () => ({ y: start, grade: 0 });
    const ramp = (length - Math.abs(end - start) / limit) / 2;
    if (!(ramp > 0)) throw new ConstraintError("maxGrade cannot reach endpoint with level joins");
    const grade = (end - start) / (length - ramp);
    return (s: number) => {
        const d = Math.min(s, length - s);
        if (d >= ramp) return { y: start + grade * (s - ramp / 2), grade };
        const slope = grade * d / ramp;
        return { y: s < ramp ? start + slope * d / 2 : end - slope * d / 2, grade: d === 0 ? 0 : slope };
    };
}

// Project each terrain sample onto the interval reachable from the previous
// sample AND the end. Reserve half a segment for each level terminal ramp.
function terrainProfile(plan: Plan, count: number, start: number, end: number,
    limit: number, sample: NonNullable<RouteOptions["sampleHeight"]>) {
    const step = plan.length / count;
    const rise = limit * step;
    if (Math.abs(end - start) > rise * (count - 1))
        throw new ConstraintError("maxGrade cannot reach terrain endpoint with level joins");
    const heights = [start];
    for (let i = 1; i < count; i++) {
        const y = sample(...plan.at(i * step).p);
        requireFinite("Terrain height", y);
        const reach = rise * (i === 1 ? 0.5 : 1);
        const remaining = rise * (count - i - 0.5);
        heights.push(clamp(y, Math.max(heights[i - 1] - reach, end - remaining),
            Math.min(heights[i - 1] + reach, end + remaining)));
    }
    heights.push(end);
    return (s: number) => {
        if (s === plan.length) return { y: end, grade: 0 };
        const i = Math.min(count - 1, Math.floor(s / step)), t = s / step - i;
        const dy = heights[i + 1] - heights[i];
        const weight = i === 0 ? t * t : i === count - 1 ? t * (2 - t) : t;
        const slope = i === 0 ? 2 * t : i === count - 1 ? 2 * (1 - t) : 1;
        return { y: heights[i] + weight * dy, grade: slope * dy / step };
    };
}

export function connectRoad(start: Span, end: Span, options: RouteOptions = {}): Road {
    const a = terminal(start), b = terminal(end);
    const distance = norm(sub(b.p, a.p));
    if (!(distance > 0)) throw new RangeError("Coincident span centres");
    const { seed = 0, wander = 0, controlSpacing = 40, step = 1, minRadius = 0,
        maxGrade = 0.08, width, bank } = options;
    requireFinite("Route options", distance, seed, wander, controlSpacing, step, minRadius, maxGrade);
    if (step <= 0 || controlSpacing <= 0) throw new RangeError("step and controlSpacing must be positive");
    if (wander < 0 || minRadius < 0 || maxGrade < 0) throw new RangeError("Negative wander, minRadius or maxGrade");
    const base = new Cubic(a.p, b.p, mul(a.heading, distance), mul(b.heading, distance));

    function crossSection(t: number) {
        const seam = t === 0 ? a : t === 1 ? b : undefined;
        const w = width ? width(t) : mix(a.width, b.width, smooth(t));
        const roll = bank ? bank(t) : 0;
        const angle = mix(a.bank, b.bank, smooth(t)) + roll;
        requireFinite("width and bank", w, roll, angle);
        if (w <= 0) throw new RangeError("Road width must be positive");
        if (Math.abs(angle) >= Math.PI / 2) throw new RangeError("Vertical or inverted bank");
        if (seam && (Math.abs(w - seam.width) > 1e-9 || Math.abs(roll) > 1e-12))
            throw new RangeError("Width or bank does not match terminal seam");
        return { bank: seam?.bank ?? angle, halfWidth: (seam?.width ?? w) / 2 };
    }

    let maxHalfWidth = Math.max(a.width, b.width) / 2;
    if (width || bank) {
        for (let i = 0; i <= 256; i++)
            maxHalfWidth = Math.max(maxHalfWidth, crossSection(i / 256).halfWidth);
    }

    function solve(curves: Cubic[]) {
        const plan = new Plan(curves, minRadius, maxHalfWidth);
        const { length } = plan;
        const count = Math.max(options.sampleHeight ? 2 : 1, Math.ceil(length / Math.min(step, 1)));
        if (count > 2_000_000) throw new RangeError("Too many road samples");
        const profile = options.sampleHeight
            ? terrainProfile(plan, count, a.y, b.y, maxGrade, options.sampleHeight)
            : elevation(length, a.y, b.y, maxGrade);

        function at(station: number): Section {
            requireFinite("Station", station);
            const s = clamp(station, 0, length);
            const seam = s === 0 ? a : s === length ? b : undefined;
            const { p, v } = plan.at(s);
            const f = seam?.heading ?? unit(v), l = left(f);
            const { y, grade } = profile(s);
            const { bank, halfWidth } = crossSection(s / length);
            const edge = (offset: number): Point => {
                const [x, z] = add(p, l, offset);
                const h = y + offset * Math.tan(bank);
                requireFinite("Pavement", x, h, z);
                return [x, h, z];
            };
            return {
                s, pos: [p[0], y, p[1]], tangent: [f[0], 0, f[1]], left: [l[0], 0, l[1] || 0],
                grade, bank, halfWidth, edges: seam?.edges ?? [edge(-halfWidth), edge(halfWidth)],
            };
        }

        const samples: Section[] = [];
        let arc = 0;
        for (let i = 0; i <= count; i++) {
            const section = at(i === count ? length : length * i / count);
            samples.push(section);
            while (plan.arcs[arc].end < section.s) arc++;
            if (plan.arcs[arc].curvatureBound * section.halfWidth >= 1)
                throw new ConstraintError("Folded pavement");
        }
        const road: Road = {
            length, samples, at, maxGrade, ...strip(samples),
            closestPoint(x, z) {
                requireFinite("Query coordinates", x, z);
                return at(plan.closest([x, z]));
            },
        };
        return road;
    }

    const failures = new Set<string>();
    for (const curves of candidates(base, seed, wander, controlSpacing)) {
        try {
            return solve(curves);
        } catch (e) {
            if (!(e instanceof ConstraintError)) throw e;
            failures.add(e.message);
        }
    }
    throw new RangeError(`No viable route: ${[...failures].join(", ")}`);
}

function subXZ(a: Point, b: Point): XZ {
    return [a[0] - b[0], a[2] - b[2]];
}

export function branchSpan(host: Road, side: "left" | "right", fromS: number, toS: number): Span {
    if ((side !== "left" && side !== "right") || !(fromS >= 0 && fromS < toS && toS <= host.length))
        throw new RangeError("Expected a side and increasing branch stations on the host");
    const index = side === "left" ? 1 : 0;
    const a = host.at(fromS).edges[index], b = host.at(toS).edges[index];
    const mid = host.at((fromS + toS) / 2);
    const outward = subXZ(mid.edges[index], mid.pos);
    return dot(terminal([a, b]).heading, outward) > 0 ? [a, b] : [b, a];
}

export function connectBranch(host: Road, side: "left" | "right", fromS: number, toS: number,
    end: Span, options?: RouteOptions): RoadLink {
    const branch = connectRoad(branchSpan(host, side, fromS, toS), end, options);
    return { host, hostS: (fromS + toS) / 2, branch, branchS: 0 };
}

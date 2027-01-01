import type { Point, Road, Section, XZ } from "./types.js";
import { clamp, ConstraintError, dist3, mix, requireFinite } from "./math.js";

export function splitQuadAC(a: Point, b: Point, c: Point, d: Point): boolean {
    const ac = dist3(a, c), bd = dist3(b, d);
    return Math.abs(ac - bd) > 1e-9 ? ac < bd : a[1] + c[1] >= b[1] + d[1];
}

type Edge = { a: Point; b: Point; s0: number; s1: number };
type Box = { x0: number; x1: number; z0: number; z1: number };
type Segment = Box & { start: Section; end: Section; edges: Edge[] };
type Tree<T extends Box = Segment> = T | (Box & { left: Tree<T>; right: Tree<T> });
const eps = 1e-9;
const orient = (a: Point, b: Point, p: Point) =>
    (b[0] - a[0]) * (p[2] - a[2]) - (b[2] - a[2]) * (p[0] - a[0]);

export function bounds(a: Point, b: Point): Box {
    return { x0: Math.min(a[0], b[0]), x1: Math.max(a[0], b[0]), z0: Math.min(a[2], b[2]), z1: Math.max(a[2], b[2]) };
}
export function union(a: Box, b: Box): Box {
    return { x0: Math.min(a.x0, b.x0), x1: Math.max(a.x1, b.x1), z0: Math.min(a.z0, b.z0), z1: Math.max(a.z1, b.z1) };
}
function overlaps(a: Box, b: Box, r: number) {
    return a.x0 <= b.x1 + r && a.x1 >= b.x0 - r && a.z0 <= b.z1 + r && a.z1 >= b.z0 - r;
}
export function index<T extends Box>(segments: T[], lo = 0, hi = segments.length): Tree<T> {
    if (hi === lo) throw new RangeError("Empty spatial index");
    if (hi - lo === 1) return segments[lo];
    const mid = (lo + hi) >> 1;
    const left = index(segments, lo, mid), right = index(segments, mid, hi);
    return { ...union(left, right), left, right };
}
export function some<T extends Box>(tree: Tree<T>, box: Box, r: number, test: (segment: T) => boolean): boolean {
    if (!overlaps(tree, box, r)) return false;
    return "left" in tree ? some(tree.left, box, r, test) || some(tree.right, box, r, test) : test(tree);
}
export function project(p: Point, a: Point, b: Point) {
    const dx = b[0] - a[0], dz = b[2] - a[2];
    const u = p[0] - a[0], v = p[2] - a[2];
    const t = clamp((dx * u + dz * v) / (dx * dx + dz * dz || 1), 0, 1);
    return { d: Math.hypot(u - dx * t, v - dz * t), t };
}
export function touch(a: Point, b: Point, c: Point, d: Point, r: number) {
    if (!overlaps(bounds(a, b), bounds(c, d), r)) return false;
    return (orient(a, b, c) * orient(a, b, d) < 0 && orient(c, d, a) * orient(c, d, b) < 0)
        || project(a, c, d).d <= r || project(b, c, d).d <= r
        || project(c, a, b).d <= r || project(d, a, b).d <= r;
}

function segmentsOf(samples: readonly Section[]) {
    return samples.slice(1).map((end, i) => {
        const start = samples[i], s0 = start.s, s1 = end.s;
        const [a, b] = start.edges, [d, c] = end.edges;
        if (!(orient(a, b, c) > 0 && orient(b, c, d) > 0 && orient(c, d, a) > 0 && orient(d, a, b) > 0))
            throw new ConstraintError("Folded pavement at station " + s0);
        const edges = [{ a, b: d, s0, s1 }, { a: b, b: c, s0, s1 }];
        if (i === 0) edges.push({ a, b, s0, s1: s0 });
        if (i === samples.length - 2) edges.push({ a: d, b: c, s0: s1, s1 });
        return { ...union(bounds(a, b), bounds(c, d)), start, end, edges };
    });
}

export function triangle(p: Point, a: Point, b: Point, c: Point, sa: number, sb: number, sc: number) {
    const area = orient(a, b, c);
    const u = orient(b, c, p) / area, v = orient(c, a, p) / area, w = 1 - u - v;
    if (Math.min(u, v, w) < -1e-11) return;
    return { y: a[1] + v * (b[1] - a[1]) + w * (c[1] - a[1]), s: sa + v * (sb - sa) + w * (sc - sa) };
}

function pavement(tree: Tree, p: Point) {
    let hit: ReturnType<typeof triangle>;
    some(tree, bounds(p, p), eps, ({ start, end }) => {
        const [a, b] = start.edges, [d, c] = end.edges;
        hit = splitQuadAC(a, b, c, d)
            ? (triangle(p, a, b, c, start.s, start.s, end.s) ?? triangle(p, a, c, d, start.s, end.s, end.s))
            : (triangle(p, a, b, d, start.s, start.s, end.s) ?? triangle(p, b, c, d, start.s, end.s, end.s));
        return !!hit;
    });
    return hit;
}

function nearestEdge(tree: Tree, p: Point, limit = Infinity) {
    let best = { d: limit, y: 0, s: 0 };
    const lower = (b: Box) => Math.hypot(Math.max(b.x0 - p[0], 0, p[0] - b.x1), Math.max(b.z0 - p[2], 0, p[2] - b.z1));
    function search(node: Tree) {
        if (lower(node) >= best.d) return;
        if ("left" in node) {
            const { left, right } = node;
            if (lower(left) <= lower(right)) { search(left); search(right); }
            else { search(right); search(left); }
            return;
        }
        for (const { a, b, s0, s1 } of node.edges) {
            const { d, t } = project(p, a, b);
            if (d < best.d) best = { d, y: mix(a[1], b[1], t), s: mix(s0, s1, t) };
        }
    }
    search(tree);
    return best;
}

export function strip(samples: readonly Section[]): Omit<Road, "length" | "samples" | "at" | "closestPoint"> {
    const segments = segmentsOf(samples), tree = index(segments);
    for (const { edges } of segments) {
        for (const { a, b } of edges) {
            if (some(tree, bounds(a, b), 0, other => other.edges.some(({ a: c, b: d }) =>
                a !== c && a !== d && b !== c && b !== d && touch(a, b, c, d, 0))))
                throw new ConstraintError("Self-intersecting pavement outline");
        }
    }

    function contains(x: number, z: number) {
        requireFinite("Query coordinates", x, z);
        return !!pavement(tree, [x, 0, z]);
    }

    function intersects(polygon: readonly XZ[], setback = 0) {
        requireFinite("setback", setback);
        if (setback < 0 || polygon.length < 3) throw new RangeError("Expected polygon and nonnegative setback");
        const vertices = polygon.map(([x, z]): Point => {
            requireFinite("Polygon", x, z);
            return [x, 0, z];
        });
        if (contains(...polygon[0])) return true;
        const [x, , z] = samples[0].pos;
        let enclosed = false, a = vertices.at(-1)!;
        for (const b of vertices) {
            const r = setback + eps;
            if (some(tree, bounds(a, b), r, seg => seg.edges.some(e => touch(a, b, e.a, e.b, r)))) return true;
            if ((a[2] > z) !== (b[2] > z) && x < mix(a[0], b[0], (z - a[2]) / (b[2] - a[2])))
                enclosed = !enclosed;
            a = b;
        }
        return enclosed;
    }

    return {
        contains, intersects,
        distanceToEdge(x, z) {
            const inside = contains(x, z);
            const { d } = nearestEdge(tree, [x, 0, z]);
            return d <= eps ? 0 : inside ? -d : d;
        },
    };
}

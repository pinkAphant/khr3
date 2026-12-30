import {
    add, sub, norm, unit, mul, cross, dot, mix, left, ConstraintError, requireFinite,
    dist2, dist3, angle2, rotate2, intersectSegments2, polygonContainsPoint2, type Vec2,
} from "./math.js";
import { triangle, project, touch, bounds, union, index, some, splitQuadAC } from "./strip.js";
import type { Point, XZ, Road, RoadLink, Section } from "./types.js";

const xz = (p: Point): Vec2 => [p[0],p[2]];
const eps = 1e-7;

export interface Intersection extends RoadLink {
    cornerRadius?: number;
}

/** Refine a polyline intersection on the original splines. Multiple crossings need an explicit station. */
export function connectCrossing(host: Road, branch: Road, options: {cornerRadius?: number; nearS?: number} = {}): Intersection {
    if (options.nearS !== undefined) requireFinite("nearS", options.nearS);
    const hits: Intersection[] = [];
    const intervals = index(branch.samples.slice(1).map((end,k) => ({
        ...bounds(branch.samples[k].pos,end.pos), k:k+1
    })));
    for (let i=1; i<host.samples.length; i++) {
        const a=xz(host.samples[i-1].pos), b=xz(host.samples[i].pos);
        some(intervals, bounds(host.samples[i-1].pos,host.samples[i].pos), eps, ({k}) => {
            const c=xz(branch.samples[k-1].pos), d=xz(branch.samples[k].pos);
            const hit=intersectSegments2(a,b,c,d);
            if (!hit) return false;
            let s=host.samples[i-1].s+dist2(a,hit), t=branch.samples[k-1].s+dist2(c,hit);
            for (let j=0; j<8; j++) {
                const p=host.at(s), q=branch.at(t), delta=sub(xz(q.pos),xz(p.pos));
                const f=xz(p.tangent), g=xz(q.tangent), det=cross(f,g);
                if (Math.abs(det)<eps) throw new ConstraintError("Tangential crossing");
                s+=cross(delta,g)/det;
                t+=cross(delta,f)/det;
                if (norm(delta)<eps) break;
            }
            if (s<=eps || s>=host.length-eps || t<=eps || t>=branch.length-eps) return false;
            if (norm(sub(xz(host.at(s).pos),xz(branch.at(t).pos)))>eps) return false;
            if (!hits.some(h=>Math.abs(h.hostS-s)<eps))
                hits.push({host,branch,hostS:s,branchS:t,cornerRadius:options.cornerRadius});
            return false;
        });
    }
    if (!hits.length) throw new ConstraintError("No interior crossing");
    if (hits.length>1 && options.nearS===undefined) throw new ConstraintError("Ambiguous crossing, specify nearS");
    const near=options.nearS??0;
    return hits.sort((a,b)=>Math.abs(a.hostS-near)-Math.abs(b.hostS-near))[0];
}

interface Arm {
    road: Road;
    sign: number;
    station: number;
    width: number;
    direction: Vec2;
    cut: number;
    seam: Section;
}

function junction(link: Intersection, radius: number) {
    const {host,hostS,branch,branchS}=link;
    if (radius<=0 || !Number.isFinite(radius)) throw new RangeError("Invalid corner radius");
    if (!(hostS>0 && hostS<host.length && branchS>=0 && branchS<branch.length))
        throw new RangeError("Invalid junction stations");
    const center=host.at(hostS).pos, origin=branch.at(branchS).pos;
    const arms: Arm[]=[];
    function arm(road:Road, station:number, sign:number) {
        const seam=road.at(station);
        arms.push({road,station,sign,seam,cut:0,width:seam.halfWidth,direction:mul(xz(seam.tangent),sign)});
    }
    arm(host,hostS,-1);
    arm(host,hostS,1);
    arm(branch,branchS,1);
    if (branchS>0) {
        if (dist3(center,origin)>0.05)
            throw new ConstraintError("Declare only coincident at-grade crossings");
        arm(branch,branchS,-1);
    } else {
        // A T joins the host pavement along a span, which can be banked or graded.
        let midpoint = 0;
        for (const [x,y,z] of branch.at(0).edges) {
            const section = host.closestPoint(x,z);
            midpoint += section.s / 2;
            const delta = sub([x,z], xz(section.pos));
            const lateral = dot(delta, xz(section.left));
            const pavement = section.pos[1] + lateral * Math.tan(section.bank);
            if (Math.abs(dot(delta, xz(section.tangent))) > 0.05 ||
                Math.abs(lateral) > section.halfWidth + 0.05 || Math.abs(y - pavement) > 0.05)
                throw new ConstraintError("T-junction must meet the host pavement at grade");
        }
        if (Math.abs(midpoint - hostS) > 0.05)
            throw new ConstraintError("T-junction does not match the declared host station");
    }
    const angle=(a:Arm)=>Math.atan2(a.direction[1],a.direction[0]);
    arms.sort((a,b)=>angle(a)-angle(b));
    const next=(i:number)=>arms[(i+1)%arms.length];
    // Distance to the corner between two offset lines, plus the tangent
    // run of the circular fillet. A branch starts at the host's outer edge.
    for (const [i,a] of arms.entries()) {
        const b=next(i), sin=cross(a.direction,b.direction), cos=dot(a.direction,b.direction);
        if (cos < -1+eps) continue;
        if (sin<eps) throw new ConstraintError("Insufficient approach angle");
        for (const [p,q] of [[a,b],[b,a]]) {
            const reach=(q.width+p.width*cos+radius*(1+cos))/sin;
            const offset=dot(sub(xz(p.seam.pos),xz(center)),p.direction);
            p.cut=Math.max(p.cut,reach-offset+0.6);
        }
    }
    for (const a of arms) {
        const s=a.station+a.sign*a.cut;
        if (s<=0 || s>=a.road.length) throw new ConstraintError("Road too short to trim");
        a.seam=a.road.at(s);
    }
    const boundary:Point[]=[];
    for (const [i,a] of arms.entries()) {
        const b=next(i);
        const ai=a.sign===1?0:1, bi=b.sign===1?1:0;
        const p=a.seam.edges[ai], q=b.seam.edges[bi];
        boundary.push(a.seam.edges[1-ai],p);
        const pa=a.road.at(a.seam.s+a.sign*0.001).edges[ai];
        const qb=b.road.at(b.seam.s+b.sign*0.001).edges[bi];
        const u=unit(sub(xz(pa),xz(p))), v=unit(sub(xz(qb),xz(q)));
        if (a.road===b.road) {
            // The uninterrupted side of a T follows the original samples.
            const mids=a.road.samples.filter(s=>s.s>Math.min(a.seam.s,b.seam.s) && s.s<Math.max(a.seam.s,b.seam.s));
            if (a.seam.s>b.seam.s) mids.reverse();
            for (const s of mids) boundary.push(s.edges[ai]);
            continue;
        }
        const delta=sub(xz(p),xz(q)), det=cross(u,v);
        if (det<=eps) throw new ConstraintError("Inverted junction");
        const turn=Math.PI-angle2(u,v), run=radius*Math.tan(turn/2);
        const da=cross(delta,v)/det-run, db=cross(delta,u)/det-run;
        if (Math.min(da,db)<-eps) throw new ConstraintError("Corner does not fit approach geometry");
        const start=add(xz(p),u,-da), pivot=add(start,left(u),-radius);
        const length=da+radius*turn+db, steps=Math.ceil(turn*12);
        for (let j=0; j<=steps; j++) {
            const phi=turn*j/steps, d=da+radius*phi;
            if (d<eps || length-d<eps) continue;
            const [x,z]=rotate2(start,pivot,-phi);
            boundary.push([x,mix(p[1],q[1],d/length),z]);
        }
    }
    return {arms,boundary,center};
}

function pointInTriXZ(p: Vec2, a: Vec2, b: Vec2, c: Vec2): boolean {
    const c1 = cross(sub(b, a), sub(p, a));
    const c2 = cross(sub(c, b), sub(p, b));
    const c3 = cross(sub(a, c), sub(p, c));
    const neg = c1 < -1e-12 || c2 < -1e-12 || c3 < -1e-12;
    const pos = c1 > 1e-12 || c2 > 1e-12 || c3 > 1e-12;
    return !(neg && pos);
}

/**
 * Triangulate a simple CCW XZ junction polygon while preserving the interior `center` crown/bank
 * elevation vertex: uses a direct star fan when `center` sees every boundary edge, and falls back
 * to ear-clipping + interior `center` insertion on concave curved-host T-junctions.
 */
function triangulateBoundary(points: readonly Point[], center: Point): Array<[Point, Point, Point]> {
    const ring: Point[] = [];
    for (const p of points) {
        const prev = ring[ring.length - 1];
        if (!prev || dist2(xz(prev), xz(p)) > eps) ring.push(p);
    }
    while (ring.length > 2 && dist2(xz(ring[0]!), xz(ring[ring.length - 1]!)) <= eps) {
        ring.pop();
    }
    const n = ring.length;
    if (n < 3) throw new ConstraintError("Folded or degenerate junction");

    const pts2 = ring.map(xz);
    let area2 = 0;
    for (let i = 0; i < n; i++) area2 += cross(pts2[i]!, pts2[(i + 1) % n]!);
    if (!(area2 > 0)) throw new ConstraintError("Folded or degenerate junction");

    const c2 = xz(center);
    let starShaped = true;
    for (let i = 0; i < n; i++) {
        const a = pts2[i]!, b = pts2[(i + 1) % n]!;
        if (!(cross(sub(b, a), sub(c2, a)) > eps)) {
            starShaped = false;
            break;
        }
    }
    if (starShaped) {
        const fan: Array<[Point, Point, Point]> = [];
        for (let i = 0; i < n; i++) fan.push([ring[i]!, ring[(i + 1) % n]!, center]);
        return fan;
    }

    const indices = Array.from({ length: n }, (_, i) => i);
    const tris: Array<[Point, Point, Point]> = [];
    let guard = 0;
    while (indices.length > 3 && guard++ < n * n) {
        let clipped = false;
        const m = indices.length;
        for (let i = 0; i < m; i++) {
            const a = indices[(i + m - 1) % m]!;
            const b = indices[i]!;
            const c = indices[(i + 1) % m]!;
            const pa = pts2[a]!, pb = pts2[b]!, pc = pts2[c]!;
            if (cross(sub(pb, pa), sub(pc, pa)) <= 1e-12) continue;
            let inside = false;
            for (let j = 0; j < m; j++) {
                const u = indices[j]!;
                if (u === a || u === b || u === c) continue;
                if (pointInTriXZ(pts2[u]!, pa, pb, pc)) {
                    inside = true;
                    break;
                }
            }
            if (!inside) {
                tris.push([ring[a]!, ring[b]!, ring[c]!]);
                indices.splice(i, 1);
                clipped = true;
                break;
            }
        }
        if (!clipped) {
            // Remove collinear vertex if present
            let dropped = false;
            for (let i = 0; i < indices.length; i++) {
                const a = indices[(i + indices.length - 1) % indices.length]!;
                const b = indices[i]!;
                const c = indices[(i + 1) % indices.length]!;
                if (Math.abs(cross(sub(pts2[b]!, pts2[a]!), sub(pts2[c]!, pts2[a]!))) <= 1e-12) {
                    indices.splice(i, 1);
                    dropped = true;
                    break;
                }
            }
            if (!dropped) throw new ConstraintError("Folded or degenerate junction");
        }
    }
    if (indices.length === 3) {
        const [a, b, c] = indices as [number, number, number];
        if (cross(sub(pts2[b]!, pts2[a]!), sub(pts2[c]!, pts2[a]!)) > 0) {
            tris.push([ring[a]!, ring[b]!, ring[c]!]);
        }
    }
    if (!tris.length) throw new ConstraintError("Folded or degenerate junction");

    // Insert interior `center` vertex when strictly inside a triangle or on an interior diagonal.
    for (let i = 0; i < tris.length; i++) {
        const [a, b, c] = tris[i]!;
        const pa = xz(a), pb = xz(b), pc = xz(c);
        const w0 = cross(sub(pb, pa), sub(c2, pa));
        const w1 = cross(sub(pc, pb), sub(c2, pb));
        const w2 = cross(sub(pa, pc), sub(c2, pc));
        if (w0 > eps && w1 > eps && w2 > eps) {
            tris.splice(i, 1, [a, b, center], [b, c, center], [c, a, center]);
            return tris;
        }
        const edge: [Point, Point, Point] | null =
            Math.abs(w0) <= eps && w1 > eps && w2 > eps ? [a, b, c]
            : Math.abs(w1) <= eps && w2 > eps && w0 > eps ? [b, c, a]
            : Math.abs(w2) <= eps && w0 > eps && w1 > eps ? [c, a, b]
            : null;
        if (edge) {
            const [u, v, w] = edge;
            const twinIdx = tris.findIndex((t, j) =>
                j !== i &&
                ((t[0] === v && t[1] === u) || (t[1] === v && t[2] === u) || (t[2] === v && t[0] === u)),
            );
            if (twinIdx >= 0) {
                const twin = tris[twinIdx]!;
                const d = twin[0] === v && twin[1] === u ? twin[2]
                    : twin[1] === v && twin[2] === u ? twin[0] : twin[1];
                const hi = Math.max(i, twinIdx), lo = Math.min(i, twinIdx);
                tris.splice(hi, 1);
                tris.splice(lo, 1, [u, center, w], [center, v, w], [v, center, d], [center, u, d]);
                return tris;
            }
        }
    }
    return tris;
}

export function buildRoadNetwork(roads: readonly Road[], connections: readonly Intersection[] = [],
    options: {cornerRadius?:number} = {}) {
    const neighbors=new Map(roads.map(r=>[r,new Set<Road>()]));
    const cuts=new Map(roads.map(r=>[r,[] as {from:Section;to:Section}[]]));
    const vertices:Point[]=[], ids=new Map<string,number>(), faces:number[]=[];
    const boundary=new Map<string,[number,number]>();
    function id(point:Point) {
        const vx = Math.fround(point[0]) || 0;
        const vy = Math.fround(point[1]) || 0;
        const vz = Math.fround(point[2]) || 0;
        const key = `${vx}:${vy}:${vz}`;
        const existing=ids.get(key);
        if (existing!==undefined) return existing;
        const i=vertices.length;
        const vertex: Point = [vx, vy, vz];
        requireFinite("Float32 road vertex", ...vertex);
        vertices.push(vertex);
        ids.set(key,i);
        return i;
    }
    function face(a:Point,b:Point,c:Point) {
        const i=id(a), j=id(b), k=id(c);
        const p=xz(vertices[i]), q=xz(vertices[j]), r=xz(vertices[k]);
        if (!(cross(sub(q,p),sub(r,p))>0)) throw new ConstraintError("Folded or degenerate junction");
        faces.push(i,k,j);
        for (const [u,v] of [[i,k],[k,j],[j,i]]) {
            if (!boundary.delete(v+":"+u)) boundary.set(u+":"+v,[u,v]);
        }
    }
    const junctions=connections.map(link=>{
        const {host,branch}=link;
        if (host===branch || !neighbors.has(host) || !neighbors.has(branch))
            throw new RangeError("Connection needs two different roads in the network");
        neighbors.get(host)!.add(branch);
        neighbors.get(branch)!.add(host);
        const {arms,boundary,center}=junction(link, link.cornerRadius??options.cornerRadius??2);
        for (const road of [host,branch]) {
            const from=arms.find(a=>a.road===road && a.sign<0)?.seam ?? road.samples[0];
            const to=arms.find(a=>a.road===road && a.sign>0)!.seam;
            cuts.get(road)!.push({from,to});
        }
        for (const [a, b, c] of triangulateBoundary(boundary, center)) face(a, b, c);
        return {center,link,seams:arms.map(a=>a.seam)};
    });
    for (const [road,intervals] of cuts) {
        let current=road.samples[0];
        function ribbon(end:Section) {
            if (end.s<current.s) throw new ConstraintError("Overlapping junctions");
            if (end.s===current.s) return;
            const parts=road.samples.filter(s=>s.s>current.s+eps && s.s<end.s-eps);
            parts.push(end);
            for (const s of parts) {
                const [a,b]=current.edges,[d,c]=s.edges;
                if (splitQuadAC(a,b,c,d)) {
                    face(a,b,c);
                    face(a,c,d);
                } else {
                    face(a,b,d);
                    face(b,c,d);
                }
                current=s;
            }
        }
        for (const gap of intervals.sort((a,b)=>a.from.s-b.from.s)) {
            ribbon(gap.from);
            current=gap.to;
        }
        ribbon(road.samples.at(-1)!);
    }
    const edges=Array.from(boundary.values(),([i,j])=>[vertices[i],vertices[j]]);
    const surface = faces.length ? index(Array.from({length:faces.length/3},(_,n)=>{
        const i=n*3, a=vertices[faces[i]], b=vertices[faces[i+1]], c=vertices[faces[i+2]];
        return {...union(bounds(a,b),bounds(b,c)),i};
    })) : undefined;
    function heightsAt(x:number,z:number) {
        requireFinite("Coordinates",x,z);
        const hits:number[]=[];
        const point:Point=[x,0,z];
        if (surface) some(surface,bounds(point,point),eps,({i})=>{
            const t=triangle(point,vertices[faces[i]],vertices[faces[i+1]],vertices[faces[i+2]],0,0,0);
            if (t && !hits.some(y=>Math.abs(y-t.y)<eps)) hits.push(t.y);
            return false;
        });
        return hits.sort((a,b)=>a-b);
    }
    const contains=(x:number,z:number)=>heightsAt(x,z).length>0;
    function distanceToEdge(x:number,z:number) {
        const p:Point=[x,0,z];
        let d=Infinity;
        for (const [a,b] of edges) d=Math.min(d,project(p,a,b).d);
        return d<eps?0:contains(x,z)?-d:d;
    }
    function clearance(polygon:readonly XZ[]) {
        if (polygon.length<3 || polygon.some(p=>p.length!==2 || !p.every(Number.isFinite))) throw new RangeError("Invalid polygon");
        const flat=polygon.flat();
        if (contains(...polygon[0])) return 0;
        const points=polygon.map(([x,z]):Point=>[x,0,z]);
        let d=Infinity;
        for (const [a,b] of edges) {
            if (polygonContainsPoint2(flat,polygon.length,xz(a))) return 0;
            let p=points.at(-1)!;
            for (const q of points) {
                if (touch(a,b,p,q,eps)) return 0;
                d=Math.min(d,project(a,p,q).d,project(b,p,q).d,project(p,a,b).d,project(q,a,b).d);
                p=q;
            }
        }
        return d;
    }
    function intersects(polygon:readonly XZ[],setback=0) {
        requireFinite("Setback",setback);
        if (setback<0) throw new RangeError("Negative setback");
        return clearance(polygon)<=setback+eps;
    }
    function reachable(from:Road) {
        if (!neighbors.has(from)) throw new RangeError("Unknown road");
        const seen=new Set([from]);
        for (const r of seen) for (const next of neighbors.get(r)!) seen.add(next);
        return seen;
    }
    return {positions:new Float32Array(vertices.flat()),indices:new Uint32Array(faces),junctions,
        neighbors,reachable,contains,heightsAt,distanceToEdge,clearance,intersects};
}

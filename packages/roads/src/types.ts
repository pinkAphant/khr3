export type Point = readonly [x: number, y: number, z: number];
export type Span = readonly [a: Point, b: Point];
export type XZ = readonly [x: number, z: number];

export interface RouteOptions {
    sampleHeight?: (x: number, z: number) => number; // preferred elevation between fixed terminals
    seed?: number;            // default 0
    wander?: number;          // lateral displacement budget in meters, default 0
    controlSpacing?: number;  // horizontal meters, default 40
    step?: number;            // maximum sample spacing in meters, default 1
    minRadius?: number;       // horizontal meters, additional constraint when supplied
    maxGrade?: number;        // absolute rise/run, default 0.08
    bank?: (t: number) => number;  // extra roll in radians, zero at both ends
    width?: (t: number) => number; // full horizontal width in meters, must match ends
}

export interface Section {
    s: number;
    pos: Point;
    tangent: Point;           // horizontal unit tangent
    left: Point;              // horizontal unit lateral, +X when heading +Z
    grade: number;
    bank: number;
    halfWidth: number;
    edges: Span;
}

export interface Road {
    readonly maxGrade?: number;
    readonly length: number;  // horizontal centerline arc length in meters
    readonly samples: readonly Section[];
    at(s: number): Section;
    closestPoint(x: number, z: number): Section;
    contains(x: number, z: number): boolean;
    distanceToEdge(x: number, z: number): number;
    intersects(polygon: readonly XZ[], setback?: number): boolean;
}

export interface RoadLink {
    host: Road;
    hostS: number;
    branch: Road;
    branchS: number;
}

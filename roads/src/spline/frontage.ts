/**
 * Lots along a road: evenly spaced plots on either side, set back from the edge, facing the road.
 * Towns, villages and cities (see `@khr3/c12` settlements) place buildings on these.
 */
import type { Road, V3 } from "./road.js";

export interface FrontageLot {
  /** Arc length of the lot's centre along the road. */
  s: number;
  side: "left" | "right";
  /** Lot front-centre on the ground (metres), `setback` beyond the road edge. */
  front: V3;
  /** Unit horizontal direction from the lot toward the road. */
  facing: V3;
  /** Road surface height at the lot. */
  groundY: number;
}

export interface FrontageOptions {
  /** Lot pitch along the road (metres). */
  spacing: number;
  /** Gap between the road edge and the lot front (metres). */
  setback: number;
  /** Skip this much road at each end (metres). */
  margin?: number;
  sides?: ReadonlyArray<"left" | "right">;
}

export function frontage(road: Road, o: FrontageOptions): FrontageLot[] {
  if (!(o.spacing > 0) || !(o.setback >= 0)) throw new RangeError("frontage: spacing must be > 0 and setback >= 0");
  const margin = o.margin ?? o.spacing / 2;
  if (![o.spacing, o.setback, margin, road.length].every(Number.isFinite) || margin < 0 || road.length / o.spacing > 2_000_000)
    throw new RangeError("frontage: invalid margin or spacing");
  const sides = o.sides ?? ["left", "right"];
  const out: FrontageLot[] = [];
  for (let s = margin; s <= road.length - margin + 1e-9; s += o.spacing) {
    const f = road.at(s);
    for (const side of sides) {
      const k = (side === "left" ? 1 : -1) * (road.halfWidth + o.setback);
      out.push({
        s,
        side,
        front: [f.pos[0] + f.left[0] * k, f.pos[1], f.pos[2] + f.left[2] * k],
        facing: side === "left" ? [-f.left[0], 0, -f.left[2]] : [f.left[0], 0, f.left[2]],
        groundY: f.pos[1],
      });
    }
  }
  return out;
}

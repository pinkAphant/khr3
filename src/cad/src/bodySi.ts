/**
 * Canonical `[1, 1, 1]` SI humanoid capsule constants, `<Ecctrl>` locomotion tuning,
 * and standard held-item socket IDs (`+Y` up, `+Z` forward, `minY = 0`).
 */

export type BodyPerspective = "first" | "third";

export interface BodySiConstants {
    /** `<Ecctrl capsuleHalfHeight>` in metres. */
    readonly capsuleHalfHeight: number;
    /** `<Ecctrl capsuleRadius>` in metres. */
    readonly capsuleRadius: number;
    /** `<Ecctrl floatHeight>` in metres. */
    readonly floatHeight: number;
    /** Eye height above the floor in metres. */
    readonly eyeHeight: number;
    /** Camera dolly distance in first person (metres). The lens sits this far behind the orbit target. */
    readonly firstPersonDistance: number;
    /**
     * How far the first-person lens sits in front of the nasal tip (metres).
     * The orbit target must lead the tip by `firstPersonDistance + firstPersonLensClearance`,
     * or the lens remains inside the skull.
     */
    readonly firstPersonLensClearance: number;
    /** Camera dolly distance in third person (metres). */
    readonly thirdPersonDistance: number;
}

/** 1.75 m standing adult: `2 * 0.50 + 2 * 0.30 + 0.15 = 1.75 m`, eye at `1.62 m`. */
export const BODY_SI: BodySiConstants = Object.freeze({
    capsuleHalfHeight: 0.5,
    capsuleRadius: 0.3,
    floatHeight: 0.15,
    eyeHeight: 1.62,
    firstPersonDistance: 0.02,
    firstPersonLensClearance: 0.04,
    thirdPersonDistance: 3.2,
});

export const BODY_MOVE_TUNE = Object.freeze({
    maxWalkVel: 2.5,
    maxRunVel: 9.0,
    accDeltaTime: 0.96,
    decDeltaTime: 0.9,
    slideGripFactor: 1.0,
    moveImpulsePointOffset: 0,
    airDragFactor: 0.85,
    enableToggleRun: false as const,
});

export type BodySocketId = "Socket_Hand_R" | "Socket_Hand_L" | "Socket_Head" | "Socket_Back";

export const BODY_SOCKET_IDS: readonly BodySocketId[] = Object.freeze([
    "Socket_Hand_R",
    "Socket_Hand_L",
    "Socket_Head",
    "Socket_Back",
]);

function assertBodySi(b: BodySiConstants): void {
    for (const [k, v] of Object.entries(b)) {
        if (!(typeof v === "number" && Number.isFinite(v) && v >= 0)) {
            throw new RangeError(`BODY_SI.${k} must be a finite non-negative number, got ${String(v)}`);
        }
    }
    if (!(b.capsuleRadius > 0)) {
        throw new RangeError("BODY_SI.capsuleRadius must be > 0");
    }
}

/** Rigid-body centre height when standing at rest on flat ground (`0.95 m`). */
export function bodyRestCenterY(b: BodySiConstants = BODY_SI): number {
    assertBodySi(b);
    return b.floatHeight + b.capsuleRadius + b.capsuleHalfHeight;
}

/** Total standing height from floor to the top of the capsule (`1.75 m`). */
export function bodyStandingHeight(b: BodySiConstants = BODY_SI): number {
    return bodyRestCenterY(b) + b.capsuleHalfHeight + b.capsuleRadius;
}

/** Camera target offset above the rigid-body centre (`0.67 m`). */
export function bodyEyeOffsetY(b: BodySiConstants = BODY_SI): number {
    const off = b.eyeHeight - bodyRestCenterY(b);
    if (!(off > 0)) {
        throw new RangeError("BODY_SI.eyeHeight must sit above the body centre");
    }
    return off;
}

/** Camera dolly distance for `"first"` (`firstPersonDistance`) or `"third"` (`thirdPersonDistance`) person. */
export function bodyCameraDistance(perspective: BodyPerspective = "first", b: BodySiConstants = BODY_SI): number {
    assertBodySi(b);
    return perspective === "first" ? b.firstPersonDistance : b.thirdPersonDistance;
}

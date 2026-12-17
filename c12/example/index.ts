import {
    Ex,
    ROOT3,
    toFloat,
    latticePose,
    localSockets,
    worldSockets,
    snapPose,
    poseEq,
    buildFootprint,
    instanceBatches,
} from "../dist/index.js";

console.log("ROOT3 * ROOT3 =", toFloat(Ex.mul(ROOT3, ROOT3)));

const own = localSockets("FoundationTriangle").findIndex((s) => s.kind === "edge" && s.yaw === 10);
let pose = latticePose(8, 4, 0);
const first = pose;
for (let i = 0; i < 6; i++) {
    const target = worldSockets("FoundationTriangle", pose).find(
        (s) => s.kind === "edge" && s.yaw === (2 + pose.yaw) % 12,
    )!;
    pose = snapPose("FoundationTriangle", target, own);
}
console.log("6-triangle ring closed exactly:", poseEq(pose, first));

if (!poseEq(pose, first)) throw new Error("Ring did not close");
const building = buildFootprint("hall", first, 2, 3, 2);
console.log("Piece batches:", instanceBatches(building.pieces).map(b => [b.kind, b.count]));

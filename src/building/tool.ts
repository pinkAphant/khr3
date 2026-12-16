import {
    PIECE_KINDS, poseFromJSON, validateBlueprint, type PlacementIndex, type PieceKind, type PiecePoseJSON,
} from "../../c12/src/index.js";

type WirePiece = { id: string; kind: PieceKind; pose: PiecePoseJSON };

// Bound untrusted integers and shifts before invoking BigInt arithmetic.
const digits = /^-?[0-9]{1,64}$/;
const maxShift = 64;
const maxPieces = 4096;
const maxId = 128;

function validPiece(p: unknown): p is WirePiece {
    if (!p || typeof p !== "object" || Object.keys(p).length !== 3) return false;
    const { id, kind, pose } = p as Partial<WirePiece>;
    if (!kind || !PIECE_KINDS.includes(kind) || typeof id !== "string" || !id.length || id.length > maxId)
        return false;
    if (!Array.isArray(pose) || pose.length !== 2 || !Number.isInteger(pose[1]) || pose[1] < 0 || pose[1] >= 12)
        return false;
    const xyz = pose[0];
    return Array.isArray(xyz) && xyz.length === 3 && xyz.every(s =>
        Array.isArray(s) && s.length === 3 && typeof s[0] === "string" && digits.test(s[0]) &&
        typeof s[1] === "string" && digits.test(s[1]) && Number.isInteger(s[2]) && s[2] >= 0 && s[2] <= maxShift);
}

/** Supply definition to tools/list and call with tools/call arguments. Only the host supplies world state. */
export function createBuildingTool(current: () => PlacementIndex) {
    const integer = { type: "string", pattern: digits.source };
    const scalar = { type: "array", minItems: 3, maxItems: 3, prefixItems: [
        integer, integer, { type: "integer", minimum: 0, maximum: maxShift },
    ] };
    const pose = { type: "array", minItems: 2, maxItems: 2, prefixItems: [
        { type: "array", minItems: 3, maxItems: 3, items: scalar },
        { type: "integer", minimum: 0, maximum: 11 },
    ] };
    const item = {
        type: "object", additionalProperties: false, required: ["id", "kind", "pose"],
        properties: { id: { type: "string", minLength: 1, maxLength: maxId }, kind: { enum: PIECE_KINDS }, pose },
    };
    return {
        definition: {
            name: "check_build",
            description: "Check ordered C12 placements without building. Pose is [[x,y,z],yaw]. Each coordinate is [a,b,k] for (a+b√3)/2^k metres, with a and b decimal strings. Yaw is in 30-degree steps.",
            annotations: { readOnlyHint: true },
            inputSchema: {
                type: "object" as const, additionalProperties: false, required: ["pieces"],
                properties: { pieces: { type: "array", maxItems: maxPieces, items: item } },
            },
        },
        call(args: unknown) {
            const pieces = args && typeof args === "object" && "pieces" in args && Object.keys(args).length === 1 && args.pieces;
            if (!Array.isArray(pieces) || pieces.length > maxPieces || !pieces.every(validPiece))
                return { isError: true, content: [{ type: "text" as const, text: `Expected up to ${maxPieces} pieces with id, kind and a C12 JSON pose.` }] };
            const result = validateBlueprint(current(), pieces.map(({ id, kind, pose }) => ({ id, kind, pose: poseFromJSON(pose) })));
            return { structuredContent: result, content: [{ type: "text" as const, text: JSON.stringify(result) }] };
        },
    };
}

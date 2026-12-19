export interface DetentStage {
    at: number;
    impulseNs?: number;
}

/** Indexed click-clack joint: discrete detent stages plus a breakaway impulse. */
export interface ClickClackJointRecord {
    kind: "click-clack";
    detentStages: readonly DetentStage[];
    breakawayImpulseNs: number;
}

export interface PieceRecord {
    id: string;
    joint?: ClickClackJointRecord;
}

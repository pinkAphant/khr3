import * as THREE from "three";
import { exportSceneToRawGlb } from "./exporter.js";
import { KhrValidationError } from "./types.js";

export interface KhrReplayPose {
    position: readonly [number, number, number] | THREE.Vector3;
    quaternion: readonly [number, number, number, number] | THREE.Quaternion;
}

export interface KhrReplayTrackData {
    readonly nodeName: string;
    readonly times: Float32Array;
    readonly positions: Float32Array;
    readonly quaternions: Float32Array;
}

export interface KhrReplayExportOptions {
    clipName?: string;
    onlyVisible?: boolean;
}

export type KhrReplayTracksInput =
    | KhrReplayRecorder
    | THREE.AnimationClip
    | readonly (THREE.KeyframeTrack | KhrReplayTrackData)[];

interface MutableTrackBuffers {
    count: number;
    capacity: number;
    times: Float32Array;
    positions: Float32Array;
    quaternions: Float32Array;
}

const INITIAL_CAPACITY = 64;
const TIME_EPS = 1e-9;

function createTrackBuffers(initialCapacity = INITIAL_CAPACITY): MutableTrackBuffers {
    return {
        count: 0,
        capacity: initialCapacity,
        times: new Float32Array(initialCapacity),
        positions: new Float32Array(initialCapacity * 3),
        quaternions: new Float32Array(initialCapacity * 4),
    };
}

function growBuffers(buf: MutableTrackBuffers): void {
    const nextCap = buf.capacity * 2;
    const nextTimes = new Float32Array(nextCap);
    nextTimes.set(buf.times);
    const nextPositions = new Float32Array(nextCap * 3);
    nextPositions.set(buf.positions);
    const nextQuats = new Float32Array(nextCap * 4);
    nextQuats.set(buf.quaternions);
    buf.capacity = nextCap;
    buf.times = nextTimes;
    buf.positions = nextPositions;
    buf.quaternions = nextQuats;
}

function readPositionTuple(
    pos: readonly [number, number, number] | THREE.Vector3,
    nodeName: string,
): [number, number, number] {
    const x = Array.isArray(pos) ? pos[0] : (pos as THREE.Vector3).x;
    const y = Array.isArray(pos) ? pos[1] : (pos as THREE.Vector3).y;
    const z = Array.isArray(pos) ? pos[2] : (pos as THREE.Vector3).z;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
        throw new KhrValidationError(`KhrReplayRecorder: non-finite position for node "${nodeName}"`);
    }
    return [x, y, z];
}

function readNormalizedQuatTuple(
    quat: readonly [number, number, number, number] | THREE.Quaternion,
    nodeName: string,
): [number, number, number, number] {
    const x = Array.isArray(quat) ? quat[0] : (quat as THREE.Quaternion).x;
    const y = Array.isArray(quat) ? quat[1] : (quat as THREE.Quaternion).y;
    const z = Array.isArray(quat) ? quat[2] : (quat as THREE.Quaternion).z;
    const w = Array.isArray(quat) ? quat[3] : (quat as THREE.Quaternion).w;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z) || !Number.isFinite(w)) {
        throw new KhrValidationError(`KhrReplayRecorder: non-finite quaternion for node "${nodeName}"`);
    }
    const len = Math.hypot(x, y, z, w);
    if (!(len > 1e-8))
        return [0, 0, 0, 1];
    return [x / len, y / len, z / len, w / len];
}

function isObject3D(entry: THREE.Object3D | KhrReplayPose): entry is THREE.Object3D {
    return typeof (entry as THREE.Object3D).isObject3D === "boolean" && (entry as THREE.Object3D).isObject3D;
}

/**
 * Records variable-`dt` object trajectories into packed `Float32Array` timestamped buffers
 * (accumulating exact `delta` seconds per step, never hardcoded `1/60`) and builds Three.js
 * `VectorKeyframeTrack` (`.position`) and `QuaternionKeyframeTrack` (`.quaternion`) instances.
 */
export class KhrReplayRecorder {
    private _elapsed = 0;
    private _frameCount = 0;
    private _recording = true;
    private readonly _tracks = new Map<string, MutableTrackBuffers>();

    get elapsedTime(): number {
        return this._elapsed;
    }

    get frameCount(): number {
        return this._frameCount;
    }

    get isRecording(): boolean {
        return this._recording;
    }

    get nodeNames(): string[] {
        return [...this._tracks.keys()];
    }

    start(): void {
        this._recording = true;
    }

    stop(): void {
        this._recording = false;
    }

    reset(): void {
        this._elapsed = 0;
        this._frameCount = 0;
        this._tracks.clear();
    }

    advance(deltaSeconds: number): number {
        if (!Number.isFinite(deltaSeconds) || deltaSeconds < 0) {
            throw new KhrValidationError(`KhrReplayRecorder.advance: expected finite delta >= 0, got ${String(deltaSeconds)}`);
        }
        this._elapsed += deltaSeconds;
        return this._elapsed;
    }

    capturePose(
        nodeName: string,
        position: readonly [number, number, number] | THREE.Vector3,
        quaternion: readonly [number, number, number, number] | THREE.Quaternion,
        time: number = this._elapsed,
    ): void {
        if (!nodeName)
            throw new KhrValidationError("KhrReplayRecorder.capturePose: nodeName must be non-empty");
        if (!Number.isFinite(time) || time < 0) {
            throw new KhrValidationError(`KhrReplayRecorder.capturePose: invalid timestamp ${String(time)} for "${nodeName}"`);
        }
        const [px, py, pz] = readPositionTuple(position, nodeName);
        const [qx, qy, qz, qw] = readNormalizedQuatTuple(quaternion, nodeName);

        let buf = this._tracks.get(nodeName);
        if (!buf) {
            buf = createTrackBuffers();
            this._tracks.set(nodeName, buf);
        }

        let writeIdx = buf.count;
        if (writeIdx > 0) {
            const prevTime = buf.times[writeIdx - 1];
            if (time < prevTime - TIME_EPS) {
                throw new KhrValidationError(
                    `KhrReplayRecorder.capturePose: non-monotonic timestamp ${time} < ${prevTime} for "${nodeName}"`,
                );
            }
            if (Math.abs(time - prevTime) <= TIME_EPS) {
                writeIdx -= 1;
            }
        }

        if (writeIdx >= buf.capacity)
            growBuffers(buf);

        buf.times[writeIdx] = time;
        const pOff = writeIdx * 3;
        buf.positions[pOff] = px;
        buf.positions[pOff + 1] = py;
        buf.positions[pOff + 2] = pz;
        const qOff = writeIdx * 4;
        buf.quaternions[qOff] = qx;
        buf.quaternions[qOff + 1] = qy;
        buf.quaternions[qOff + 2] = qz;
        buf.quaternions[qOff + 3] = qw;
        buf.count = writeIdx + 1;
    }

    captureObject(nodeName: string, object: THREE.Object3D, time: number = this._elapsed): void {
        this.capturePose(nodeName, object.position, object.quaternion, time);
    }

    recordFrame(
        deltaSeconds: number,
        entries:
            | ReadonlyMap<string, THREE.Object3D | KhrReplayPose>
            | Readonly<Record<string, THREE.Object3D | KhrReplayPose>>,
    ): number {
        if (!this._recording)
            return this._elapsed;
        const t = this.advance(deltaSeconds);
        this._frameCount += 1;
        const iterable = entries instanceof Map ? entries.entries() : Object.entries(entries);
        for (const [nodeName, entry] of iterable) {
            if (isObject3D(entry))
                this.captureObject(nodeName, entry, t);
            else
                this.capturePose(nodeName, entry.position, entry.quaternion, t);
        }
        return t;
    }

    getTracks(): KhrReplayTrackData[] {
        const out: KhrReplayTrackData[] = [];
        for (const [nodeName, buf] of this._tracks) {
            if (buf.count === 0)
                continue;
            out.push({
                nodeName,
                times: buf.times.slice(0, buf.count),
                positions: buf.positions.slice(0, buf.count * 3),
                quaternions: buf.quaternions.slice(0, buf.count * 4),
            });
        }
        return out;
    }

    toKeyframeTracks(): THREE.KeyframeTrack[] {
        const tracks: THREE.KeyframeTrack[] = [];
        for (const t of this.getTracks()) {
            tracks.push(new THREE.VectorKeyframeTrack(`${t.nodeName}.position`, t.times, t.positions));
            tracks.push(new THREE.QuaternionKeyframeTrack(`${t.nodeName}.quaternion`, t.times, t.quaternions));
        }
        return tracks;
    }

    toAnimationClip(name = "Replay"): THREE.AnimationClip {
        return new THREE.AnimationClip(name, -1, this.toKeyframeTracks());
    }
}

function isKeyframeTrack(item: THREE.KeyframeTrack | KhrReplayTrackData): item is THREE.KeyframeTrack {
    return item instanceof THREE.KeyframeTrack || typeof (item as unknown as { getValueSize?: unknown }).getValueSize === "function";
}

function buildAnimationClip(tracks: KhrReplayTracksInput, clipName: string): THREE.AnimationClip {
    if (tracks instanceof THREE.AnimationClip) {
        if (tracks.name === clipName)
            return tracks;
        return new THREE.AnimationClip(clipName, tracks.duration, tracks.tracks, tracks.blendMode);
    }
    if (tracks instanceof KhrReplayRecorder) {
        return tracks.toAnimationClip(clipName);
    }
    const kfTracks: THREE.KeyframeTrack[] = [];
    for (const item of tracks) {
        if (isKeyframeTrack(item)) {
            kfTracks.push(item);
        }
        else {
            if (item.times.length === 0)
                continue;
            kfTracks.push(new THREE.VectorKeyframeTrack(`${item.nodeName}.position`, item.times, item.positions));
            kfTracks.push(new THREE.QuaternionKeyframeTrack(`${item.nodeName}.quaternion`, item.times, item.quaternions));
        }
    }
    return new THREE.AnimationClip(clipName, -1, kfTracks);
}

/**
 * Serializes `sceneRoot` and variable-`dt` replay `tracks` into a binary glTF 2.0 `.glb` buffer
 * via Three.js `GLTFExporter` (`binary: true`, `animations: [clip]`).
 */
export async function exportReplayGlb(
    tracks: KhrReplayTracksInput,
    sceneRoot: THREE.Object3D,
    options?: KhrReplayExportOptions,
): Promise<ArrayBuffer> {
    if (!sceneRoot)
        throw new KhrValidationError("exportReplayGlb: sceneRoot is required");
    const clipName = options?.clipName ?? "Replay";
    const clip = buildAnimationClip(tracks, clipName);
    if (clip.tracks.length === 0)
        throw new KhrValidationError("exportReplayGlb: at least one non-empty keyframe track is required");
    for (const track of clip.tracks) {
        if (track.times.length === 0)
            throw new KhrValidationError(`exportReplayGlb: track "${track.name}" has zero keyframes`);
        for (let i = 0; i < track.times.length; i++) {
            if (!Number.isFinite(track.times[i]))
                throw new KhrValidationError(`exportReplayGlb: track "${track.name}" has non-finite timestamp`);
        }
        for (let i = 0; i < track.values.length; i++) {
            if (!Number.isFinite(track.values[i]))
                throw new KhrValidationError(`exportReplayGlb: track "${track.name}" has non-finite value`);
        }
    }

    return exportSceneToRawGlb(sceneRoot, {
        animations: [clip],
        ...(options?.onlyVisible === undefined ? {} : { onlyVisible: options.onlyVisible }),
    });
}

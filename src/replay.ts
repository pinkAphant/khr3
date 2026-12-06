import * as THREE from "three";
import { exportSceneToRawGlb } from "./exporter.js";
import { KhrValidationError } from "./types.js";

export interface KhrReplayPose {
    position: readonly [number, number, number] | THREE.Vector3;
    quaternion: readonly [number, number, number, number] | THREE.Quaternion;
}

export interface KhrReplayTrackData {
    readonly nodeName: string;
    readonly targetUuid?: string;
    readonly times: Float32Array;
    readonly positions: Float32Array;
    readonly quaternions: Float32Array;
}

export interface KhrReplayExportOptions {
    clipName?: string;
    onlyVisible?: boolean;
}

export type KhrReplayEvictionPolicy = "ring" | "stop";

export interface KhrReplayRecorderOptions {
    maxFrames?: number;
    maxDurationSeconds?: number;
    evictionPolicy?: KhrReplayEvictionPolicy;
    initialCapacity?: number;
}

export type KhrReplayTracksInput =
    | KhrReplayRecorder
    | THREE.AnimationClip
    | readonly (THREE.KeyframeTrack | KhrReplayTrackData)[];

interface MutableTrackBuffers {
    nodeName: string;
    targetUuid?: string;
    head: number;
    count: number;
    capacity: number;
    times: Float32Array;
    positions: Float32Array;
    quaternions: Float32Array;
}

const DEFAULT_MAX_FRAMES = 18_000;
const DEFAULT_MAX_DURATION_SECONDS = 600;
const DEFAULT_INITIAL_CAPACITY = 64;
const TIME_EPS = 1e-9;

function createTrackBuffers(nodeName: string, targetUuid: string | undefined, initialCapacity: number): MutableTrackBuffers {
    return {
        nodeName,
        ...(targetUuid ? { targetUuid } : {}),
        head: 0,
        count: 0,
        capacity: initialCapacity,
        times: new Float32Array(initialCapacity),
        positions: new Float32Array(initialCapacity * 3),
        quaternions: new Float32Array(initialCapacity * 4),
    };
}

function linearizeTrackBuffers(buf: MutableTrackBuffers): {
    times: Float32Array;
    positions: Float32Array;
    quaternions: Float32Array;
} {
    const { head, count, capacity } = buf;
    if (count === 0) {
        return {
            times: new Float32Array(0),
            positions: new Float32Array(0),
            quaternions: new Float32Array(0),
        };
    }
    if (head === 0 || head + count <= capacity) {
        return {
            times: buf.times.slice(head, head + count),
            positions: buf.positions.slice(head * 3, (head + count) * 3),
            quaternions: buf.quaternions.slice(head * 4, (head + count) * 4),
        };
    }
    const firstLen = capacity - head;
    const secondLen = count - firstLen;
    const times = new Float32Array(count);
    times.set(buf.times.subarray(head, capacity), 0);
    times.set(buf.times.subarray(0, secondLen), firstLen);

    const positions = new Float32Array(count * 3);
    positions.set(buf.positions.subarray(head * 3, capacity * 3), 0);
    positions.set(buf.positions.subarray(0, secondLen * 3), firstLen * 3);

    const quaternions = new Float32Array(count * 4);
    quaternions.set(buf.quaternions.subarray(head * 4, capacity * 4), 0);
    quaternions.set(buf.quaternions.subarray(0, secondLen * 4), firstLen * 4);

    return { times, positions, quaternions };
}

function growBuffers(buf: MutableTrackBuffers, maxFrames: number): void {
    const nextCap = Math.min(buf.capacity * 2, maxFrames);
    if (nextCap <= buf.capacity)
        return;
    const linear = linearizeTrackBuffers(buf);
    const nextTimes = new Float32Array(nextCap);
    nextTimes.set(linear.times);
    const nextPositions = new Float32Array(nextCap * 3);
    nextPositions.set(linear.positions);
    const nextQuats = new Float32Array(nextCap * 4);
    nextQuats.set(linear.quaternions);
    buf.head = 0;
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
 * Returns a deterministic `"Parent/Child"` hierarchy path from `sceneRoot` (or the nearest
 * unnamed root) down to `node`.
 */
export function getReplayNodePath(node: THREE.Object3D, sceneRoot?: THREE.Object3D): string {
    if (sceneRoot && node === sceneRoot)
        return node.name || node.uuid;
    const parts: string[] = [];
    for (let cur: THREE.Object3D | null = node; cur && cur !== sceneRoot; cur = cur.parent) {
        if (!sceneRoot && !cur.parent && !cur.name)
            break;
        parts.push(cur.name || cur.uuid);
    }
    parts.reverse();
    return parts.join("/");
}

/**
 * Records bounded variable-`dt` object trajectories into packed `Float32Array` timestamped
 * buffers (accumulating exact `delta` seconds per step, never hardcoded `1/60`) and builds
 * Three.js `VectorKeyframeTrack` (`.position`) and `QuaternionKeyframeTrack` (`.quaternion`) instances.
 */
export class KhrReplayRecorder {
    private readonly _maxFrames: number;
    private readonly _maxDurationSeconds: number;
    private readonly _evictionPolicy: KhrReplayEvictionPolicy;
    private readonly _initialCapacity: number;
    private _elapsed = 0;
    private _frameCount = 0;
    private _droppedFrameCount = 0;
    private _recording = true;
    private _inRecordFrame = false;
    private _frameEvictedCount = 0;
    private _lastEvictedTime = -Infinity;
    private readonly _tracks = new Map<string, MutableTrackBuffers>();

    constructor(options: KhrReplayRecorderOptions = {}) {
        const maxFrames = options.maxFrames ?? DEFAULT_MAX_FRAMES;
        if (!Number.isInteger(maxFrames) || maxFrames < 1) {
            throw new KhrValidationError(`KhrReplayRecorder: maxFrames must be an integer >= 1, got ${String(maxFrames)}`);
        }
        const maxDurationSeconds = options.maxDurationSeconds ?? DEFAULT_MAX_DURATION_SECONDS;
        if (!Number.isFinite(maxDurationSeconds) || maxDurationSeconds <= 0) {
            throw new KhrValidationError(
                `KhrReplayRecorder: maxDurationSeconds must be finite > 0, got ${String(maxDurationSeconds)}`,
            );
        }
        const evictionPolicy = options.evictionPolicy ?? "ring";
        if (evictionPolicy !== "ring" && evictionPolicy !== "stop") {
            throw new KhrValidationError(`KhrReplayRecorder: invalid evictionPolicy "${String(evictionPolicy)}"`);
        }
        const rawInitCap = options.initialCapacity ?? DEFAULT_INITIAL_CAPACITY;
        if (!Number.isInteger(rawInitCap) || rawInitCap < 1) {
            throw new KhrValidationError(
                `KhrReplayRecorder: initialCapacity must be an integer >= 1, got ${String(rawInitCap)}`,
            );
        }
        this._maxFrames = maxFrames;
        this._maxDurationSeconds = maxDurationSeconds;
        this._evictionPolicy = evictionPolicy;
        this._initialCapacity = Math.min(rawInitCap, maxFrames);
    }

    get maxFrames(): number {
        return this._maxFrames;
    }

    get maxDurationSeconds(): number {
        return this._maxDurationSeconds;
    }

    get evictionPolicy(): KhrReplayEvictionPolicy {
        return this._evictionPolicy;
    }

    get droppedFrameCount(): number {
        return this._droppedFrameCount;
    }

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
        return [...this._tracks.values()].map((t) => t.nodeName);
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
        this._droppedFrameCount = 0;
        this._inRecordFrame = false;
        this._frameEvictedCount = 0;
        this._lastEvictedTime = -Infinity;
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
        this.capturePoseInternal(nodeName, position, quaternion, time);
    }

    captureObject(object: THREE.Object3D, time?: number): void;
    captureObject(nodeName: string, object: THREE.Object3D, time?: number): void;
    captureObject(
        nodeNameOrObject: string | THREE.Object3D,
        objectOrTime?: THREE.Object3D | number,
        maybeTime?: number,
    ): void {
        if (typeof nodeNameOrObject === "string") {
            const object = objectOrTime as THREE.Object3D;
            const time = maybeTime ?? this._elapsed;
            this.capturePoseInternal(nodeNameOrObject, object.position, object.quaternion, time, object.uuid);
            return;
        }
        const object = nodeNameOrObject;
        const time = typeof objectOrTime === "number" ? objectOrTime : this._elapsed;
        this.capturePoseInternal(getReplayNodePath(object), object.position, object.quaternion, time, object.uuid);
    }

    private noteEviction(evictedCount: number, time: number): void {
        if (evictedCount <= 0)
            return;
        if (this._inRecordFrame) {
            if (evictedCount > this._frameEvictedCount)
                this._frameEvictedCount = evictedCount;
            return;
        }
        if (Math.abs(time - this._lastEvictedTime) > TIME_EPS) {
            this._droppedFrameCount += evictedCount;
            this._lastEvictedTime = time;
        }
    }

    private capturePoseInternal(
        nodeName: string,
        position: readonly [number, number, number] | THREE.Vector3,
        quaternion: readonly [number, number, number, number] | THREE.Quaternion,
        time: number,
        targetUuid?: string,
    ): void {
        if (!this._recording)
            return;
        if (!nodeName)
            throw new KhrValidationError("KhrReplayRecorder.capturePose: nodeName must be non-empty");
        if (!Number.isFinite(time) || time < 0) {
            throw new KhrValidationError(`KhrReplayRecorder.capturePose: invalid timestamp ${String(time)} for "${nodeName}"`);
        }
        const [px, py, pz] = readPositionTuple(position, nodeName);
        const [qx, qy, qz, qw] = readNormalizedQuatTuple(quaternion, nodeName);

        const key = targetUuid ? `uuid:${targetUuid}` : `name:${nodeName}`;
        let buf = this._tracks.get(key);
        if (!buf && targetUuid) {
            const legacy = this._tracks.get(`name:${nodeName}`);
            if (legacy && !legacy.targetUuid) {
                this._tracks.delete(`name:${nodeName}`);
                legacy.targetUuid = targetUuid;
                this._tracks.set(key, legacy);
                buf = legacy;
            }
        }
        if (!buf && !targetUuid) {
            const matchingUuidTracks = [...this._tracks.values()].filter((t) => t.nodeName === nodeName);
            if (matchingUuidTracks.length === 1)
                buf = matchingUuidTracks[0];
        }
        if (!buf) {
            buf = createTrackBuffers(nodeName, targetUuid, this._initialCapacity);
            this._tracks.set(key, buf);
        }

        if (buf.count > 0) {
            const lastSlot = (buf.head + buf.count - 1) % buf.capacity;
            const prevTime = buf.times[lastSlot];
            if (time < prevTime - TIME_EPS) {
                throw new KhrValidationError(
                    `KhrReplayRecorder.capturePose: non-monotonic timestamp ${time} < ${prevTime} for "${nodeName}"`,
                );
            }
            if (Math.abs(time - prevTime) <= TIME_EPS) {
                this.writeSlot(buf, lastSlot, time, px, py, pz, qx, qy, qz, qw);
                return;
            }
        }

        if (this._evictionPolicy === "stop") {
            const exceedsFrames = buf.count >= this._maxFrames;
            const exceedsDuration =
                buf.count > 0 && time - buf.times[buf.head] > this._maxDurationSeconds + TIME_EPS;
            if (exceedsFrames || exceedsDuration) {
                this._recording = false;
                return;
            }
        }

        let evictedThisCall = 0;
        if (this._evictionPolicy === "ring" && buf.count > 0) {
            while (buf.count > 1 && time - buf.times[buf.head] > this._maxDurationSeconds + TIME_EPS) {
                buf.head = (buf.head + 1) % buf.capacity;
                buf.count -= 1;
                evictedThisCall += 1;
            }
        }

        if (buf.count === buf.capacity && buf.capacity < this._maxFrames) {
            growBuffers(buf, this._maxFrames);
        }

        let writeSlotIdx: number;
        if (buf.count < buf.capacity) {
            writeSlotIdx = (buf.head + buf.count) % buf.capacity;
            buf.count += 1;
        }
        else {
            writeSlotIdx = buf.head;
            buf.head = (buf.head + 1) % buf.capacity;
            evictedThisCall += 1;
        }

        this.writeSlot(buf, writeSlotIdx, time, px, py, pz, qx, qy, qz, qw);
        this.noteEviction(evictedThisCall, time);
    }

    private writeSlot(
        buf: MutableTrackBuffers,
        slot: number,
        time: number,
        px: number,
        py: number,
        pz: number,
        qx: number,
        qy: number,
        qz: number,
        qw: number,
    ): void {
        buf.times[slot] = time;
        const pOff = slot * 3;
        buf.positions[pOff] = px;
        buf.positions[pOff + 1] = py;
        buf.positions[pOff + 2] = pz;
        const qOff = slot * 4;
        buf.quaternions[qOff] = qx;
        buf.quaternions[qOff + 1] = qy;
        buf.quaternions[qOff + 2] = qz;
        buf.quaternions[qOff + 3] = qw;
    }

    recordFrame(
        deltaSeconds: number,
        entries:
            | ReadonlyMap<string, THREE.Object3D | KhrReplayPose>
            | Readonly<Record<string, THREE.Object3D | KhrReplayPose>>,
    ): number {
        if (!this._recording)
            return this._elapsed;
        const nextTime = this._elapsed + deltaSeconds;
        if (!Number.isFinite(deltaSeconds) || deltaSeconds < 0) {
            throw new KhrValidationError(`KhrReplayRecorder.advance: expected finite delta >= 0, got ${String(deltaSeconds)}`);
        }
        if (this._evictionPolicy === "stop") {
            let maxCount = 0;
            let oldestTime = Infinity;
            for (const buf of this._tracks.values()) {
                if (buf.count > maxCount)
                    maxCount = buf.count;
                if (buf.count > 0 && buf.times[buf.head] < oldestTime)
                    oldestTime = buf.times[buf.head];
            }
            if (maxCount >= this._maxFrames || (maxCount > 0 && nextTime - oldestTime > this._maxDurationSeconds + TIME_EPS)) {
                this._recording = false;
                return this._elapsed;
            }
        }

        const t = this.advance(deltaSeconds);
        this._frameCount += 1;
        this._inRecordFrame = true;
        this._frameEvictedCount = 0;
        try {
            const iterable = entries instanceof Map ? entries.entries() : Object.entries(entries);
            for (const [nodeName, entry] of iterable) {
                if (isObject3D(entry))
                    this.capturePoseInternal(nodeName, entry.position, entry.quaternion, t, entry.uuid);
                else
                    this.capturePoseInternal(nodeName, entry.position, entry.quaternion, t);
            }
            this._droppedFrameCount += this._frameEvictedCount;
        }
        finally {
            this._inRecordFrame = false;
            this._frameEvictedCount = 0;
        }
        return t;
    }

    getTracks(): KhrReplayTrackData[] {
        const out: KhrReplayTrackData[] = [];
        for (const buf of this._tracks.values()) {
            if (buf.count === 0)
                continue;
            const linear = linearizeTrackBuffers(buf);
            out.push({
                nodeName: buf.nodeName,
                ...(buf.targetUuid ? { targetUuid: buf.targetUuid } : {}),
                times: linear.times,
                positions: linear.positions,
                quaternions: linear.quaternions,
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

interface SceneNodeLookup {
    byUuid: Map<string, THREE.Object3D>;
    byName: Map<string, THREE.Object3D[]>;
    byRelPath: Map<string, THREE.Object3D[]>;
}

function buildSceneNodeLookup(sceneRoot: THREE.Object3D): SceneNodeLookup {
    const byUuid = new Map<string, THREE.Object3D>();
    const byName = new Map<string, THREE.Object3D[]>();
    const byRelPath = new Map<string, THREE.Object3D[]>();

    const push = (map: Map<string, THREE.Object3D[]>, key: string, obj: THREE.Object3D): void => {
        if (!key)
            return;
        const list = map.get(key);
        if (list)
            list.push(obj);
        else
            map.set(key, [obj]);
    };

    sceneRoot.traverse((obj) => {
        byUuid.set(obj.uuid, obj);
        if (obj.name)
            push(byName, obj.name, obj);
        const relPath = getReplayNodePath(obj, sceneRoot);
        push(byRelPath, relPath, obj);
        if (sceneRoot.name && obj !== sceneRoot) {
            push(byRelPath, `${sceneRoot.name}/${relPath}`, obj);
        }
    });

    return { byUuid, byName, byRelPath };
}

function splitTrackName(trackName: string): { target: string; propSuffix: string } {
    const dot = trackName.lastIndexOf(".");
    if (dot <= 0)
        throw new KhrValidationError(`exportReplayGlb: invalid track name "${trackName}"`);
    return {
        target: trackName.slice(0, dot),
        propSuffix: trackName.slice(dot + 1),
    };
}

function resolveReplayTarget(
    lookup: SceneNodeLookup,
    sceneRoot: THREE.Object3D,
    target: string,
    targetUuid?: string,
): THREE.Object3D {
    if (targetUuid) {
        const hit = lookup.byUuid.get(targetUuid);
        if (!hit)
            throw new KhrValidationError(`exportReplayGlb: target UUID "${targetUuid}" ("${target}") not found in sceneRoot`);
        return hit;
    }
    const uuidHit = lookup.byUuid.get(target);
    if (uuidHit)
        return uuidHit;
    if (target === "." || (target === sceneRoot.name && target.length > 0 && (lookup.byName.get(target)?.length ?? 0) === 1))
        return target === "." ? sceneRoot : lookup.byName.get(target)![0];
    if (target.includes("/")) {
        const hits = lookup.byRelPath.get(target) ?? [];
        if (hits.length === 0)
            throw new KhrValidationError(`exportReplayGlb: hierarchical path "${target}" not found in sceneRoot`);
        if (hits.length > 1)
            throw new KhrValidationError(`exportReplayGlb: ambiguous hierarchical path "${target}" (${hits.length} matches)`);
        return hits[0];
    }
    const nameHits = lookup.byName.get(target) ?? [];
    if (nameHits.length === 0)
        throw new KhrValidationError(`exportReplayGlb: node "${target}" not found in sceneRoot`);
    if (nameHits.length > 1) {
        throw new KhrValidationError(
            `exportReplayGlb: ambiguous node name "${target}" matched ${nameHits.length} nodes in sceneRoot; use captureObject() or "Parent/Child" path`,
        );
    }
    return nameHits[0];
}

function isKeyframeTrack(item: THREE.KeyframeTrack | KhrReplayTrackData): item is THREE.KeyframeTrack {
    return item instanceof THREE.KeyframeTrack || typeof (item as unknown as { getValueSize?: unknown }).getValueSize === "function";
}

function cloneTrackWithName(track: THREE.KeyframeTrack, name: string): THREE.KeyframeTrack {
    const times = new Float32Array(track.times);
    const values = new Float32Array(track.values);
    const interp = track.getInterpolation();
    if (track instanceof THREE.QuaternionKeyframeTrack || name.endsWith(".quaternion")) {
        return new THREE.QuaternionKeyframeTrack(name, times, values, interp);
    }
    if (track instanceof THREE.VectorKeyframeTrack || name.endsWith(".position") || name.endsWith(".scale")) {
        return new THREE.VectorKeyframeTrack(name, times, values, interp);
    }
    const cloned = track.clone();
    cloned.name = name;
    return cloned;
}

function buildBoundClip(
    tracks: KhrReplayTracksInput,
    sceneRoot: THREE.Object3D,
    clipName: string,
): THREE.AnimationClip {
    const lookup = buildSceneNodeLookup(sceneRoot);
    const boundTracks: THREE.KeyframeTrack[] = [];

    const bindRawTrack = (track: THREE.KeyframeTrack, explicitUuid?: string): void => {
        const { target, propSuffix } = splitTrackName(track.name);
        const resolved = resolveReplayTarget(lookup, sceneRoot, target, explicitUuid);
        if (resolved === sceneRoot && (sceneRoot as THREE.Scene).isScene) {
            throw new KhrValidationError(
                `exportReplayGlb: cannot animate THREE.Scene root directly ("${target}"); animate child nodes inside a Group or Scene`,
            );
        }
        boundTracks.push(cloneTrackWithName(track, `${resolved.uuid}.${propSuffix}`));
    };

    if (tracks instanceof THREE.AnimationClip) {
        for (const t of tracks.tracks)
            bindRawTrack(t);
        return new THREE.AnimationClip(clipName, tracks.duration, boundTracks, tracks.blendMode);
    }

    const items: ReadonlyArray<THREE.KeyframeTrack | KhrReplayTrackData> =
        tracks instanceof KhrReplayRecorder ? tracks.getTracks() : tracks;

    for (const item of items) {
        if (isKeyframeTrack(item)) {
            bindRawTrack(item);
        }
        else {
            if (item.times.length === 0)
                continue;
            const resolved = resolveReplayTarget(lookup, sceneRoot, item.nodeName, item.targetUuid);
            if (resolved === sceneRoot && (sceneRoot as THREE.Scene).isScene) {
                throw new KhrValidationError(
                    `exportReplayGlb: cannot animate THREE.Scene root directly ("${item.nodeName}"); animate child nodes inside a Group or Scene`,
                );
            }
            boundTracks.push(
                new THREE.VectorKeyframeTrack(`${resolved.uuid}.position`, new Float32Array(item.times), new Float32Array(item.positions)),
            );
            boundTracks.push(
                new THREE.QuaternionKeyframeTrack(`${resolved.uuid}.quaternion`, new Float32Array(item.times), new Float32Array(item.quaternions)),
            );
        }
    }

    return new THREE.AnimationClip(clipName, -1, boundTracks);
}

/**
 * Serializes `sceneRoot` and variable-`dt` replay `tracks` into a binary glTF 2.0 `.glb` buffer
 * via Three.js `GLTFExporter` (`binary: true`, `animations: [clip]`), resolving duplicate names
 * safely via `targetUuid` or `"Parent/Child"` hierarchy paths without mutating `node.name`.
 */
export async function exportReplayGlb(
    tracks: KhrReplayTracksInput,
    sceneRoot: THREE.Object3D,
    options?: KhrReplayExportOptions,
): Promise<ArrayBuffer> {
    if (!sceneRoot)
        throw new KhrValidationError("exportReplayGlb: sceneRoot is required");
    const clipName = options?.clipName ?? "Replay";
    const clip = buildBoundClip(tracks, sceneRoot, clipName);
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

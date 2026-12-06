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

export type KhrReplayTracksInput =
    | KhrReplayRecorder
    | THREE.AnimationClip
    | readonly (THREE.KeyframeTrack | KhrReplayTrackData)[];

interface MutableTrackBuffers {
    nodeName: string;
    targetUuid?: string;
    count: number;
    capacity: number;
    times: Float32Array;
    positions: Float32Array;
    quaternions: Float32Array;
}

const INITIAL_CAPACITY = 64;
const TIME_EPS = 1e-9;

function createTrackBuffers(nodeName: string, targetUuid?: string, initialCapacity = INITIAL_CAPACITY): MutableTrackBuffers {
    return {
        nodeName,
        ...(targetUuid ? { targetUuid } : {}),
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

        let key = targetUuid ? `uuid:${targetUuid}` : `name:${nodeName}`;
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
            buf = createTrackBuffers(nodeName, targetUuid);
            this._tracks.set(key, buf);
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
                this.capturePoseInternal(nodeName, entry.position, entry.quaternion, t, entry.uuid);
            else
                this.capturePoseInternal(nodeName, entry.position, entry.quaternion, t);
        }
        return t;
    }

    getTracks(): KhrReplayTrackData[] {
        const out: KhrReplayTrackData[] = [];
        for (const buf of this._tracks.values()) {
            if (buf.count === 0)
                continue;
            out.push({
                nodeName: buf.nodeName,
                ...(buf.targetUuid ? { targetUuid: buf.targetUuid } : {}),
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

import { BufferGeometry, Float32BufferAttribute, Mesh, type Object3D, type Vector3Tuple } from "three";
import { finalizeGeometry } from "./mesh.js";
import { taggedPanel as panelSolid } from "./panels.js";

/** Indices in one authoring frame, before material and joint partitioning. */
export interface PanelSource {
    positions: (readonly [number, number, number])[];
    faces: Record<string, Vector3Tuple[]>;
}

const partitions = new WeakMap<BufferGeometry, { source: PanelSource; tag: string; pivot: Vector3Tuple }>();

export function recordPanel(
    geometry: BufferGeometry,
    source: PanelSource,
    tag: string,
    pivot: Vector3Tuple = [0, 0, 0],
) {
    partitions.set(geometry, { source, tag, pivot });
}

/** Assign IDs by reference. Equal coordinates in separate drawings never weld. */
export function indexedDrawing(positions: PanelSource["positions"]) {
    const indices = new Map(positions.map((p, i) => [p, i]));
    const source: PanelSource = { positions, faces: {} };
    return {
        source,
        add(tag: string, vertices: PanelSource["positions"]) {
            const ids = vertices.map((v) => {
                const index = indices.get(v);
                if (index === undefined) throw new Error("Panel vertex outside control surface");
                return index;
            });
            const faces = (source.faces[tag] ??= []);
            for (let i = 2; i < ids.length; i++) faces.push([ids[0], ids[i - 1], ids[i]]);
        },
    };
}

export function panelGeometry(source: PanelSource, tag: string, pivot: Vector3Tuple = [0, 0, 0], depth?: number) {
    const solid =
        depth &&
        panelSolid(
            {
                positions: source.positions.map((p) => [...p]),
                offsets: source.positions.map(() => [0, 0, -1]),
                triangles: source.faces[tag],
                faceTags: source.faces[tag].map(() => tag),
            },
            tag,
            depth,
            (n) => n,
        );
    const raw = new BufferGeometry();
    raw.setAttribute(
        "position",
        new Float32BufferAttribute(
            (solid ? solid.positions : source.positions).flatMap(([x, y, z]) => [
                x - pivot[0],
                y - pivot[1],
                z - pivot[2],
            ]),
            3,
        ),
    );
    raw.setIndex((solid ? solid.triangles : source.faces[tag]).flat());
    const geometry = finalizeGeometry(raw, { flatShading: true, forceBoxUVs: true });
    recordPanel(geometry, source, tag, pivot);
    return geometry;
}

export function panelPartitions(root: Object3D) {
    const parts: { mesh: Mesh; source: PanelSource; tag: string; pivot: Vector3Tuple }[] = [];
    root.traverse((node) => {
        if (!(node instanceof Mesh)) return;
        const partition = partitions.get(node.geometry);
        if (partition) parts.push({ mesh: node, ...partition });
    });
    return parts;
}

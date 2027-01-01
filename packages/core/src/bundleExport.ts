import * as THREE from "three";
import { ConvexGeometry } from "three/examples/jsm/geometries/ConvexGeometry.js";
import { patchGlbJsonChunk } from "./glb.js";
import { compileKhrScene } from "./scene.js";
import { exportKhrGlb } from "./exporter.js";
import type { KhrExportNodeSpec, KhrJointLimit } from "./schema.js";
import {
    meshColliderOptions,
    type KhrJointSpec,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrColliderSpec,
} from "./bundleTypes.js";

export interface BundleExportOptions<T extends KhrBodySpec = KhrBodySpec> {
    nodes?: readonly KhrExportNodeSpec[];
    sceneExtras?: Record<string, unknown>;
    bodyExtras?: (body: T) => Record<string, unknown>;
    colliderOnlyExtras?: Record<string, unknown>;
}

function prepareExportGeometries(root: THREE.Object3D): {
    restore: () => void;
} {
    const geoCloneMap = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
    const restoredMeshes: { mesh: THREE.Mesh; origGeo: THREE.BufferGeometry }[] = [];

    root.traverse((obj) => {
        if (!(obj instanceof THREE.Mesh) || !obj.geometry) return;
        const origGeo = obj.geometry;
        const needsClean =
            Boolean(origGeo.getAttribute("_cadBary")) ||
            Boolean(origGeo.getAttribute("_cadEdge")) ||
            !origGeo.getAttribute("normal");
        if (!needsClean) return;

        let cloned = geoCloneMap.get(origGeo);
        if (!cloned) {
            const next: THREE.BufferGeometry = origGeo.clone();
            if (next.getAttribute("_cadBary")) next.deleteAttribute("_cadBary");
            if (next.getAttribute("_cadEdge")) next.deleteAttribute("_cadEdge");
            if (!next.getAttribute("normal")) next.computeVertexNormals();
            geoCloneMap.set(origGeo, next);
            cloned = next;
        }
        restoredMeshes.push({ mesh: obj, origGeo });
        obj.geometry = cloned;
    });

    return {
        restore: () => {
            for (const entry of restoredMeshes) {
                entry.mesh.geometry = entry.origGeo;
            }
            for (const cloned of geoCloneMap.values()) {
                cloned.dispose();
            }
        },
    };
}

function exportMotion(body: KhrBodySpec): NonNullable<KhrExportNodeSpec["motion"]> {
    // Core omits undefined motion fields, leaving unprovided mass properties to Rapier.
    return {
        isKinematic: body.isKinematic,
        mass: body.mass,
        gravityFactor: body.gravityFactor,
        linearVelocity: body.linearVelocity,
        angularVelocity: body.angularVelocity,
        centerOfMass: body.centerOfMass,
        inertiaDiagonal: body.inertiaDiagonal,
        inertiaOrientation: body.inertiaOrientation,
    };
}

function buildColliderMaterialProps(col: KhrColliderSpec) {
    const { friction, staticFriction, dynamicFriction, restitution, frictionCombine, restitutionCombine } = col;
    return { friction, staticFriction, dynamicFriction, restitution, frictionCombine, restitutionCombine };
}

/** Both projections must see the same anchors, sensor nodes and body-local frames. */
function projectBundle<T extends KhrBodySpec, R>(
    bundle: KhrAssetBundle & { bodies: T[] },
    options: BundleExportOptions<T>,
    project: (nodes: KhrExportNodeSpec[], meshes: ReadonlyMap<string, THREE.Mesh>) => R,
): R {
    const tempColNodes: THREE.Object3D[] = [];
    const colliderMeshes = new Map<string, THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>>();

    function restore() {
        for (const mesh of colliderMeshes.values()) {
            mesh.removeFromParent();
            mesh.geometry.dispose();
            mesh.material.dispose();
        }
        for (const node of tempColNodes) {
            node.removeFromParent();
        }
        bundle.scene.updateMatrixWorld(true);
    }

    try {
        const usedNames = new Set<string>();
        bundle.scene.traverse((obj) => {
            if (obj.name) usedNames.add(obj.name);
        });
        const allocUniqueName = (base: string): string => {
            let candidate = base;
            let suffix = 1;
            while (usedNames.has(candidate)) {
                candidate = `${base}_${suffix++}`;
            }
            usedNames.add(candidate);
            return candidate;
        };

        const exportNodes: KhrExportNodeSpec[] = [...(options.nodes ?? [])];

        const densityExtras = (col: KhrColliderSpec) =>
            col.density === undefined ? undefined : { cadDensityKgM3: col.density };
        const pushColliderNode = (body: KhrBodySpec, col: KhrColliderSpec, idx: number): void => {
            const matProps = {
                ...buildColliderMaterialProps(col),
                ...(col.collisionFilter === undefined ? {} : bundle.collisionFilters?.[col.collisionFilter]),
            };
            if ("vertices" in col.shape) {
                const shape = col.shape;
                let nodeName = shape.meshNodeName;
                // Displacement cells and imported physics-only meshes have no
                // visible counterpart. Give KHR3 a mesh to serialize, then keep
                // it non-rendering in ordinary glTF viewers.
                if (!(bundle.scene.getObjectByName(nodeName) instanceof THREE.Mesh)) {
                    nodeName = allocUniqueName(nodeName || `${body.nodeName}_Col_${idx}`);
                    const geometry =
                        "indices" in shape
                            ? new THREE.BufferGeometry()
                                  .setAttribute("position", new THREE.BufferAttribute(shape.vertices, 3))
                                  .setIndex(new THREE.BufferAttribute(shape.indices, 1))
                            : new ConvexGeometry(
                                  Array.from({ length: shape.vertices.length / 3 }, (_, i) =>
                                      new THREE.Vector3().fromArray(shape.vertices, i * 3),
                                  ),
                              );
                    const mesh = new THREE.Mesh(
                        geometry,
                        new THREE.MeshBasicMaterial({
                            opacity: 0,
                            alphaTest: 1,
                            colorWrite: false,
                            depthWrite: false,
                        }),
                    );
                    mesh.name = nodeName;
                    mesh.userData = { ...options.colliderOnlyExtras, khrColliderOnly: true };
                    mesh.position.fromArray(col.localPosition);
                    mesh.quaternion.fromArray(col.localQuaternion);
                    colliderMeshes.set(nodeName, mesh);
                    body.object.add(mesh);
                }
                exportNodes.push({
                    nodeName,
                    extras: densityExtras(col),
                    collider: {
                        meshNodeName: nodeName,
                        ...meshColliderOptions(col.shape),
                        ...matProps,
                    },
                });
                return;
            }
            const colName = allocUniqueName(`${body.nodeName}_Col_${idx}`);
            const colNode = new THREE.Object3D();
            colNode.name = colName;
            colNode.position.fromArray(col.localPosition);
            colNode.quaternion.fromArray(col.localQuaternion);
            body.object.add(colNode);
            tempColNodes.push(colNode);
            exportNodes.push({
                nodeName: colName,
                extras: densityExtras(col),
                collider: {
                    shape: col.shape,
                    ...matProps,
                },
            });
        };

        const encodeLink = (j: KhrJointSpec, object: THREE.Object3D) => {
            const isFixed = j.kind === "fixed";
            const rawLimits = j.kind === "generic" ? j.definition?.limits : undefined;
            if (j.kind === "generic" && !j.definition) throw new RangeError("Missing generic joint definition");
            // Anchor one belongs to the connected body. For an authored
            // offset without explicit frames, derive the relative rotation.
            const connectedRotation =
                j.frame1 ??
                bundle.scene
                    .getObjectByName(j.connectedNodeName)
                    ?.getWorldQuaternion(new THREE.Quaternion())
                    .invert()
                    .multiply(object.getWorldQuaternion(new THREE.Quaternion()))
                    .toArray();
            return {
                connectedNodeName: j.connectedNodeName,
                kind: j.kind,
                connectedFrame: { translation: j.anchor1, rotation: connectedRotation },
                frame: { translation: j.anchor2, rotation: j.frame2 },
                axis: j.axis,
                limits: j.kind === "generic" ? ((rawLimits ?? []) as KhrJointLimit[]) : j.limits,
                enableCollision: j.enableCollision,
                limitDamping: j.limitDamping,
                limitStiffness: j.limitStiffness,
                drives: isFixed ? [] : j.drives.length > 1 ? j.drives : j.drive ? [j.drive] : j.drives,
            };
        };

        const linked = new Set<KhrJointSpec>();
        const attachments = new Set<string>();
        for (const b of bundle.bodies as T[]) {
            // KHR carries mass and inertia. Keep uniform authoring density in node extras.
            const density = b.colliders[0]?.density;
            const material =
                density !== undefined && b.colliders.every((c) => c.density === density)
                    ? { cadDensityKgM3: density }
                    : {};
            if (b.joint === null) {
                b.colliders.forEach((col, idx) => pushColliderNode(b, col, idx));
                exportNodes.push({
                    nodeName: b.nodeName,
                    motion: b.hasExplicitMotion === false ? undefined : exportMotion(b),
                    extras: { ...material, ...options.bodyExtras?.(b) },
                });
            } else {
                linked.add(b.joint);
                if (b.joint.attachmentNodeNames) attachments.add(b.joint.attachmentNodeNames[0]);
                const firstCol = b.colliders[0];
                const isFirstImplicit = Boolean(firstCol) && !("vertices" in firstCol!.shape);
                const hasColOffset =
                    Boolean(firstCol) &&
                    Math.hypot(firstCol!.localPosition[0], firstCol!.localPosition[1], firstCol!.localPosition[2]) >
                        1e-12;
                const hasColQuat = Boolean(firstCol) && Math.hypot(...firstCol!.localQuaternion.slice(0, 3)) > 1e-12;
                const inlineFirstCollider = isFirstImplicit && !hasColOffset && !hasColQuat;

                exportNodes.push({
                    nodeName: b.nodeName,
                    motion: b.hasExplicitMotion === false ? undefined : exportMotion(b),
                    ...(inlineFirstCollider && firstCol && !("vertices" in firstCol.shape)
                        ? {
                              collider: {
                                  shape: firstCol.shape,
                                  ...buildColliderMaterialProps(firstCol),
                                  ...(firstCol.collisionFilter === undefined
                                      ? {}
                                      : bundle.collisionFilters?.[firstCol.collisionFilter]),
                              },
                          }
                        : {}),
                    joint: encodeLink(b.joint, b.object),
                    extras: {
                        ...material,
                        ...(inlineFirstCollider && densityExtras(firstCol!)),
                        ...options.bodyExtras?.(b),
                    },
                });
                b.colliders.forEach((col, idx) => {
                    if (idx === 0 && inlineFirstCollider) return;
                    pushColliderNode(b, col, idx);
                });
            }
        }

        // The visual parent tree omits closure constraints. Author each extra
        // link on an identity child so the axes and anchors stay body-local.
        for (const link of bundle.joints ?? []) {
            if (linked.has(link) || (link.attachmentNodeNames && attachments.has(link.attachmentNodeNames[0])))
                continue;
            const body = bundle.bodies.find((b) => b.nodeName === link.nodeName);
            if (!body) throw new RangeError("Missing joint body " + link.nodeName);
            const pivot = new THREE.Object3D();
            pivot.name = allocUniqueName(link.nodeName + "_Link");
            body.object.add(pivot);
            tempColNodes.push(pivot);
            exportNodes.push({ node: pivot, joint: encodeLink(link, body.object) });
        }
        const named = new Map(exportNodes.map((spec) => [spec.nodeName, spec]));
        for (const sensor of bundle.triggers ?? []) {
            const { shape, nodeName, collisionFilter } = sensor;
            const existing = named.get(nodeName);
            const filter = collisionFilter === undefined ? undefined : bundle.collisionFilters?.[collisionFilter];
            const trigger =
                existing?.trigger ??
                ("vertices" in shape
                    ? { meshNodeName: shape.meshNodeName, ...meshColliderOptions(shape) }
                    : { shape });
            const merged = { ...filter, ...trigger };
            if (existing) exportNodes[exportNodes.indexOf(existing)] = { ...existing, trigger: merged };
            else exportNodes.push({ nodeName, trigger: merged });
        }
        bundle.scene.updateMatrixWorld(true);
        const result = project(exportNodes, colliderMeshes);
        if (result instanceof Promise) return result.finally(restore) as R;
        restore();
        return result;
    } catch (error) {
        restore();
        throw error;
    }
}

/** Compile an independent runtime scene without a file writer, binary buffer or loader. */
export function compileKhrBundleScene<TBody = unknown, TJoint = unknown, T extends KhrBodySpec = KhrBodySpec>(
    bundle: KhrAssetBundle & { bodies: T[] },
    options: BundleExportOptions<T> = {},
) {
    return projectBundle(bundle, options, nodes =>
        compileKhrScene<TBody, TJoint>(bundle.scene, nodes, options.sceneExtras));
}

export async function exportKhrBundle<T extends KhrBodySpec>(
    bundle: KhrAssetBundle & { bodies: T[] },
    options: BundleExportOptions<T> = {},
): Promise<ArrayBuffer> {
    const geoSwap = prepareExportGeometries(bundle.scene);
    try {
        return await projectBundle(bundle, options, async (exportNodes, meshes) => {
            const bytes = await exportKhrGlb(bundle.scene, exportNodes, options.sceneExtras);
            if (!meshes.size) return bytes;
            // A `geometry.node` collider reads the node's own mesh, so keep it non-rendering in standard glTF viewers.
            return patchGlbJsonChunk(bytes, (gltf) => {
                const used = new Set<string>(Array.isArray(gltf.extensionsUsed) ? gltf.extensionsUsed : []);
                used.add("KHR_node_visibility");
                gltf.extensionsUsed = [...used];
                for (const node of gltf.nodes ?? []) {
                    if (node.name && meshes.has(node.name)) {
                        node.extras = { ...node.extras, ...options.colliderOnlyExtras, khrColliderOnly: true };
                        node.extensions = { ...node.extensions, KHR_node_visibility: { visible: false } };
                    }
                }
            });
        });
    } finally {
        geoSwap.restore();
    }
}

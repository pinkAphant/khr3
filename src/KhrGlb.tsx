import { createRef, useEffect, useMemo, type RefObject } from "react";
import { useLoader } from "@react-three/fiber";
import {
  BallCollider, CapsuleCollider, CoefficientCombineRule as Rule, ConeCollider, ConvexHullCollider,
  CuboidCollider, CylinderCollider, RigidBody, TrimeshCollider, interactionGroups,
  useImpulseJoint, useRapier, type RapierRigidBody,
} from "@react-three/rapier";
import type { ImpulseJoint, World } from "@dimforge/rapier3d-compat";
import { Line, Matrix4, Mesh, Points, Quaternion, Vector3, type Object3D } from "three";
import { GLTFLoader, type GLTF } from "three/examples/jsm/loaders/GLTFLoader.js";
import { clone } from "three/examples/jsm/utils/SkeletonUtils.js";
import type {
  KhrCollisionFilter, KhrGlbHandlers, KhrGlbProps, KhrLocalFrame, KhrMotion, KhrNodeJoint,
  KhrNodePhysicsExt, KhrParsedAsset, KhrParsedBody, KhrParsedCollider, KhrParsedJoint,
  KhrRootPhysicsExt, KhrRootShapesExt,
} from "./types.js";

const rules = { average: Rule.Average, minimum: Rule.Min, maximum: Rule.Max, multiply: Rule.Multiply };
const systems = new WeakMap<World, Map<string, number>>();
const allGroups = Array.from({ length: 16 }, (_, i) => i);

export function resolveCollisionGroups(world: World, filter: KhrCollisionFilter) {
  const ids = systems.get(world) ?? new Map<string, number>();
  const names = new Set([...ids.keys(), ...(filter.collisionSystems ?? []),
    ...(filter.collideWithSystems ?? []), ...(filter.notCollideWithSystems ?? [])]);
  if (names.size > allGroups.length) return null;
  systems.set(world, ids);
  function bit(name: string) {
    if (!ids.has(name)) ids.set(name, ids.size);
    return ids.get(name)!;
  }
  const members = filter.collisionSystems?.map(bit) ?? allGroups;
  if (filter.notCollideWithSystems) {
    const excluded = filter.notCollideWithSystems.map(bit);
    return interactionGroups(members, allGroups.filter(i => !excluded.includes(i)));
  }
  return interactionGroups(members, filter.collideWithSystems?.map(bit));
}

function local(body: KhrParsedBody, node: Object3D): KhrLocalFrame {
  const inverse = body.rotation.clone().invert();
  return {
    position: node.getWorldPosition(new Vector3()).sub(body.position).applyQuaternion(inverse),
    quaternion: inverse.multiply(node.getWorldQuaternion(new Quaternion())),
  };
}

export function applyBodyMotion(body: RapierRigidBody, motion: KhrMotion, scale: Vector3) {
  if (motion.linearVelocity) body.setLinvel(new Vector3(...motion.linearVelocity).applyQuaternion(body.rotation()), true);
  if (motion.angularVelocity) body.setAngvel(new Vector3(...motion.angularVelocity).applyQuaternion(body.rotation()), true);
  if (motion.mass === undefined && !motion.centerOfMass && !motion.inertiaDiagonal && !motion.inertiaOrientation) return;
  body.recomputeMassPropertiesFromColliders();
  const original = body.mass();
  if (motion.mass !== undefined && motion.mass > 0 && original > 0) {
    // Preserve Rapier's mass distribution and let it compute the new inertia.
    for (let i = 0; i < body.numColliders(); i++) {
      const collider = body.collider(i);
      if (!collider.isSensor()) collider.setMass(motion.mass * collider.mass() / original);
    }
    body.recomputeMassPropertiesFromColliders();
    if (!motion.centerOfMass && !motion.inertiaDiagonal && !motion.inertiaOrientation) return;
  }
  const mass = motion.mass ?? original;
  if (!(mass > 0)) return;
  const center = motion.centerOfMass ? new Vector3(...motion.centerOfMass).multiply(scale) : body.localCom();
  const inertia = motion.inertiaDiagonal ? new Vector3(...motion.inertiaDiagonal) : body.principalInertia();
  const frame = motion.inertiaOrientation ? new Quaternion(...motion.inertiaOrientation) : body.principalInertiaLocalFrame();
  for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
  body.setAdditionalMassProperties(mass, center, inertia, frame, true);
  body.recomputeMassPropertiesFromColliders();
}

export function readScene({ parser, scene: sourceScene }: GLTF, src: string): KhrParsedAsset {
  const warned = new Set<string>();
  const label = src.startsWith("data:") ? "embedded glTF" : src.split(/[?#]/, 1)[0];
  function warn(message: string) {
    if (!warned.has(message)) {
      warned.add(message);
      console.warn(`[@khr3/r3f] ${label} — ${message}`);
    }
    return null;
  }
  sourceScene.updateMatrixWorld(true);
  const scene = clone(sourceScene);
  scene.updateMatrixWorld(true);
  const physics: KhrRootPhysicsExt = parser.json.extensions?.KHR_physics_rigid_bodies ?? {};
  const implicit: KhrRootShapesExt = parser.json.extensions?.KHR_implicit_shapes ?? {};
  const nodes = new Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody }>();
  const bodies: KhrParsedBody[] = [];
  const links: { index: number; data: KhrNodeJoint }[] = [];
  const compoundTriggers: { index: number; owner: KhrParsedBody; name: string; childIndices: number[]; collisionFilter?: number }[] = [];
  const claimedByCompound = new Set<number>();

  // Pre-scan compound trigger node lists so referenced leaf trigger geometries attach only once to the compound owner.
  const rawNodes: { extensions?: { KHR_physics_rigid_bodies?: KhrNodePhysicsExt } }[] = parser.json.nodes ?? [];
  for (let idx = 0; idx < rawNodes.length; idx++) {
    const trig = rawNodes[idx]?.extensions?.KHR_physics_rigid_bodies?.trigger;
    if (trig && "nodes" in trig) {
      for (const childIdx of trig.nodes) claimedByCompound.add(childIdx);
    }
  }

  function body(object: Object3D, motion?: KhrMotion): KhrParsedBody {
    const b: KhrParsedBody = {
      object, motion, colliders: [], ref: createRef<RapierRigidBody>(),
      position: object.getWorldPosition(new Vector3()),
      rotation: object.getWorldQuaternion(new Quaternion()),
      scale: object.getWorldScale(new Vector3()),
    };
    bodies.push(b);
    return b;
  }

  const fixed = body(scene);
  function walk(source: Object3D, node: Object3D, owner: KhrParsedBody) {
    const index = parser.associations.get(source)?.nodes;
    if (index !== undefined) {
      const ext: KhrNodePhysicsExt = rawNodes[index]?.extensions?.KHR_physics_rigid_bodies ?? {};
      if (ext.motion) owner = body(node, ext.motion);
      nodes.set(index, { source, node, owner });
      const { collider, trigger, joint } = ext;
      if (trigger && "nodes" in trigger) {
        compoundTriggers.push({ index, owner, name: node.name, childIndices: trigger.nodes, collisionFilter: trigger.collisionFilter });
      }
      const standaloneTrigger = trigger && "geometry" in trigger && !claimedByCompound.has(index) ? trigger : undefined;
      if (collider || standaloneTrigger) {
        const scale = node.getWorldScale(new Vector3());
        if (scale.lengthSq() > 0) {
          const pose = { ...local(owner, node), scale, name: node.name, index };
          if (collider) owner.colliders.push({ ...pose, data: collider, sensor: false });
          if (standaloneTrigger) owner.colliders.push({ ...pose, data: standaloneTrigger, sensor: true });
        }
      }
      if (joint) links.push({ index, data: joint });
    }
    source.children.forEach((child, i) => walk(child, node.children[i], owner));
  }
  walk(sourceScene, scene, fixed);

  for (const compound of compoundTriggers) {
    for (const childIdx of compound.childIndices) {
      const entry = nodes.get(childIdx);
      const childTrig = rawNodes[childIdx]?.extensions?.KHR_physics_rigid_bodies?.trigger;
      if (!entry || !childTrig || !("geometry" in childTrig)) {
        warn(`Node ${compound.index}: compound trigger child ${childIdx} has no geometry trigger`);
        continue;
      }
      const scale = entry.node.getWorldScale(new Vector3());
      if (scale.lengthSq() > 0) {
        compound.owner.colliders.push({
          ...local(compound.owner, entry.node),
          scale,
          name: compound.name || entry.node.name,
          index: childIdx,
          data: {
            geometry: childTrig.geometry,
            collisionFilter: compound.collisionFilter ?? childTrig.collisionFilter,
          },
          sensor: true,
        });
      }
    }
  }

  const joints: KhrParsedJoint[] = links.flatMap(({ index, data }) => {
    function skip(reason: string): never[] {
      warn(`Node ${index}: skipped joint ${data.joint} — ${reason}`);
      return [];
    }
    const a = nodes.get(index)!;
    const b = nodes.get(data.connectedNode);
    const definition = physics.physicsJoints?.[data.joint];
    if (!b || a.owner === b.owner || !definition) return skip("invalid joint or connected node");
    const free = new Set([0, 1, 2, 3, 4, 5]);
    let bounds: [number, number] | undefined;
    let boundedAxis: number | undefined;
    for (const limit of definition.limits ?? []) {
      const axes = limit.linearAxes ?? limit.angularAxes ?? [];
      if (limit.stiffness !== undefined || (limit.damping ?? 0) !== 0) return skip("soft limits");
      const offset = limit.angularAxes ? 3 : 0;
      if (limit.max === 0 && (limit.min === 0 || (limit.min === undefined && axes.length > 1))) {
        for (const i of axes) free.delete(i + offset);
      } else {
        if (axes.length !== 1 || bounds) return skip("coupled limits");
        boundedAxis = axes[0] + offset;
        bounds = [limit.min ?? -Infinity, limit.max ?? Infinity];
      }
    }
    const axis = [...free][0];
    const frameA = local(a.owner, a.node), frameB = local(b.owner, b.node);
    if (bounds && (free.size !== 1 || boundedAxis !== axis)) return skip("limits do not match the free axis");
    const spherical = free.size === 3 && axis === 3 && free.has(4) && free.has(5);
    if (free.size !== 0 && !spherical) {
      if (free.size !== 1) return skip("unsupported axes");
      const dirA = new Vector3().setComponent(axis % 3, 1).applyQuaternion(frameA.quaternion);
      const dirB = new Vector3().setComponent(axis % 3, 1).applyQuaternion(frameB.quaternion);
      // Rapier's Revolute/Prismatic JointData takes one shared local axis vector across both body frames;
      // prismatic axes and angular-limit zero references also require aligned body-local frames.
      const needsFullFrameMatch = axis < 3 || bounds !== undefined || (definition.drives ?? []).some(d => d.positionTarget !== undefined);
      if (needsFullFrameMatch ? frameA.quaternion.angleTo(frameB.quaternion) > 1e-4 : dirA.angleTo(dirB) > 1e-4)
        return skip("unsupported axes or mismatched frames");
    }
    let drives = definition.drives ?? [];
    if (drives.length > 1 || drives.some(d => free.size !== 1 || d.axis + (d.type === "angular" ? 3 : 0) !== axis || d.maxForce !== undefined)) {
      warn(`Node ${index}: skipped motor on joint ${data.joint} — unsupported axis, drive count or force cap`);
      drives = [];
    }
    return [{
      index,
      name: a.node.name || b.node.name,
      ref: createRef<ImpulseJoint | undefined>() as RefObject<ImpulseJoint | undefined>,
      first: a.owner,
      second: b.owner,
      contacts: data.enableCollision ?? false,
      a: frameA,
      b: frameB,
      spherical,
      axis,
      bounds,
      drives,
    }];
  });

  // Resolve every body-local pose before detaching nested visuals from the clone.
  for (const { motion, object, scale } of bodies) {
    if (!motion) continue;
    object.removeFromParent();
    object.position.set(0, 0, 0);
    object.quaternion.identity();
    object.scale.copy(scale);
    object.updateMatrix();
  }
  if (!fixed.colliders.length && !joints.some(j => j.first === fixed || j.second === fixed)) bodies.shift();
  return { scene, nodes, bodies, joints, physics, shapes: implicit.shapes, parser, warn };
}

export function KhrJoint({
  link,
  firstRef,
  secondRef,
}: {
  link: KhrParsedJoint;
  firstRef?: RefObject<RapierRigidBody | null>;
  secondRef?: RefObject<RapierRigidBody | null>;
}) {
  const { rapier } = useRapier();
  const { first, second, a, b, contacts, axis, spherical, bounds, drives } = link;
  const J = rapier.JointData;
  function descriptor() {
    if (axis === undefined) return J.fixed(a.position, a.quaternion, b.position, b.quaternion);
    if (spherical) return J.spherical(a.position, b.position);
    const direction = new Vector3().setComponent(axis % 3, 1).applyQuaternion(a.quaternion);
    return axis < 3 ? J.prismatic(a.position, b.position, direction) : J.revolute(a.position, b.position, direction);
  }
  const ref = useImpulseJoint(
    (firstRef ?? first.ref) as RefObject<RapierRigidBody>,
    (secondRef ?? second.ref) as RefObject<RapierRigidBody>,
    descriptor(),
  );
  useEffect(() => {
    const joint = ref.current;
    (link.ref as { current: ImpulseJoint | undefined }).current = joint;
    if (!joint) return;
    joint.setContactsEnabled(contacts);
    if (joint instanceof rapier.RevoluteImpulseJoint || joint instanceof rapier.PrismaticImpulseJoint) {
      if (bounds) joint.setLimits(...bounds);
      for (const drive of drives) {
        joint.configureMotorModel(drive.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased);
        joint.configureMotor(drive.positionTarget ?? 0, drive.velocityTarget ?? 0, drive.stiffness ?? 0, drive.damping ?? 0);
      }
    }
    return () => {
      if (link.ref.current === joint) {
        (link.ref as { current: ImpulseJoint | undefined }).current = undefined;
      }
    };
  }, [link, rapier, ref, bounds, contacts, drives]);
  return null;
}

export function KhrCollider({
  item,
  asset,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
}: {
  item: KhrParsedCollider;
  asset: KhrParsedAsset;
} & KhrGlbHandlers) {
  const { world } = useRapier();
  const { data, scale, sensor, position, quaternion } = item;
  const geo = data.geometry;
  const shape = geo?.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  const target = geo?.node !== undefined && geo.shape === undefined ? asset.nodes.get(geo.node)?.source : undefined;
  function skip(reason: string) {
    const kind = sensor ? "sensor" : "collider";
    return asset.warn(`Node ${item.index} (${item.name}): skipped ${kind} — ${reason}`);
  }
  const [x, y, z] = scale.toArray().map(Math.abs);
  // PMNDRS uses the buffer identities to decide when to recreate a collider.
  const buffers = useMemo(() => {
    if (shape?.type === "plane") {
      const { sizeX, sizeZ } = shape.plane ?? {};
      if (!sizeX || !sizeZ) return "infinite plane";
      const w = sizeX * x / 2, d = sizeZ * z / 2;
      return { points: new Float32Array([-w, 0, -d, w, 0, -d, w, 0, d, -w, 0, d]), indices: new Uint32Array([0, 2, 1, 0, 3, 2]) };
    }
    if (!target) return;
    const vertices: number[] = [], indices: number[] = [];
    const v = new Vector3();
    // Geometry is local to the referenced node. Only descendants add transforms.
    function collect(part: Object3D, transform: Matrix4): string | undefined {
      if (part instanceof Mesh || (geo.convexHull && (part instanceof Line || part instanceof Points))) {
        const error = append(part, transform);
        if (error) return error;
      }
      for (const child of part.children) {
        const error = collect(child, transform.clone().multiply(child.matrix));
        if (error) return error;
      }
    }
    function append(part: Mesh | Line | Points, transform: Matrix4) {
      const { geometry } = part;
      const { index, attributes } = geometry;
      if (!attributes.position) return "mesh primitive has no POSITION";
      const offset = vertices.length / 3;
      for (let i = 0; i < attributes.position.count; i++) {
        if (part instanceof Mesh) part.getVertexPosition(i, v);
        else v.fromBufferAttribute(attributes.position, i);
        v.applyMatrix4(transform);
        vertices.push(v.x, v.y, v.z);
      }
      if (geo.convexHull) return;
      for (let i = 0; i < (index?.count ?? attributes.position.count); i++)
        indices.push(offset + (index ? index.getX(i) : i));
    }
    const error = collect(target, new Matrix4().makeScale(scale.x, scale.y, scale.z));
    if (error) return error;
    if (!vertices.length) return "empty collider mesh";
    return { points: new Float32Array(vertices), indices: new Uint32Array(indices) };
  }, [target, shape, scale, x, z, geo]);
  if (!geo || (geo.node === undefined) === (geo.shape === undefined))
    return skip("expected exactly one node or shape reference");
  if (typeof buffers === "string") return skip(buffers);
  if (geo.node !== undefined && !buffers) return skip("missing node " + geo.node);
  const mat = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  if (data.physicsMaterial !== undefined && !mat || data.collisionFilter !== undefined && !filter)
    return skip("missing physics material or filter");
  const collisionGroups = filter ? resolveCollisionGroups(world, filter) : undefined;
  if (collisionGroups === null) return skip("Rapier collision groups exhausted");
  const props = {
    position: position.toArray(),
    quaternion: quaternion.toArray(),
    sensor,
    name: item.name,
    ...(sensor
      ? { density: 0, onIntersectionEnter, onIntersectionExit }
      : { onCollisionEnter, onCollisionExit, onContactForce }),
    ...(collisionGroups !== undefined && { collisionGroups }),
    ...(mat && { friction: mat.dynamicFriction ?? 0.6, restitution: mat.restitution ?? 0 }),
    ...(mat?.frictionCombine && { frictionCombineRule: rules[mat.frictionCombine] }),
    ...(mat?.restitutionCombine && { restitutionCombineRule: rules[mat.restitutionCombine] }),
  };
  if (buffers) return geo.node !== undefined && geo.convexHull ? <ConvexHullCollider {...props} args={[buffers.points]} />
    : <TrimeshCollider {...props} args={[buffers.points, buffers.indices]} />;
  if (!shape) return skip("missing shape " + geo.shape);
  switch (shape.type) {
    case "box": {
      const [w, h, d] = shape.box?.size ?? [1, 1, 1];
      if (!(w > 0 && h > 0 && d > 0)) return skip("invalid box dimensions");
      return <CuboidCollider {...props} args={[w * x / 2, h * y / 2, d * z / 2]} />;
    }
    case "sphere": {
      const radius = shape.sphere?.radius ?? 0.5;
      if (!(radius > 0)) return skip("invalid sphere radius");
      if (Math.fround(x) !== Math.fround(y) || Math.fround(x) !== Math.fround(z))
        return skip(`Rapier cannot represent nonuniformly scaled sphere at shape ${geo.shape}`);
      return <BallCollider {...props} args={[radius * x]} />;
    }
    case "capsule":
    case "cylinder": {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
        return skip(`Invalid ${shape.type} dimensions at shape ${geo.shape}`);
      if (Math.fround(x) !== Math.fround(z) || (shape.type === "capsule" && Math.fround(x) !== Math.fround(y)))
        return skip(`Scale distorts the round surface of ${shape.type} at shape ${geo.shape}`);
      const half = height * y / 2;
      if (shape.type === "cylinder" && radiusTop === 0)
        return <ConeCollider {...props} args={[half, radiusBottom * x]} />;
      if (shape.type === "cylinder" && radiusBottom === 0) {
        // Rapier's apex is +Y. Flip the collider in its local frame.
        const flipped = quaternion.clone().multiply(new Quaternion(1, 0, 0, 0));
        return <ConeCollider {...props} quaternion={flipped.toArray()} args={[half, radiusTop * x]} />;
      }
      if (radiusTop !== radiusBottom)
        return skip(`Rapier has no tapered ${shape.type} primitive for shape ${geo.shape} (top ${radiusTop}, bottom ${radiusBottom})`);
      return shape.type === "capsule"
        ? <CapsuleCollider {...props} args={[half, radiusTop * x]} />
        : <CylinderCollider {...props} args={[half, radiusTop * x]} />;
    }
    default: return skip("Unknown implicit shape " + geo.shape);
  }
}

export function KhrGlb({
  src,
  ref,
  onAsset,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
  ...props
}: KhrGlbProps) {
  const gltf = useLoader(GLTFLoader, src);
  const asset = useMemo(() => readScene(gltf, src), [gltf, src]);
  useEffect(() => {
    for (const { ref: bodyRef, motion, scale } of asset.bodies) {
      if (!motion || !bodyRef.current) continue;
      applyBodyMotion(bodyRef.current, motion, scale);
    }
    onAsset?.(asset);
  }, [asset, onAsset]);
  return <group {...props} ref={ref} dispose={null}>
    <primitive object={asset.scene} />
    {asset.bodies.map(({ object, motion, position, rotation, colliders, ref: bodyRef }) =>
      <RigidBody key={object.uuid} ref={bodyRef as RefObject<RapierRigidBody>} name={object.name} colliders={false}
        type={!motion ? "fixed" : motion.isKinematic ? "kinematicVelocity" : "dynamic"}
        position={position.toArray()} quaternion={rotation.toArray()} gravityScale={motion?.gravityFactor ?? 1}>
        {motion && <primitive object={object} />}
        {colliders.map((item, i) => <KhrCollider key={i} item={item} asset={asset}
          onIntersectionEnter={onIntersectionEnter} onIntersectionExit={onIntersectionExit}
          onCollisionEnter={onCollisionEnter} onCollisionExit={onCollisionExit}
          onContactForce={onContactForce} />)}
      </RigidBody>)}
    {asset.joints.map(link => <KhrJoint key={asset.scene.uuid + link.index} link={link} />)}
  </group>;
}

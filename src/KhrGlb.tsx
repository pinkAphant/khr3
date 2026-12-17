import { createRef, use, useEffect, useMemo, type RefObject } from "react";
import { useLoader } from "@react-three/fiber";
import {
  BallCollider, CapsuleCollider, CoefficientCombineRule as Rule, ConvexHullCollider,
  CuboidCollider, CylinderCollider, RigidBody, TrimeshCollider, interactionGroups,
  useImpulseJoint, useRapier, type RapierRigidBody,
} from "@react-three/rapier";
import type { World } from "@dimforge/rapier3d-compat";
import { Mesh, Object3D, Quaternion, Vector3 } from "three";
import { GLTFLoader, type GLTF } from "three/examples/jsm/loaders/GLTFLoader.js";
import { clone } from "three/examples/jsm/utils/SkeletonUtils.js";
import type { Collider, KhrGlbProps, Physics, PhysicsNode, Shape } from "./types.js";

const rules = { average: Rule.Average, minimum: Rule.Min, maximum: Rule.Max, multiply: Rule.Multiply };
const systems = new WeakMap<World, Map<string, number>>();

function groups(world: World, filter: NonNullable<Physics["collisionFilters"]>[number]) {
  const ids = systems.get(world) ?? new Map([["default", 0]]);
  systems.set(world, ids);
  function bit(name: string) {
    if (!ids.has(name)) {
      if (ids.size >= 16) throw Error("Rapier supports 16 collision groups per world");
      ids.set(name, ids.size);
    }
    return ids.get(name)!;
  }
  const excluded = filter.notCollideWithSystems?.map(bit) ?? [];
  return interactionGroups((filter.collisionSystems ?? ["default"]).map(bit),
    filter.collideWithSystems?.map(bit) ?? Array.from({length: 16}, (_, i) => i).filter(i => !excluded.includes(i)));
}

type Body = {
  object: Object3D;
  ref: RefObject<RapierRigidBody>;
  motion?: PhysicsNode["motion"];
  position: Vector3;
  rotation: Quaternion;
  colliders: { node: Object3D; data: Collider; sensor: boolean }[];
};

function local(body: Body, node: Object3D) {
  const inverse = body.rotation.clone().invert();
  return {
    position: node.getWorldPosition(new Vector3()).sub(body.position).applyQuaternion(inverse),
    quaternion: inverse.multiply(node.getWorldQuaternion(new Quaternion())),
  };
}

function readScene(gltf: GLTF) {
  const { parser } = gltf;
  const scene = clone(gltf.scene);
  scene.updateMatrixWorld(true);
  const nodes = new Map<number, Object3D>();
  const owners = new Map<number, Body>();
  const bodies: Body[] = [];
  const links: { index: number; data: NonNullable<PhysicsNode["joint"]> }[] = [];
  const world = new Object3D();
  function body(object: Object3D, motion?: PhysicsNode["motion"]): Body {
    const b: Body = { object, motion, colliders: [], ref: createRef<RapierRigidBody>() as RefObject<RapierRigidBody>,
      position: object.getWorldPosition(new Vector3()), rotation: object.getWorldQuaternion(new Quaternion()) };
    bodies.push(b);
    return b;
  }
  const fixed = body(world);
  function walk(source: Object3D, node: Object3D, owner: Body) {
    const index = parser.associations.get(source)?.nodes;
    if (index !== undefined) {
      const physics: PhysicsNode = parser.json.nodes[index].extensions?.KHR_physics_rigid_bodies ?? {};
      if (physics.motion) owner = body(node, physics.motion);
      nodes.set(index, node);
      owners.set(index, owner);
      if (physics.collider) owner.colliders.push({ node, data: physics.collider, sensor: false });
      if (physics.trigger && "geometry" in physics.trigger)
        owner.colliders.push({ node, data: physics.trigger, sensor: true });
      if (physics.joint) links.push({ index, data: physics.joint });
    }
    source.children.forEach((child, i) => walk(child, node.children[i], owner));
  }
  walk(gltf.scene, scene, fixed);
  const physics: Physics = parser.json.extensions?.KHR_physics_rigid_bodies ?? {};
  const joints = links.map(({index, data}) => {
    const first = owners.get(index)!;
    const second = owners.get(data.connectedNode);
    const definition = physics.physicsJoints?.[data.joint];
    if (!second || first === second || !definition) throw Error("Invalid joint at node " + index);
    return { index, first, second, definition, contacts: data.enableCollision ?? false,
      a: local(first, nodes.get(index)!), b: local(second, nodes.get(data.connectedNode)!) };
  });
  // Capture every pose before detaching any nested visual.
  const parts = bodies.map(b => ({ ...b, scale: b.object.getWorldScale(new Vector3()),
    shapes: b.colliders.map(c => ({ ...c, ...local(b, c.node), scale: c.node.getWorldScale(new Vector3()) })) }));
  for (const part of parts) {
    if (!part.motion) continue;
    part.object.removeFromParent();
    part.object.position.set(0, 0, 0);
    part.object.quaternion.identity();
    part.object.scale.copy(part.scale);
    part.object.updateMatrix();
  }
  if (!fixed.colliders.length && !joints.some(j => j.first === fixed || j.second === fixed)) parts.shift();
  return { scene, parts, joints, physics, nodes };
}

type Asset = ReturnType<typeof readScene>;

function Joint({ link }: { link: Asset["joints"][number] }) {
  const { rapier } = useRapier();
  const { first, second, definition, a, b, contacts } = link;
  const free = new Set([0, 1, 2, 3, 4, 5]);
  let bounds: [number, number] | undefined;
  let boundedAxis: number | undefined;
  for (const limit of definition.limits ?? []) {
    const axes = limit.linearAxes ?? limit.angularAxes ?? [];
    if (limit.stiffness !== undefined || limit.damping !== undefined)
      throw Error("Soft limits require a spring constraint at node " + link.index);
    if (limit.max === 0 && (limit.min === 0 || (limit.min === undefined && axes.length > 1))) {
      for (const i of axes) free.delete(i + (limit.angularAxes ? 3 : 0));
    } else {
      if (axes.length !== 1 || bounds) throw Error("Unsupported coupled limits at node " + link.index);
      boundedAxis = axes[0] + (limit.angularAxes ? 3 : 0);
      bounds = [limit.min ?? -Infinity, limit.max ?? Infinity];
    }
  }
  const axis = [...free][0];
  if (bounds && (free.size !== 1 || boundedAxis !== axis))
    throw Error("Joint limits must match the free axis at node " + link.index);
  const drives = definition.drives ?? [];
  if (drives.length > 1 || drives.some(d => free.size !== 1 || d.axis + (d.type === "angular" ? 3 : 0) !== axis || d.maxForce !== undefined))
    throw Error("Unsupported motor axis or force cap at node " + link.index);
  const direction = new Vector3().setComponent((axis ?? 0) % 3, 1).applyQuaternion(a.quaternion);
  const J = rapier.JointData;
  function descriptor() {
    if (!free.size) return J.fixed(a.position, a.quaternion, b.position, b.quaternion);
    if (free.size === 3 && axis === 3 && !bounds) return J.spherical(a.position, b.position);
    if (free.size !== 1 || a.quaternion.angleTo(b.quaternion) > 1e-4)
      throw Error("Unsupported joint axes or mismatched frames at node " + link.index);
    return axis < 3 ? J.prismatic(a.position, b.position, direction) : J.revolute(a.position, b.position, direction);
  }
  const ref = useImpulseJoint(first.ref, second.ref, descriptor());
  useEffect(() => {
    const joint = ref.current!;
    joint.setContactsEnabled(contacts);
    if (!(joint instanceof rapier.RevoluteImpulseJoint || joint instanceof rapier.PrismaticImpulseJoint)) return;
    if (bounds) joint.setLimits(...bounds);
    for (const drive of drives) {
      joint.configureMotorModel(drive.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased);
      joint.configureMotor(drive.positionTarget ?? 0, drive.velocityTarget ?? 0, drive.stiffness ?? 0, drive.damping ?? 0);
    }
  }, [link, rapier, ref]);
  return null;
}

function ShapeCollider({ item, asset, gltf, onIntersectionEnter, onIntersectionExit }: {
  item: Asset["parts"][number]["shapes"][number]; asset: Asset; gltf: GLTF;
} & Pick<KhrGlbProps, "onIntersectionEnter" | "onIntersectionExit">) {
  const { world } = useRapier();
  const { data, scale, sensor, position, quaternion } = item;
  const mat = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  if (data.physicsMaterial !== undefined && !mat || data.collisionFilter !== undefined && !filter)
    throw Error("Missing physics material or filter on " + item.node.name);
  const friction = mat?.dynamicFriction ?? mat?.staticFriction;
  const props = {
    position, quaternion, sensor, name: item.node.name,
    ...(sensor && { density: 0, onIntersectionEnter, onIntersectionExit }),
    ...(filter && { collisionGroups: groups(world, filter) }),
    ...(friction !== undefined && { friction }),
    ...(mat?.restitution !== undefined && { restitution: mat.restitution }),
    ...(mat?.frictionCombine && { frictionCombineRule: rules[mat.frictionCombine] }),
    ...(mat?.restitutionCombine && { restitutionCombineRule: rules[mat.restitutionCombine] }),
  };
  const geo = data.geometry;
  const shape: Shape | undefined = geo.shape === undefined ? undefined
    : gltf.parser.json.extensions?.KHR_implicit_shapes?.shapes?.[geo.shape];
  const target = geo.mesh === undefined ? undefined : use<Object3D>(gltf.parser.getDependency("mesh", geo.mesh));
  const [x,y,z] = scale.toArray().map(Math.abs);
  // PMNDRS uses the buffer identities to decide when to recreate a collider.
  const buffers = useMemo(() => {
    if (shape?.type === "plane") {
      const {sizeX, sizeZ} = shape.plane ?? {};
      if (!sizeX || !sizeZ) throw Error("Infinite planes require a native Rapier half-space");
      const w = sizeX*x/2, d = sizeZ*z/2;
      return { points: new Float32Array([-w,0,-d,w,0,-d,w,0,d,-w,0,d]), indices: new Uint32Array([0,2,1,0,3,2]) };
    }
    if (!target) return;
    const vertices: number[] = [], indices: number[] = [];
    const v = new Vector3();
    const primitives = gltf.parser.json.meshes[geo.mesh!].primitives;
    for (const mesh of target instanceof Mesh ? [target] : target.children.slice(0, primitives.length)) {
      if (!(mesh instanceof Mesh)) continue;
      const { index, attributes } = mesh.geometry;
      const offset = vertices.length / 3;
      for (let i = 0; i < attributes.position.count; i++) {
        mesh.getVertexPosition(i, v).multiply(scale);
        vertices.push(v.x, v.y, v.z);
      }
      for (let i = 0; i < (index?.count ?? attributes.position.count); i++)
        indices.push(offset + (index ? index.getX(i) : i));
    }
    if (!vertices.length) throw Error("Empty collider mesh on " + item.node.name);
    return { points: new Float32Array(vertices), indices: new Uint32Array(indices) };
  }, [target, shape, item, scale, x, z, gltf, geo]);
  if (buffers) return geo.convexHull ? <ConvexHullCollider {...props} args={[buffers.points]} />
    : <TrimeshCollider {...props} args={[buffers.points, buffers.indices]} />;
  if (!shape) throw Error("Missing collider geometry on " + item.node.name);
  switch (shape.type) {
    case "box": {
      const [w,h,d] = shape.box?.size ?? [1,1,1];
      return <CuboidCollider {...props} args={[w*x/2,h*y/2,d*z/2]} />;
    }
    case "sphere":
      return <BallCollider {...props} args={[(shape.sphere?.radius ?? 0.5)*Math.max(x,y,z)]} />;
    case "capsule":
    case "cylinder": {
      const capsule = shape.type === "capsule";
      const round = capsule ? shape.capsule : shape.cylinder;
      const half = (round?.height ?? (capsule ? 1 : 2))*y/2;
      const radius = Math.max(round?.radiusTop ?? 0.5, round?.radiusBottom ?? 0.5)*Math.max(x,z);
      return capsule ? <CapsuleCollider {...props} args={[half,radius]} /> : <CylinderCollider {...props} args={[half,radius]} />;
    }
    default: throw Error("Unknown implicit shape " + geo.shape);
  }
}

export function KhrGlb({ src, onIntersectionEnter, onIntersectionExit, ...props }: KhrGlbProps) {
  const gltf = useLoader(GLTFLoader, src);
  const asset = useMemo(() => readScene(gltf), [gltf]);
  const group = useMemo(() => createRef<Object3D>(), []);
  useEffect(() => {
    const orientation = group.current!.getWorldQuaternion(new Quaternion());
    for (const {ref, motion, rotation} of asset.parts) {
      if (!motion) continue;
      const body = ref.current;
      const q = orientation.clone().multiply(rotation);
      if (motion.linearVelocity) body.setLinvel(new Vector3(...motion.linearVelocity).applyQuaternion(q), true);
      if (motion.angularVelocity) body.setAngvel(new Vector3(...motion.angularVelocity).applyQuaternion(q), true);
      if (motion.mass === undefined && !motion.centerOfMass && !motion.inertiaDiagonal && !motion.inertiaOrientation) continue;
      body.recomputeMassPropertiesFromColliders();
      const original = body.mass();
      const mass = motion.mass ?? original;
      const center = motion.centerOfMass ? new Vector3(...motion.centerOfMass) : body.localCom();
      const inertia = motion.inertiaDiagonal ? new Vector3(...motion.inertiaDiagonal)
        : new Vector3().copy(body.principalInertia()).multiplyScalar(original ? mass / original : 1);
      const frame = motion.inertiaOrientation ? new Quaternion(...motion.inertiaOrientation) : body.principalInertiaLocalFrame();
      for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
      body.setAdditionalMassProperties(mass, center, inertia, frame, true);
      body.recomputeMassPropertiesFromColliders();
    }
  }, [asset, group]);
  return <group {...props} ref={group} dispose={null}>
    <primitive object={asset.scene} />
    {asset.parts.map(({ object, motion, position, rotation, shapes, ref }) =>
      <RigidBody key={object.uuid} ref={ref} name={object.name} colliders={false}
        type={!motion ? "fixed" : motion.isKinematic ? "kinematicVelocity" : "dynamic"}
        position={position} quaternion={rotation} gravityScale={motion?.gravityFactor ?? 1}>
        {motion && <primitive object={object} />}
        {shapes.map((item,i) => <ShapeCollider key={i} item={item} asset={asset} gltf={gltf}
          onIntersectionEnter={onIntersectionEnter} onIntersectionExit={onIntersectionExit} />)}
      </RigidBody>)}
    {asset.joints.map(link => <Joint key={asset.scene.uuid + link.index} link={link} />)}
  </group>;
}

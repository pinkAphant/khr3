import React, { StrictMode, Suspense, createRef, useEffect, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Canvas, useThree } from '@react-three/fiber';
import { Physics, RigidBody, useBeforePhysicsStep, useRapier } from '@react-three/rapier';
import { KhrAssembly, useKhrGlb } from '@khr3/core/react';
import { Vector3 } from 'three';

const query = new URLSearchParams(location.search);
const size = query.get('size') === '6x6' ? '6x6' : '3x3';
const url = '/c12_elevator_' + size + '.glb';
const test = query.has('test');
const handles = [createRef(), createRef()];
const rider = createRef();
const bundles = [];
const bench = window.bench = { handles, bundles, rider, clear: () => useKhrGlb.clear(url) };

function Elevator({ index }) {
  const bundle = useKhrGlb(url);
  // Only ramp the command. Rapier owns the car, rider and contacts.
  const motion = React.useRef({position:0, velocity:0, target:0});
  useEffect(() => {
    commands[index] = motion.current;
    return () => { delete commands[index]; };
  },[index]);
  useBeforePhysicsStep(world => {
    const m = motion.current;
    const distance = m.target - m.position;
    if (!distance && !m.velocity) return;
    const dt = world.timestep;
    const acceleration = 2;
    const desired = Math.sign(distance) * Math.min(2, Math.sqrt(2 * acceleration * Math.abs(distance)));
    const dv = acceleration * dt;
    m.velocity += Math.max(-dv, Math.min(dv, desired - m.velocity));
    if (Math.abs(distance) <= dv * dt && Math.abs(m.velocity) <= 2 * dv) {
      m.position = m.target;
      m.velocity = 0;
    } else {
      m.position += m.velocity * dt;
    }
    motor('elevator_lift', m.position, index);
  });
  useEffect(() => { bundles[index] = bundle; return () => { delete bundles[index]; }; }, [bundle, index]);
  return <KhrAssembly ref={handles[index]} bundle={bundle}
    position={index ? [10, 1, -2] : [0, 0, 0]} rotation={[0, index ? Math.PI / 2 : 0, 0]} />;
}

function Probe() {
  const api = useRapier();
  useEffect(() => {
    bench.api = api;
    bench.counts = () => [api.world.bodies.len(), api.world.colliders.len(), api.world.impulseJoints.len()];
    bench.step = n => { for (let i = 0; i < n; i++) api.step(1/60); };
  }, [api]);
  return null;
}

function motor(name, target, index = 0) {
  const spec = bundles[index].bodies.find(b => b.nodeName === name);
  const drive = spec.joint.drives[0];
  const joint = handles[index].current.getJoint(name);
  joint.body2().wakeUp();
  joint.configureMotorPosition(target, drive.stiffness, drive.damping);
}
const commands = [];
bench.lift = (y, i = 0) => { if (commands[i]) commands[i].target = y; };
bench.doors = (open, i = 0) => {
  if (!bundles[i] || !handles[i].current?.getJoint('elevator_lift')) return;
  for (const spec of bundles[i].bodies.filter(b => b.nodeName.includes('door'))) {
    const [lo, hi] = spec.joint.limits;
    motor(spec.nodeName, open ? lo || hi : 0, i);
  }
};
bench.travel = (i = 0) => handles[i].current.getBody('elevator_lift').translation().y - (i ? 1 : 0) - 0.1;
bench.alignment = i => {
  const errors = [];
  for (const b of bundles[i].bodies) {
    const body = handles[i].current.getBody(b.nodeName);
    const pos = b.object.getWorldPosition(new Vector3());
    errors.push(pos.distanceTo(body.translation()));
    b.colliders.forEach((col, j) => {
      const target = new Vector3(...col.localPosition).applyQuaternion(b.object.getWorldQuaternion(b.object.quaternion.clone())).add(pos);
      errors.push(target.distanceTo(body.collider(j).translation()));
    });
  }
  return Math.max(...errors);
};

function CameraControls() {
  const {camera, gl} = useThree();
  useEffect(() => {
    const controls = new OrbitControls(camera, gl.domElement);
    controls.target.set(0,4.5,0);
    controls.zoomToCursor = true;
    controls.minDistance = 0.25;
    controls.maxPolarAngle = Math.PI / 2;
    // Keep panning and cursor zoom above the opaque ground too.
    const keepAboveGround = () => {
      if (camera.position.y < 0.1) {
        controls.target.y += 0.1 - camera.position.y;
        camera.position.y = 0.1;
      }
    };
    controls.addEventListener('change', keepAboveGround);
    controls.update();
    controls.saveState();
    bench.reset = () => controls.reset();
    if (test) bench.camera = camera;
    return () => {
      controls.removeEventListener('change', keepAboveGround);
      controls.dispose();
      delete bench.reset;
      delete bench.camera;
    };
  }, [camera, gl]);
  return null;
}

function App() {
  const [count, mount] = useState(test ? 0 : 1);
  const [debug, setDebug] = useState(false);
  useEffect(() => { bench.mount = mount; }, []);
  return <>
    <Canvas camera={{position:size === '6x6' ? [8,6,19] : [6,6,16],fov:42}} onCreated={({camera}) => camera.lookAt(0,4.5,0)}>
      <CameraControls/>
      <hemisphereLight intensity={2}/><directionalLight position={[4,8,6]} intensity={3}/>
      <StrictMode><Physics paused={test} numSolverIterations={32} interpolate={!test} debug={debug}>
        <Probe />
        <RigidBody type="fixed" position={[0,-0.3,0]}><mesh><boxGeometry args={[30,0.4,30]}/><meshStandardMaterial color="#39465b"/></mesh></RigidBody>
        <Suspense fallback={null}>
        <RigidBody ref={rider} position={[0,0.42,0]} density={0.2}>
          <mesh><boxGeometry args={[0.4,0.4,0.4]}/><meshStandardMaterial color="orange"/></mesh>
        </RigidBody>
        {Array.from({ length:count }, (_,i) => <Elevator key={i} index={i}/>)}</Suspense>
      </Physics></StrictMode>
    </Canvas>
    <nav>
      {[0,3,6].map(y => <button key={y} onClick={() => bench.lift(y)}>{y} m</button>)}
      <button onClick={() => bench.doors(true)}>Open</button>
      <button onClick={() => bench.doors(false)}>Close</button>
      <button aria-pressed={debug} onClick={() => setDebug(!debug)}>Debug</button>
      <button onClick={()=>bench.reset?.()}>Reset view</button>
    </nav>
  </>;
}
createRoot(document.getElementById('root')).render(<StrictMode><App/></StrictMode>);

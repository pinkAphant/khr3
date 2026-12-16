import { createRef, StrictMode, Suspense, useLayoutEffect, useMemo, useRef, useState, type ComponentRef } from 'react'
import { createRoot } from 'react-dom/client'
import { Canvas, useThree } from '@react-three/fiber'
import { Physics } from '@react-three/rapier'
import { OrbitControls } from '@react-three/drei/core/OrbitControls.js'
import { Construction } from './Construction'
import { Elevator } from './Elevator'
import { Roads } from './Roads'
import { Terrain } from './Terrain'
import core from './Elevator.tsx?raw'
import c12 from './Construction.tsx?raw'
import roads from './Roads.tsx?raw'
import world from './Terrain.tsx?raw'
import './playground.css'

const sources = { core, c12, roads, world }
type Example = keyof typeof sources
const names = Object.keys(sources) as Example[]
const query = new URLSearchParams(location.search)
const initial = names.find(name => name === query.get('example')) ?? 'core'

function Camera({ example, reset }: { example: Example; reset: number }) {
  const { camera, size, invalidate } = useThree()
  const orbit = useRef<ComponentRef<typeof OrbitControls>>(null)
  useLayoutEffect(() => {
    const controls = orbit.current
    if (!controls || !size.width) return
    const lift = example === 'core'
    const distance = { core: 18, c12: 10, roads: 62, world: 63 }[example]
    controls.target.set(0, lift ? 4.5 : 0, 0)
    camera.position.set(...(lift ? [0.48, 0.24, 1] : [0.45, 1, 0.7]) as [number, number, number])
      .setLength(distance * Math.max(1, size.height / size.width)).add(controls.target)
    controls.update()
    invalidate()
  }, [camera, size.width, size.height, example, reset, invalidate])
  return <OrbitControls ref={orbit} maxPolarAngle={Math.PI / 2 - 0.001} enableDamping={false} />
}

function App() {
  const [example, select] = useState(initial)
  const [source, show] = useState(false)
  const [reset, setReset] = useState(0)
  const [size, setSize] = useState(query.get('size') === '6x6' ? '6x6' : '3x3')
  const [target, setTarget] = useState(0)
  const [open, setOpen] = useState(false)
  const [count, setCount] = useState(6)
  const [yaw, setYaw] = useState(0)
  const [crossing, setCrossing] = useState(true)
  const [radius, setRadius] = useState(2)
  const [seed, setSeed] = useState(7)
  const [amplitude, setAmplitude] = useState(7)
  const [wireframe, setWireframe] = useState({ roads: false, world: false })
  const url = '/c12_elevator_' + size + '.glb'
  // A suspended previous car can still run useFrame while the next GLB loads.
  const height = useMemo(() => createRef<HTMLOutputElement>(), [url])

  return <>
    <header>
      <strong>KHR3</strong><nav aria-label="Examples">{names.map(name => <button key={name} aria-pressed={example === name}
        onClick={() => select(name)}>{name}</button>)}</nav>
      <button aria-pressed={source} onClick={() => show(!source)}>Source</button>
    </header>
    <main>
      <section aria-label={example + " preview"}>
        <Canvas camera={{ fov: 42 }} frameloop={example === 'core' ? 'always' : 'demand'}>
          <Camera example={example} reset={reset} />
          <hemisphereLight intensity={1.8} />
          <directionalLight position={[4, 8, 6]} intensity={2.4} />
          <Suspense fallback={null}>
            {example === 'core' && <Physics timeStep="vary" numSolverIterations={32}>
              <Elevator height={height} key={url} url={url} target={target} open={open} />
            </Physics>}
            {example === 'c12' && <Construction count={count} yaw={yaw} />}
            {example === 'roads' && <Roads crossing={crossing} radius={radius} wireframe={wireframe.roads} />}
            {example === 'world' && <Terrain seed={seed} amplitude={amplitude} wireframe={wireframe.world} />}
          </Suspense>
        </Canvas>
      </section>
      {source && <pre tabIndex={0}><code>{sources[example]}</code></pre>}
    </main>
    <footer>
      {example === 'core' && <>
        <label>Car Y <output key={url} ref={height} aria-live="off">…</output></label>
        <select aria-label="Elevator" value={size} onChange={e => setSize(e.target.value)}>
          <option value="3x3">3 × 3</option><option value="6x6">6 × 6</option>
        </select>
        {[0, 3, 6].map(y => <button key={y} aria-pressed={target === y} onClick={() => setTarget(y)}>{y} m</button>)}
        <button aria-pressed={open} onClick={() => setOpen(!open)}>Doors</button>
      </>}
      {example === 'c12' && <>
        <label>Pieces <input type="range" min="1" max="6" value={count}
          onChange={e => setCount(e.target.valueAsNumber)} />{count}</label>
        <label>Yaw <input type="range" min="0" max="11" value={yaw}
          onChange={e => setYaw(e.target.valueAsNumber)} />{yaw * 30}°</label>
      </>}
      {example === 'roads' && <>
        <button aria-pressed={crossing} onClick={() => setCrossing(!crossing)}>Crossing</button>
        <label>Radius <input type="range" min="1" max="8" value={radius}
          onChange={e => setRadius(e.target.valueAsNumber)} />{radius} m</label>
      </>}
      {example === 'world' && <>
        <label>Seed <input type="number" value={seed}
          onChange={e => setSeed(Number(e.target.value))} /></label>
        <label>Amplitude <input type="range" min="0" max="12" value={amplitude}
          onChange={e => setAmplitude(e.target.valueAsNumber)} />{amplitude}</label>
      </>}
      {(example === 'roads' || example === 'world') &&
        <button aria-pressed={wireframe[example]} onClick={() =>
          setWireframe(prev => ({ ...prev, [example]: !prev[example] }))}>Wireframe</button>}
      <button onClick={() => setReset(n => n + 1)}>Reset view</button>
    </footer>
  </>
}

createRoot(document.getElementById('root')!).render(<StrictMode><App /></StrictMode>)

// Build one indexed surface from a seeded heightfield.
import { useMemo } from 'react'
import { makeTerrain, terrainMesh } from '@khr3/world'
import { Color } from 'three'

export function Terrain({ seed, amplitude, wireframe }: {
  seed: number; amplitude: number; wireframe: boolean
}) {
  const { positions, indices, colors } = useMemo(() => {
    const tile = makeTerrain(seed, {
      originX: -16, originZ: -16, spacing: 0.5, rows: 65, columns: 65,
      wavelength: 14, amplitude,
    })
    const { positions, indices } = terrainMesh(tile)
    const colors = new Float32Array(positions.length)
    const low = new Color('#254765'), high = new Color('#dcf588')
    const color = new Color()
    tile.heights.forEach((h, i) => {
      color.lerpColors(low, high, Math.max(0, Math.min(1, 0.5 + h / 10))).toArray(colors, i * 3)
    })
    return { positions, indices, colors }
  }, [seed, amplitude])

  return (
    <mesh>
      <bufferGeometry key={seed + '/' + amplitude}>
        <bufferAttribute attach="attributes-position" args={[positions, 3]} />
        <bufferAttribute attach="attributes-color" args={[colors, 3]} />
        <bufferAttribute attach="index" args={[indices, 1]} />
      </bufferGeometry>
      {wireframe ? <meshBasicMaterial wireframe color="#9dcaff" /> : <meshStandardMaterial vertexColors flatShading />}
    </mesh>
  )
}

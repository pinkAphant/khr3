// Snap six equilateral modules around one corner in exact 30° steps.
import { useMemo } from 'react'
import { latticePose, poseToFloat, snapPose, worldSockets, triangleCorners } from '@khr3/c12'

const [a, b, c] = triangleCorners()
const vertices = new Float32Array([...a, ...b, ...c])

export function Construction({ count, yaw }: { count: number; yaw: number }) {
  const poses = useMemo(() => {
    let pose = latticePose(0, 0, yaw)
    return Array.from({ length: count }, () => {
      const current = poseToFloat(pose)
      pose = snapPose('FoundationTriangle', worldSockets('FoundationTriangle', pose)[1], 2)
      return current
    })
  }, [count, yaw])

  return (
    <group position={[-poses.reduce((v, p) => v + p.position[0], 0) / count, 0,
                      -poses.reduce((v, p) => v + p.position[2], 0) / count]}>
      {poses.map(({ position, quaternion }, i) => (
        <mesh key={i} position={position} quaternion={quaternion} scale={0.98}>
          <bufferGeometry>
            <bufferAttribute attach="attributes-position" args={[vertices, 3]} />
          </bufferGeometry>
          <meshBasicMaterial color={i === count - 1 ? '#c8f240' : i % 2 ? '#9dcaff' : '#e6e2dd'} />
        </mesh>
      ))}
    </group>
  )
}

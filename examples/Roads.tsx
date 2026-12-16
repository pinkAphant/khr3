// Both approaches and the junction share a single indexed surface.
import { useMemo } from 'react'
import { connectRoad, connectBranch, connectCrossing, buildRoadNetwork } from '@khr3/roads'

export function Roads({ crossing, radius, wireframe }: {
  crossing: boolean; radius: number; wireframe: boolean
}) {
  const { positions, indices } = useMemo(() => {
    const main = connectRoad([[-3, 0, -22], [3, 0, -22]], [[-3, 0, 22], [3, 0, 22]])
    const link = crossing
      ? connectCrossing(main, connectRoad([[-22, 0, 3], [-22, 0, -3]], [[22, 0, 3], [22, 0, -3]]))
      : connectBranch(main, 'left', 19, 25, [[22, 0, 3], [22, 0, -3]])
    return buildRoadNetwork([main, link.branch], [link], { cornerRadius: radius })
  }, [crossing, radius])

  return (
    <mesh>
      <bufferGeometry key={Number(crossing) + '/' + radius}>
        <bufferAttribute attach="attributes-position" args={[positions, 3]} />
        <bufferAttribute attach="index" args={[indices, 1]} />
      </bufferGeometry>
      <meshStandardMaterial color="#c8f240" flatShading wireframe={wireframe} />
    </mesh>
  )
}

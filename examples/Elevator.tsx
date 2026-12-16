// One command per frame with Physics timeStep="vary".
import { useRef, type RefObject } from 'react'
import { useFrame } from '@react-three/fiber'
import { KhrAssembly, useKhrGlb, type KhrAssemblyHandle } from '@khr3/core/react'
import type { PrismaticImpulseJoint } from '@dimforge/rapier3d-compat'

export function Elevator({ url, target, open, height }: {
  url: string; target: number; open: boolean; height: RefObject<HTMLOutputElement | null>
}) {
  const bundle = useKhrGlb(url)
  const assembly = useRef<KhrAssemblyHandle>(null)
  const motion = useRef({ position: 0, velocity: 0, open: false })

  function move(name: string, goal: number) {
    const joint = assembly.current?.getJoint(name) as PrismaticImpulseJoint | null
    const drive = bundle.bodies.find(b => b.nodeName === name)?.joint?.drives[0]
    if (!joint || !drive) return
    joint.body2().wakeUp()
    joint.configureMotorPosition(goal, drive.stiffness ?? 0, drive.damping ?? 0)
  }

  useFrame((_, delta) => {
    const car = motion.current
    const body = assembly.current?.getBody('elevator_lift')
    if (body && height.current) {
      const reading = body.translation().y.toFixed(2) + ' m'
      if (height.current.value !== reading) height.current.value = reading
    }
    if (!assembly.current?.getJoint('elevator_lift')) return
    if (open !== car.open) {
      for (const { nodeName, joint } of bundle.bodies) {
        if (!nodeName.includes('door') || !joint?.limits) continue
        const [lo, hi] = joint.limits
        move(nodeName, open ? lo || hi : 0)
      }
      car.open = open
    }
    // Ramp only the motor target. Rapier moves the car and its passenger.
    if (target === car.position && !car.velocity) return
    advance(car, target, delta)
    move('elevator_lift', car.position)
  })

  return <KhrAssembly ref={assembly} bundle={bundle} />
}

export function advance(car: { position: number; velocity: number }, target: number, dt: number) {
  const distance = target - car.position
  const acceleration = 2
  const desired = Math.sign(distance) * Math.min(2, Math.sqrt(2 * acceleration * Math.abs(distance)))
  const dv = acceleration * dt
  car.velocity += Math.max(-dv, Math.min(dv, desired - car.velocity))
  if (Math.abs(distance) <= dv * dt && Math.abs(car.velocity) <= 2 * dv) {
    car.position = target
    car.velocity = 0
  } else {
    car.position += car.velocity * dt
  }
}

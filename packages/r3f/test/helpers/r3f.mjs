globalThis.IS_REACT_ACT_ENVIRONMENT = true;
globalThis.self ??= globalThis;
globalThis.ProgressEvent ??= class ProgressEvent extends Event {
  constructor(type, init = {}) {
    super(type);
    Object.assign(this, init);
  }
};

import { createElement } from "react";
import { create } from "@react-three/test-renderer";
import { useFrame } from "@react-three/fiber";
import { Physics, useRapier } from "@react-three/rapier";
import RAPIER from "@dimforge/rapier3d-compat";

await RAPIER.init();

export function physics(children, props = {}) {
  return createElement(
    Physics,
    { gravity: [0, -9.81, 0], paused: true, timeStep: "vary", ...props },
    ...children,
  );
}

export async function mount(element) {
  const renderer = await create(element);
  return {
    renderer,
    advance: async (frames, delta = 1 / 60) => {
      for (let i = 0; i < frames; i++) await renderer.advanceFrames(1, delta);
    },
    update: (next) => renderer.update(next),
    unmount: () => renderer.unmount(),
  };
}

export function Stepper({ priority } = {}) {
  const { step } = useRapier();
  useFrame((_, delta) => step(delta), priority);
  return null;
}

export { createElement };

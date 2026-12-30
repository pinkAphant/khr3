globalThis.IS_REACT_ACT_ENVIRONMENT = true;
globalThis.self ??= globalThis;
globalThis.requestAnimationFrame ??= (cb) => {
  const timer = setTimeout(() => cb(performance.now()), 16);
  return timer.unref?.() ?? timer;
};
globalThis.cancelAnimationFrame ??= (id) => clearTimeout(id);
globalThis.ProgressEvent ??= class ProgressEvent extends Event {
  constructor(type, init = {}) {
    super(type);
    Object.assign(this, init);
  }
};
globalThis.FileReader ??= class TestFileReader extends EventTarget {
  result = null;
  onloadend = null;
  readAsArrayBuffer(blob) {
    blob.arrayBuffer().then((b) => {
      this.result = b;
      this.onloadend?.({ target: this });
      this.dispatchEvent(new Event("loadend"));
    });
  }
};

import { act, createElement } from "react";
import { create } from "@react-three/test-renderer";
import { getScheduler, useFrame } from "@react-three/fiber";
import { Physics, useRapier } from "@pinkaphant/react-three-rapier";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { createKhrLoaderPlugin } from "../../../core/dist/index.js";

export async function parseKhrGlb(source) {
  const buf =
    source instanceof ArrayBuffer
      ? source
      : source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength);
  const loader = new GLTFLoader();
  loader.register(createKhrLoaderPlugin({ headlessTextures: true }));
  const gltf = await loader.parseAsync(buf, "");
  return gltf.userData.khr;
}

await RAPIER.init();

export function physics(children, props = {}) {
  return createElement(
    Physics,
    { gravity: [0, -9.81, 0], paused: true, timeStep: "vary", ...props },
    ...children,
  );
}

let physicsWarmed = false;

export async function mount(element) {
  if (!physicsWarmed) {
    physicsWarmed = true;
    const warm = await create(createElement(Physics, { paused: true }));
    await act(async () => {
      await new Promise((r) => setTimeout(r, 15));
    });
    await warm.unmount();
  }
  const renderer = await create(element);
  await act(async () => {});
  const scheduler = getScheduler();
  let clockMs = (scheduler.loopState.lastTime ?? 0) + 1000;
  let seededRoots = false;
  return {
    renderer,
    advance: async (frames, delta = 1 / 60) => {
      await act(async () => {
        scheduler.loopState.lastTime = clockMs;
        if (!seededRoots) {
          seededRoots = true;
          for (const root of scheduler.roots.values()) {
            if (root.lastTickTime === null) root.lastTickTime = clockMs;
          }
        }
        for (let i = 0; i < frames; i++) {
          const dt = Array.isArray(delta) ? (delta[i] ?? delta.at(-1)) : delta;
          clockMs += dt * 1000;
          scheduler.step(clockMs);
        }
      });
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

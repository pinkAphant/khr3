globalThis.IS_REACT_ACT_ENVIRONMENT = true;
globalThis.ProgressEvent ??= class ProgressEvent extends Event {
  constructor(type, init = {}) {
    super(type);
    Object.assign(this, init);
  }
};

import { Suspense, createElement, createRef } from "react";
import { create } from "@react-three/test-renderer";
import { Physics, useRapier } from "@react-three/rapier";
import RAPIER from "@dimforge/rapier3d-compat";
import { KhrGlb } from "../../dist/index.js";
import { makeGlb } from "./glb.mjs";

await RAPIER.init();

export async function mountKhrGlb(json, { props = {}, physics = {}, bin } = {}) {
  const src = typeof json === "string" ? json : makeGlb(json, bin);
  const { onAsset: userOnAsset, ...rest } = props;
  let asset;
  let resolveAsset;
  const assetReady = new Promise(resolve => { resolveAsset = resolve; });
  let world;
  let rapier;
  function WorldProbe() {
    const context = useRapier();
    world = context.world;
    rapier = context.rapier;
    return null;
  }
  const onAsset = value => {
    asset = value;
    resolveAsset(value);
    userOnAsset?.(value);
  };
  const ref = createRef();
  const element = (extra = {}) => createElement(
    Suspense,
    { fallback: null },
    createElement(
      Physics,
      { gravity: [0, -9.81, 0], ...physics },
      createElement(WorldProbe),
      createElement(KhrGlb, { src, ref, onAsset, ...rest, ...extra }),
    ),
  );
  const renderer = await create(element());
  await assetReady;
  return {
    renderer,
    ref,
    world,
    rapier,
    src,
    get asset() { return asset; },
    update: extra => renderer.update(element(extra)),
    step: (frames, delta = 1 / 60) => renderer.advanceFrames(frames, delta),
    unmount: () => renderer.unmount(),
  };
}

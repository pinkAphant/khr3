import assert from 'node:assert/strict';
import { createElement, createRef } from 'react';
import type { KhrAssetBundle } from '@khr3/core';
import * as react from '@khr3/core/react';

assert.deepEqual(Object.keys(react).sort(), ['KhrAssembly','KhrCollider','useKhrGlb']);
const ref = createRef<react.KhrAssemblyHandle>();
export function Elevator() {
  const bundle: KhrAssetBundle = react.useKhrGlb('/c12_elevator_3x3.glb');
  return createElement(react.KhrAssembly, {bundle, ref});
}

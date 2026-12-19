import * as THREE from 'three';
import { applyBoxUVs, applyCadCreaseAttributes } from './finalize.js';

const BAYER_4X4: readonly number[] = [
  0, 8, 2, 10,
  12, 4, 14, 6,
  3, 11, 1, 9,
  15, 7, 13, 5,
];

/**
 * Byte-space terrain and facade dither uses steps of eight, unlike normalized CAD channels.
 */
export function writeDitheredPixel(
    data: Uint8Array,
    idx: number,
    x: number,
    y: number,
    r: number,
    g: number,
    b: number,
): void {
    const threshold = (BAYER_4X4[((y & 3) << 2) | (x & 3)]! / 16 - 0.5) * 8.0;
    const qr = Math.max(0, Math.min(255, Math.round((r + threshold) / 8) * 8));
    const qg = Math.max(0, Math.min(255, Math.round((g + threshold) / 8) * 8));
    const qb = Math.max(0, Math.min(255, Math.round((b + threshold) / 8) * 8));
    data[idx] = qr;
    data[idx + 1] = qg;
    data[idx + 2] = qb;
    data[idx + 3] = 255;
}

function hash2D(x: number, y: number, seed: number): number {
  let h = Math.imul(x | 0, 374761393) ^ Math.imul(y | 0, 668265263) ^ Math.imul(seed | 0, 1442695041);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

function tileableValueNoise(u: number, v: number, period: number, seed: number): number {
  const gx = u * period;
  const gy = v * period;
  const x0 = Math.floor(gx);
  const y0 = Math.floor(gy);
  const fx = gx - x0;
  const fy = gy - y0;
  const sx = fx * fx * (3 - 2 * fx);
  const sy = fy * fy * (3 - 2 * fy);
  const wrap = (n: number) => ((n % period) + period) % period;
  const wx0 = wrap(x0);
  const wy0 = wrap(y0);
  const wx1 = wrap(x0 + 1);
  const wy1 = wrap(y0 + 1);
  const n00 = hash2D(wx0, wy0, seed);
  const n10 = hash2D(wx1, wy0, seed);
  const n01 = hash2D(wx0, wy1, seed);
  const n11 = hash2D(wx1, wy1, seed);
  const nx0 = n00 + (n10 - n00) * sx;
  const nx1 = n01 + (n11 - n01) * sx;
  return nx0 + (nx1 - nx0) * sy;
}

/** Quantizes a normalized channel `[0, 1]` to 5-bit RGB555 (`0..31`) using 4x4 Bayer ordered dithering. */
export function quantizeRgb555Bayer(value01: number, px: number, py: number, spread = 0.82): number {
  const bx = ((px % 4) + 4) % 4;
  const by = ((py % 4) + 4) % 4;
  const threshold = (BAYER_4X4[by * 4 + bx]! + 0.5) / 16 - 0.5;
  const q5 = Math.max(0, Math.min(31, Math.round(value01 * 31 + threshold * spread)));
  return Math.round((q5 / 31) * 255);
}

/**
 * Quantizes a `[0, 1]` channel to 5-bit RGB555 (`0..31`) via 4x4 Bayer ordered dither
 * and expands back to 8-bit `0..255` via exact 5-bit replication `(q5 << 3) | (q5 >> 2)`.
 */
export function quantizeRgb555BayerByte(v01: number, x: number, y: number, spread = 1.0): number {
  const clamped = THREE.MathUtils.clamp(v01, 0, 1);
  if (clamped <= 0) return 0;
  if (clamped >= 1) return 255;
  const raw = quantizeRgb555Bayer(clamped, x, y, spread);
  const q5 = Math.max(0, Math.min(31, Math.round((raw * 31) / 255)));
  return (q5 << 3) | (q5 >> 2);
}

export interface Rgb555SurfaceTextures {
  readonly roughnessMap: THREE.DataTexture;
  readonly grainMap: THREE.DataTexture;
  readonly plankMap: THREE.DataTexture;
}

let cachedSurfaceTextures: Rgb555SurfaceTextures | null = null;

/** Frees the shared module-level RGB555 surface DataTextures (for GPU teardown / test cleanup). */
export function disposeCadSurfaceTextureCache(): void {
  if (!cachedSurfaceTextures) return;
  THREE.DataTexture.prototype.dispose.call(cachedSurfaceTextures.roughnessMap);
  THREE.DataTexture.prototype.dispose.call(cachedSurfaceTextures.grainMap);
  THREE.DataTexture.prototype.dispose.call(cachedSurfaceTextures.plankMap);
  cachedSurfaceTextures = null;
}

/**
 * Generates deterministic, tileable 256x256 brushed-satin roughness, micro-grain,
 * and caulked timber plank DataTextures quantized to 15-bit RGB555 Bayer levels (pure Three.js, zero DOM).
 */
export function getRgb555SurfaceTextures(): Rgb555SurfaceTextures {
  if (cachedSurfaceTextures) return cachedSurfaceTextures;
  const size = 256;
  const roughData = new Uint8Array(size * size * 4);
  const grainData = new Uint8Array(size * size * 4);
  const plankData = new Uint8Array(size * size * 4);

  for (let y = 0; y < size; y += 1) {
    for (let x = 0; x < size; x += 1) {
      const u = x / size;
      const v = y / size;
      const coarse = tileableValueNoise(u, v, 8, 19);
      const med = tileableValueNoise(u, v, 24, 59);
      const fine = tileableValueNoise(u, v, 64, 103);
      const streak = tileableValueNoise(u * 0.5, v, 32, 311);
      const grain = hash2D(x, y, 223);

      const signal = coarse * 0.32 + med * 0.3 + fine * 0.22 + streak * 0.11 + grain * 0.05;
      const rByte = quantizeRgb555Bayer(0.72 + signal * 0.28, x, y, 0.55);
      const gByte = quantizeRgb555Bayer(0.93 + signal * 0.07, x, y, 0.45);

      const plankCoord = (u * 8) % 1;
      const isSeam = plankCoord < 0.055 || plankCoord > 0.945;
      const plankIdx = Math.floor(u * 8);
      const woodFiber = tileableValueNoise(u * 2, v * 0.35 + plankIdx * 0.17, 16, 409);
      const plankTone = isSeam ? 0.38 : 0.86 + woodFiber * 0.14 - (plankIdx % 2) * 0.035;
      const pByte = quantizeRgb555Bayer(plankTone, x, y, 0.52);

      const off = (y * size + x) * 4;
      roughData[off] = rByte;
      roughData[off + 1] = rByte;
      roughData[off + 2] = rByte;
      roughData[off + 3] = 255;

      grainData[off] = gByte;
      grainData[off + 1] = gByte;
      grainData[off + 2] = gByte;
      grainData[off + 3] = 255;

      plankData[off] = pByte;
      plankData[off + 1] = pByte;
      plankData[off + 2] = pByte;
      plankData[off + 3] = 255;
    }
  }

  const buildTex = (data: Uint8Array, colorSpace: THREE.ColorSpace): THREE.DataTexture => {
    const tex = new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.magFilter = THREE.LinearFilter;
    tex.minFilter = THREE.LinearMipmapLinearFilter;
    tex.generateMipmaps = true;
    tex.anisotropy = 8;
    tex.colorSpace = colorSpace;
    tex.userData = { sharedCadTexture: true, sharedCadCache: true };
    tex.dispose = () => {};
    tex.needsUpdate = true;
    return tex;
  };

  cachedSurfaceTextures = {
    roughnessMap: buildTex(roughData, THREE.NoColorSpace),
    grainMap: buildTex(grainData, THREE.SRGBColorSpace),
    plankMap: buildTex(plankData, THREE.SRGBColorSpace),
  };
  return cachedSurfaceTextures;
}

const patchedMaterials = new WeakSet<THREE.Material>();
const cadShaderByMaterial = new WeakMap<
  THREE.Material,
  { uniforms: Record<string, { value: number }> }
>();

export interface Rgb555ShaderOptions {
  diffuseBands?: number;
  diffuseBlend?: number;
  ditherMix?: number;
  edgeInkStrength?: number;
  usePlankMap?: boolean;
  /** Attach shared procedural RGB555 roughness & grain/plank textures when missing (default `true`). */
  attachSurfaceTextures?: boolean;
  /** Apply stepped multi-band diffuse quantization & subtle horizon rim bounce (default `true`). */
  steppedDiffuse?: boolean;
}

/**
 * Extends MeshStandardMaterial / MeshPhysicalMaterial with:
 * 1) Optional stepped multi-band diffuse quantization + subtle horizon rim bounce
 * 2) Screen-space 1px RGB555 (5-bit 0..31 per channel) 4x4 Bayer ordered dithering
 * 3) Exact 1.0px fwidth() screen-space CAD panel-seam and crease ink borders
 */
export function attachRgb555CadShader<T extends THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial>(
  mat: T,
  options: Rgb555ShaderOptions = {},
): T {
  if (patchedMaterials.has(mat) || mat.transparent) return mat;
  patchedMaterials.add(mat);

  if (options.attachSurfaceTextures !== false) {
    const tex = getRgb555SurfaceTextures();
    if (!mat.roughnessMap) mat.roughnessMap = tex.roughnessMap;
    if (!mat.map) mat.map = options.usePlankMap ? tex.plankMap : tex.grainMap;
  }

  const stepped = options.steppedDiffuse !== false;
  const bands = Math.max(3, Math.min(12, options.diffuseBands ?? 7));
  const blend = stepped ? THREE.MathUtils.clamp(options.diffuseBlend ?? 0.46, 0, 1) : 0.0;
  const ditherMix = THREE.MathUtils.clamp(options.ditherMix ?? 0.72, 0, 1);
  const edgeStrength = THREE.MathUtils.clamp(options.edgeInkStrength ?? 0.82, 0, 1);
  const rimBounce = stepped ? 1.0 : 0.0;
  const sig = `cad-rgb555-v3:${bands}:${stepped ? 1 : 0}`;

  mat.userData.cadBaseEdgeInk = edgeStrength;
  mat.userData.cadBaseDitherMix = ditherMix;
  mat.userData.cadBaseDiffuseBlend = blend;
  mat.userData.cadEdgeInk = edgeStrength;
  mat.userData.cadDitherMix = ditherMix;
  mat.userData.cadDiffuseBlend = blend;

  const prevCompile = mat.onBeforeCompile;
  const prevCacheKey = mat.customProgramCacheKey;

  mat.onBeforeCompile = function (this: THREE.Material, shader, renderer) {
    prevCompile.call(this, shader, renderer);
    shader.uniforms.uCadBands = { value: bands };
    shader.uniforms.uCadBlend = { value: Number(this.userData.cadDiffuseBlend ?? blend) };
    shader.uniforms.uCadDitherMix = { value: Number(this.userData.cadDitherMix ?? ditherMix) };
    shader.uniforms.uCadEdgeInk = { value: Number(this.userData.cadEdgeInk ?? edgeStrength) };
    shader.uniforms.uCadRimBounce = { value: rimBounce };
    cadShaderByMaterial.set(this, {
      uniforms: shader.uniforms as unknown as Record<string, { value: number }>,
    });

    shader.vertexShader = shader.vertexShader
      .replace(
        '#include <common>',
        `#include <common>
attribute vec3 _cadBary;
attribute vec3 _cadEdge;
varying vec3 vCadBary;
varying vec3 vCadEdge;`,
      )
      .replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
vCadBary = _cadBary;
vCadEdge = _cadEdge;`,
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <common>',
        `#include <common>
uniform float uCadBands;
uniform float uCadBlend;
uniform float uCadDitherMix;
uniform float uCadEdgeInk;
uniform float uCadRimBounce;
varying vec3 vCadBary;
varying vec3 vCadEdge;
float cadBayer4x4( vec2 fc ) {
  ivec2 p = ivec2( mod( floor( fc ), 4.0 ) );
  int idx = p.y * 4 + p.x;
  float r = 0.0;
  if ( idx == 0 ) r = 0.0;
  else if ( idx == 1 ) r = 8.0;
  else if ( idx == 2 ) r = 2.0;
  else if ( idx == 3 ) r = 10.0;
  else if ( idx == 4 ) r = 12.0;
  else if ( idx == 5 ) r = 4.0;
  else if ( idx == 6 ) r = 14.0;
  else if ( idx == 7 ) r = 6.0;
  else if ( idx == 8 ) r = 3.0;
  else if ( idx == 9 ) r = 11.0;
  else if ( idx == 10 ) r = 1.0;
  else if ( idx == 11 ) r = 9.0;
  else if ( idx == 12 ) r = 15.0;
  else if ( idx == 13 ) r = 7.0;
  else if ( idx == 14 ) r = 13.0;
  else r = 5.0;
  return ( r + 0.5 ) / 16.0 - 0.5;
}`,
      )
      .replace(
        '#include <lights_fragment_end>',
        `#include <lights_fragment_end>
{
  if ( uCadBlend > 0.001 ) {
    float cadLuma = dot( reflectedLight.directDiffuse, vec3( 0.2126, 0.7152, 0.0722 ) );
    if ( cadLuma > 1e-5 ) {
      float cL = clamp( cadLuma, 0.0, 1.45 );
      float stepped = floor( cL * uCadBands + 0.5 ) / uCadBands;
      float qL = mix( cadLuma, stepped, uCadBlend );
      reflectedLight.directDiffuse *= ( qL / cadLuma );
    }
  }
  if ( uCadRimBounce > 0.001 ) {
    float cadLuma = dot( reflectedLight.directDiffuse, vec3( 0.2126, 0.7152, 0.0722 ) );
    #ifdef FLAT_SHADED
      vec3 cadN = normalize( cross( dFdx( vViewPosition ), dFdy( vViewPosition ) ) );
    #else
      vec3 cadN = normalize( vNormal );
    #endif
    vec3 cadV = normalize( vViewPosition );
    float cadRim = pow( 1.0 - clamp( abs( dot( cadN, cadV ) ), 0.0, 1.0 ), 2.5 ) * 0.055;
    vec3 seaBounce = mix( vec3( 0.16, 0.44, 0.52 ), vec3( 0.42, 0.80, 0.88 ), clamp( cadLuma, 0.0, 1.0 ) );
    reflectedLight.indirectDiffuse += seaBounce * cadRim * uCadRimBounce;
  }
}`,
      )
      .replace(
        '#include <dithering_fragment>',
        `#include <dithering_fragment>
{
  if ( uCadDitherMix > 0.001 ) {
    float bayer = cadBayer4x4( gl_FragCoord.xy );
    vec3 q555 = floor( clamp( gl_FragColor.rgb, 0.0, 1.0 ) * 31.0 + bayer * 0.78 + 0.5 ) / 31.0;
    gl_FragColor.rgb = mix( gl_FragColor.rgb, clamp( q555, 0.0, 1.0 ), uCadDitherMix );
  }

  float hasBary = step( 0.001, vCadBary.x + vCadBary.y + vCadBary.z );
  vec3 dBary = max( fwidth( vCadBary ), vec3( 1e-5 ) );
  vec3 pxDist = vCadBary / dBary;
  vec3 edgeLine = ( 1.0 - smoothstep( 0.32, 1.22, pxDist ) ) * step( 0.5, vCadEdge ) * hasBary;
  float edgeInk = max( edgeLine.x, max( edgeLine.y, edgeLine.z ) );
  float baseLuma = dot( gl_FragColor.rgb, vec3( 0.2126, 0.7152, 0.0722 ) );
  vec3 inkColor = baseLuma < 0.07 ? vec3( 0.22, 0.29, 0.34 ) : gl_FragColor.rgb * 0.24;
  gl_FragColor.rgb = mix( gl_FragColor.rgb, inkColor, edgeInk * uCadEdgeInk );
}`,
      );
  };

  mat.customProgramCacheKey = function (this: THREE.Material) {
    const base = prevCacheKey ? prevCacheKey.call(this) : '';
    return base ? `${base}|${sig}` : sig;
  };
  mat.needsUpdate = true;
  return mat;
}

/**
 * Updates live RGB555 Bayer dither, diffuse stepping, and 1.0px `fwidth()` CAD crease
 * shader uniforms across every patched material under `root` without recompiling programs.
 */
export function syncRgb555DitherStyle(root: THREE.Object3D, enabled: boolean): void {
  const seen = new Set<THREE.Material>();
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh)) return;
    const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
    for (const m of mats) {
      if (!m || seen.has(m)) continue;
      seen.add(m);
      if (!(m instanceof THREE.MeshStandardMaterial) || m.transparent) continue;
      if (m.userData.cadBaseEdgeInk === undefined) continue;
      const baseEdge = Number(m.userData.cadBaseEdgeInk ?? 0.34);
      const baseDither = Number(m.userData.cadBaseDitherMix ?? 0.72);
      const baseBlend = Number(m.userData.cadBaseDiffuseBlend ?? 0.46);

      const nextEdge = enabled ? Math.max(baseEdge, 0.62) : baseEdge * 0.4;
      const nextDither = enabled ? Math.max(baseDither, 0.85) : 0.0;
      const nextBlend = enabled ? Math.max(baseBlend, 0.32) : 0.0;

      m.userData.cadEdgeInk = nextEdge;
      m.userData.cadDitherMix = nextDither;
      m.userData.cadDiffuseBlend = nextBlend;

      const entry = cadShaderByMaterial.get(m);
      if (entry?.uniforms) {
        if (entry.uniforms.uCadEdgeInk) entry.uniforms.uCadEdgeInk.value = nextEdge;
        if (entry.uniforms.uCadDitherMix) entry.uniforms.uCadDitherMix.value = nextDither;
        if (entry.uniforms.uCadBlend) entry.uniforms.uCadBlend.value = nextBlend;
      }
    }
  });
}

/**
 * Applies the RGB555 Bayer dither + 1.0px CAD crease shader across an imported or GLB-reloaded scene tree,
 * populating `_cadBary` / `_cadEdge` crease attributes on any mesh lacking them.
 */
export function applyRgb555ShaderToScene(root: THREE.Object3D, boostDither = false): void {
  const remappedGeos = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
  const seenMats = new Set<THREE.Material>();
  const { grainMap, roughnessMap } = getRgb555SurfaceTextures();

  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh)) return;
    const geo = obj.geometry;
    if (geo instanceof THREE.BufferGeometry) {
      const existing = remappedGeos.get(geo);
      if (existing) {
        obj.geometry = existing;
      } else if (!geo.attributes._cadBary || !geo.attributes._cadEdge) {
        if (!geo.attributes.uv) applyBoxUVs(geo, 0.55);
        const converted = applyCadCreaseAttributes(geo, 23);
        remappedGeos.set(geo, converted);
        remappedGeos.set(converted, converted);
        obj.geometry = converted;
      } else {
        remappedGeos.set(geo, geo);
      }
    }
    const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
    for (const m of mats) {
      if (!m || seenMats.has(m)) continue;
      seenMats.add(m);
      if (m instanceof THREE.MeshStandardMaterial && !m.transparent) {
        if (!m.map && !m.roughnessMap && m.emissiveIntensity <= 0.01 && m.metalness < 0.8 && !m.vertexColors) {
          m.map = grainMap;
          m.roughnessMap = roughnessMap;
        }
        attachRgb555CadShader(m, {
          attachSurfaceTextures: false,
          edgeInkStrength: boostDither ? 0.62 : 0.3,
          ditherMix: boostDither ? 0.85 : 0.0,
          diffuseBlend: boostDither ? 0.32 : 0.0,
        });
        m.needsUpdate = true;
      }
    }
  });
  syncRgb555DitherStyle(root, boostDither);
}

export interface CadMaterialConfig {
  roughness?: number;
  metalness?: number;
  clearcoat?: number;
  clearcoatRoughness?: number;
  sheen?: number;
  sheenRoughness?: number;
  sheenColor?: THREE.ColorRepresentation;
  transparent?: boolean;
  opacity?: number;
  emissive?: THREE.ColorRepresentation;
  emissiveIntensity?: number;
  flatShading?: boolean;
  side?: THREE.Side;
  usePlankMap?: boolean;
  noCadShader?: boolean;
}

export function createCadMaterial(
  name: string,
  color: THREE.ColorRepresentation,
  config: CadMaterialConfig = {},
): THREE.MeshPhysicalMaterial {
  const transparent = config.transparent ?? false;
  const mat = new THREE.MeshPhysicalMaterial({
    name,
    color,
    roughness: config.roughness ?? 0.54,
    metalness: config.metalness ?? 0.08,
    clearcoat: config.clearcoat ?? 0,
    clearcoatRoughness: config.clearcoatRoughness ?? 0.22,
    sheen: config.sheen ?? 0,
    sheenRoughness: config.sheenRoughness ?? 0.6,
    ...(config.sheenColor !== undefined ? { sheenColor: new THREE.Color(config.sheenColor) } : {}),
    transparent,
    opacity: config.opacity ?? 1,
    depthWrite: !transparent,
    emissive: config.emissive !== undefined ? new THREE.Color(config.emissive) : new THREE.Color(0x000000),
    emissiveIntensity: config.emissiveIntensity ?? (config.emissive !== undefined ? 0.8 : 0),
    flatShading: config.flatShading ?? true,
    side: config.side ?? (transparent ? THREE.DoubleSide : THREE.FrontSide),
  });
  if (transparent) {
    mat.polygonOffset = true;
    mat.polygonOffsetFactor = -1;
    mat.polygonOffsetUnits = -1;
    return mat;
  }
  if (config.noCadShader) return mat;
  return attachRgb555CadShader(mat, { usePlankMap: config.usePlankMap });
}

/**
 * Enforces canonical Kolmo flat shading (`flatShading = true`) across all opaque materials
 * in an `Object3D` subtree while leaving transparent/sheer materials untouched.
 */
export function enforceFlatOpaqueMaterials(root: THREE.Object3D): void {
  const seen = new Set<THREE.Material>();
  root.traverse((obj) => {
    const mesh = obj as THREE.Mesh;
    if (!mesh.isMesh || !mesh.material) return;
    if (mesh.userData?.opticLensType) return;
    const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const mat of mats) {
      if (!mat || seen.has(mat)) continue;
      seen.add(mat);
      if ('flatShading' in mat) {
        const std = mat as THREE.MeshStandardMaterial;
        const phys = mat as THREE.MeshPhysicalMaterial;
        const isGlass =
          (typeof phys.transmission === 'number' && phys.transmission > 0.05) ||
          Boolean(std.transparent);
        if (!isGlass && !std.flatShading) {
          std.flatShading = true;
          std.needsUpdate = true;
        }
      }
    }
  });
}

export const enforceFlatShadingOnOpaqueMaterials = enforceFlatOpaqueMaterials;

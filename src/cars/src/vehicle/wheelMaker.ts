import * as THREE from 'three';

export type WheelPresetId = 'steelie' | 'rally' | 'five-spoke' | 'turbofan' | 'beadlock' | 'lunar-mesh';

export interface WheelPuckSpec {
  preset?: WheelPresetId;
  sides: number;
  radius: number;
  width: number;
  rimRatio: number;
  cullInnerBackface: boolean;
}

export const WHEEL_LIBRARY_PRESETS: { id: WheelPresetId; label: string }[] = [
  { id: 'steelie', label: 'Truck Steelie' },
  { id: 'rally', label: 'Rally Gravel' },
  { id: 'five-spoke', label: '5-Spoke Alloy' },
  { id: 'turbofan', label: 'Aero Turbofan' },
  { id: 'beadlock', label: '4x4 Beadlock' },
  { id: 'lunar-mesh', label: 'Woven Wire Mesh' },
];

const MAX_WHEEL_CAP_CACHE = 32;
const capCache = new Map<string, THREE.DataTexture>();
let treadCache: THREE.DataTexture | null = null;

/** Frees all cached procedural wheel DataTextures (LRU teardown for tests & hot-reload cleanup). */
export function disposeWheelTextureCache(): void {
  for (const tex of capCache.values()) {
    THREE.DataTexture.prototype.dispose.call(tex);
  }
  capCache.clear();
  if (treadCache) {
    THREE.DataTexture.prototype.dispose.call(treadCache);
    treadCache = null;
  }
}

type Rgba = readonly [number, number, number, number];

function hexToRgba(hex: number): Rgba {
  return [(hex >> 16) & 0xff, (hex >> 8) & 0xff, hex & 0xff, 255];
}

function setPixel(buf: Uint8Array, size: number, x: number, y: number, c: Rgba): void {
  if (x < 0 || x >= size || y < 0 || y >= size) return;
  const idx = (y * size + x) * 4;
  buf[idx] = c[0];
  buf[idx + 1] = c[1];
  buf[idx + 2] = c[2];
  buf[idx + 3] = c[3];
}

function fillRectBuf(buf: Uint8Array, size: number, x0: number, y0: number, w: number, h: number, c: Rgba): void {
  const minX = Math.max(0, Math.floor(x0));
  const maxX = Math.min(size, Math.ceil(x0 + w));
  const minY = Math.max(0, Math.floor(y0));
  const maxY = Math.min(size, Math.ceil(y0 + h));
  for (let y = minY; y < maxY; y++) {
    for (let x = minX; x < maxX; x++) {
      setPixel(buf, size, x, y, c);
    }
  }
}

function fillCircleBuf(buf: Uint8Array, size: number, cx: number, cy: number, r: number, c: Rgba): void {
  const r2 = r * r;
  const minX = Math.max(0, Math.floor(cx - r));
  const maxX = Math.min(size - 1, Math.ceil(cx + r));
  const minY = Math.max(0, Math.floor(cy - r));
  const maxY = Math.min(size - 1, Math.ceil(cy + r));
  for (let y = minY; y <= maxY; y++) {
    const dy = y + 0.5 - cy;
    for (let x = minX; x <= maxX; x++) {
      const dx = x + 0.5 - cx;
      if (dx * dx + dy * dy <= r2) setPixel(buf, size, x, y, c);
    }
  }
}

function strokeCircleBuf(buf: Uint8Array, size: number, cx: number, cy: number, r: number, lw: number, c: Rgba): void {
  const half = lw * 0.5;
  const rIn2 = Math.max(0, r - half) ** 2;
  const rOut2 = (r + half) ** 2;
  const minX = Math.max(0, Math.floor(cx - r - half));
  const maxX = Math.min(size - 1, Math.ceil(cx + r + half));
  const minY = Math.max(0, Math.floor(cy - r - half));
  const maxY = Math.min(size - 1, Math.ceil(cy + r + half));
  for (let y = minY; y <= maxY; y++) {
    const dy = y + 0.5 - cy;
    for (let x = minX; x <= maxX; x++) {
      const dx = x + 0.5 - cx;
      const d2 = dx * dx + dy * dy;
      if (d2 >= rIn2 && d2 <= rOut2) setPixel(buf, size, x, y, c);
    }
  }
}

function strokeSegmentBuf(
  buf: Uint8Array,
  size: number,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  lw: number,
  c: Rgba,
): void {
  const half = lw * 0.5;
  const half2 = half * half;
  const minX = Math.max(0, Math.floor(Math.min(x0, x1) - half));
  const maxX = Math.min(size - 1, Math.ceil(Math.max(x0, x1) + half));
  const minY = Math.max(0, Math.floor(Math.min(y0, y1) - half));
  const maxY = Math.min(size - 1, Math.ceil(Math.max(y0, y1) + half));
  const vx = x1 - x0;
  const vy = y1 - y0;
  const len2 = Math.max(1e-6, vx * vx + vy * vy);
  for (let y = minY; y <= maxY; y++) {
    const py = y + 0.5;
    for (let x = minX; x <= maxX; x++) {
      const px = x + 0.5;
      const t = Math.max(0, Math.min(1, ((px - x0) * vx + (py - y0) * vy) / len2));
      const dx = px - (x0 + t * vx);
      const dy = py - (y0 + t * vy);
      if (dx * dx + dy * dy <= half2) setPixel(buf, size, x, y, c);
    }
  }
}

function drawLugsBuf(buf: Uint8Array, size: number, c: number, orbit: number, n: number, color: Rgba, rad: number): void {
  for (let i = 0; i < n; i++) {
    const a = (i / n) * Math.PI * 2;
    fillCircleBuf(buf, size, c + Math.cos(a) * orbit, c + Math.sin(a) * orbit, rad, color);
  }
}

/**
 * Synthesizes deterministic 256x256 RGBA wheel-face art in a pure headless `DataTexture`
 * (identical across Node, Cloudflare Workers, and browsers — zero DOM canvas usage).
 */
function getWheelCapTexture(preset: WheelPresetId, rimRatio: number): THREE.DataTexture {
  const clampedRatio = THREE.MathUtils.clamp(rimRatio, 0.44, 0.76);
  const key = `${preset}:${clampedRatio.toFixed(2)}`;
  const hit = capCache.get(key);
  if (hit) {
    capCache.delete(key);
    capCache.set(key, hit);
    return hit;
  }

  const S = 256;
  const C = S * 0.5;
  const buf = new Uint8Array(S * S * 4);

  fillRectBuf(buf, S, 0, 0, S, S, hexToRgba(0x1b1d21));
  fillCircleBuf(buf, S, C, C, C, hexToRgba(0x1e2126));
  fillCircleBuf(buf, S, C, C, C * 0.94, hexToRgba(0x252930));
  fillCircleBuf(buf, S, C, C, C * 0.88, hexToRgba(0x191b1f));
  strokeCircleBuf(buf, S, C, C, C * 0.82, 3, hexToRgba(0x2d3139));

  const rRim = C * clampedRatio;

  if (preset === 'steelie') {
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0xadb4be));
    strokeCircleBuf(buf, S, C, C, rRim * 0.94, 5, hexToRgba(0x6e7682));
    fillCircleBuf(buf, S, C, C, rRim * 0.82, hexToRgba(0x9aa2ae));
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2;
      fillCircleBuf(buf, S, C + Math.cos(a) * rRim * 0.61, C + Math.sin(a) * rRim * 0.61, rRim * 0.11, hexToRgba(0x202329));
    }
    fillCircleBuf(buf, S, C, C, rRim * 0.42, hexToRgba(0xbfc6d0));
    strokeCircleBuf(buf, S, C, C, rRim * 0.42, 3, hexToRgba(0x5c636e));
    drawLugsBuf(buf, S, C, rRim * 0.29, 5, hexToRgba(0x2b2f36), 4.5);
    fillCircleBuf(buf, S, C, C, rRim * 0.16, hexToRgba(0x2b2f36));
  } else if (preset === 'rally') {
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0xf1f5f9));
    strokeCircleBuf(buf, S, C, C, rRim * 0.92, 4, hexToRgba(0xcbd5e1));
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      strokeSegmentBuf(
        buf,
        S,
        C + Math.cos(a) * rRim * 0.66,
        C + Math.sin(a) * rRim * 0.66,
        C + Math.cos(a) * rRim * 0.82,
        C + Math.sin(a) * rRim * 0.82,
        rRim * 0.09,
        hexToRgba(0x1e293b),
      );
    }
    strokeCircleBuf(buf, S, C, C, rRim * 0.52, 4, hexToRgba(0x2563eb));
    drawLugsBuf(buf, S, C, rRim * 0.3, 5, hexToRgba(0x334155), 4.5);
    fillCircleBuf(buf, S, C, C, rRim * 0.15, hexToRgba(0xdc2626));
  } else if (preset === 'five-spoke') {
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0x14161a));
    strokeSegmentBuf(buf, S, C + rRim * 0.55, C - rRim * 0.22, C + rRim * 0.55, C + rRim * 0.22, rRim * 0.22, hexToRgba(0xdc2626));
    strokeCircleBuf(buf, S, C, C, rRim * 0.95, 7, hexToRgba(0xd4d8df));
    for (let i = 0; i < 5; i++) {
      const a = (i / 5) * Math.PI * 2 + Math.PI * 0.5;
      strokeSegmentBuf(
        buf,
        S,
        C + Math.cos(a) * rRim * 0.18,
        C + Math.sin(a) * rRim * 0.18,
        C + Math.cos(a) * rRim * 0.92,
        C + Math.sin(a) * rRim * 0.92,
        rRim * 0.22,
        hexToRgba(0xcbd2dc),
      );
    }
    fillCircleBuf(buf, S, C, C, rRim * 0.28, hexToRgba(0x949ca8));
    drawLugsBuf(buf, S, C, rRim * 0.19, 5, hexToRgba(0x1f2329), 4.5);
    fillCircleBuf(buf, S, C, C, rRim * 0.09, hexToRgba(0x18181b));
  } else if (preset === 'turbofan') {
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0x18181b));
    strokeCircleBuf(buf, S, C, C, rRim * 0.95, 6, hexToRgba(0xeab308));
    for (let i = 0; i < 16; i++) {
      const a = (i / 16) * Math.PI * 2;
      const col = hexToRgba(i % 2 === 0 ? 0xe4e4e7 : 0x52525b);
      strokeSegmentBuf(
        buf,
        S,
        C + Math.cos(a) * rRim * 0.28,
        C + Math.sin(a) * rRim * 0.28,
        C + Math.cos(a + 0.18) * rRim * 0.88,
        C + Math.sin(a + 0.18) * rRim * 0.88,
        4,
        col,
      );
    }
    fillCircleBuf(buf, S, C, C, rRim * 0.26, hexToRgba(0x27272a));
    fillCircleBuf(buf, S, C, C, rRim * 0.15, hexToRgba(0xef4444));
  } else if (preset === 'lunar-mesh') {
    fillRectBuf(buf, S, 0, 0, S, S, hexToRgba(0x3f4652));
    fillCircleBuf(buf, S, C, C, C, hexToRgba(0x525b68));
    for (let i = 0; i < 24; i++) {
      const a = (i / 24) * Math.PI * 2;
      const col = hexToRgba(i % 2 === 0 ? 0xcbd5e1 : 0x94a3b8);
      strokeSegmentBuf(buf, S, C + Math.cos(a) * rRim, C + Math.sin(a) * rRim, C + Math.cos(a + 0.26) * C * 0.98, C + Math.sin(a + 0.26) * C * 0.98, 2.4, col);
      strokeSegmentBuf(buf, S, C + Math.cos(a) * rRim, C + Math.sin(a) * rRim, C + Math.cos(a - 0.26) * C * 0.98, C + Math.sin(a - 0.26) * C * 0.98, 2.4, col);
    }
    strokeCircleBuf(buf, S, C, C, C * 0.96, 4, hexToRgba(0x94a3b8));
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0xcbd5e1));
    strokeCircleBuf(buf, S, C, C, rRim * 0.93, 4, hexToRgba(0x475569));
    fillCircleBuf(buf, S, C, C, rRim * 0.84, hexToRgba(0xea580c));
    fillCircleBuf(buf, S, C, C, rRim * 0.68, hexToRgba(0xd97706));
    fillCircleBuf(buf, S, C, C, rRim * 0.44, hexToRgba(0xf59e0b));
    drawLugsBuf(buf, S, C, rRim * 0.76, 8, hexToRgba(0x1e293b), 3.6);
    fillCircleBuf(buf, S, C, C, rRim * 0.18, hexToRgba(0xb45309));
  } else {
    fillCircleBuf(buf, S, C, C, rRim, hexToRgba(0x926239));
    strokeCircleBuf(buf, S, C, C, rRim * 0.93, 9, hexToRgba(0xd69e2e));
    drawLugsBuf(buf, S, C, rRim * 0.93, 12, hexToRgba(0x1c1917), 3.2);
    fillCircleBuf(buf, S, C, C, rRim * 0.72, hexToRgba(0x292524));
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2;
      fillCircleBuf(buf, S, C + Math.cos(a) * rRim * 0.52, C + Math.sin(a) * rRim * 0.52, rRim * 0.12, hexToRgba(0x784f2b));
    }
    fillCircleBuf(buf, S, C, C, rRim * 0.28, hexToRgba(0x44403c));
    drawLugsBuf(buf, S, C, rRim * 0.19, 6, hexToRgba(0xd6d3d1), 4.5);
  }

  const tex = new THREE.DataTexture(buf, S, S, THREE.RGBAFormat);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.magFilter = THREE.LinearFilter;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.generateMipmaps = true;
  tex.userData.sharedWheelCache = true;
  tex.dispose = () => {};
  tex.needsUpdate = true;
  if (capCache.size >= MAX_WHEEL_CAP_CACHE) {
    const oldestKey = capCache.keys().next().value;
    if (oldestKey !== undefined) {
      const oldest = capCache.get(oldestKey);
      capCache.delete(oldestKey);
      if (oldest) THREE.DataTexture.prototype.dispose.call(oldest);
    }
  }
  capCache.set(key, tex);
  return tex;
}

function getWheelTreadTexture(): THREE.DataTexture {
  if (treadCache) return treadCache;
  const S = 128;
  const buf = new Uint8Array(S * S * 4);
  fillRectBuf(buf, S, 0, 0, S, S, hexToRgba(0x1b1d21));
  const lugCol = hexToRgba(0x111317);
  for (let x = 0; x < S; x += 16) {
    fillRectBuf(buf, S, x, 8, 7, 50, lugCol);
    fillRectBuf(buf, S, (x + 8) % S, 70, 7, 50, lugCol);
  }
  const ribCol = hexToRgba(0x252930);
  fillRectBuf(buf, S, 0, 38, S, 5, ribCol);
  fillRectBuf(buf, S, 0, 85, S, 5, ribCol);

  const tex = new THREE.DataTexture(buf, S, S, THREE.RGBAFormat);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.repeat.set(3, 1);
  tex.magFilter = THREE.LinearFilter;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.generateMipmaps = true;
  tex.userData.sharedWheelCache = true;
  tex.dispose = () => {};
  tex.needsUpdate = true;
  treadCache = tex;
  return tex;
}

export const DEFAULT_WHEEL_PUCK: WheelPuckSpec = {
  preset: 'steelie',
  sides: 12,
  radius: 0.36,
  width: 0.24,
  rimRatio: 0.58,
  cullInnerBackface: false,
};

function alignCapUvsToCarYZ(geo: THREE.BufferGeometry, R: number, startVert = 0, endVert?: number): void {
  const pos = geo.attributes.position;
  const uv = geo.attributes.uv;
  if (!pos || !uv) return;
  const limit = endVert ?? pos.count;
  const inv2R = 0.5 / Math.max(1e-4, R);
  for (let i = startVert; i < limit; i++) {
    const y = pos.getY(i);
    const z = pos.getZ(i);
    uv.setXY(i, 0.5 + z * inv2R, 0.5 + y * inv2R);
  }
  uv.needsUpdate = true;
}

/**
 * Builds a single-mesh Kolmogorov N-gon wheel puck (default 12-gon = 48 tris total, or 36 with outboard-only cap)
 * with spin axle aligned along local +-X for `@pinkaphant/ecctrl/vehicle` `<ShapeCastWheel>`.
 */
export function buildWheelPuckGroup(
  spec: WheelPuckSpec,
  sideSign: 1 | -1,
  name: string,
  flatShading = true,
): THREE.Group {
  const sides = Math.max(5, Math.min(24, Math.round(spec.sides)));
  const R = Math.max(0.05, spec.radius);
  const W = Math.max(0.03, spec.width);
  const preset = spec.preset ?? 'steelie';
  const flat = flatShading !== false;

  const group = new THREE.Group();
  group.name = name;

  const treadTex = getWheelTreadTexture();
  const capTex = getWheelCapTexture(preset, spec.rimRatio);

  const treadMat = new THREE.MeshStandardMaterial({
    name: `${name}_TreadMat`,
    color: 0xffffff,
    map: treadTex,
    roughness: 0.88,
    metalness: 0.05,
    flatShading: flat,
  });

  const capMat = new THREE.MeshStandardMaterial({
    name: `${name}_FaceMat`,
    color: 0xffffff,
    map: capTex,
    roughness: 0.45,
    metalness: 0.3,
    flatShading: flat,
  });

  if (spec.cullInnerBackface) {
    const rawBarrel = new THREE.CylinderGeometry(R, R, W, sides, 1, true);
    rawBarrel.rotateZ(Math.PI / 2);
    const barrelGeo = rawBarrel.index ? rawBarrel.toNonIndexed() : rawBarrel;
    if (rawBarrel.index) rawBarrel.dispose();
    barrelGeo.computeVertexNormals();

    const barrel = new THREE.Mesh(barrelGeo, treadMat);
    barrel.name = `${name}_PuckBarrel`;
    barrel.castShadow = true;
    barrel.receiveShadow = true;

    const rawCap = new THREE.CircleGeometry(R, sides);
    rawCap.rotateY(sideSign > 0 ? Math.PI / 2 : -Math.PI / 2);
    rawCap.translate(sideSign * W * 0.5, 0, 0);
    const capGeo = rawCap.index ? rawCap.toNonIndexed() : rawCap;
    if (rawCap.index) rawCap.dispose();
    alignCapUvsToCarYZ(capGeo, R);
    capGeo.computeVertexNormals();

    const cap = new THREE.Mesh(capGeo, capMat);
    cap.name = `${name}_PuckFace`;
    cap.castShadow = true;
    group.add(barrel, cap);
  } else {
    const innerMat = new THREE.MeshStandardMaterial({
      name: `${name}_InboardMat`,
      color: 0x181a1e,
      roughness: 0.85,
      metalness: 0.1,
      flatShading: flat,
    });
    const rawPuck = new THREE.CylinderGeometry(R, R, W, sides, 1, false);
    rawPuck.rotateZ(Math.PI / 2);
    const puckGeo = rawPuck.index ? rawPuck.toNonIndexed() : rawPuck;
    if (rawPuck.index) rawPuck.dispose();
    for (const grp of puckGeo.groups) {
      if (grp.materialIndex === 1 || grp.materialIndex === 2) {
        alignCapUvsToCarYZ(puckGeo, R, grp.start, grp.start + grp.count);
      }
    }
    puckGeo.computeVertexNormals();

    const mats = sideSign > 0 ? [treadMat, innerMat, capMat] : [treadMat, capMat, innerMat];
    const puck = new THREE.Mesh(puckGeo, mats);
    puck.name = `${name}_Puck`;
    puck.castShadow = true;
    puck.receiveShadow = true;
    group.add(puck);
  }

  return group;
}

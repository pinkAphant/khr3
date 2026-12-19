/**
 * Zero-allocation 2D spatial hash grid & smooth SDF primitives for terrain & road carving.
 * Eliminates millions of string template allocations (`"${cx},${cz}"`) and Map lookups
 * per heightfield evaluation pass.
 */

/**
 * Inigo Quilez Quadratic Polynomial Smooth Minimum (`smin`).
 * Smoothly blends two signed distance values `a` and `b` over transition radius `k > 0`,
 * returning both the C1-smooth distance `d` and the blend weight `t` in `[0, 1]`
 * (`0` = pure `a`, `1` = pure `b`).
 */
export interface SmoothMinOut {
  d: number;
  t: number;
}

export function sminPoly(a: number, b: number, k: number, out: SmoothMinOut): SmoothMinOut {
  if (k <= 1e-6) {
    if (a <= b) {
      out.d = a;
      out.t = 0;
    } else {
      out.d = b;
      out.t = 1;
    }
    return out;
  }
  const h = Math.max(k - Math.abs(a - b), 0) / k;
  const m = 0.5 * h;
  const s = 0.25 * k * h * h;
  if (a < b) {
    out.d = a - s;
    out.t = m;
  } else {
    out.d = b - s;
    out.t = 1 - m;
  }
  return out;
}

function nextPow2(v: number): number {
  let p = 16;
  while (p < v) {
    p *= 2;
    if (p > 2 ** 30) throw new RangeError("Spatial grid capacity is too large");
  }
  return p;
}

function validItemIndex(itemIndex: number): boolean {
  return Number.isSafeInteger(itemIndex) && itemIndex >= 0 && itemIndex <= 0x7fffffff;
}

/**
 * Open-addressed integer-keyed 2D spatial hash table storing linked item lists in flat `Int32Array`s.
 * Supports `O(1)` cell insertion and zero-allocation 2D cell neighborhood iteration.
 */
export class FlatSpatialGrid {
  readonly invCell: number;
  private mask: number;
  private capacity: number;
  private cellKeysX: Int32Array;
  private cellKeysZ: Int32Array;
  private cellHeads: Int32Array;
  private entryItems: Int32Array;
  private entryNext: Int32Array;
  private entryCount = 0;
  private cellCount = 0;

  constructor(cellSize: number, expectedCells = 512, expectedEntries = 2048) {
    if (!Number.isFinite(cellSize) || cellSize <= 0) {
      throw new RangeError("Spatial grid cell size must be finite and positive");
    }
    if (!Number.isSafeInteger(expectedCells) || expectedCells < 0
      || !Number.isSafeInteger(expectedEntries) || expectedEntries < 0) {
      throw new RangeError("Spatial grid capacities must be nonnegative safe integers");
    }
    this.invCell = 1 / cellSize;
    const cap = nextPow2(Math.max(32, expectedCells * 2));
    this.capacity = cap;
    this.mask = cap - 1;
    this.cellKeysX = new Int32Array(cap);
    this.cellKeysZ = new Int32Array(cap);
    this.cellHeads = new Int32Array(cap).fill(-1);
    const eCap = Math.max(64, expectedEntries);
    this.entryItems = new Int32Array(eCap);
    this.entryNext = new Int32Array(eCap);
  }

  private hash(gx: number, gz: number): number {
    return (Math.imul(gx, 73856093) ^ Math.imul(gz, 19349663)) & this.mask;
  }

  private growCells(): void {
    const nextCapacity = this.capacity * 2;
    if (nextCapacity > 2 ** 30) throw new RangeError("Spatial grid has too many cells");
    const keysX = new Int32Array(nextCapacity);
    const keysZ = new Int32Array(nextCapacity);
    const heads = new Int32Array(nextCapacity).fill(-1);
    const nextMask = nextCapacity - 1;

    for (let slot = 0; slot < this.capacity; slot++) {
      let ptr = this.cellHeads[slot];
      if (ptr === -1) continue;
      const gx = this.cellKeysX[slot];
      const gz = this.cellKeysZ[slot];
      let nextSlot = (Math.imul(gx, 73856093) ^ Math.imul(gz, 19349663)) & nextMask;
      while (heads[nextSlot] !== -1) nextSlot = (nextSlot + 1) & nextMask;
      keysX[nextSlot] = gx;
      keysZ[nextSlot] = gz;

      let head = -1;
      while (ptr !== -1) {
        const next = this.entryNext[ptr]!;
        this.entryNext[ptr] = head;
        head = ptr;
        ptr = next;
      }
      heads[nextSlot] = head;
    }

    this.capacity = nextCapacity;
    this.mask = nextMask;
    this.cellKeysX = keysX;
    this.cellKeysZ = keysZ;
    this.cellHeads = heads;
  }

  insertCell(gx: number, gz: number, itemIndex: number): void {
    if (!Number.isSafeInteger(gx) || !Number.isSafeInteger(gz) || !validItemIndex(itemIndex)) {
      throw new RangeError("Invalid spatial grid cell or item index");
    }
    if ((this.cellCount + 1) * 2 > this.capacity) this.growCells();
    let slot = this.hash(gx, gz);
    while (true) {
      const head = this.cellHeads[slot];
      if (head === -1) {
        this.cellKeysX[slot] = gx;
        this.cellKeysZ[slot] = gz;
        this.cellCount++;
        break;
      }
      if (this.cellKeysX[slot] === gx && this.cellKeysZ[slot] === gz) {
        break;
      }
      slot = (slot + 1) & this.mask;
    }

    const idx = this.entryCount++;
    if (idx >= this.entryItems.length) {
      const nextLen = this.entryItems.length * 2;
      const nextItems = new Int32Array(nextLen);
      const nextLinks = new Int32Array(nextLen);
      nextItems.set(this.entryItems);
      nextLinks.set(this.entryNext);
      this.entryItems = nextItems;
      this.entryNext = nextLinks;
    }

    this.entryItems[idx] = itemIndex;
    this.entryNext[idx] = this.cellHeads[slot];
    this.cellHeads[slot] = idx;
  }

  insertPoint(x: number, z: number, itemIndex: number): void {
    if (!Number.isFinite(x) || !Number.isFinite(z)) {
      throw new RangeError("Spatial grid point coordinates must be finite");
    }
    this.insertCell(Math.floor(x * this.invCell), Math.floor(z * this.invCell), itemIndex);
  }

  insertAABB(minX: number, minZ: number, maxX: number, maxZ: number, itemIndex: number): void {
    if (![minX, minZ, maxX, maxZ].every(Number.isFinite) || minX > maxX || minZ > maxZ) {
      throw new RangeError("Invalid spatial grid bounds");
    }
    const x0 = Math.floor(minX * this.invCell);
    const x1 = Math.floor(maxX * this.invCell);
    const z0 = Math.floor(minZ * this.invCell);
    const z1 = Math.floor(maxZ * this.invCell);
    for (let gx = x0; gx <= x1; gx++) {
      for (let gz = z0; gz <= z1; gz++) {
        this.insertCell(gx, gz, itemIndex);
      }
    }
  }

  /** Returns head entry pointer (`-1` if empty) for exact integer cell `(gx, gz)`. */
  getHead(gx: number, gz: number): number {
    if (!Number.isSafeInteger(gx) || !Number.isSafeInteger(gz)) return -1;
    let slot = this.hash(gx, gz);
    while (true) {
      const head = this.cellHeads[slot];
      if (head === -1) return -1;
      if (this.cellKeysX[slot] === gx && this.cellKeysZ[slot] === gz) return head;
      slot = (slot + 1) & this.mask;
    }
  }

  getItem(entryPtr: number): number {
    return this.entryItems[entryPtr];
  }

  getNext(entryPtr: number): number {
    return this.entryNext[entryPtr];
  }
}

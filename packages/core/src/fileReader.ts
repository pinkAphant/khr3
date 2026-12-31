export function bytesToBase64(bytes: Uint8Array): string {
  if (typeof Buffer !== "undefined") {
    return Buffer.from(bytes.buffer, bytes.byteOffset, bytes.byteLength).toString("base64");
  }
  const CHUNK = 0x8000;
  const chunks: string[] = [];
  for (let i = 0; i < bytes.length; i += CHUNK) {
    chunks.push(String.fromCharCode(...bytes.subarray(i, i + CHUNK)));
  }
  return btoa(chunks.join(""));
}

/** Install the subset of FileReader used by Three's GLTFExporter on headless hosts. */
export function ensureHeadlessFileReader(): void {
  if (typeof globalThis.FileReader !== "undefined") return;
  class HeadlessFileReader extends EventTarget {
    static readonly EMPTY = 0;
    static readonly LOADING = 1;
    static readonly DONE = 2;
    readonly EMPTY = 0;
    readonly LOADING = 1;
    readonly DONE = 2;
    readyState = 0;
    result: string | ArrayBuffer | null = null;
    error: unknown = null;
    onload: ((event: Event) => void) | null = null;
    onloadend: ((event: Event) => void) | null = null;
    onerror: ((event: Event) => void) | null = null;
    onabort: ((event: Event) => void) | null = null;
    private generation = 0;

    private emit(type: "load" | "loadend" | "error" | "abort"): void {
      const event = new Event(type);
      this.dispatchEvent(event);
      this[`on${type}`]?.(event);
    }
    abort(): void {
      this.result = null;
      if (this.readyState !== this.LOADING) return;
      this.generation++;
      this.readyState = this.DONE;
      this.emit("abort");
      this.emit("loadend");
    }
    readAsArrayBuffer(blob: Blob): void {
      this.read(blob, false);
    }
    readAsDataURL(blob: Blob): void {
      this.read(blob, true);
    }
    private read(blob: Blob, dataUrl: boolean): void {
      if (this.readyState === this.LOADING) throw new DOMException("Already reading", "InvalidStateError");
      const generation = ++this.generation;
      this.readyState = this.LOADING;
      this.result = this.error = null;
      const finish = (event: "load" | "error") => {
        this.readyState = this.DONE;
        this.emit(event);
        if (generation === this.generation) this.emit("loadend");
      };
      blob.arrayBuffer().then(buffer => {
        if (generation !== this.generation) return;
        this.result = dataUrl
          ? `data:${blob.type || "application/octet-stream"};base64,${bytesToBase64(new Uint8Array(buffer))}`
          : buffer;
        finish("load");
      }, error => {
        if (generation !== this.generation) return;
        this.error = error;
        finish("error");
      });
    }
  }
  Object.defineProperty(globalThis, "FileReader", { value: HeadlessFileReader, configurable: true, writable: true });
}

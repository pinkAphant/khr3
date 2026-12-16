import { useLayoutEffect, useMemo, useRef } from "react";
import { useLoader, useThree } from "@react-three/fiber";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { cloneScene, registerBundleResources, disposeKhrBundle } from "../core/clone.js";
import { KHR_BUNDLE_USERDATA_KEY, attachStandardGltfDecoders, configureSharedKtx2Renderer, createKhrGltfPlugin, hasKtx2SupportDetection } from "../core/loader.js";
import { type KhrAssetBundle, KhrValidationError, type UseKhrGlbOptions } from "../core/types.js";

const cachedTemplates = new WeakMap<typeof GLTFLoader, Map<string, KhrAssetBundle>>();
const clearedUrls = new WeakMap<typeof GLTFLoader, Set<string>>();

function rememberLoadedTemplate(loader: GLTFLoader, url: string, gltf: GLTF): void {
    const Proto = loader.constructor as typeof GLTFLoader;
    const template = gltf.userData[KHR_BUNDLE_USERDATA_KEY] as KhrAssetBundle | undefined;
    if (!template)
        return;
    if (clearedUrls.get(Proto)?.has(url)) {
        disposeKhrBundle(template);
        return;
    }
    let templates = cachedTemplates.get(Proto);
    if (!templates) {
        templates = new Map();
        cachedTemplates.set(Proto, templates);
    }
    templates.set(url, template);
}

class KhrGLTFLoader extends GLTFLoader {
    static readonly khrLoaderScope = Symbol("KhrGLTFLoader");

    load(...args: Parameters<GLTFLoader["load"]>): void {
        const [url, onLoad, onProgress, onError] = args;
        const Proto = this.constructor as typeof GLTFLoader;
        clearedUrls.get(Proto)?.delete(url);
        super.load(url, (gltf) => {
            rememberLoadedTemplate(this, url, gltf);
            onLoad(gltf);
        }, onProgress, onError);
    }
}

interface ScopedLoaderEntry {
    readonly Proto: typeof GLTFLoader;
    readonly registerExtensions: (loader: GLTFLoader) => void;
}

const khrPlugin = createKhrGltfPlugin();
const configuredLoaders = new WeakSet<GLTFLoader>();
const customExtendedLoaders = new WeakSet<GLTFLoader>();
const fnIds = new WeakMap<NonNullable<UseKhrGlbOptions["extendLoader"]>, number>();
let nextFnId = 1;
const scopedRegistry = new Map<string, Map<string, ScopedLoaderEntry>>();

function configureKhrLoader(loader: GLTFLoader, dracoDecoderPath?: string | false, ktx2TranscoderPath?: string | false): void {
    if (!configuredLoaders.has(loader)) {
        configuredLoaders.add(loader);
        loader.register(khrPlugin as (parser: GLTFParser) => GLTFLoaderPlugin);
    }
    attachStandardGltfDecoders(loader, dracoDecoderPath, ktx2TranscoderPath);
}

function hasCustomLoaderOpts(options?: UseKhrGlbOptions): options is UseKhrGlbOptions {
    return Boolean(options?.extendLoader || options?.cacheKey !== undefined || options?.dracoDecoderPath !== undefined || options?.ktx2TranscoderPath !== undefined);
}

function getLoaderCacheKey(options: UseKhrGlbOptions): string {
    const dracoSuffix = options.dracoDecoderPath !== undefined ? `:draco=${String(options.dracoDecoderPath)}` : "";
    const ktx2Suffix = options.ktx2TranscoderPath !== undefined ? `:ktx2=${String(options.ktx2TranscoderPath)}` : "";
    const decoderSuffix = `${dracoSuffix}${ktx2Suffix}`;
    if (options.cacheKey !== undefined)
        return `key:${options.cacheKey}${decoderSuffix}`;
    if (!options.extendLoader)
        return `default${decoderSuffix}`;
    const fn = options.extendLoader;
    let id = fnIds.get(fn);
    if (id === undefined) {
        id = nextFnId++;
        fnIds.set(fn, id);
    }
    return `fn:${id}${decoderSuffix}`;
}

function createScopedGltfLoaderClass(): typeof GLTFLoader {
    return class ScopedKhrGLTFLoader extends KhrGLTFLoader {};
}

function clearCachedTemplate(Proto: typeof GLTFLoader, url: string): void {
    let cleared = clearedUrls.get(Proto);
    if (!cleared) {
        cleared = new Set();
        clearedUrls.set(Proto, cleared);
    }
    cleared.add(url);
    const templates = cachedTemplates.get(Proto);
    const template = templates?.get(url);
    templates?.delete(url);
    useLoader.clear(Proto, url);
    if (template)
        disposeKhrBundle(template, { disposeTemplate: true });
}

function getScopedLoaderEntry(url: string, options: UseKhrGlbOptions): ScopedLoaderEntry {
    const key = getLoaderCacheKey(options);
    let urlMap = scopedRegistry.get(url);
    if (!urlMap) {
        urlMap = new Map();
        scopedRegistry.set(url, urlMap);
    }
    let entry = urlMap.get(key);
    if (!entry) {
        const Proto = createScopedGltfLoaderClass();
        const extend = options.extendLoader;
        const dracoPath = options.dracoDecoderPath;
        const ktx2Path = options.ktx2TranscoderPath;
        const created: ScopedLoaderEntry = {
            Proto,
            registerExtensions: (target: GLTFLoader) => {
                configureKhrLoader(target, dracoPath, ktx2Path);
                if (extend && !customExtendedLoaders.has(target)) {
                    try {
                        extend(target);
                        customExtendedLoaders.add(target);
                    }
                    catch (err) {
                        const map = scopedRegistry.get(url);
                        if (map?.get(key) === created) {
                            map.delete(key);
                            if (map.size === 0)
                                scopedRegistry.delete(url);
                        }
                        throw err;
                    }
                }
            },
        };
        entry = created;
        urlMap.set(key, entry);
    }
    return entry;
}

export function useKhrGlb(url: string, options?: UseKhrGlbOptions): KhrAssetBundle {
    const gl = useThree((s) => s.gl);
    if (options?.ktx2TranscoderPath !== false && typeof Worker !== "undefined") {
        configureSharedKtx2Renderer(gl, options?.ktx2TranscoderPath || undefined);
    }
    const scoped = hasCustomLoaderOpts(options) ? getScopedLoaderEntry(url, options) : null;
    const Proto = scoped ? scoped.Proto : KhrGLTFLoader;
    const reg = scoped ? scoped.registerExtensions : configureKhrLoader;
    const gltf = useLoader(Proto, url, reg);
    const template = gltf.userData[KHR_BUNDLE_USERDATA_KEY] as KhrAssetBundle | undefined;
    if (!template)
        throw new KhrValidationError(`useKhrGlb: missing "${KHR_BUNDLE_USERDATA_KEY}" on loaded GLTF for "${url}"`);
    const cloned = useMemo(() => cloneScene(template), [template]);
    const cloneMountsRef = useRef(new WeakMap<KhrAssetBundle, number>());
    useLayoutEffect(() => {
        registerBundleResources(cloned);
        const counts = cloneMountsRef.current;
        counts.set(cloned, (counts.get(cloned) ?? 0) + 1);
        return () => {
            const next = Math.max(0, (counts.get(cloned) ?? 1) - 1);
            counts.set(cloned, next);
            queueMicrotask(() => {
                if ((counts.get(cloned) ?? 0) === 0)
                    disposeKhrBundle(cloned);
            });
        };
    }, [cloned]);
    return cloned;
}

export namespace useKhrGlb {
    export const preload = (url: string, options?: UseKhrGlbOptions & { renderer?: Parameters<typeof configureSharedKtx2Renderer>[0] }): void => {
        if (options?.ktx2TranscoderPath !== false && typeof Worker !== "undefined") {
            // Avoid caching a failed decode before a canvas is available.
            if (options?.renderer) configureSharedKtx2Renderer(options.renderer, options.ktx2TranscoderPath);
            else if (!hasKtx2SupportDetection(options?.ktx2TranscoderPath)) return;
        }
        const scoped = hasCustomLoaderOpts(options) ? getScopedLoaderEntry(url, options) : null;
        const Proto = scoped ? scoped.Proto : KhrGLTFLoader;
        const reg = scoped ? scoped.registerExtensions : configureKhrLoader;
        useLoader.preload(Proto, url, reg);
    };

    export const clear = (url: string, options?: UseKhrGlbOptions): void => {
        if (hasCustomLoaderOpts(options)) {
            const urlMap = scopedRegistry.get(url);
            if (!urlMap)
                return;
            const key = getLoaderCacheKey(options);
            const entry = urlMap.get(key);
            if (entry) {
                clearCachedTemplate(entry.Proto, url);
                urlMap.delete(key);
                if (urlMap.size === 0)
                    scopedRegistry.delete(url);
            }
        }
        else {
            clearCachedTemplate(KhrGLTFLoader, url);
            if (options === undefined) {
                const urlMap = scopedRegistry.get(url);
                if (urlMap) {
                    for (const entry of urlMap.values())
                        clearCachedTemplate(entry.Proto, url);
                    scopedRegistry.delete(url);
                }
            }
        }
    };
}

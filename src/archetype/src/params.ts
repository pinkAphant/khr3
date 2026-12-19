import type { ArchetypeSpec } from "./spec.js";

export type ParamKind = "length" | "angle" | "count";
export type ParamGroup = string;

export interface ParamDef {
    key: string;
    label: string;
    unit: string;
    kind: ParamKind;
    group: ParamGroup;
    min: number;
    max: number;
    step: number;
    default: number;
}

export function clampParamValue(def: ParamDef, rawValue: number): number {
    const clamped = Math.min(def.max, Math.max(def.min, rawValue));
    return def.kind === "count" ? Math.round(clamped) : clamped;
}

function readPath(record: Record<string, unknown>, key: string): unknown {
    if (!key.includes(".")) return record[key];
    let cur: unknown = record;
    for (const part of key.split(".")) {
        if (!cur || typeof cur !== "object") return undefined;
        cur = (cur as Record<string, unknown>)[part];
    }
    return cur;
}

export function readBlueprintParam(
    values: Record<string, unknown>,
    spec: ArchetypeSpec,
    def: ParamDef,
): number {
    const fromValues = readPath(values, def.key);
    if (typeof fromValues === "number" && Number.isFinite(fromValues)) return fromValues;
    const fromSpec = spec.dimensions[def.key];
    if (typeof fromSpec === "number" && Number.isFinite(fromSpec)) return fromSpec;
    return def.default;
}

export function patchBlueprintParam(
    values: Record<string, unknown>,
    params: readonly ParamDef[],
    key: string,
    rawValue: number,
): Record<string, unknown> {
    const def = params.find((p) => p.key === key);
    const value = def ? clampParamValue(def, rawValue) : rawValue;
    return { ...values, [key]: value };
}

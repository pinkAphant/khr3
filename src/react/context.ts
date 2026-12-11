import { createContext, type MutableRefObject, type Ref } from "react";
import type { JointRegistry } from "../core/types.js";

export const JointRegistryContext = createContext<JointRegistry | null>(null);

export function assignRef<T>(ref: Ref<T> | undefined, value: T | null): (() => void) | undefined {
    if (typeof ref === "function") {
        const cleanup = ref(value);
        return typeof cleanup === "function" ? cleanup : undefined;
    }
    if (ref && typeof ref === "object") {
        (ref as MutableRefObject<T | null>).current = value;
        if (value !== null) {
            return () => {
                if ((ref as MutableRefObject<T | null>).current === value) {
                    (ref as MutableRefObject<T | null>).current = null;
                }
            };
        }
    }
    return undefined;
}

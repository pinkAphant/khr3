// React Three Rapier 2.2 references an unexported Rapier subpath.
// Supply its two type aliases from Rapier's public API for strict consumers.
// Keep this file free of top-level imports/exports: this declares the missing
// module rather than augmenting a module that cannot be resolved.
declare module "@dimforge/rapier3d-compat/math" {
    export type { Rotation, Vector } from "@dimforge/rapier3d-compat";
}

/**
 * The glue between a physics world's step callbacks and a BuoyancySolver, without React: it builds the solver from the
 * body's colliders when it first sees the body (and again when the colliders or the options change), reads gravity,
 * the substep count and the step length off the world, adds the fluid force before the step and takes it back after.
 * The React hook is a thin wrapper around this, so the logic that matters runs against a real Rapier world in the
 * headless tests.
 *
 * The callback contract is react-three-rapier's: for every step `beforeStep` runs, then the world steps, then
 * `afterStep` runs. Stock `@react-three/rapier` `<Physics>` sets `world.timestep` after `beforeStep`, so pass a fixed
 * `timeStep` there; `@khr3/core`'s `<PhysicsWorld>` publishes `world.timestep` before `step()`, so `timeStep` can be
 * omitted and `beforeStep` reads `world.timestep` directly. In both cases `afterStep` checks the world stepped the
 * exact length the force was computed for: a force held over a different duration is the wrong impulse, so any
 * mismatch throws a `RangeError` rather than drifting silently.
 */
import type { BuildCellsOptions } from "./hydro.js";
import type { Vec3Like } from "./math.js";
import {
    BuoyancySolver,
    BuoyancyStats,
    resolveBuoyancyOptions,
    type BuoyancyBody,
    type BuoyancyOptions,
    type GravityFn,
    type RapierBodyShapes,
} from "./solver.js";
import type { WaterSurface } from "./surface.js";

/** What the controller reads from the physics world. Rapier's `World` satisfies it. */
export interface WaterWorld {
    /** Length of the step in seconds. Rapier keeps it as a 32-bit float. */
    readonly timestep: number;
    /** The engine's own gravity. */
    readonly gravity: Vec3Like;
    readonly integrationParameters: { readonly numSolverIterations: number };
}

/** What the controller needs of a body: the solver's view of it, its colliders, and a handle to tell bodies apart. */
export interface WaterBody extends BuoyancyBody, RapierBodyShapes {
    readonly handle: number;
    /** Fixed and kinematic bodies ignore forces, so there is nothing for the water to do to them. */
    isDynamic(): boolean;
    /** Brings mass, center of mass and inertia up to date with the colliders: the engine does it lazily, inside the next step. */
    recomputeMassPropertiesFromColliders(): void;
}

export interface BuoyancyControllerOptions extends Omit<BuoyancyOptions, "applyWeight" | "substeps"> {
    surface: WaterSurface;
    /** Water time in seconds at the start of the step about to run. Every body and the shader should read one clock. */
    time: () => number;
    /**
     * Where gravity comes from. "world" (the default) is the physics world's own gravity, read every step; the
     * world applies the weight. A function is a gravity field (planets, tilted fields, ecctrl's `useCustomGravity`):
     * then the controller applies the weight itself as a force over the step, which the world's gravity must not
     * also do, so the world's gravity has to be zero. Do not call `applyGravityField` on the same body either.
     */
    gravity?: "world" | GravityFn;
    /** Length of the physics step in seconds, the `timeStep` of the physics world. Default: the world's current step length. */
    timeStep?: number;
    /** How the hydrostatic cells are built from the colliders. */
    cells?: BuildCellsOptions;
}

function toSolverOptions(o: BuoyancyControllerOptions, substeps: number): BuoyancyOptions {
    return {
        fluidDensity: o.fluidDensity,
        drag: o.drag,
        slamming: o.slamming,
        addedMass: o.addedMass,
        buoyancyDirection: o.buoyancyDirection,
        implicit: o.implicit,
        substeps,
        applyWeight: o.gravity !== undefined && o.gravity !== "world",
    };
}

/** Everything that decides how the solver is built: when it changes the solver is built again. */
function structureKey(o: BuoyancyControllerOptions): string {
    return JSON.stringify([
        o.fluidDensity,
        o.drag?.linear,
        o.drag?.quadratic,
        o.drag?.angular,
        o.slamming,
        o.addedMass,
        o.buoyancyDirection,
        o.implicit,
        o.gravity !== undefined && o.gravity !== "world",
        o.cells?.sides,
        o.cells?.capRings,
        o.cells?.slices,
    ]);
}

export class BuoyancyController {
    /** What the last step found. The same object for the life of the controller, whatever happens to the solver. */
    readonly stats = new BuoyancyStats();

    private config: BuoyancyControllerOptions;
    private current: BuoyancySolver | null = null;
    private key: string;
    private stale = true;
    private bodyHandle = -1;
    private colliderCount = -1;
    private dt = 0;
    private pending = false;
    private readonly pull: Vec3Like = { x: 0, y: 0, z: 0 };
    private readonly worldGravity: GravityFn = (_x, _y, _z, out) => {
        out.x = this.pull.x;
        out.y = this.pull.y;
        out.z = this.pull.z;
    };

    constructor(options: BuoyancyControllerOptions) {
        resolveBuoyancyOptions(toSolverOptions(options, 4));
        this.config = options;
        this.key = structureKey(options);
    }

    /** The solver of the current body, or null before the first step. */
    get solver(): BuoyancySolver | null {
        return this.current;
    }

    /**
     * Takes new options. The surface, the clock, the gravity and the step length are used from the next step on; a
     * change to the density, drag, added mass, direction, implicit flag, gravity mode or cell options builds the solver again.
     */
    configure(options: BuoyancyControllerOptions): void {
        resolveBuoyancyOptions(toSolverOptions(options, 4));
        const key = structureKey(options);
        if (key !== this.key) {
            this.key = key;
            this.stale = true;
        }
        this.config = options;
    }

    /** Builds the cells again at the next step, and refreshes the body's mass properties: call it after a collider's shape or density changed. */
    rebuild(): void {
        this.stale = true;
    }

    /** Call right before the world steps. */
    beforeStep(world: WaterWorld, body: WaterBody, duration = this.config.timeStep ?? world.timestep): void {
        if (!body.isDynamic()) throw new RangeError("buoyancy needs a dynamic rigid body: a fixed or kinematic body ignores forces");
        const o = this.config;
        const mode = o.gravity ?? "world";
        const own = world.gravity;
        let field: GravityFn;
        if (mode === "world") {
            this.pull.x = own.x;
            this.pull.y = own.y;
            this.pull.z = own.z;
            field = this.worldGravity;
        } else {
            if (own.x !== 0 || own.y !== 0 || own.z !== 0) {
                throw new RangeError(
                    `the physics world's own gravity is (${own.x}, ${own.y}, ${own.z}) while a gravity function was given: the weight would act twice. ` +
                        `Set the world's gravity to zero, or leave gravity as "world"`,
                );
            }
            field = mode;
        }
        const substeps = world.integrationParameters.numSolverIterations;
        if (this.current === null || this.stale || body.handle !== this.bodyHandle || body.numColliders() !== this.colliderCount) {
            this.build(body, substeps);
        }
        const solver = this.current!;
        if (solver.substeps !== substeps) solver.substeps = substeps;
        const dt = Math.fround(duration);
        solver.step(body, o.surface, field, o.time(), dt);
        this.stats.copyFrom(solver.stats);
        this.dt = dt;
        this.pending = true;
    }

    /** Call right after the world has stepped. Takes the force back first, then checks the step was the length it was computed for. */
    afterStep(world: WaterWorld, body: WaterBody): void {
        if (!this.pending) return;
        this.pending = false;
        this.current!.release(body);
        if (Math.fround(world.timestep) !== Math.fround(this.dt)) {
            throw new RangeError(
                `the world stepped ${world.timestep} s but the buoyancy force was computed for ${this.dt} s, and a force held over the step is the wrong impulse for any other length. ` +
                    `Use a fixed timestep and pass it as timeStep (the timeStep of <Physics>)`,
            );
        }
    }

    private build(body: WaterBody, substeps: number): void {
        const old = this.current;
        if (old !== null && body.handle === this.bodyHandle) old.release(body);
        // The engine updates mass properties lazily, inside the next step, so a body whose collider density was set after
        // the collider was created (react-three-rapier does) still reports a mass of 1 kg here, and the first step's
        // force would be computed for the wrong body. The weight of a body is not the solver's to guess.
        body.recomputeMassPropertiesFromColliders();
        this.current = BuoyancySolver.fromBody(body, toSolverOptions(this.config, substeps), this.config.cells ?? {});
        this.bodyHandle = body.handle;
        this.colliderCount = body.numColliders();
        this.stale = false;
    }
}

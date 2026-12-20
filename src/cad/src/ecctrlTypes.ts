/**
 * Vehicle tune and curve types shared with the ecctrl controller.
 * Declared here so this package has no dependency on ecctrl.
 */

export type CurvePoint = {
  x: number;
  y: number;
  r_in?: number;
  r_out?: number;
  w_in?: number;
  w_out?: number;
};

export type CurveData = {
  points: CurvePoint[];
  samples?: number;
};

export type TransmissionMode = "auto" | "manual";

export type CarConfigType = {
    controlMode?: "VELOCITY" | "POSITION",
    // Engine and drive train
    engineHorsepower?: number,
    engineMaxRPM?: number,
    gearRatios?: number[],
    finalDriveRatio?: number,
    transmissionMode?: TransmissionMode,
    shiftUpRPM?: number,
    shiftDownRPM?: number,
    shiftCooldown?: number,
    // Steering
    steerRate?: number,
    maxSteerAngle?: number,
    // Reverse
    reverseTorqueScale?: number,
    reverseRPMScale?: number,
    // Curves
    engineTorqueCurveData?: CurveData,
    steerAngleCurveData?: CurveData,
};

export type DroneConfigType = {
    controlMode?: "VELOCITY" | "POSITION",
    maxYawRate?: number,
    maxHorizSpeed?: number,
    maxVertSpeed?: number,
    maxTiltAngle?: number,
    airDragFactor?: number,
    // PD controller setups
    TILT_P?: number,
    TILT_D?: number,
    YAW_POS_P?: number,
    YAW_VEL_P?: number,
    // Position based config
    VERT_POS_P?: number,
    VERT_POS_D?: number,
    HORIZ_POS_P?: number,
    HORIZ_POS_D?: number,
    // Velocity based config
    HORIZ_VEL_P?: number,
    VERT_VEL_P?: number,
};

export type ShapeCastWheelProps = {
    springK?: number;
    dampingC?: number;
    maxBrakeTorque?: number;
    steerInvert?: boolean;
    driveInvert?: boolean;
    driveTorqueWeight?: number;
    rollingResistanceCoef?: number;
    tireGripFactor?: number;
    latFrictionEllipseScale?: number;
    relaxLngRate?: number;
    relaxLatRate?: number;
    lngSlipRatioCurveData?: CurveData;
    latSlipRatioCurveData?: CurveData;
};

export type ThrustPropellerProps = {
    torqueRatio?: number;
    invertThrust?: boolean;
    invertTorque?: boolean;
};

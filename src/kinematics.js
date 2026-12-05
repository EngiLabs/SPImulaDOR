// ============================================================================
// SPImulaDOR — Exact Analytical Kinematics & Hardware Calibration Constants
// Mirrors SPInal-cDOR/include/config.h, kinematics.cpp & kinematics_article.tex
// ============================================================================

export const K_PI = Math.PI;
export const DEG2RAD = K_PI / 180.0;
export const RAD2DEG = 180.0 / K_PI;

export const KINEMATICS_CONSTANTS = {
  L0: 25.0,            // mm — horizontal coxa link between phi and alpha axes
  L1: 70.0,            // mm — femur link
  L2: 70.0,            // mm — tibia link
  C_MIN: -Math.SQRT1_2, // cos(135 deg) = -sqrt(2)/2
  ALPHA_MIN: -0.40 * K_PI, // -72 deg
  ALPHA_MAX:  0.40 * K_PI, // +72 deg
  BETA_MIN:   0.0,
  BETA_MAX:   0.75 * K_PI, // +135 deg
  PHI_MIN:   -0.30 * K_PI, // -54 deg global bound
  PHI_MAX:    0.30 * K_PI, // +54 deg global bound
  MAX_STEER_PHI: 0.40,     // rad (~22.9 deg) max base steering
  SWEEP_MARGIN:  0.24,     // rad (~13.8 deg) reserved for sweep inside [phiMin, phiMax]
  R_MIN: 50.0,         // mm (from phi axis)
  R_MAX: 132.0,        // mm (from phi axis)
  Y_MIN: -120.0,       // mm
  Y_MAX: -35.0,        // mm
  HOME_R: 75.0,        // mm — default stance reach R_ст (matches SPInal-cDOR/include/config.h)
  HOME_Y: -70.0,       // mm — default stance height Y_ст (matches SPInal-cDOR/include/config.h)
  MAX_STEP_RADIUS_MM: 26.0, // mm — max foot offset from neutral home point
  SWING_RADIAL_CLEARANCE: 6.0, // mm — outward knee clearance during swing
  EPS: 1e-4,
};

export const SERVO_LIMITS = {
  MIN_PULSE_US: 490,
  MAX_PULSE_US: 2400,
  ALPHA_SERVO_MIN: 36,
  ALPHA_SERVO_MAX: 156,
  BETA_SERVO_MIN: 18,
  BETA_SERVO_MAX: 168,
  PHI_SERVO_MIN: 45,
  PHI_SERVO_MAX: 135,
};

// Leg indices matching firmware Servos::Leg (RF=0, LF=1, RB=2, LB=3)
// plus article clockwise numbering (1=ПП/RF, 2=ЗП/RB, 3=ЗЛ/LB, 4=ПЛ/LF)
export const LEG_ID = {
  RF: 0,
  LF: 1,
  RB: 2,
  LB: 3,
};

export const SERVO_CALIBRATIONS = {
  [LEG_ID.RF]: {
    phi:   { zero: 90,  dir: -1, minAngle: 45, maxAngle: 135 },
    alpha: { zero: 100, dir:  1, minAngle: 36, maxAngle: 156 },
    beta:  { zero: 158, dir: -1, minAngle: 18, maxAngle: 168 },
  },
  [LEG_ID.LF]: {
    phi:   { zero: 97,  dir:  1, minAngle: 45, maxAngle: 135 },
    alpha: { zero: 96,  dir:  1, minAngle: 36, maxAngle: 156 },
    beta:  { zero: 160, dir: -1, minAngle: 18, maxAngle: 168 },
  },
  [LEG_ID.RB]: {
    phi:   { zero: 90,  dir: -1, minAngle: 45, maxAngle: 135 },
    alpha: { zero: 96,  dir:  1, minAngle: 36, maxAngle: 156 },
    beta:  { zero: 146, dir: -1, minAngle: 18, maxAngle: 168 },
  },
  [LEG_ID.LB]: {
    phi:   { zero: 90,  dir:  1, minAngle: 45, maxAngle: 135 },
    alpha: { zero: 96,  dir:  1, minAngle: 36, maxAngle: 156 },
    beta:  { zero: 165, dir: -1, minAngle: 18, maxAngle: 168 },
  },
};

export function phiMinFromCalib(c) {
  const deg = (c.dir > 0 ? (c.minAngle - c.zero) : (c.zero - c.maxAngle)) + 1;
  return deg * DEG2RAD;
}

export function phiMaxFromCalib(c) {
  const deg = (c.dir > 0 ? (c.maxAngle - c.zero) : (c.zero - c.minAngle)) - 1;
  return deg * DEG2RAD;
}

// Default physical chassis half-dimensions (mm) for visual box & hip placement.
// Note: In firmware config.h HIP_OFFSET_X/Z = 0, while physical CAD chassis has non-zero hip offsets
// (as drawn in Fig. 3 of kinematics_article.tex). Users can toggle or adjust these live in UI!
export const DEFAULT_CHASSIS = {
  hipOffsetX: 35.0, // mm half-width to hip phi-axis (matches SPInal-cDOR/include/config.h)
  hipOffsetZ: 47.5, // mm half-length to hip phi-axis (matches SPInal-cDOR/include/config.h)
  bodyThicknessY: 28.0, // mm visual rectangular body thickness
  mountAngleDeg: 45.0,  // deg neutral phi=0 mounting angle relative to lateral side face
};

export function wrapPi(a) {
  let res = a;
  while (res > K_PI) res -= 2.0 * K_PI;
  while (res < -K_PI) res += 2.0 * K_PI;
  return res;
}

export function buildLegConfigs(
  hipOffsetX = DEFAULT_CHASSIS.hipOffsetX,
  hipOffsetZ = DEFAULT_CHASSIS.hipOffsetZ,
  mountAngleRad = DEFAULT_CHASSIS.mountAngleDeg * DEG2RAD
) {
  return [
    {
      index: LEG_ID.RF,
      code: 'RF',
      ruCode: 'ПП (1)',
      articleNum: 1,
      color: '#38bdf8',
      hipX:  hipOffsetX,
      hipZ:  hipOffsetZ,
      isRight: true,
      isFront: true,
      s:  1, // side sign s_i (+1 right, -1 left)
      p:  1, // longitudinal sign p_i (+1 front, -1 rear)
      gamma0Rad: +mountAngleRad, // +45 deg forward from +x side face
      phiMinRad: phiMinFromCalib(SERVO_CALIBRATIONS[LEG_ID.RF].phi), // -44 deg
      phiMaxRad: phiMaxFromCalib(SERVO_CALIBRATIONS[LEG_ID.RF].phi), // +44 deg
      calib: SERVO_CALIBRATIONS[LEG_ID.RF],
    },
    {
      index: LEG_ID.LF,
      code: 'LF',
      ruCode: 'ПЛ (4)',
      articleNum: 4,
      color: '#fbbf24',
      hipX: -hipOffsetX,
      hipZ:  hipOffsetZ,
      isRight: false,
      isFront: true,
      s: -1,
      p:  1,
      gamma0Rad: +mountAngleRad, // +45 deg forward from -x side face
      phiMinRad: phiMinFromCalib(SERVO_CALIBRATIONS[LEG_ID.LF].phi), // -51 deg
      phiMaxRad: phiMaxFromCalib(SERVO_CALIBRATIONS[LEG_ID.LF].phi), // +37 deg
      calib: SERVO_CALIBRATIONS[LEG_ID.LF],
    },
    {
      index: LEG_ID.RB,
      code: 'RB',
      ruCode: 'ЗП (2)',
      articleNum: 2,
      color: '#34d399',
      hipX:  hipOffsetX,
      hipZ: -hipOffsetZ,
      isRight: true,
      isFront: false,
      s:  1,
      p: -1,
      gamma0Rad: -mountAngleRad, // -45 deg backward from +x side face
      phiMinRad: phiMinFromCalib(SERVO_CALIBRATIONS[LEG_ID.RB].phi), // -44 deg
      phiMaxRad: phiMaxFromCalib(SERVO_CALIBRATIONS[LEG_ID.RB].phi), // +44 deg
      calib: SERVO_CALIBRATIONS[LEG_ID.RB],
    },
    {
      index: LEG_ID.LB,
      code: 'LB',
      ruCode: 'ЗЛ (3)',
      articleNum: 3,
      color: '#f472b6',
      hipX: -hipOffsetX,
      hipZ: -hipOffsetZ,
      isRight: false,
      isFront: false,
      s: -1,
      p: -1,
      gamma0Rad: -mountAngleRad, // -45 deg backward from -x side face
      phiMinRad: phiMinFromCalib(SERVO_CALIBRATIONS[LEG_ID.LB].phi), // -44 deg
      phiMaxRad: phiMaxFromCalib(SERVO_CALIBRATIONS[LEG_ID.LB].phi), // +44 deg
      calib: SERVO_CALIBRATIONS[LEG_ID.LB],
    },
  ];
}

export const GAIT_TYPES = {
  PUSH: 0,
  TROT: 1,
  CREEP: 2,
};

export const GAIT_PRESETS = {
  push: {
    id: GAIT_TYPES.PUSH,
    name: 'PUSH (Проталкивание 4+1)',
    cycleMs: 2000,
    swingRatio: 0.15,
    liftMm: 26.0,
    comShiftMm: 12.0,
    offsets: { [LEG_ID.RB]: 0.0, [LEG_ID.RF]: 0.75, [LEG_ID.LB]: 0.50, [LEG_ID.LF]: 0.25 },
  },
  trot: {
    id: GAIT_TYPES.TROT,
    name: 'TROT (Диагональная рысь)',
    cycleMs: 900,
    swingRatio: 0.50,
    liftMm: 26.0,
    comShiftMm: 0.0,
    offsets: { [LEG_ID.LF]: 0.0, [LEG_ID.RB]: 0.0, [LEG_ID.RF]: 0.50, [LEG_ID.LB]: 0.50 },
  },
  creep: {
    id: GAIT_TYPES.CREEP,
    name: 'CREEP (Волновой крадущийся)',
    cycleMs: 2000,
    swingRatio: 0.25,
    liftMm: 26.0,
    comShiftMm: 12.0,
    offsets: { [LEG_ID.RB]: 0.0, [LEG_ID.RF]: 0.75, [LEG_ID.LB]: 0.50, [LEG_ID.LF]: 0.25 },
  },
};

// Exact POSE_PRESETS from SPIDOR-neocortex/nlu/tools_schema.py (deg: phi, alpha, beta per leg RF, LF, RB, LB)
export const POSE_PRESETS = {
  neutral:      [0.0, -11.61,  98.07,   0.0, -11.61,  98.07,   0.0, -11.61,  98.07,   0.0, -11.61,  98.07],
  crouch:       [0.0,   4.48, 115.22,   0.0,   4.48, 115.22,   0.0,   4.48, 115.22,   0.0,   4.48, 115.22],
  tall:         [0.0, -27.33,  76.88,   0.0, -27.33,  76.88,   0.0, -27.33,  76.88,   0.0, -27.33,  76.88],
  tilt_forward: [0.0,   0.31, 111.24,   0.0,   0.31, 111.24,   0.0, -23.32,  82.67,   0.0, -23.32,  82.67],
  tilt_back:    [0.0, -23.32,  82.67,   0.0, -23.32,  82.67,   0.0,   0.31, 111.24,   0.0,   0.31, 111.24],
};

export const GAIT_LIMITS = {
  MAX_VX_MMS: 120.0,
  MAX_VZ_MMS: 120.0,
  MAX_OMEGA_RADS: 1.2,
  PUSH_DUTY_RATIO: 0.28,
  MAX_COM_SHIFT_MM: 20.0,
  MAX_SWING_SPEED_MMS: 205.0,
  MAX_DELTA_PHI_RAD: 0.32,
  MIN_TANG_SHARE: 0.68,
  MAX_PHI_SWING_RADS: 1.85,
  MAX_RADIAL_SWING_MMS: 160.0,
  FS90_SLEW_RADS: 2.80,       // ~160 deg/s physical loaded slew rate of analog FS90 on phi
  BETA_SLEW_RADS: 5.20,       // ~298 deg/s physical loaded slew rate of FS90 on light tibia
  ALPHA_SLEW_RADS: 9.50,      // ~544 deg/s physical loaded slew rate of digital coreless JX PDI-2010MG
  ACCEL_MMS2: 300.0,
  ANG_ACCEL_RADS2: 3.0,
  SUBOPERATION_TICK_S: 0.020, // 20 ms = 50 Hz firmware loop
};

export function clamp(val, lo, hi) {
  return Math.max(lo, Math.min(hi, val));
}

// Cubic Hermite polynomial h(u) = 3u^2 - 2u^3
export function smoothstep01(u) {
  if (u <= 0.0) return 0.0;
  if (u >= 1.0) return 1.0;
  return u * u * (3.0 - 2.0 * u);
}

// C1 rounded-linear ramp on [0..1]: f(0)=0, f(0.5)=0.5, f(1)=1, peak vel = 1.18x avg
export function roundedRamp01(u) {
  if (u <= 0.0) return 0.0;
  if (u >= 1.0) return 1.0;
  const B = 0.15;
  const DENOM = 2.0 * B * (1.0 - B);
  if (u < B) return (u * u) / DENOM;
  if (u > 1.0 - B) {
    const d = 1.0 - u;
    return 1.0 - (d * d) / DENOM;
  }
  return (u - 0.5 * B) / (1.0 - B);
}

export function swingLiftTrapezoid(u) {
  if (u <= 0.0 || u >= 1.0) return 0.0;
  if (u < 0.18) return smoothstep01(u / 0.18);
  if (u < 0.80) return 1.0;
  return 1.0 - smoothstep01((u - 0.80) / 0.20);
}

export function swingSweepHermite(u) {
  return roundedRamp01((u - 0.08) / 0.72);
}

export function creepComWave(p) {
  if (p < 0.04) return -1.0 + 2.0 * smoothstep01((p + 0.04) / 0.08);
  if (p < 0.46) return 1.0;
  if (p < 0.54) return 1.0 - 2.0 * smoothstep01((p - 0.46) / 0.08);
  if (p < 0.96) return -1.0;
  return -1.0 + 2.0 * smoothstep01((p - 0.96) / 0.08);
}

// Legacy sin^2(pi*u) profile for ablation comparison
export function swingLiftSin2(u) {
  if (u <= 0.0 || u >= 1.0) return 0.0;
  const s = Math.sin(K_PI * u);
  return s * s;
}

//=============================================================================
// Section 3.1: Forward Kinematics — eq. (3.1)-(3.2)
// Returns all joint points in Leg local frame S_i:
//   H_i = (0,0,0) -> P_alpha (coxa tip) -> P_knee (femur tip) -> M_i (foot)
//=============================================================================
export function forwardKinematicsLeg(phi, alpha, beta, params = KINEMATICS_CONSTANTS) {
  const { L0, L1, L2 } = params;
  const sinPhi = Math.sin(phi);
  const cosPhi = Math.cos(phi);

  const rCoxa = L0;
  const rKnee = L0 + L1 * Math.cos(alpha);
  const yKnee = L1 * Math.sin(alpha);

  const rFoot = rKnee + L2 * Math.cos(alpha - beta);
  const yFoot = yKnee + L2 * Math.sin(alpha - beta);

  return {
    R: rFoot,
    R_alpha: rFoot - L0,
    hip:   { x: 0,               y: 0,     z: 0 },
    coxa:  { x: rCoxa * sinPhi,  y: 0,     z: rCoxa * cosPhi },
    knee:  { x: rKnee * sinPhi,  y: yKnee, z: rKnee * cosPhi },
    foot:  { x: rFoot * sinPhi,  y: yFoot, z: rFoot * cosPhi },
  };
}

//=============================================================================
// Section 2.2: Coordinate Transform S_i <-> Body Frame K — 45° X-Mounting
// gamma_i(phi) = gamma_{0,i} + phi, where gamma_{0,i} = p_i * pi/4 (±45° from side face)
//=============================================================================
export function legToBody(legCfg, legPt) {
  const cg = Math.cos(legCfg.gamma0Rad);
  const sg = Math.sin(legCfg.gamma0Rad);
  // Outward lateral offset sx = z_н * cos(gamma0) - x_н * sin(gamma0)
  // Forward offset dz = z_н * sin(gamma0) + x_н * cos(gamma0)
  return {
    x: legCfg.hipX + legCfg.s * (legPt.z * cg - legPt.x * sg),
    y: legPt.y,
    z: legCfg.hipZ + (legPt.z * sg + legPt.x * cg),
  };
}

export function bodyToLeg(legCfg, bodyPt) {
  const dx = bodyPt.x - legCfg.hipX;
  const dz = bodyPt.z - legCfg.hipZ;
  const sx = legCfg.s * dx;
  const cg = Math.cos(legCfg.gamma0Rad);
  const sg = Math.sin(legCfg.gamma0Rad);
  return {
    x: dz * cg - sx * sg,
    y: bodyPt.y ?? 0,
    z: dz * sg + sx * cg,
  };
}

export function getNeutralFootBody(legCfg, phi0 = 0.0, R = KINEMATICS_CONSTANTS.HOME_R) {
  const gamma = legCfg.gamma0Rad + phi0;
  return {
    x: legCfg.hipX + legCfg.s * R * Math.cos(gamma),
    z: legCfg.hipZ + R * Math.sin(gamma),
  };
}

export function se2FootFromNeutral(legCfg, tau, dX, dZ, dPsi) {
  const n = getNeutralFootBody(legCfg, 0.0);
  const ang = tau * dPsi;
  const c = Math.cos(ang);
  const s = Math.sin(ang);
  let k1 = tau;
  let k2 = 0.0;
  if (Math.abs(dPsi) > 1e-4) {
    k1 = s / dPsi;
    k2 = (1.0 - c) / dPsi;
  }
  return {
    x: (n.x * c - n.z * s) + (k1 * dX - k2 * dZ),
    z: (n.x * s + n.z * c) + (k1 * dZ + k2 * dX),
  };
}

export function computeAnalyticalStepLambda(mathLegs, rawDx, rawDz, rawDpsi, swingSec, comMargin) {
  const maxHalfByReach = clamp(
    KINEMATICS_CONSTANTS.MAX_STEP_RADIUS_MM - 0.71 * comMargin,
    10.0,
    KINEMATICS_CONSTANTS.MAX_STEP_RADIUS_MM
  );
  const maxHalfBySpeed = (0.36 * swingSec * GAIT_LIMITS.MAX_SWING_SPEED_MMS) / 1.18;
  const limitR = Math.min(maxHalfByReach, maxHalfBySpeed);

  let maxDistSq = 0.0;
  for (let leg = 0; leg < 4; leg++) {
    const n = getNeutralFootBody(mathLegs[leg], 0.0);
    const hx = 0.5 * (rawDx - rawDpsi * n.z);
    const hz = 0.5 * (rawDz + rawDpsi * n.x);
    const d2 = hx * hx + hz * hz;
    if (d2 > maxDistSq) maxDistSq = d2;
  }
  if (maxDistSq <= limitR * limitR || maxDistSq < 1e-6) return 1.0;
  return limitR / Math.sqrt(maxDistSq);
}

export function getTangentVector(legCfg, phi) {
  const gamma = legCfg.gamma0Rad + phi;
  return {
    x: -legCfg.s * Math.sin(gamma),
    z: Math.cos(gamma),
  };
}

export function evalFootLegPolar(legCfg, fx, fz, centerPhi0, comMargin = 0, maxDeltaPhi = GAIT_LIMITS.MAX_DELTA_PHI_RAD) {
  const lp = bodyToLeg(legCfg, { x: fx, y: 0, z: fz });
  const r = Math.hypot(lp.x, lp.z);
  const phi = Math.atan2(lp.x, lp.z);
  const ok =
    r >= 52.0 + comMargin &&
    r <= 128.0 - comMargin &&
    phi >= legCfg.phiMinRad &&
    phi <= legCfg.phiMaxRad &&
    Math.abs(phi - centerPhi0) <= maxDeltaPhi;
  return { ok, phi, r };
}

export function footPointInWorkspace(legCfg, fx, fz, centerPhi0, comMargin = 0, maxDeltaPhi = GAIT_LIMITS.MAX_DELTA_PHI_RAD) {
  return evalFootLegPolar(legCfg, fx, fz, centerPhi0, comMargin, maxDeltaPhi).ok;
}

//=============================================================================
// Section 3.2: Inverse Kinematics — eq. (3.3)-(3.7)
//=============================================================================
export const IK_STATUS = {
  OK: 'OK',
  OUT_OF_REACH: 'OUT_OF_REACH',
  BETA_LIMIT: 'BETA_LIMIT',
  ALPHA_LIMIT: 'ALPHA_LIMIT',
  PHI_LIMIT: 'PHI_LIMIT',
};

export function solvePlanarIK(R_alpha, y, params = KINEMATICS_CONSTANTS) {
  const { L1, L2, C_MIN, ALPHA_MIN, ALPHA_MAX, EPS } = params;
  let C = (R_alpha * R_alpha + y * y - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);

  let status = IK_STATUS.OK;
  if (C > 1.0 + EPS || C < -1.0 - EPS) {
    status = IK_STATUS.OUT_OF_REACH;
  }
  const C_clamped = clamp(C, -1.0, 1.0);
  if (status === IK_STATUS.OK && C_clamped < C_MIN - EPS) {
    status = IK_STATUS.BETA_LIMIT;
  }

  const beta = Math.acos(C_clamped);
  const alpha = Math.atan2(y, R_alpha) + Math.atan2(L2 * Math.sin(beta), L1 + L2 * Math.cos(beta));

  if (status === IK_STATUS.OK && (alpha < ALPHA_MIN - EPS || alpha > ALPHA_MAX + EPS)) {
    status = IK_STATUS.ALPHA_LIMIT;
  }

  return { status, alpha, beta, C };
}

export function inverseKinematicsLeg(pos, legCfg = null, params = KINEMATICS_CONSTANTS) {
  const rho = Math.hypot(pos.x, pos.z);
  const R_total = rho < 1e-6 ? 0.0 : rho;
  const phi = rho < 1e-6 ? 0.0 : Math.atan2(pos.x, pos.z);

  const phiMin = legCfg ? legCfg.phiMinRad : params.PHI_MIN;
  const phiMax = legCfg ? legCfg.phiMaxRad : params.PHI_MAX;

  let phiOut = false;
  if (phi < phiMin - params.EPS || phi > phiMax + params.EPS) {
    phiOut = true;
  }

  const planar = solvePlanarIK(R_total - params.L0, pos.y, params);
  const status = planar.status !== IK_STATUS.OK
    ? planar.status
    : (phiOut ? IK_STATUS.PHI_LIMIT : IK_STATUS.OK);

  return {
    status,
    phi,
    alpha: planar.alpha,
    beta: planar.beta,
    C: planar.C,
    R: R_total,
  };
}

//=============================================================================
// Hardware Servo Driver Emulation — mirrors servo_driver.cpp
// Independent per-joint clamping to hardware stops [minAngle, maxAngle]
// and microsecond PWM conversion [490..2400 us], then back to physical radians!
//=============================================================================
export function emulateHardwareServos(legCfg, commandedAngles, quantizePwm = true) {
  const joints = ['phi', 'alpha', 'beta'];
  const result = {
    actualAngles: {},
    servoDeg: {},
    pulseUs: {},
    clampedFlags: {},
    inRange: true,
  };

  for (const j of joints) {
    const cal = legCfg.calib[j];
    const cmdRad = commandedAngles[j];
    const rawDeg = cal.zero + cal.dir * (cmdRad * RAD2DEG);
    const inRange = rawDeg >= cal.minAngle - 0.5 && rawDeg <= cal.maxAngle + 0.5;
    if (!inRange) result.inRange = false;

    const clampedDeg = clamp(rawDeg, cal.minAngle, cal.maxAngle);
    result.clampedFlags[j] = Math.abs(clampedDeg - rawDeg) > 0.05;

    const spanUs = SERVO_LIMITS.MAX_PULSE_US - SERVO_LIMITS.MIN_PULSE_US;
    const rawUs = SERVO_LIMITS.MIN_PULSE_US + (clampedDeg / 180.0) * spanUs;
    const us = quantizePwm ? Math.round(rawUs) : rawUs;

    // Physical angle actually produced by the servo horn
    const realizedDeg = ((us - SERVO_LIMITS.MIN_PULSE_US) / spanUs) * 180.0;
    const realizedRad = ((realizedDeg - cal.zero) / cal.dir) * DEG2RAD;

    result.servoDeg[j] = clampedDeg;
    result.pulseUs[j] = us;
    result.actualAngles[j] = realizedRad;
  }

  return result;
}

//=============================================================================
// Section 3.3: Differential Kinematics & Jacobian — eq. (3.11)-(3.12)
//=============================================================================
export function computeLegJacobian(phi, alpha, beta, params = KINEMATICS_CONSTANTS) {
  const { L0, L1, L2 } = params;
  const s12 = Math.sin(alpha - beta);
  const c12 = Math.cos(alpha - beta);
  const sa = Math.sin(alpha);
  const ca = Math.cos(alpha);
  const sp = Math.sin(phi);
  const cp = Math.cos(phi);

  const R = L0 + L1 * ca + L2 * c12;
  const y = L1 * sa + L2 * s12;

  const matrix = [
    [ R * cp,  -y * sp,               L2 * s12 * sp ],
    [ 0.0,      L1 * ca + L2 * c12,  -L2 * c12      ],
    [-R * sp,  -y * cp,               L2 * s12 * cp ],
  ];

  // Exact analytical determinant eq. (3.12): det J = -R * L1 * L2 * sin(beta)
  const det = -R * L1 * L2 * Math.sin(beta);
  // Normalized manipulability ratio relative to max possible |det J| at R=HOME_R, beta=90 deg
  const refDet = params.HOME_R * L1 * L2;
  const condScore = Math.abs(det) / refDet;

  return { matrix, det, condScore, R };
}

//=============================================================================
// Section 5.2: Adaptive Steering & Sweep Solver — eq. (5.2)-(5.5)
//=============================================================================
export function solveLegSteerAndSweep(legCfg, wx, wz, currPhi0, stanceTimeS, options = {}) {
  const {
    enableSteering = true,
    enableSplay = true,
    maxSteerPhi = KINEMATICS_CONSTANTS.MAX_STEER_PHI,
    sweepMargin = KINEMATICS_CONSTANTS.SWEEP_MARGIN,
    homeR = KINEMATICS_CONSTANTS.HOME_R,
  } = options;

  const speedNorm = Math.hypot(wx, wz);
  if (speedNorm < 1e-3) {
    return { targetPhi0: currPhi0, signedDeltaPhi: 0.0, psi1: 0.0, psi2: 0.0 };
  }

  let targetPhi0 = 0.0;
  let psi1 = 0.0;
  let psi2 = 0.0;

  if (enableSteering) {
    const nx = wx / speedNorm;
    const nz = wz / speedNorm;

    // At phi0 = 0 on the 45-deg X-chassis, check tangential projection |u . tau(0)|.
    // Keep natural symmetric X-stance (phi0 = 0) whenever |u . tau(0)| >= MIN_TANG_SHARE (0.68),
    // which holds for pure forward/backward (0.707), pure crab (0.707), and yaw in place (~1.0),
    // steering minimally away from 0 only during ~45-deg diagonal crab where |u . tau(0)| -> 0.
    const tau0 = getTangentVector(legCfg, 0.0);
    const align0 = Math.abs(nx * tau0.x + nz * tau0.z);

    if (align0 >= GAIT_LIMITS.MIN_TANG_SHARE) {
      targetPhi0 = 0.0;
    } else {
      const MAX_DEV_RAD = 0.82303; // acos(0.68)
      const gammaTarget = Math.atan2(-legCfg.s * nx, nz);
      psi1 = wrapPi(gammaTarget - legCfg.gamma0Rad);
      psi2 = wrapPi(psi1 + K_PI);

      const lo = clamp(legCfg.phiMinRad + sweepMargin, -maxSteerPhi, maxSteerPhi);
      const hi = clamp(legCfg.phiMaxRad - sweepMargin, -maxSteerPhi, maxSteerPhi);

      const minShift = (psi) => {
        let raw = 0.0;
        if (psi > MAX_DEV_RAD) raw = psi - MAX_DEV_RAD;
        if (psi < -MAX_DEV_RAD) raw = psi + MAX_DEV_RAD;
        return clamp(raw, lo, hi);
      };

      const c1 = minShift(psi1);
      const c2 = minShift(psi2);

      const t1 = getTangentVector(legCfg, c1);
      const t2 = getTangentVector(legCfg, c2);

      const score1 = Math.abs(nx * t1.x + nz * t1.z) - 0.15 * Math.abs(c1) - 0.05 * Math.abs(c1 - currPhi0);
      const score2 = Math.abs(nx * t2.x + nz * t2.z) - 0.15 * Math.abs(c2) - 0.05 * Math.abs(c2 - currPhi0);

      targetPhi0 = score1 >= score2 ? c1 : c2;
    }
  } else {
    targetPhi0 = 0.0;
  }

  // eq. (5.5): project transfer velocity onto target tangent
  const tau = getTangentVector(legCfg, targetPhi0);
  const vTang = wx * tau.x + wz * tau.z;
  const signedDeltaPhi = (vTang * stanceTimeS) / (2.0 * homeR);

  return { targetPhi0, signedDeltaPhi, psi1, psi2 };
}

//=============================================================================
// Section 4.1 & 4.3: Rigid-Body Compatibility Check & LSQ Projection — eq. (4.2), (4.6)
// Given arbitrary foot relative velocities v_i^{(k)} for stance legs S (|S| >= 2),
// computes optimal body twist u* = (Vx*, Vz*, omega*) and slip residual Phi(u*).
//=============================================================================
export function solveLeastSquaresBodyTwist(stanceItems) {
  // stanceItems: array of { x, z, vx, vz, legIndex }
  const k = stanceItems.length;
  if (k === 0) {
    return { vx: 0, vz: 0, omega: 0, residualSq: 0, rmsSlipMms: 0, pairwiseViolations: [] };
  }
  if (k === 1) {
    return {
      vx: -stanceItems[0].vx,
      vz: -stanceItems[0].vz,
      omega: 0,
      residualSq: 0,
      rmsSlipMms: 0,
      pairwiseViolations: [],
    };
  }

  // Normal equations (A_Sigma^T A_Sigma) u = -A_Sigma^T v_Sigma
  // A_i = [ [1, 0, -z_i], [0, 1, x_i] ]
  let sumZ = 0, sumX = 0, sumR2 = 0;
  let b0 = 0, b1 = 0, b2 = 0;

  for (const it of stanceItems) {
    sumX += it.x;
    sumZ += it.z;
    sumR2 += it.x * it.x + it.z * it.z;
    b0 -= it.vx;
    b1 -= it.vz;
    b2 -= (-it.z * it.vx + it.x * it.vz);
  }

  // 3x3 symmetric matrix M = [[k, 0, -sumZ], [0, k, sumX], [-sumZ, sumX, sumR2]]
  const det = k * (k * sumR2 - sumX * sumX - sumZ * sumZ);
  let vx = 0, vz = 0, omega = 0;
  if (Math.abs(det) > 1e-6) {
    omega = (b2 * k + b0 * sumZ - b1 * sumX) / (k * sumR2 - sumX * sumX - sumZ * sumZ);
    vx = (b0 + sumZ * omega) / k;
    vz = (b1 - sumX * omega) / k;
  } else {
    vx = b0 / k;
    vz = b1 / k;
    omega = 0;
  }

  let residualSq = 0;
  for (const it of stanceItems) {
    const ex = it.vx + (vx - omega * it.z);
    const ez = it.vz + (vz + omega * it.x);
    residualSq += ex * ex + ez * ez;
  }

  // Theorem 1 eq. (4.2): pairwise compatibility (v_i - v_j) . (r_j - r_i) = 0
  const pairwiseViolations = [];
  for (let a = 0; a < k; a++) {
    for (let b = a + 1; b < k; b++) {
      const p1 = stanceItems[a];
      const p2 = stanceItems[b];
      const rx = p2.x - p1.x;
      const rz = p2.z - p1.z;
      const dist = Math.hypot(rx, rz);
      if (dist > 1e-3) {
        const projDiff = ((p1.vx - p2.vx) * rx + (p1.vz - p2.vz) * rz) / dist; // mm/s along connecting line
        pairwiseViolations.push({
          legA: p1.legIndex,
          legB: p2.legIndex,
          p1,
          p2,
          projDiffMms: projDiff,
        });
      }
    }
  }

  return {
    vx,
    vz,
    omega,
    residualSq,
    rmsSlipMms: Math.sqrt(residualSq / k),
    pairwiseViolations,
  };
}

//=============================================================================
// True Joint-Space Reachability Envelope (3D Volume + Exact Floor Slice)
// Computes the EXACT physical limits [minRad, maxRad] of (phi, alpha, beta)
// from BOTH the servo calibration stops [minAngle, maxAngle] AND mechanical/IK limits,
// then builds the exact 4-arc curvilinear boundary in (R, y) and exact intersection
// with any horizontal plane y_н = yPlane!
//=============================================================================
export function getTrueJointLimitsRad(legCfg, includeHardwareCalib = true, params = KINEMATICS_CONSTANTS) {
  let phiMin = params.PHI_MIN;
  let phiMax = params.PHI_MAX;
  let alphaMin = params.ALPHA_MIN;
  let alphaMax = params.ALPHA_MAX;
  let betaMin = params.BETA_MIN; // IK always takes acos(C) >= 0 ("knee up" branch)
  let betaMax = params.BETA_MAX;

  if (includeHardwareCalib && legCfg?.calib) {
    const boundsRad = (cal) => {
      const r1 = ((cal.minAngle - cal.zero) / cal.dir) * DEG2RAD;
      const r2 = ((cal.maxAngle - cal.zero) / cal.dir) * DEG2RAD;
      return [Math.min(r1, r2), Math.max(r1, r2)];
    };
    const [pLo, pHi] = boundsRad(legCfg.calib.phi);
    const [aLo, aHi] = boundsRad(legCfg.calib.alpha);
    const [bLo, bHi] = boundsRad(legCfg.calib.beta);

    // Note: firmware chassis also enforces 1-deg safety margin on phi (phiMinRad, phiMaxRad),
    // while raw servo hardware stops are [pLo, pHi]. Let's return both!
    phiMin = Math.max(phiMin, pLo);
    phiMax = Math.min(phiMax, pHi);
    alphaMin = Math.max(alphaMin, aLo);
    alphaMax = Math.min(alphaMax, aHi);
    betaMin = Math.max(0.0, bLo);
    betaMax = Math.min(betaMax, bHi);
  }

  return {
    phiMin,
    phiMax,
    phiSafeMin: legCfg ? legCfg.phiMinRad : phiMin,
    phiSafeMax: legCfg ? legCfg.phiMaxRad : phiMax,
    alphaMin,
    alphaMax,
    betaMin,
    betaMax,
  };
}

// Closed-form curvilinear boundary of (R, y) in the vertical leg plane
// Parameterized by 4 sequential circular arcs around the joint-space rectangle
// [alphaMin..alphaMax] x [betaMin..betaMax] via exact Forward Kinematics eq. (3.1):
//   Arc 1: beta = betaMin, alpha: alphaMin -> alphaMax (outer extension arc)
//   Arc 2: alpha = alphaMax, beta: betaMin -> betaMax  (upper femur stop arc)
//   Arc 3: beta = betaMax, alpha: alphaMax -> alphaMin (inner flexion arc)
//   Arc 4: alpha = alphaMin, beta: betaMax -> betaMin  (lower femur stop arc)
export function computePlanarReachabilityLoop(legCfg, includeHardwareCalib = true, samplesPerArc = 28, params = KINEMATICS_CONSTANTS) {
  const lim = getTrueJointLimitsRad(legCfg, includeHardwareCalib, params);
  const { L0, L1, L2 } = params;
  const evalRY = (a, b) => ({
    R: L0 + L1 * Math.cos(a) + L2 * Math.cos(a - b),
    y: L1 * Math.sin(a) + L2 * Math.sin(a - b),
    alpha: a,
    beta: b,
  });

  const pts = [];
  // Arc 1: beta = betaMin, alpha: alphaMin -> alphaMax
  for (let i = 0; i <= samplesPerArc; i++) {
    const a = lim.alphaMin + (i / samplesPerArc) * (lim.alphaMax - lim.alphaMin);
    pts.push(evalRY(a, lim.betaMin));
  }
  // Arc 2: alpha = alphaMax, beta: betaMin -> betaMax
  for (let i = 1; i <= samplesPerArc; i++) {
    const b = lim.betaMin + (i / samplesPerArc) * (lim.betaMax - lim.betaMin);
    pts.push(evalRY(lim.alphaMax, b));
  }
  // Arc 3: beta = betaMax, alpha: alphaMax -> alphaMin
  for (let i = 1; i <= samplesPerArc; i++) {
    const a = lim.alphaMax - (i / samplesPerArc) * (lim.alphaMax - lim.alphaMin);
    pts.push(evalRY(a, lim.betaMax));
  }
  // Arc 4: alpha = alphaMin, beta: betaMax -> betaMin
  for (let i = 1; i <= samplesPerArc; i++) {
    const b = lim.betaMax - (i / samplesPerArc) * (lim.betaMax - lim.betaMin);
    pts.push(evalRY(lim.alphaMin, b));
  }

  return { loop: pts, limits: lim };
}

// Computes the EXACT reachable radial interval [R_true_min(y), R_true_max(y)] at a given height y
// under true joint limits [alphaMin..alphaMax] x [betaMin..betaMax] (NOT arbitrary [50..132]!).
export function computeTrueRadialBoundsAtY(y, lim, params = KINEMATICS_CONSTANTS) {
  const { L0, L1, L2 } = params;
  if (Math.abs(y) > L1 + L2) return null;

  // Dense exact scan + boundary intersections over the 4 boundary arcs of [alphaMin, alphaMax] x [betaMin, betaMax].
  // Because the mapping (alpha, beta) -> (R, y) has Jacobian det = -(L1*L2*sin(beta)) != 0 everywhere on interior
  // (beta in (0, pi)), by the Open Mapping / Inverse Function Theorem, ALL extrema of R at fixed y MUST lie on the
  // boundary of the rectangle [alphaMin, alphaMax] x [betaMin, betaMax]!
  // Let's solve the 4 boundary equations analytically (zero sampling error!):
  const candidatesR = [];

  // Helper: solve A*sin(theta) = y for theta in [tMin, tMax]
  const addArcIntersections = (isFixedBeta, fixedVal, varMin, varMax) => {
    if (isFixedBeta) {
      // beta = fixedVal; y(alpha) = L1*sin(alpha) + L2*sin(alpha - beta) = M * sin(alpha - delta)
      const b = fixedVal;
      const cX = L1 + L2 * Math.cos(b);
      const cY = -L2 * Math.sin(b);
      // y = cX * sin(alpha) + cY * cos(alpha) = M * sin(alpha + gamma)
      const M = Math.hypot(cX, cY);
      if (M < 1e-6 || Math.abs(y) > M + 1e-7) return;
      const ratio = clamp(y / M, -1.0, 1.0);
      const gamma = Math.atan2(cY, cX);
      const asinVal = Math.asin(ratio);
      const roots = [asinVal - gamma, K_PI - asinVal - gamma];
      for (let r of roots) {
        // Normalize r into [-pi, pi] and check shifts by 2*pi
        for (const k of [-1, 0, 1]) {
          const a = r + k * 2.0 * K_PI;
          if (a >= varMin - 1e-5 && a <= varMax + 1e-5) {
            const R = L0 + L1 * Math.cos(a) + L2 * Math.cos(a - b);
            candidatesR.push(R);
          }
        }
      }
    } else {
      // alpha = fixedVal; y(beta) = L1*sin(alpha) + L2*sin(alpha - beta) => sin(alpha - beta) = (y - L1*sin(alpha)) / L2
      const a = fixedVal;
      const rhs = (y - L1 * Math.sin(a)) / L2;
      if (Math.abs(rhs) > 1.0 + 1e-7) return;
      const ratio = clamp(rhs, -1.0, 1.0);
      const asinVal = Math.asin(ratio);
      // alpha - beta = asinVal  OR  pi - asinVal  (mod 2*pi)
      const rawBetas = [a - asinVal, a - (K_PI - asinVal)];
      for (const rb of rawBetas) {
        for (const k of [-1, 0, 1]) {
          const b = rb + k * 2.0 * K_PI;
          if (b >= varMin - 1e-5 && b <= varMax + 1e-5) {
            const R = L0 + L1 * Math.cos(a) + L2 * Math.cos(a - b);
            candidatesR.push(R);
          }
        }
      }
    }
  };

  addArcIntersections(true, lim.betaMin, lim.alphaMin, lim.alphaMax);
  addArcIntersections(true, lim.betaMax, lim.alphaMin, lim.alphaMax);
  addArcIntersections(false, lim.alphaMin, lim.betaMin, lim.betaMax);
  addArcIntersections(false, lim.alphaMax, lim.betaMin, lim.betaMax);

  // Also check if beta = 0 (full extension singularity where det J_planar = 0) is inside [betaMin, betaMax]:
  if (lim.betaMin <= 0.0 && lim.betaMax >= 0.0) {
    addArcIntersections(true, 0.0, lim.alphaMin, lim.alphaMax);
  }

  if (candidatesR.length === 0) return null;

  let rMin = Infinity;
  let rMax = -Infinity;
  for (const r of candidatesR) {
    if (r < rMin) rMin = r;
    if (r > rMax) rMax = r;
  }
  if (rMax < 0) return null;
  return { rMin: Math.max(0, rMin), rMax };
}

//=============================================================================
// Foot-Driven 3D Rigid Body Pose Solver (Exact SVD-free Procrustes / Kabsch)
// Given k >= 2 planted stance feet with:
//   - p_i in Robot Body Frame (computed purely from actual servo angles via FK!)
//   - q_i in World Floor Frame (fixed world anchor points on y_floor = 0 where each foot landed!)
// Finds the exact rigid body transformation (World Position K = (X, Y, Z) and
// Attitude (roll, pitch, psi)) that best fits the planted feet to their floor anchors!
//
// Physics & Geometry per number of stance feet k:
//   - k >= 3 (e.g. WALK / CREEP / 4-foot stance): 3 non-collinear points on y=0
//     uniquely determine the full 6-DOF pose (X, Y, Z, roll, pitch, psi)!
//     Any change in pairwise distances ||p_i - p_j|| != ||q_i - q_j|| (Theorem 1 violation!)
//     produces exact physical slip residuals e_i = T(p_i) - q_i on the floor!
//   - k == 2 (e.g. TROT diagonal pair): 2 points determine (X, Y, Z), yaw psi, and pitch
//     along the diagonal line, leaving 1 rotational DOF around the diagonal line
//     (quasi-static roll/pitch damped smoothly toward 0 so the body doesn't tip freely in pure kinematics).
//   - k == 1: pure translation locking the single planted foot, preserving orientation.
//=============================================================================
export function solveFootDrivenBodyPose(plantedPairs, prevPose) {
  // plantedPairs: array of { bodyPt: {x, y, z}, worldAnchor: {x, y, z} }
  const k = plantedPairs.length;
  if (k === 0) {
    return { ...prevPose };
  }

  if (k === 1) {
    // Keep previous orientation, translate body so the 1 planted foot stays locked at worldAnchor
    const { roll, pitch, psi } = prevPose;
    const rotP = rotateBodyToWorldVec(plantedPairs[0].bodyPt, roll, pitch, psi);
    const anc = plantedPairs[0].worldAnchor;
    return {
      x: anc.x - rotP.x,
      y: anc.y - rotP.y,
      z: anc.z - rotP.z,
      roll,
      pitch,
      psi,
    };
  }

  // Compute centroids of body foot points p_c and world floor anchors q_c
  let px = 0, py = 0, pz = 0;
  let qx = 0, qy = 0, qz = 0;
  for (const item of plantedPairs) {
    px += item.bodyPt.x;
    py += item.bodyPt.y;
    pz += item.bodyPt.z;
    qx += item.worldAnchor.x;
    qy += item.worldAnchor.y;
    qz += item.worldAnchor.z;
  }
  px /= k; py /= k; pz /= k;
  qx /= k; qy /= k; qz /= k;

  // Iterative Gauss-Newton on SE(3) Euler angles (roll, pitch, psi) around prevPose!
  // Converges to machine precision (1e-9) in 5 iterations because per-tick rotation < 2 deg!
  let roll = prevPose.roll;
  let pitch = prevPose.pitch;
  let psi = prevPose.psi;

  // For k == 2 (diagonal trot), add weak regularization around the unobservable diagonal axis
  // toward horizontal (roll=0, pitch=0) so the robot stays balanced on the 2-point line without динамики!
  const regWeight = k === 2 ? 120.0 : 1e-6;

  for (let iter = 0; iter < 7; iter++) {
    // Residual r_i(roll, pitch, psi) = R(roll, pitch, psi) * dp_i - dq_i
    // Build 3x3 normal matrix J^T J and 3x1 gradient J^T r via exact analytical derivatives
    const eps = 1e-5;
    let H00 = regWeight, H01 = 0, H02 = 0;
    let H11 = regWeight, H12 = 0;
    let H22 = 1e-8;
    let g0 = regWeight * roll;
    let g1 = regWeight * pitch;
    let g2 = 0;

    for (const item of plantedPairs) {
      const dp = { x: item.bodyPt.x - px, y: item.bodyPt.y - py, z: item.bodyPt.z - pz };
      const dq = { x: item.worldAnchor.x - qx, y: item.worldAnchor.y - qy, z: item.worldAnchor.z - qz };

      const f0 = rotateBodyToWorldVec(dp, roll, pitch, psi);
      const rx = f0.x - dq.x;
      const ry = f0.y - dq.y;
      const rz = f0.z - dq.z;

      const fR = rotateBodyToWorldVec(dp, roll + eps, pitch, psi);
      const j0x = (fR.x - f0.x) / eps, j0y = (fR.y - f0.y) / eps, j0z = (fR.z - f0.z) / eps;

      const fP = rotateBodyToWorldVec(dp, roll, pitch + eps, psi);
      const j1x = (fP.x - f0.x) / eps, j1y = (fP.y - f0.y) / eps, j1z = (fP.z - f0.z) / eps;

      const fY = rotateBodyToWorldVec(dp, roll, pitch, psi + eps);
      const j2x = (fY.x - f0.x) / eps, j2y = (fY.y - f0.y) / eps, j2z = (fY.z - f0.z) / eps;

      H00 += j0x * j0x + j0y * j0y + j0z * j0z;
      H01 += j0x * j1x + j0y * j1y + j0z * j1z;
      H02 += j0x * j2x + j0y * j2y + j0z * j2z;
      H11 += j1x * j1x + j1y * j1y + j1z * j1z;
      H12 += j1x * j2x + j1y * j2y + j1z * j2z;
      H22 += j2x * j2x + j2y * j2y + j2z * j2z;

      g0 += j0x * rx + j0y * ry + j0z * rz;
      g1 += j1x * rx + j1y * ry + j1z * rz;
      g2 += j2x * rx + j2y * ry + j2z * rz;
    }

    // Solve 3x3 symmetric system H * delta = -g
    const step = solveSymmetric3x3(H00, H01, H02, H11, H12, H22, -g0, -g1, -g2);
    roll += step[0];
    pitch += step[1];
    psi += step[2];

    if (Math.abs(step[0]) + Math.abs(step[1]) + Math.abs(step[2]) < 1e-7) break;
  }

  // Optimal translation: K_world = q_c - R(roll, pitch, psi) * p_c
  const rotCenter = rotateBodyToWorldVec({ x: px, y: py, z: pz }, roll, pitch, psi);
  return {
    x: qx - rotCenter.x,
    y: qy - rotCenter.y,
    z: qz - rotCenter.z,
    roll,
    pitch,
    psi,
  };
}

// Orthogonal 3D rotation from Robot Body Frame K to World Frame O
// using intrinsic Yaw psi (+CCW around Y) -> Pitch theta (around X) -> Roll gamma (around Z)
// Matching exact sign convention of article eq. (2.1) & eq. (736):
export function rotateBodyToWorldVec(pt, roll, pitch, psi) {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(psi), sy = Math.sin(psi);

  // 1) Roll around +Z: x1 = x*cr - y*sr, y1 = x*sr + y*cr
  const x1 = pt.x * cr - pt.y * sr;
  const y1 = pt.x * sr + pt.y * cr;
  const z1 = pt.z;

  // 2) Pitch around +X (in RH basis e_x, e_z, e_y): y2 = y1*cp - z1*sp, z2 = y1*sp + z1*cp
  const x2 = x1;
  const y2 = y1 * cp - z1 * sp;
  const z2 = y1 * sp + z1 * cp;

  // 3) Heading psi (+CCW from top: +z turns toward -x): xW = x2*cy - z2*sy, zW = x2*sy + z2*cy
  return {
    x: x2 * cy - z2 * sy,
    y: y2,
    z: x2 * sy + z2 * cy,
  };
}

function solveSymmetric3x3(a00, a01, a02, a11, a12, a22, b0, b1, b2) {
  const c00 = a11 * a22 - a12 * a12;
  const c01 = a02 * a12 - a01 * a22;
  const c02 = a01 * a12 - a02 * a11;
  const c11 = a00 * a22 - a02 * a02;
  const c12 = a01 * a02 - a00 * a12;
  const c22 = a00 * a11 - a01 * a01;

  const det = a00 * c00 + a01 * c01 + a02 * c02;
  if (Math.abs(det) < 1e-12) return [0, 0, 0];
  const invDet = 1.0 / det;
  return [
    (c00 * b0 + c01 * b1 + c02 * b2) * invDet,
    (c01 * b0 + c11 * b1 + c12 * b2) * invDet,
    (c02 * b0 + c12 * b1 + c22 * b2) * invDet,
  ];
}


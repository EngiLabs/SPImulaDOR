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
  HOME_R: 70.0,        // mm — default stance reach R_ст
  HOME_Y: -80.0,       // mm — default stance height Y_ст
  SWING_RADIAL_CLEARANCE: 6.0, // mm — Delta R_под during swing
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
  hipOffsetX: 42.0, // mm half-width to hip phi-axis (set 0 to match raw config.h)
  hipOffsetZ: 65.0, // mm half-length to hip phi-axis (set 0 to match raw config.h)
  bodyThicknessY: 28.0, // mm visual rectangular body thickness
};

export function buildLegConfigs(hipOffsetX = DEFAULT_CHASSIS.hipOffsetX, hipOffsetZ = DEFAULT_CHASSIS.hipOffsetZ) {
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
      phiMinRad: phiMinFromCalib(SERVO_CALIBRATIONS[LEG_ID.LB].phi), // -44 deg
      phiMaxRad: phiMaxFromCalib(SERVO_CALIBRATIONS[LEG_ID.LB].phi), // +44 deg
      calib: SERVO_CALIBRATIONS[LEG_ID.LB],
    },
  ];
}

export const GAIT_TYPES = {
  WALK: 0,
  TROT: 1,
  CREEP: 2,
};

export const GAIT_PRESETS = {
  walk: {
    id: GAIT_TYPES.WALK,
    name: 'WALK (Обычный шаг)',
    cycleMs: 1800,
    swingRatio: 0.25,
    liftMm: 30.0,
    comShiftMm: 4.0,
    offsets: { [LEG_ID.RB]: 0.0, [LEG_ID.RF]: 0.25, [LEG_ID.LB]: 0.50, [LEG_ID.LF]: 0.75 },
  },
  trot: {
    id: GAIT_TYPES.TROT,
    name: 'TROT (Диагональная рысь)',
    cycleMs: 1200,
    swingRatio: 0.50,
    liftMm: 30.0,
    comShiftMm: 0.0,
    offsets: { [LEG_ID.LF]: 0.0, [LEG_ID.RB]: 0.0, [LEG_ID.RF]: 0.50, [LEG_ID.LB]: 0.50 },
  },
  creep: {
    id: GAIT_TYPES.CREEP,
    name: 'CREEP (Медленный крадущийся)',
    cycleMs: 2200,
    swingRatio: 0.25,
    liftMm: 30.0,
    comShiftMm: 6.0,
    offsets: { [LEG_ID.LF]: 0.0, [LEG_ID.RF]: 0.25, [LEG_ID.LB]: 0.50, [LEG_ID.RB]: 0.75 },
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
  MAX_DELTA_PHI_RAD: 0.30, // ~17.2 deg
  ACCEL_MMS2: 300.0,
  ANG_ACCEL_RADS2: 3.0,
  SUBOPERATION_TICK_S: 0.020, // 20 ms = 50 Hz firmware loop
};

export function clamp(val, lo, hi) {
  return Math.max(lo, Math.min(hi, val));
}

// Cubic Hermite polynomial h(u) = 3u^2 - 2u^3, eq. (5.6)
export function smoothstep01(u) {
  if (u <= 0.0) return 0.0;
  if (u >= 1.0) return 1.0;
  return u * u * (3.0 - 2.0 * u);
}

// 3-phase trapezoidal swing lift L(u), eq. (5.6):
// [0..0.22] lift up -> [0.22..0.78] plateau in air -> [0.78..1.0] vertical touch-down
export function swingLiftTrapezoid(u) {
  if (u <= 0.0 || u >= 1.0) return 0.0;
  if (u < 0.22) return smoothstep01(u / 0.22);
  if (u < 0.78) return 1.0;
  return 1.0 - smoothstep01((u - 0.78) / 0.22);
}

// Swing horizontal sweep interpolation h_phi(u), eq. (5.6): active on [0.12..0.85]
export function swingSweepHermite(u) {
  return smoothstep01((u - 0.12) / 0.73);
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
// Section 2.2: Coordinate Transform S_i <-> Body Frame K — eq. (2.3)-(2.5)
//=============================================================================
export function legToBody(legCfg, legPt) {
  // x_к = x_Hi + s_i * z_н,  y_к = y_н,  z_к = z_Hi + x_н
  return {
    x: legCfg.hipX + legCfg.s * legPt.z,
    y: legPt.y,
    z: legCfg.hipZ + legPt.x,
  };
}

export function bodyToLeg(legCfg, bodyPt) {
  // x_н = z_к - z_Hi,  y_н = y_к,  z_н = s_i * (x_к - x_Hi)
  return {
    x: bodyPt.z - legCfg.hipZ,
    y: bodyPt.y,
    z: legCfg.s * (bodyPt.x - legCfg.hipX),
  };
}

export function getNeutralFootBody(legCfg, phi0, R = KINEMATICS_CONSTANTS.HOME_R) {
  return {
    x: legCfg.hipX + legCfg.s * R * Math.cos(phi0),
    z: legCfg.hipZ + R * Math.sin(phi0),
  };
}

export function getTangentVector(legCfg, phi) {
  return {
    x: -legCfg.s * Math.sin(phi),
    z: Math.cos(phi),
  };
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
    const sigma = nz >= 0.0 ? 1.0 : -1.0;

    // eq. (5.3)
    psi1 = Math.atan2(-legCfg.s * sigma * nx, sigma * nz);
    psi2 = psi1 >= 0.0 ? psi1 - K_PI : psi1 + K_PI;

    const lo = clamp(legCfg.phiMinRad + sweepMargin, -maxSteerPhi, maxSteerPhi);
    const hi = clamp(legCfg.phiMaxRad - sweepMargin, -maxSteerPhi, maxSteerPhi);

    const c1 = clamp(psi1, lo, hi);
    const c2 = clamp(psi2, lo, hi);

    const t1 = getTangentVector(legCfg, c1);
    const t2 = getTangentVector(legCfg, c2);

    const splayBonus1 = (enableSplay && (c1 * legCfg.p > 0.0)) ? 0.05 : 0.0;
    const splayBonus2 = (enableSplay && (c2 * legCfg.p > 0.0)) ? 0.05 : 0.0;

    // eq. (5.4)
    const score1 = Math.abs(nx * t1.x + nz * t1.z) - 0.08 * Math.abs(c1 - currPhi0) + splayBonus1;
    const score2 = Math.abs(nx * t2.x + nz * t2.z) - 0.08 * Math.abs(c2 - currPhi0) + splayBonus2;

    targetPhi0 = score1 >= score2 ? c1 : c2;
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

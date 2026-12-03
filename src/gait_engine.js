// ============================================================================
// SPImulaDOR — Full GaitController, Odometry & Ground-Truth Slip Auditor
// Mirrors SPInal-cDOR/src/gait_controller.cpp (50 Hz / 20 ms tick) + Para-RAID
// ============================================================================

import {
  K_PI,
  DEG2RAD,
  RAD2DEG,
  KINEMATICS_CONSTANTS,
  DEFAULT_CHASSIS,
  GAIT_TYPES,
  GAIT_PRESETS,
  POSE_PRESETS,
  GAIT_LIMITS,
  IK_STATUS,
  buildLegConfigs,
  clamp,
  smoothstep01,
  swingLiftTrapezoid,
  swingSweepHermite,
  swingLiftSin2,
  forwardKinematicsLeg,
  legToBody,
  bodyToLeg,
  getNeutralFootBody,
  getTangentVector,
  solvePlanarIK,
  inverseKinematicsLeg,
  emulateHardwareServos,
  computeLegJacobian,
  solveLegSteerAndSweep,
  solveLeastSquaresBodyTwist,
} from './kinematics.js';

export const MOTION_MODE = {
  IDLE: 'IDLE',
  TWIST: 'TWIST',
  GOTO_DELTA: 'GOTO_DELTA',
  DIRECT_LEGS: 'DIRECT_LEGS',
  POSE_ANGLES: 'POSE_ANGLES',
  STOPPING: 'STOPPING',
};

export const DIRECT_LEG_MODE = {
  POS_OFFSET: 0,
  VEL_VECTOR: 1,
};

function moveTowards(current, target, maxDelta) {
  if (target > current + maxDelta) return current + maxDelta;
  if (target < current - maxDelta) return current - maxDelta;
  return target;
}

export class SpidorSimulatorEngine {
  constructor() {
    this.chassisParams = {
      hipOffsetX: DEFAULT_CHASSIS.hipOffsetX,
      hipOffsetZ: DEFAULT_CHASSIS.hipOffsetZ,
      bodyThicknessY: DEFAULT_CHASSIS.bodyThicknessY,
      // Toggle whether velocity decomposition eq. (4.3) uses visual hip offsets or firmware's 0,0 hip offsets
      firmwareZeroHipInMath: false,
    };

    this.legs = buildLegConfigs(this.chassisParams.hipOffsetX, this.chassisParams.hipOffsetZ);
    this.mathLegs = buildLegConfigs(this.chassisParams.hipOffsetX, this.chassisParams.hipOffsetZ);

    // Ablation / Research switches so the user can test every formula from the article!
    this.ablations = {
      chordCompensation: true,     // eq. (5.9) 1 / cos(phi_ход)
      trapezoidSwing: true,        // eq. (5.6) 3-phase trapezoid vs legacy sin^2(pi*u)
      adaptiveSteering: true,      // eq. (5.3)-(5.4) adaptive phi_0 vs fixed phi_0 = 0
      splayPreference: true,       // eq. (5.4) eta = 0.05 front/rear splay
      workspaceScaling: true,      // eq. (5.10) unified lambda scaling
      comShiftEnabled: true,       // eq. (5.11) lateral CoM shift inside support triangle
      continuousStanceInteg: true, // eq. (5.8) -v_tau*dt/R_ст integration vs algebraic (1-2u)*dPhi
      velocitySmoothing: true,     // accel ramp 300 mm/s^2, 3.0 rad/s^2
      hardwareServoClamp: true,    // servo [45..135] deg & 1-us PWM quantization
    };

    // Motion & Gait state
    this.mode = MOTION_MODE.IDLE;
    this.gaitKey = 'walk';
    this.gaitType = GAIT_TYPES.WALK;
    this.cycleMs = GAIT_PRESETS.walk.cycleMs;
    this.swingRatio = GAIT_PRESETS.walk.swingRatio;
    this.liftHeightMm = GAIT_PRESETS.walk.liftMm;
    this.comShiftMm = GAIT_PRESETS.walk.comShiftMm;
    this.legPhaseOffsets = { ...GAIT_PRESETS.walk.offsets };

    this.phase = 0.0;
    this.simTimeS = 0.0;
    this.tickCount = 0;
    this.lambda = 1.0;
    this.workspaceClamped = false;

    this.targetTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };
    this.currentTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };
    this.effectiveTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };

    // 6-DOF Body Pose (dx, dy, dz in mm; roll, pitch, yaw in rad)
    this.bodyPose = { dx: 0.0, dy: 0.0, dz: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0 };

    // GOTO_DELTA state
    this.gotoState = { remDxMm: 0.0, remDzMm: 0.0, remDpsiRad: 0.0, maxVMms: 80.0, targetWorld: null };

    // Hybrid / Incompatible vector test state (Theorem 1 & Prop. 2)
    this.directLegMask = 0x0F;
    this.directMode = DIRECT_LEG_MODE.VEL_VECTOR;
    this.directVectors = [
      { x: 0, y: 0, z: 60 },
      { x: 0, y: 0, z: 60 },
      { x: 0, y: 0, z: 60 },
      { x: 0, y: 0, z: 60 },
    ];
    this.incompatibleTestActive = false;
    this.lsqResult = null;

    // World pose in Right-Handed Floor Frame O:
    // +X = right (at heading=0), +Y = up, +Z = forward (at heading=0), psi > 0 = CCW turn left (from +Z toward -X)
    this.worldPose = {
      x: 0.0,   // mm
      y: -KINEMATICS_CONSTANTS.HOME_Y, // 80 mm body center height above y_floor = 0
      z: 0.0,   // mm
      psi: 0.0, // rad (+CCW around +Y)
    };
    this.bodyTrail = [{ x: 0, z: 0 }];

    // Per-leg internal state & telemetry
    this.steerState = [];
    this.legTelemetry = [];
    this.history = {
      maxPoints: 220,
      t: [],
      phiDeg: [[], [], [], []],
      alphaDeg: [[], [], [], []],
      betaDeg: [[], [], [], []],
      detJ: [[], [], [], []],
      slipMm: [[], [], [], []],
      liftMm: [[], [], [], []],
      lambda: [],
    };

    this._initLegStates();
    this.applyStaticPose();
  }

  _initLegStates() {
    this.steerState = this.legs.map(() => ({
      prevPhi0: 0.0,
      currPhi0: 0.0,
      targetPhi0: 0.0,
      swingStartPhi: 0.0,
      lastPhiCmd: 0.0,
      inSwing: false,
      anchorWorld: null, // World (x, y, z) where the foot touched down at start of stance!
      footTrail: [],
    }));

    this.legTelemetry = this.legs.map((cfg) => ({
      index: cfg.index,
      code: cfg.code,
      ruCode: cfg.ruCode,
      color: cfg.color,
      inSwing: false,
      legPhase: 0,
      uSubPhase: 0,
      commandedAngles: { phi: 0, alpha: 0, beta: 0 },
      actualAngles: { phi: 0, alpha: 0, beta: 0 },
      servoDeg: { phi: 90, alpha: 96, beta: 158 },
      pulseUs: { phi: 1445, alpha: 1500, beta: 2100 },
      clampedFlags: { phi: false, alpha: false, beta: false },
      ikStatus: IK_STATUS.OK,
      currPhi0: 0,
      targetPhi0: 0,
      signedDeltaPhi: 0,
      effDeltaPhi: 0,
      rCmd: KINEMATICS_CONSTANTS.HOME_R,
      yCmd: KINEMATICS_CONSTANTS.HOME_Y,
      comShiftR: 0,
      transferVelBody: { x: 0, z: 0 },
      relVelBody: { x: 0, z: 0 },
      fkLeg: null,
      jointsBody: null,
      jointsWorld: null,
      anchorWorld: null,
      slipVectorWorld: { x: 0, z: 0 },
      slipNormMm: 0,
      jacobianDet: 0,
      jacobianCond: 1,
    }));
  }

  updateChassisDimensions(hipOffsetX, hipOffsetZ, firmwareZeroHipInMath = this.chassisParams.firmwareZeroHipInMath) {
    this.chassisParams.hipOffsetX = hipOffsetX;
    this.chassisParams.hipOffsetZ = hipOffsetZ;
    this.chassisParams.firmwareZeroHipInMath = firmwareZeroHipInMath;

    this.legs = buildLegConfigs(hipOffsetX, hipOffsetZ);
    const mathHx = firmwareZeroHipInMath ? 0.0 : hipOffsetX;
    const mathHz = firmwareZeroHipInMath ? 0.0 : hipOffsetZ;
    this.mathLegs = buildLegConfigs(mathHx, mathHz);

    // Re-anchor stance feet cleanly to avoid false jump slip when resizing chassis
    for (const s of this.steerState) {
      s.anchorWorld = null;
    }
    if (this.mode === MOTION_MODE.IDLE) {
      this.applyStaticPose();
    } else {
      this._refreshAllKinematicsOnly();
    }
  }

  setGaitPreset(gaitKey) {
    const preset = GAIT_PRESETS[gaitKey] || GAIT_PRESETS.walk;
    this.gaitKey = gaitKey in GAIT_PRESETS ? gaitKey : 'walk';
    this.gaitType = preset.id;
    this.cycleMs = preset.cycleMs;
    this.swingRatio = preset.swingRatio;
    this.liftHeightMm = preset.liftMm;
    this.comShiftMm = preset.comShiftMm;
    this.legPhaseOffsets = { ...preset.offsets };
  }

  setGaitParams({ typeKey, cycleMs, liftMm, comShiftMm }) {
    if (typeKey && GAIT_PRESETS[typeKey]) {
      const preset = GAIT_PRESETS[typeKey];
      this.gaitKey = typeKey;
      this.gaitType = preset.id;
      this.swingRatio = preset.swingRatio;
      this.legPhaseOffsets = { ...preset.offsets };
    }
    if (cycleMs !== undefined) this.cycleMs = clamp(cycleMs, 300, 5000);
    if (liftMm !== undefined) this.liftHeightMm = clamp(liftMm, 5, 65);
    if (comShiftMm !== undefined) this.comShiftMm = clamp(comShiftMm, 0, 30);
  }

  setTwist(vx, vz, omega) {
    this.incompatibleTestActive = false;
    this.targetTwist.vx = clamp(vx, -GAIT_LIMITS.MAX_VX_MMS, GAIT_LIMITS.MAX_VX_MMS);
    this.targetTwist.vz = clamp(vz, -GAIT_LIMITS.MAX_VZ_MMS, GAIT_LIMITS.MAX_VZ_MMS);
    this.targetTwist.omega = clamp(omega, -GAIT_LIMITS.MAX_OMEGA_RADS, GAIT_LIMITS.MAX_OMEGA_RADS);

    const nonZero =
      Math.abs(this.targetTwist.vx) > 0.5 ||
      Math.abs(this.targetTwist.vz) > 0.5 ||
      Math.abs(this.targetTwist.omega) > 1e-3;

    if (nonZero) {
      this.mode = MOTION_MODE.TWIST;
    } else if (this.mode === MOTION_MODE.TWIST || this.mode === MOTION_MODE.GOTO_DELTA) {
      this.mode = MOTION_MODE.STOPPING;
    }
  }

  setGotoDelta(dxMm, dzMm, dpsiRad, maxVMms = 80.0) {
    this.incompatibleTestActive = false;
    this.gotoState.remDxMm = dxMm;
    this.gotoState.remDzMm = dzMm;
    this.gotoState.remDpsiRad = dpsiRad;
    this.gotoState.maxVMms = clamp(maxVMms, 15.0, GAIT_LIMITS.MAX_VZ_MMS);

    // Compute target marker in World Frame for 3D visualization
    const c = Math.cos(this.worldPose.psi);
    const s = Math.sin(this.worldPose.psi);
    // In RH basis (e_x, e_z, e_y) with +psi CCW from +X toward +Z:
    // e_x(psi) = (cos psi, 0, sin psi),  e_z(psi) = (-sin psi, 0, cos psi)
    const worldX = this.worldPose.x + dxMm * c - dzMm * s;
    const worldZ = this.worldPose.z + dxMm * s + dzMm * c;
    this.gotoState.targetWorld = {
      x: worldX,
      z: worldZ,
      psi: this.worldPose.psi + dpsiRad,
    };

    this.mode = MOTION_MODE.GOTO_DELTA;
  }

  setBodyPose(pose) {
    this.bodyPose.dx = clamp(pose.dx ?? this.bodyPose.dx, -25.0, 25.0);
    this.bodyPose.dy = clamp(pose.dy ?? this.bodyPose.dy, -30.0, 30.0);
    this.bodyPose.dz = clamp(pose.dz ?? this.bodyPose.dz, -25.0, 25.0);
    this.bodyPose.roll = clamp(pose.roll ?? this.bodyPose.roll, -0.35, 0.35);
    this.bodyPose.pitch = clamp(pose.pitch ?? this.bodyPose.pitch, -0.35, 0.35);
    this.bodyPose.yaw = clamp(pose.yaw ?? this.bodyPose.yaw, -0.35, 0.35);

    if (this.mode === MOTION_MODE.IDLE) {
      this.applyStaticPose();
    }
  }

  applyPosePresetAngles(presetKey) {
    const arr = POSE_PRESETS[presetKey];
    if (!arr) return;
    this.incompatibleTestActive = false;
    this.mode = MOTION_MODE.POSE_ANGLES;
    this.targetTwist = { vx: 0, vz: 0, omega: 0 };
    this.currentTwist = { vx: 0, vz: 0, omega: 0 };
    this.effectiveTwist = { vx: 0, vz: 0, omega: 0 };

    for (let leg = 0; leg < 4; leg++) {
      const cmd = {
        phi: arr[leg * 3 + 0] * DEG2RAD,
        alpha: arr[leg * 3 + 1] * DEG2RAD,
        beta: arr[leg * 3 + 2] * DEG2RAD,
      };
      this.steerState[leg].inSwing = false;
      this.steerState[leg].anchorWorld = null;
      this._commitLegAngles(leg, cmd, IK_STATUS.OK);
    }
    this._autoGroundHeightFromStance();
    this._refreshWorldPositionsAndSlip();
  }

  // Theorem 1 & Proposition 2 Demo Mode: feed arbitrary independent foot relative velocity vectors v_i^{(k)}!
  setIncompatibleFootVectors(vectorsBodyRelMms) {
    // vectorsBodyRelMms: array of 4 { vx, vz } relative foot velocities in body frame
    this.incompatibleTestActive = true;
    this.mode = MOTION_MODE.DIRECT_LEGS;
    this.directLegMask = 0x0F;
    this.directMode = DIRECT_LEG_MODE.VEL_VECTOR;
    for (let i = 0; i < 4; i++) {
      // Transfer velocity w_i = -v_i^{(k)}
      this.directVectors[i] = {
        x: -(vectorsBodyRelMms[i]?.vx ?? 0),
        y: 0,
        z: -(vectorsBodyRelMms[i]?.vz ?? 0),
      };
      this.steerState[i].anchorWorld = null;
    }
  }

  stop(immediate = false) {
    this.targetTwist = { vx: 0, vz: 0, omega: 0 };
    this.gotoState.remDxMm = 0;
    this.gotoState.remDzMm = 0;
    this.gotoState.remDpsiRad = 0;
    this.gotoState.targetWorld = null;

    if (immediate || this.mode === MOTION_MODE.DIRECT_LEGS || this.mode === MOTION_MODE.POSE_ANGLES || this.mode === MOTION_MODE.IDLE) {
      this.incompatibleTestActive = false;
      this.currentTwist = { vx: 0, vz: 0, omega: 0 };
      this.effectiveTwist = { vx: 0, vz: 0, omega: 0 };
      this.mode = MOTION_MODE.IDLE;
      this.workspaceClamped = false;
      this.lambda = 1.0;
      for (const s of this.steerState) {
        s.inSwing = false;
        s.lastPhiCmd = s.currPhi0;
        s.anchorWorld = null;
      }
      this.applyStaticPose();
    } else {
      this.mode = MOTION_MODE.STOPPING;
    }
  }

  resetWorldAndHome() {
    this.incompatibleTestActive = false;
    this.lsqResult = null;
    this.targetTwist = { vx: 0, vz: 0, omega: 0 };
    this.currentTwist = { vx: 0, vz: 0, omega: 0 };
    this.effectiveTwist = { vx: 0, vz: 0, omega: 0 };
    this.bodyPose = { dx: 0, dy: 0, dz: 0, roll: 0, pitch: 0, yaw: 0 };
    this.gotoState = { remDxMm: 0, remDzMm: 0, remDpsiRad: 0, maxVMms: 80, targetWorld: null };
    this.phase = 0.0;
    this.simTimeS = 0.0;
    this.tickCount = 0;
    this.lambda = 1.0;
    this.workspaceClamped = false;
    this.mode = MOTION_MODE.IDLE;

    this.worldPose = {
      x: 0.0,
      y: -KINEMATICS_CONSTANTS.HOME_Y,
      z: 0.0,
      psi: 0.0,
    };
    this.bodyTrail = [{ x: 0, z: 0 }];

    this.history.t = [];
    for (let i = 0; i < 4; i++) {
      this.history.phiDeg[i] = [];
      this.history.alphaDeg[i] = [];
      this.history.betaDeg[i] = [];
      this.history.detJ[i] = [];
      this.history.slipMm[i] = [];
      this.history.liftMm[i] = [];
    }
    this.history.lambda = [];

    this._initLegStates();
    this.applyStaticPose();
  }

  // Transform a point in Body Frame K (with visual 6-DOF bodyPose visualization) to World Frame O
  // Right-handed basis (e_x, e_z, e_y): e_x x e_z = e_y.
  // Rotation by +psi around +e_y maps:
  //   e_x ->  cos(psi)*i_x + sin(psi)*i_z
  //   e_z -> -sin(psi)*i_x + cos(psi)*i_z
  // Check: at r_body = (0, 0, z) and dpsi > 0, dx_world = -z * dpsi < 0 (turns left toward -X!).
  // Matches eq. (2.1): omega x r = (-omega * z) e_x + (omega * x) e_z!
  bodyToWorldPoint(ptBody) {
    // Include body 6-DOF visual orientation & translation relative to world stance frame
    const { dx, dy, dz, roll, pitch, yaw } = this.bodyPose;

    // Rotate body local point by small roll (around Z), pitch (around X), yaw (around Y)
    // Wait: in GaitController, legs are commanded in opposite direction (-dx, -dy, -dz, -roll, -pitch, -yaw)
    // so that planted feet stay fixed on the floor while the chassis shifts/tilts by (+dx, +dy, +dz, +roll, +pitch, +yaw)!
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);

    // Apply pitch (about +X: z -> z*cp - y*sp? Let's check eq. 736 of article!)
    // In article eq. (736):
    // y_{n,i} = (y_{k,i} - dy)*cos(gamma)*cos(theta) - (x_{k,i} - dx)*sin(gamma) + (z_{k,i} - dz)*sin(theta)
    // phi_{kom,i} = phi_i - psi_k.
    // For a foot at (x_i, HOME_Y, z_i) to remain at y_world = 0 when body tilts by (gamma, theta, psi_k) and shifts by (dx, dy, dz):
    // Let's make sure the chassis transform is the exact rigid inverse of eq. (736) so static 6-DOF pose keeps feet glued to y_world = 0!
    // In eq. (736): foot_y_in_tilted_body = (HOME_Y - dy)*cr*cp - (x - dx)*sr + (z - dz)*sp.
    // Therefore, a point p_tilted in the tilted chassis maps to the un-tilted stance frame via:
    //   y_stance = dy + p_tilted.y * cr * cp + p_tilted.x * sr - p_tilted.z * sp (to first/exact order).
    // Let's use the exact 3D orthogonal rotation matrix R_pose = R_y(yaw) * R_z(roll) * R_x(-pitch):
    // Let's check R_z(roll) in (x, y, z): if roll > 0 lifts left/lowers right or lifts right:
    // In eq. (736), when roll (gamma) > 0 and x > 0 (right side), y_{n,i} decreases (becomes more negative, e.g. -80 - x*sin(gamma) = -90 mm),
    // meaning the right leg extends DOWNWARD, so the right side of the chassis goes UP!
    // Let's verify: right side (x > 0) going UP means y_chassis(x) = y_0 + x * sin(gamma).
    // And for pitch (theta) > 0 and z > 0 (front), y_{n,i} increases (-80 + z*sin(theta) = -70 mm),
    // meaning the front leg retracts UPWARD, so the front nose of the chassis pitches DOWN (or rear goes up): y_chassis(z) = y_0 - z * sin(theta).
    // And for yaw (psi_k) > 0: phi_{kom,i} = phi_i - psi_k. For right leg, z_k = R*sin(phi), so decreasing phi moves foot backward (-z), meaning chassis yaws +CCW!
    // Let's construct the exact orthogonal 3D rotation R_pose matching all three signs!
    //   1) Roll gamma around +Z (right-hand rule x -> y: x'=x*cr - y*sr, y'=x*sr + y*cr => at y=0, y' = +x*sr! Exact match!)
    //   2) Pitch theta around +X (right-hand rule y -> z: y'=y*cp - z*sp, z'=y*sp + z*cp => wait: around +X in RH (e_x, e_z, e_y), e_z x e_y = -e_x, so e_y x e_z = +e_x. At y=0, y' = -z*sp! Exact match!)
    //   3) Yaw psi_k around +Y (CCW: x'=x*cy - z*sy, z'=x*sy + z*cy! Exact match!)

    // Step 1: Roll around Z
    const x1 = ptBody.x * cr - ptBody.y * sr;
    const y1 = ptBody.x * sr + ptBody.y * cr;
    const z1 = ptBody.z;

    // Step 2: Pitch around X
    const x2 = x1;
    const y2 = y1 * cp - z1 * sp;
    const z2 = y1 * sp + z1 * cp;

    // Step 3: Yaw around Y (+CCW) + bodyPose translation (dx, dy, dz)
    const xStance = dx + (x2 * cy - z2 * sy);
    const yStance = dy + y2;
    const zStance = dz + (x2 * sy + z2 * cy);

    // Step 4: Transform from Robot Stance Frame to World Floor Frame O using worldPose (x, y, z, psi)
    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);

    return {
      x: this.worldPose.x + (xStance * cPsi - zStance * sPsi),
      y: this.worldPose.y + yStance,
      z: this.worldPose.z + (xStance * sPsi + zStance * cPsi),
    };
  }

  // Transform a 2D horizontal vector (vx, vz) in Robot Stance Frame to World Frame O
  bodyVecToWorld(vx, vz) {
    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    return {
      x: vx * cPsi - vz * sPsi,
      z: vx * sPsi + vz * cPsi,
    };
  }

  applyStaticPose() {
    const { dx, dy, dz, roll, pitch, yaw } = this.bodyPose;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);

    this.worldPose.y = -KINEMATICS_CONSTANTS.HOME_Y;

    for (let leg = 0; leg < 4; leg++) {
      const mathCfg = this.mathLegs[leg];
      const currPhi0 = this.steerState[leg].currPhi0;
      const neutral = getNeutralFootBody(mathCfg, currPhi0);

      const px = neutral.x - dx;
      const py = KINEMATICS_CONSTANTS.HOME_Y - dy;
      const pz = neutral.z - dz;

      const yRot = py * cr * cp - px * sr + pz * sp;
      const rHoriz = clamp(Math.hypot(px, pz) - 0.0, KINEMATICS_CONSTANTS.R_MIN, KINEMATICS_CONSTANTS.R_MAX);
      // Note: when mathCfg.hipX != 0, distance from hip (hipX, hipZ) to (bx - dx, bz - dz):
      const hx = px - mathCfg.hipX;
      const hz = pz - mathCfg.hipZ;
      const rFromHip = clamp(Math.hypot(hx, hz), KINEMATICS_CONSTANTS.R_MIN, KINEMATICS_CONSTANTS.R_MAX);
      const phiFromHip = Math.atan2(hz, mathCfg.s * hx);

      const yClamped = clamp(yRot, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX);
      const planar = solvePlanarIK(rFromHip - KINEMATICS_CONSTANTS.L0, yClamped);

      const cmdPhi = (mathCfg.hipX === 0 && mathCfg.hipZ === 0)
        ? (currPhi0 - yaw)
        : (phiFromHip - yaw);

      this.steerState[leg].inSwing = false;
      this.legTelemetry[leg].rCmd = rFromHip;
      this.legTelemetry[leg].yCmd = yClamped;
      this._commitLegAngles(leg, { phi: cmdPhi, alpha: planar.alpha, beta: planar.beta }, planar.status);
    }

    this._refreshWorldPositionsAndSlip();
  }

  // Advance simulation by one discrete 20 ms firmware tick (50 Hz), exactly as on Arduino Uno!
  stepTick(dt = GAIT_LIMITS.SUBOPERATION_TICK_S) {
    this.simTimeS += dt;
    this.tickCount += 1;

    if (this.mode === MOTION_MODE.IDLE || this.mode === MOTION_MODE.POSE_ANGLES) {
      this._recordHistory();
      return;
    }

    if (this.mode === MOTION_MODE.DIRECT_LEGS) {
      this._executeDirectLegsStep(dt);
      this._recordHistory();
      return;
    }

    if (this.mode === MOTION_MODE.GOTO_DELTA) {
      this._updateGotoController();
    }

    this._stepVelocityRamp(dt);
    this._executePhiDominantStep(dt);
    this._recordHistory();
  }

  _stepVelocityRamp(dt) {
    if (!this.ablations.velocitySmoothing) {
      this.currentTwist = { ...this.targetTwist };
      return;
    }
    const maxLinStep = GAIT_LIMITS.ACCEL_MMS2 * dt;
    const maxAngStep = GAIT_LIMITS.ANG_ACCEL_RADS2 * dt;
    this.currentTwist.vx = moveTowards(this.currentTwist.vx, this.targetTwist.vx, maxLinStep);
    this.currentTwist.vz = moveTowards(this.currentTwist.vz, this.targetTwist.vz, maxLinStep);
    this.currentTwist.omega = moveTowards(this.currentTwist.omega, this.targetTwist.omega, maxAngStep);
  }

  _updateGotoController() {
    const { remDxMm, remDzMm, remDpsiRad, maxVMms } = this.gotoState;
    const distErr = Math.hypot(remDxMm, remDzMm);
    const angErr = Math.abs(remDpsiRad);

    if (distErr < 5.0 && angErr < 0.03) {
      this.gotoState.remDxMm = 0;
      this.gotoState.remDzMm = 0;
      this.gotoState.remDpsiRad = 0;
      this.targetTwist = { vx: 0, vz: 0, omega: 0 };
      this.mode = MOTION_MODE.STOPPING;
      return;
    }

    const KP_LIN = 1.8;
    const KP_ANG = 2.0;
    let vx = KP_LIN * remDxMm;
    let vz = KP_LIN * remDzMm;
    const vNorm = Math.hypot(vx, vz);
    if (vNorm > maxVMms && vNorm > 1e-3) {
      const scale = maxVMms / vNorm;
      vx *= scale;
      vz *= scale;
    }
    const omega = clamp(KP_ANG * remDpsiRad, -GAIT_LIMITS.MAX_OMEGA_RADS, GAIT_LIMITS.MAX_OMEGA_RADS);
    this.targetTwist = { vx, vz, omega };
  }

  _executePhiDominantStep(dt) {
    const cycleSec = this.cycleMs * 0.001;
    const stanceSec = (1.0 - this.swingRatio) * cycleSec;

    this.phase = (this.phase + dt / cycleSec) % 1.0;

    const signedDeltaPhi = [0, 0, 0, 0];
    const targetPhi0 = [0, 0, 0, 0];
    const wxArr = [0, 0, 0, 0];
    const wzArr = [0, 0, 0, 0];
    let lambda = 1.0;

    for (let leg = 0; leg < 4; leg++) {
      const mathCfg = this.mathLegs[leg];
      const currPhi0 = this.steerState[leg].currPhi0;
      const neutral = getNeutralFootBody(mathCfg, currPhi0);

      // eq. (5.2): transfer velocity w_i = -v_i^{(k)}
      const wx = this.currentTwist.vx - this.currentTwist.omega * neutral.z;
      const wz = this.currentTwist.vz + this.currentTwist.omega * neutral.x;
      wxArr[leg] = wx;
      wzArr[leg] = wz;

      if (
        this.mode === MOTION_MODE.STOPPING &&
        Math.abs(this.currentTwist.vx) < 1.0 &&
        Math.abs(this.currentTwist.vz) < 1.0 &&
        Math.abs(this.currentTwist.omega) < 0.01
      ) {
        targetPhi0[leg] = 0.0;
        signedDeltaPhi[leg] = 0.0;
      } else {
        const res = solveLegSteerAndSweep(mathCfg, wx, wz, currPhi0, stanceSec, {
          enableSteering: this.ablations.adaptiveSteering,
          enableSplay: this.ablations.splayPreference,
        });
        targetPhi0[leg] = res.targetPhi0;
        signedDeltaPhi[leg] = res.signedDeltaPhi;
      }

      this.steerState[leg].targetPhi0 = targetPhi0[leg];

      // eq. (5.10): unified workspace scaling lambda
      if (this.ablations.workspaceScaling) {
        const amp = Math.abs(signedDeltaPhi[leg]);
        if (amp > 1e-4) {
          if (amp * lambda > GAIT_LIMITS.MAX_DELTA_PHI_RAD) {
            lambda = GAIT_LIMITS.MAX_DELTA_PHI_RAD / amp;
          }
          const center = targetPhi0[leg];
          const roomHi = mathCfg.phiMaxRad - center;
          const roomLo = center - mathCfg.phiMinRad;
          const room = Math.max(0.0, Math.min(roomHi, roomLo));
          if (amp * lambda > room) {
            lambda = room / amp;
          }
        }
      }
    }

    this.lambda = lambda;
    this.workspaceClamped = lambda < 0.99;

    // eq. (5.11): Dynamic CoM lateral shift inside support triangle (for r < 0.40)
    const comShiftR = [0, 0, 0, 0];
    let bodyShiftX = 0.0;
    if (this.ablations.comShiftEnabled && this.swingRatio < 0.40 && this.comShiftMm > 0.1) {
      for (let sLeg = 0; sLeg < 4; sLeg++) {
        const lp = (this.phase + this.legPhaseOffsets[sLeg]) % 1.0;
        if (lp < this.swingRatio) {
          const u = lp / this.swingRatio;
          const shift = this.comShiftMm * Math.sin(u * K_PI);
          const swingIsRight = this.legs[sLeg].isRight;
          // Extending legs on swing side (+shift) and retracting on opposite side (-shift)
          // pushes the physical chassis AWAY from the lifted leg (by -s_j * shift along X)!
          bodyShiftX = swingIsRight ? -shift : +shift;
          for (let k = 0; k < 4; k++) {
            comShiftR[k] += this.legs[k].isRight === swingIsRight ? shift : -shift;
          }
          break;
        }
      }
    }

    // Advance World Odometry BEFORE computing world foot positions on this tick!
    // Wait: in continuous physical motion, during dt the body moves by effTwist * dt while the stance legs sweep backward by -v_tau * dt / R_ст!
    const effVx = this.currentTwist.vx * lambda;
    const effVz = this.currentTwist.vz * lambda;
    const effOmega = this.currentTwist.omega * lambda;
    this.effectiveTwist = { vx: effVx, vz: effVz, omega: effOmega };

    const stepDx = effVx * dt;
    const stepDz = effVz * dt;
    const stepDpsi = effOmega * dt;

    // Midpoint RK2 integration in world frame (matches Para-RAID state.py!)
    const midPsi = this.worldPose.psi + 0.5 * stepDpsi;
    const cMid = Math.cos(midPsi);
    const sMid = Math.sin(midPsi);
    this._baseWorldX = (this._baseWorldX ?? this.worldPose.x) + (stepDx * cMid - stepDz * sMid);
    this._baseWorldZ = (this._baseWorldZ ?? this.worldPose.z) + (stepDx * sMid + stepDz * cMid);
    this.worldPose.psi += stepDpsi;

    // Apply physical CoM lateral shift to world body coordinates so planted feet stay stationary on the floor!
    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    this.worldPose.x = this._baseWorldX + bodyShiftX * cPsi;
    this.worldPose.z = this._baseWorldZ + bodyShiftX * sPsi;
    this.worldPose.y = -KINEMATICS_CONSTANTS.HOME_Y;

    if (this.tickCount % 3 === 0) {
      const last = this.bodyTrail[this.bodyTrail.length - 1];
      if (!last || Math.hypot(this.worldPose.x - last.x, this.worldPose.z - last.z) > 3.0) {
        this.bodyTrail.push({ x: this.worldPose.x, z: this.worldPose.z });
        if (this.bodyTrail.length > 600) this.bodyTrail.shift();
      }
    }

    const { dx, dy, dz, roll, pitch, yaw } = this.bodyPose;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);

    let anyReorienting = false;

    for (let leg = 0; leg < 4; leg++) {
      const cfg = this.legs[leg];
      const mathCfg = this.mathLegs[leg];
      const st = this.steerState[leg];
      const legPhase = (this.phase + this.legPhaseOffsets[leg]) % 1.0;
      const effDelta = signedDeltaPhi[leg] * lambda;

      let phiCmd = 0.0;
      let rCmd = KINEMATICS_CONSTANTS.HOME_R + comShiftR[leg];
      let yCmd = KINEMATICS_CONSTANTS.HOME_Y - dy;
      let uSub = 0.0;

      if (legPhase < this.swingRatio) {
        // SWING PHASE
        if (!st.inSwing) {
          st.inSwing = true;
          st.prevPhi0 = st.currPhi0;
          st.swingStartPhi = st.lastPhiCmd;
          st.anchorWorld = null;
        }
        const u = legPhase / this.swingRatio;
        uSub = u;

        const liftFactor = this.ablations.trapezoidSwing ? swingLiftTrapezoid(u) : swingLiftSin2(u);
        const hPhi = this.ablations.trapezoidSwing ? swingSweepHermite(u) : smoothstep01(u);

        st.currPhi0 = st.prevPhi0 + hPhi * (st.targetPhi0 - st.prevPhi0);
        const swingEndPhi = st.targetPhi0 + effDelta;
        phiCmd = st.swingStartPhi + hPhi * (swingEndPhi - st.swingStartPhi);
        phiCmd = clamp(phiCmd, cfg.phiMinRad, cfg.phiMaxRad);

        yCmd += this.liftHeightMm * liftFactor;
        rCmd += KINEMATICS_CONSTANTS.SWING_RADIAL_CLEARANCE * liftFactor;
      } else {
        // STANCE PHASE
        const justLanded = st.inSwing;
        if (st.inSwing) {
          st.inSwing = false;
          st.currPhi0 = st.targetPhi0;
        }
        const u = (legPhase - this.swingRatio) / (1.0 - this.swingRatio);
        uSub = u;

        if (this.ablations.continuousStanceInteg) {
          const tau = getTangentVector(mathCfg, st.currPhi0);
          const vTangStance = (wxArr[leg] * tau.x + wzArr[leg] * tau.z) * lambda;
          phiCmd = st.lastPhiCmd - (vTangStance * dt) / KINEMATICS_CONSTANTS.HOME_R;
        } else {
          phiCmd = st.currPhi0 + (1.0 - 2.0 * u) * effDelta;
        }
        phiCmd = clamp(phiCmd, cfg.phiMinRad, cfg.phiMaxRad);

        if (justLanded) {
          // Will lock anchorWorld right after FK computation below
          st._needsAnchorLock = true;
        }
      }

      st.lastPhiCmd = phiCmd;

      // eq. (5.7) & (5.9): Radial chord straightening 1 / cos(phi - phi0)
      if (this.ablations.chordCompensation) {
        const sweepOffset = phiCmd - st.currPhi0;
        const cosSweep = Math.cos(sweepOffset);
        if (cosSweep > 0.7) {
          rCmd = rCmd / cosSweep;
        }
      }

      if (Math.abs(st.currPhi0 - st.targetPhi0) > 0.02) {
        anyReorienting = true;
      }

      // 6-DOF body pose compensation eq. (736)
      const footNeutral = getNeutralFootBody(mathCfg, phiCmd);
      yCmd = yCmd * cr * cp - (footNeutral.x - dx) * sr + (footNeutral.z - dz) * sp;

      rCmd = clamp(rCmd, KINEMATICS_CONSTANTS.R_MIN, KINEMATICS_CONSTANTS.R_MAX);
      yCmd = clamp(yCmd, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX);

      const planar = solvePlanarIK(rCmd - KINEMATICS_CONSTANTS.L0, yCmd);

      const tel = this.legTelemetry[leg];
      tel.inSwing = st.inSwing;
      tel.legPhase = legPhase;
      tel.uSubPhase = uSub;
      tel.currPhi0 = st.currPhi0;
      tel.targetPhi0 = st.targetPhi0;
      tel.signedDeltaPhi = signedDeltaPhi[leg];
      tel.effDeltaPhi = effDelta;
      tel.rCmd = rCmd;
      tel.yCmd = yCmd;
      tel.comShiftR = comShiftR[leg];
      tel.transferVelBody = { x: wxArr[leg] * lambda, z: wzArr[leg] * lambda };
      tel.relVelBody = { x: -wxArr[leg] * lambda, z: -wzArr[leg] * lambda };

      this._commitLegAngles(
        leg,
        { phi: phiCmd - yaw, alpha: planar.alpha, beta: planar.beta },
        planar.status
      );
    }

    // Update GOTO_DELTA remaining error in robot body frame
    if (this.mode === MOTION_MODE.GOTO_DELTA) {
      const nx = this.gotoState.remDxMm - stepDx;
      const nz = this.gotoState.remDzMm - stepDz;
      const c = Math.cos(stepDpsi);
      const s = Math.sin(stepDpsi);
      // Note: in RH basis where +dpsi turns left (+CCW), rotating vector into new body frame:
      this.gotoState.remDxMm = nx * c + nz * s;
      this.gotoState.remDzMm = -nx * s + nz * c;
      this.gotoState.remDpsiRad -= stepDpsi;
    }

    // Compute LSQ residual check (in normal TWIST mode with coherent hip offsets, residual == 0!)
    this._computeStanceCompatibilityReport();
    this._refreshWorldPositionsAndSlip();

    // Check graceful STOPPING completion
    if (
      this.mode === MOTION_MODE.STOPPING &&
      !anyReorienting &&
      Math.abs(this.currentTwist.vx) < 0.5 &&
      Math.abs(this.currentTwist.vz) < 0.5 &&
      Math.abs(this.currentTwist.omega) < 0.005
    ) {
      const allZero = this.steerState.every((s) => Math.abs(s.currPhi0) <= 0.02);
      if (allZero) {
        this.currentTwist = { vx: 0, vz: 0, omega: 0 };
        this.effectiveTwist = { vx: 0, vz: 0, omega: 0 };
        this.mode = MOTION_MODE.IDLE;
        this.workspaceClamped = false;
        this.lambda = 1.0;
        for (const s of this.steerState) {
          s.currPhi0 = 0.0;
          s.swingStartPhi = 0.0;
          s.lastPhiCmd = 0.0;
          s.inSwing = false;
          s.anchorWorld = null;
        }
        this._baseWorldX = this.worldPose.x;
        this._baseWorldZ = this.worldPose.z;
        this.applyStaticPose();
      }
    }
  }

  // Execute Direct / Incompatible Leg Vectors mode (Theorem 1 & Prop. 2 demonstration!)
  _executeDirectLegsStep(dt) {
    const cycleSec = this.cycleMs * 0.001;
    const stanceSec = (1.0 - this.swingRatio) * cycleSec;
    this.phase = (this.phase + dt / cycleSec) % 1.0;

    const stanceItems = [];

    for (let leg = 0; leg < 4; leg++) {
      const cfg = this.legs[leg];
      const st = this.steerState[leg];
      const vec = this.directVectors[leg]; // transfer velocity w_i = -v_i^{(k)}

      const res = solveLegSteerAndSweep(cfg, vec.x, vec.z, st.currPhi0, stanceSec, {
        enableSteering: this.ablations.adaptiveSteering,
        enableSplay: this.ablations.splayPreference,
      });
      const dPhi = clamp(res.signedDeltaPhi, -GAIT_LIMITS.MAX_DELTA_PHI_RAD, GAIT_LIMITS.MAX_DELTA_PHI_RAD);
      st.targetPhi0 = res.targetPhi0;

      const legPhase = (this.phase + this.legPhaseOffsets[leg]) % 1.0;
      let phiCmd = 0.0;
      let rCmd = KINEMATICS_CONSTANTS.HOME_R;
      let yCmd = KINEMATICS_CONSTANTS.HOME_Y + (vec.y || 0);
      let uSub = 0.0;

      if (legPhase < this.swingRatio) {
        if (!st.inSwing) {
          st.inSwing = true;
          st.prevPhi0 = st.currPhi0;
          st.swingStartPhi = st.lastPhiCmd;
          st.anchorWorld = null;
        }
        const u = legPhase / this.swingRatio;
        uSub = u;
        const liftFactor = this.ablations.trapezoidSwing ? swingLiftTrapezoid(u) : swingLiftSin2(u);
        const hPhi = this.ablations.trapezoidSwing ? swingSweepHermite(u) : smoothstep01(u);
        st.currPhi0 = st.prevPhi0 + hPhi * (st.targetPhi0 - st.prevPhi0);
        const endPhi = st.targetPhi0 + dPhi;
        phiCmd = clamp(st.swingStartPhi + hPhi * (endPhi - st.swingStartPhi), cfg.phiMinRad, cfg.phiMaxRad);
        yCmd += this.liftHeightMm * liftFactor;
        rCmd += KINEMATICS_CONSTANTS.SWING_RADIAL_CLEARANCE * liftFactor;
      } else {
        const justLanded = st.inSwing;
        if (st.inSwing) {
          st.inSwing = false;
          st.currPhi0 = st.targetPhi0;
        }
        const u = (legPhase - this.swingRatio) / (1.0 - this.swingRatio);
        uSub = u;
        phiCmd = clamp(st.currPhi0 + (1.0 - 2.0 * u) * dPhi, cfg.phiMinRad, cfg.phiMaxRad);
        if (justLanded) st._needsAnchorLock = true;
      }

      st.lastPhiCmd = phiCmd;
      if (this.ablations.chordCompensation) {
        const cosSweep = Math.cos(phiCmd - st.currPhi0);
        if (cosSweep > 0.7) rCmd /= cosSweep;
      }

      const planar = solvePlanarIK(rCmd - KINEMATICS_CONSTANTS.L0, clamp(yCmd, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX));

      const tel = this.legTelemetry[leg];
      tel.inSwing = st.inSwing;
      tel.legPhase = legPhase;
      tel.uSubPhase = uSub;
      tel.currPhi0 = st.currPhi0;
      tel.targetPhi0 = st.targetPhi0;
      tel.signedDeltaPhi = res.signedDeltaPhi;
      tel.effDeltaPhi = dPhi;
      tel.rCmd = rCmd;
      tel.yCmd = yCmd;
      tel.transferVelBody = { x: vec.x, z: vec.z };
      tel.relVelBody = { x: -vec.x, z: -vec.z };

      this._commitLegAngles(leg, { phi: phiCmd, alpha: planar.alpha, beta: planar.beta }, planar.status);

      if (!st.inSwing) {
        const footB = tel.jointsBody.foot;
        stanceItems.push({
          legIndex: leg,
          x: footB.x,
          z: footB.z,
          vx: -vec.x, // desired relative foot velocity v_i^{(k)}
          vz: -vec.z,
        });
      }
    }

    // Proposition 2 eq. (4.6): Least-squares body twist u* from incompatible stance foot velocities!
    const lsq = solveLeastSquaresBodyTwist(stanceItems);
    this.lsqResult = lsq;
    this.currentTwist = { vx: lsq.vx, vz: lsq.vz, omega: lsq.omega };
    this.effectiveTwist = { vx: lsq.vx, vz: lsq.vz, omega: lsq.omega };

    const stepDx = lsq.vx * dt;
    const stepDz = lsq.vz * dt;
    const stepDpsi = lsq.omega * dt;
    const midPsi = this.worldPose.psi + 0.5 * stepDpsi;
    this.worldPose.x += stepDx * Math.cos(midPsi) - stepDz * Math.sin(midPsi);
    this.worldPose.z += stepDx * Math.sin(midPsi) + stepDz * Math.cos(midPsi);
    this.worldPose.psi += stepDpsi;
    this._baseWorldX = this.worldPose.x;
    this._baseWorldZ = this.worldPose.z;

    if (this.tickCount % 3 === 0) {
      this.bodyTrail.push({ x: this.worldPose.x, z: this.worldPose.z });
      if (this.bodyTrail.length > 600) this.bodyTrail.shift();
    }

    this._refreshWorldPositionsAndSlip();
  }

  _commitLegAngles(legIndex, cmdAngles, ikStatus) {
    const cfg = this.legs[legIndex];
    const tel = this.legTelemetry[legIndex];
    tel.commandedAngles = { ...cmdAngles };
    tel.ikStatus = ikStatus;

    let actualAngles = { ...cmdAngles };
    if (this.ablations.hardwareServoClamp) {
      const hw = emulateHardwareServos(cfg, cmdAngles, true);
      actualAngles = hw.actualAngles;
      tel.servoDeg = hw.servoDeg;
      tel.pulseUs = hw.pulseUs;
      tel.clampedFlags = hw.clampedFlags;
    } else {
      const hw = emulateHardwareServos(cfg, cmdAngles, false);
      tel.servoDeg = hw.servoDeg;
      tel.pulseUs = hw.pulseUs;
      tel.clampedFlags = { phi: false, alpha: false, beta: false };
    }

    tel.actualAngles = actualAngles;

    // HONESTY GUARANTEE: Always run exact Forward Kinematics eq. (3.2) on actualAngles!
    const fkLeg = forwardKinematicsLeg(actualAngles.phi, actualAngles.alpha, actualAngles.beta);
    tel.fkLeg = fkLeg;

    tel.jointsBody = {
      hip: legToBody(cfg, fkLeg.hip),
      coxa: legToBody(cfg, fkLeg.coxa),
      knee: legToBody(cfg, fkLeg.knee),
      foot: legToBody(cfg, fkLeg.foot),
    };

    const jac = computeLegJacobian(actualAngles.phi, actualAngles.alpha, actualAngles.beta);
    tel.jacobianDet = jac.det;
    tel.jacobianCond = jac.condScore;
  }

  _autoGroundHeightFromStance() {
    let minFootY = Infinity;
    for (let leg = 0; leg < 4; leg++) {
      const fy = this.legTelemetry[leg].jointsBody.foot.y;
      if (fy < minFootY) minFootY = fy;
    }
    if (Number.isFinite(minFootY)) {
      this.worldPose.y = -minFootY;
    }
  }

  _computeStanceCompatibilityReport() {
    const stanceItems = [];
    for (let leg = 0; leg < 4; leg++) {
      const tel = this.legTelemetry[leg];
      if (!tel.inSwing && tel.jointsBody) {
        stanceItems.push({
          legIndex: leg,
          x: tel.jointsBody.foot.x,
          z: tel.jointsBody.foot.z,
          vx: tel.relVelBody.x,
          vz: tel.relVelBody.z,
        });
      }
    }
    this.lsqResult = solveLeastSquaresBodyTwist(stanceItems);
  }

  _refreshAllKinematicsOnly() {
    for (let leg = 0; leg < 4; leg++) {
      const tel = this.legTelemetry[leg];
      this._commitLegAngles(leg, tel.commandedAngles, tel.ikStatus);
    }
    this._refreshWorldPositionsAndSlip();
  }

  _refreshWorldPositionsAndSlip() {
    for (let leg = 0; leg < 4; leg++) {
      const tel = this.legTelemetry[leg];
      const st = this.steerState[leg];
      const jb = tel.jointsBody;

      tel.jointsWorld = {
        hip: this.bodyToWorldPoint(jb.hip),
        coxa: this.bodyToWorldPoint(jb.coxa),
        knee: this.bodyToWorldPoint(jb.knee),
        foot: this.bodyToWorldPoint(jb.foot),
      };

      const fw = tel.jointsWorld.foot;

      // Ground-truth stance anchor & physical slip vector!
      if (!tel.inSwing && this.mode !== MOTION_MODE.IDLE && this.mode !== MOTION_MODE.POSE_ANGLES) {
        if (!st.anchorWorld || st._needsAnchorLock) {
          st.anchorWorld = { x: fw.x, y: 0, z: fw.z };
          st._needsAnchorLock = false;
        }
        const sx = fw.x - st.anchorWorld.x;
        const sz = fw.z - st.anchorWorld.z;
        tel.anchorWorld = st.anchorWorld;
        tel.slipVectorWorld = { x: sx, z: sz };
        tel.slipNormMm = Math.hypot(sx, sz);
      } else {
        tel.anchorWorld = null;
        tel.slipVectorWorld = { x: 0, z: 0 };
        tel.slipNormMm = 0;
      }

      // Foot trajectory trail in world space
      if (this.tickCount % 2 === 0 && this.mode !== MOTION_MODE.IDLE) {
        const last = st.footTrail[st.footTrail.length - 1];
        if (!last || Math.hypot(fw.x - last.x, fw.y - last.y, fw.z - last.z) > 1.5) {
          st.footTrail.push({ x: fw.x, y: fw.y, z: fw.z, inSwing: tel.inSwing });
          if (st.footTrail.length > 180) st.footTrail.shift();
        }
      }
    }
  }

  // Instantaneous Center of Velocity (МЦС C) eq. (4.4): r_KC = (-V_Kz / omega, V_Kx / omega)
  getInstantaneousCenterWorld() {
    const { vx, vz, omega } = this.effectiveTwist;
    if (Math.abs(omega) < 0.02) return null;
    const rCx = -vz / omega;
    const rCz = vx / omega;
    if (Math.hypot(rCx, rCz) > 1500) return null; // Too far toward infinity to draw reasonably

    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    return {
      bodyX: rCx,
      bodyZ: rCz,
      worldX: this.worldPose.x + (rCx * cPsi - rCz * sPsi),
      worldZ: this.worldPose.z + (rCx * sPsi + rCz * cPsi),
    };
  }

  // Support polygon (stance feet in CCW order) & CoM ground projection stability check
  getSupportPolygonAndCoM() {
    // Order around perimeter: RF (0) -> RB (2) -> LB (3) -> LF (1)
    const perimeterOrder = [0, 2, 3, 1];
    const polygon = [];
    for (const idx of perimeterOrder) {
      const tel = this.legTelemetry[idx];
      if (!tel.inSwing && tel.jointsWorld) {
        polygon.push({
          legIndex: idx,
          code: tel.code,
          x: tel.jointsWorld.foot.x,
          z: tel.jointsWorld.foot.z,
        });
      }
    }

    const comCenterWorld = this.bodyToWorldPoint({ x: 0, y: 0, z: 0 });
    const comProj = { x: comCenterWorld.x, z: comCenterWorld.z };

    // Point-in-convex-polygon margin (positive = inside, negative = outside)
    let inside = false;
    let minEdgeDistMm = 0;

    if (polygon.length >= 3) {
      // Perimeter order RF(+,+) -> RB(+,-) -> LB(-,-) -> LF(-,+) in (x,z) is clockwise in (x,z) when +z is up and +x is right
      let minSigned = Infinity;
      for (let i = 0; i < polygon.length; i++) {
        const a = polygon[i];
        const b = polygon[(i + 1) % polygon.length];
        const ex = b.x - a.x;
        const ez = b.z - a.z;
        const len = Math.hypot(ex, ez);
        if (len > 1e-3) {
          // For CW loop in (x right, z up), inward normal is (+ez, -ex)? Wait:
          // RF(50,50) -> RB(50,-50): (ex, ez) = (0, -100). Center (0,0) has (px-ax, pz-az) = (-50, -50).
          // Cross: ex*(pz-az) - ez*(px-ax) = 0 - (-100)*(-50) = -5000 < 0!
          // So inward signed distance is -(ex*(pz - az) - ez*(px - ax)) / len:
          const signedDist = -(ex * (comProj.z - a.z) - ez * (comProj.x - a.x)) / len;
          if (signedDist < minSigned) minSigned = signedDist;
        }
      }
      minEdgeDistMm = minSigned;
      inside = minSigned >= -0.5;
    } else if (polygon.length === 2) {
      // Diagonal trot line: distance from CoM projection to support line
      const [a, b] = polygon;
      const len = Math.hypot(b.x - a.x, b.z - a.z);
      const dist = len > 1e-3 ? Math.abs((b.x - a.x) * (comProj.z - a.z) - (b.z - a.z) * (comProj.x - a.x)) / len : 0;
      minEdgeDistMm = -dist;
      inside = dist < 8.0; // dynamic balance near diagonal line
    }

    return { polygon, comProj, inside, minEdgeDistMm, count: polygon.length };
  }

  _recordHistory() {
    const h = this.history;
    h.t.push(this.simTimeS);
    h.lambda.push(this.lambda);
    if (h.t.length > h.maxPoints) {
      h.t.shift();
      h.lambda.shift();
    }

    for (let i = 0; i < 4; i++) {
      const tel = this.legTelemetry[i];
      h.phiDeg[i].push(tel.actualAngles.phi * RAD2DEG);
      h.alphaDeg[i].push(tel.actualAngles.alpha * RAD2DEG);
      h.betaDeg[i].push(tel.actualAngles.beta * RAD2DEG);
      h.detJ[i].push(Math.abs(tel.jacobianDet) / 1000.0); // in 10^3 mm^2
      h.slipMm[i].push(tel.slipNormMm);
      h.liftMm[i].push(tel.fkLeg ? tel.fkLeg.foot.y - KINEMATICS_CONSTANTS.HOME_Y : 0);

      if (h.phiDeg[i].length > h.maxPoints) {
        h.phiDeg[i].shift();
        h.alphaDeg[i].shift();
        h.betaDeg[i].shift();
        h.detJ[i].shift();
        h.slipMm[i].shift();
        h.liftMm[i].shift();
      }
    }
  }
}

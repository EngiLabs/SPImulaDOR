// ============================================================================
// SPImulaDOR — Honest Foot-Driven Gait Engine & Odometry vs Reality Auditor
//
// Core Principle:
//   1. Firmware controller (50 Hz / 20 ms tick) computes joint commands (phi, alpha, beta)
//      purely from internal state, and hardware servo emulation produces actualAngles.
//   2. Forward kinematics eq. (3.2) computes the exact 3D foot positions in Body Frame K.
//   3. Planted stance feet are anchored to the World Floor (y_world = 0) at their exact
//      touchdown coordinates.
//   4. The robot body's TRUE 6-DOF World Pose (X, Y, Z, roll, pitch, psi) is NOT driven
//      by target velocities — it is solved strictly from the planted stance feet pushing
//      against their floor anchors (solveFootDrivenBodyPose)!
//   5. Controller's internal step odometry (expectedOdomPose) is tracked separately so
//      the user can directly compare "commanded/expected trajectory" vs "actual foot-pushed trajectory"!
// ============================================================================

import {
  K_PI,
  DEG2RAD,
  RAD2DEG,
  KINEMATICS_CONSTANTS,
  DEFAULT_CHASSIS,
  LEG_ID,
  GAIT_TYPES,
  GAIT_PRESETS,
  POSE_PRESETS,
  GAIT_LIMITS,
  IK_STATUS,
  buildLegConfigs,
  clamp,
  smoothstep01,
  roundedRamp01,
  swingLiftTrapezoid,
  swingSweepHermite,
  swingLiftSin2,
  creepComWave,
  forwardKinematicsLeg,
  legToBody,
  bodyToLeg,
  getNeutralFootBody,
  se2FootFromNeutral,
  computeAnalyticalStepLambda,
  solvePlanarIK,
  emulateHardwareServos,
  computeLegJacobian,
  solveLegSteerAndSweep,
  solveLeastSquaresBodyTwist,
  solveFootDrivenBodyPose,
  rotateBodyToWorldVec,
  computePlanarReachabilityLoop,
  computeTrueRadialBoundsAtY,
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
      mountAngleRad: DEFAULT_CHASSIS.mountAngleDeg * DEG2RAD, // 45 deg from side face!
      firmwareZeroHipInMath: false,
      maxSteerPhiRad: KINEMATICS_CONSTANTS.MAX_STEER_PHI, // 0.40 rad (~22.9 deg) from config.h
    };

    this.legs = buildLegConfigs(this.chassisParams.hipOffsetX, this.chassisParams.hipOffsetZ, this.chassisParams.mountAngleRad);
    this.mathLegs = buildLegConfigs(this.chassisParams.hipOffsetX, this.chassisParams.hipOffsetZ, this.chassisParams.mountAngleRad);

    // Ablation / Research switches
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
    this.gaitKey = 'push';
    this.gaitType = GAIT_TYPES.PUSH;
    this.cycleMs = GAIT_PRESETS.push.cycleMs;
    this.swingRatio = GAIT_PRESETS.push.swingRatio;
    this.liftHeightMm = GAIT_PRESETS.push.liftMm;
    this.comShiftMm = GAIT_PRESETS.push.comShiftMm;
    this.legPhaseOffsets = { ...GAIT_PRESETS.push.offsets };

    this.pushState = {
      transferLatched: false,
      hasLatchedStep: false,
      firstRight: true,
      order: [LEG_ID.RB, LEG_ID.RF, LEG_ID.LB, LEG_ID.LF],
      latchedDx: 0.0,
      latchedDz: 0.0,
      latchedDpsi: 0.0,
      lastPushProgress: 0.5,
    };

    this.phase = 0.0;
    this.simTimeS = 0.0;
    this.tickCount = 0;
    this.lambda = 1.0;
    this.workspaceClamped = false;

    this.targetTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };
    this.currentTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };
    this.effectiveTwist = { vx: 0.0, vz: 0.0, omega: 0.0 }; // Controller's expected u_eff = lambda * u
    this.realizedTwistBody = { vx: 0.0, vz: 0.0, omega: 0.0 }; // ACTUAL body velocity produced by legs pushing on floor!

    // 6-DOF Body Pose command (sent to controller eq. 736)
    this.bodyPose = { dx: 0.0, dy: 0.0, dz: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0 };

    // GOTO_DELTA state
    this.gotoState = { remDxMm: 0.0, remDzMm: 0.0, remDpsiRad: 0.0, maxVMms: 80.0, targetWorld: null };

    // Direct / Incompatible leg vector mode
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

    // TRUE 6-DOF World Pose of Chassis Pole K solved strictly from planted feet!
    this.worldPose = {
      x: 0.0,
      y: -KINEMATICS_CONSTANTS.HOME_Y,
      z: 0.0,
      roll: 0.0,
      pitch: 0.0,
      psi: 0.0,
    };

    // Controller's internal dead-reckoning odometry (what MCU thinks its pose is)
    this.expectedOdomPose = {
      x: 0.0,
      z: 0.0,
      psi: 0.0,
    };

    this.bodyTrail = [{ x: 0, z: 0 }];
    this.expectedTrail = [{ x: 0, z: 0 }];

    this.steerState = [];
    this.legTelemetry = [];
    this.workspaceEnvelopes = [];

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
    this._rebuildWorkspaceEnvelopes();
    this._plantAllFeetAtNeutralAndSolve();
  }

  _initLegStates() {
    this.steerState = this.legs.map((cfg, idx) => {
      const n = getNeutralFootBody(this.mathLegs[idx], 0.0);
      return {
        prevPhi0: 0.0,
        currPhi0: 0.0,
        targetPhi0: 0.0,
        swingStartPhi: 0.0,
        lastPhiCmd: 0.0,
        swingStartX: n.x,
        swingStartZ: n.z,
        lastFootX: n.x,
        lastFootZ: n.z,
        inSwing: false,
        anchorWorld: null, // Fixed world floor coordinate (x, 0, z) while foot is in stance!
        footTrail: [],
      };
    });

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
      actualPushVelBody: { x: 0, z: 0 }, // Actual physical velocity of foot in body frame from finite difference!
      fkLeg: null,
      jointsBody: null,
      prevFootBody: null,
      jointsWorld: null,
      anchorWorld: null,
      slipVectorWorld: { x: 0, z: 0 },
      slipNormMm: 0,
      jacobianDet: 0,
      jacobianCond: 1,
    }));
  }

  _rebuildWorkspaceEnvelopes() {
    this.workspaceEnvelopes = this.legs.map((cfg) =>
      computePlanarReachabilityLoop(cfg, this.ablations.hardwareServoClamp, 26)
    );
  }

  // Establish initial neutral home anchors on y=0 around current (x, z, psi) and solve exact 6-DOF pose
  _plantAllFeetAtNeutralAndSolve() {
    // Compute neutral FK in body frame first
    this._computeStaticLegKinematics();

    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    for (let leg = 0; leg < 4; leg++) {
      const fb = this.legTelemetry[leg].jointsBody.foot;
      const st = this.steerState[leg];
      const mn = getNeutralFootBody(this.mathLegs[leg], st.currPhi0);
      st.inSwing = false;
      st.lastFootX = mn.x;
      st.lastFootZ = mn.z;
      st.swingStartX = mn.x;
      st.swingStartZ = mn.z;
      // Place anchor on floor y = 0 directly beneath neutral home stance at current (x, z, psi)
      const homeNeutral = getNeutralFootBody(this.legs[leg], st.currPhi0);
      st.anchorWorld = {
        x: this.worldPose.x + (homeNeutral.x * cPsi - homeNeutral.z * sPsi),
        y: 0.0,
        z: this.worldPose.z + (homeNeutral.x * sPsi + homeNeutral.z * cPsi),
      };
      this.legTelemetry[leg].prevFootBody = { ...fb };
    }

    this._solveBodyFromStanceFeet(null);
    this._refreshWorldPositionsAndSlip();
  }

  updateChassisDimensions(
    hipOffsetX,
    hipOffsetZ,
    firmwareZeroHipInMath = this.chassisParams.firmwareZeroHipInMath,
    maxSteerPhiRad = this.chassisParams.maxSteerPhiRad,
    mountAngleRad = this.chassisParams.mountAngleRad
  ) {
    this.chassisParams.hipOffsetX = hipOffsetX;
    this.chassisParams.hipOffsetZ = hipOffsetZ;
    this.chassisParams.firmwareZeroHipInMath = firmwareZeroHipInMath;
    this.chassisParams.maxSteerPhiRad = maxSteerPhiRad;
    this.chassisParams.mountAngleRad = mountAngleRad;

    this.legs = buildLegConfigs(hipOffsetX, hipOffsetZ, mountAngleRad);
    const mathHx = firmwareZeroHipInMath ? 0.0 : hipOffsetX;
    const mathHz = firmwareZeroHipInMath ? 0.0 : hipOffsetZ;
    this.mathLegs = buildLegConfigs(mathHx, mathHz, mountAngleRad);

    this._rebuildWorkspaceEnvelopes();
    this._plantAllFeetAtNeutralAndSolve();
  }

  setGaitPreset(gaitKey) {
    const preset = GAIT_PRESETS[gaitKey] || GAIT_PRESETS.push;
    const prevType = this.gaitType;
    this.gaitKey = gaitKey in GAIT_PRESETS ? gaitKey : 'push';
    this.gaitType = preset.id;
    this.cycleMs = preset.cycleMs;
    this.swingRatio = preset.swingRatio;
    this.liftHeightMm = preset.liftMm;
    this.comShiftMm = preset.comShiftMm;
    this.legPhaseOffsets = { ...preset.offsets };

    if (prevType !== this.gaitType) {
      this.pushState.transferLatched = false;
      this.pushState.hasLatchedStep = false;
      if (this.mode !== MOTION_MODE.IDLE && this.gaitType === GAIT_TYPES.PUSH) {
        this.phase = GAIT_LIMITS.PUSH_DUTY_RATIO;
      }
    }
  }

  setGaitParams({ typeKey, cycleMs, liftMm, comShiftMm }) {
    if (typeKey && GAIT_PRESETS[typeKey]) {
      this.setGaitPreset(typeKey);
    }
    let minCycle = 300;
    if (this.ablations.hardwareServoClamp) {
      if (this.gaitType === GAIT_TYPES.PUSH) minCycle = 1200;
      else if (this.gaitType === GAIT_TYPES.CREEP) minCycle = 1000;
      else minCycle = 450;
    }
    if (cycleMs !== undefined) this.cycleMs = clamp(cycleMs, minCycle, 5000);
    else if (this.cycleMs < minCycle) this.cycleMs = minCycle;
    if (liftMm !== undefined) this.liftHeightMm = clamp(liftMm, 5, 35);
    if (comShiftMm !== undefined) this.comShiftMm = clamp(comShiftMm, 0, GAIT_LIMITS.MAX_COM_SHIFT_MM);
  }

  _enterActiveMotion() {
    this._ensureStanceAnchorsInitialized();
    if (this.mode === MOTION_MODE.IDLE) {
      if (this.gaitType === GAIT_TYPES.PUSH) {
        this.phase = 0.5 * GAIT_LIMITS.PUSH_DUTY_RATIO;
        this.pushState.lastPushProgress = 0.5;
        this.pushState.transferLatched = false;
        this.pushState.hasLatchedStep = false;
      } else {
        this.phase = 0.0;
      }
    }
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
      this._enterActiveMotion();
      this.mode = MOTION_MODE.TWIST;
    } else if (this.mode === MOTION_MODE.TWIST || this.mode === MOTION_MODE.GOTO_DELTA) {
      this.mode = MOTION_MODE.STOPPING;
    }
  }

  setGotoDelta(dxMm, dzMm, dpsiRad, maxVMms = 80.0) {
    this.incompatibleTestActive = false;
    this._enterActiveMotion();
    this.gotoState.remDxMm = dxMm;
    this.gotoState.remDzMm = dzMm;
    this.gotoState.remDpsiRad = dpsiRad;
    this.gotoState.maxVMms = clamp(maxVMms, 15.0, GAIT_LIMITS.MAX_VZ_MMS);

    const c = Math.cos(this.worldPose.psi);
    const s = Math.sin(this.worldPose.psi);
    this.gotoState.targetWorld = {
      x: this.worldPose.x + dxMm * c - dzMm * s,
      z: this.worldPose.z + dxMm * s + dzMm * c,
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
    this.realizedTwistBody = { vx: 0, vz: 0, omega: 0 };

    this._ensureStanceAnchorsInitialized();

    for (let leg = 0; leg < 4; leg++) {
      const cmd = {
        phi: arr[leg * 3 + 0] * DEG2RAD,
        alpha: arr[leg * 3 + 1] * DEG2RAD,
        beta: arr[leg * 3 + 2] * DEG2RAD,
      };
      this.steerState[leg].inSwing = false;
      this._commitLegAngles(leg, cmd, IK_STATUS.OK);
    }

    // Solve true 6-DOF chassis tilt/height directly from the 4 feet resting on their floor anchors!
    this._solveBodyFromStanceFeet(null);
    this._refreshWorldPositionsAndSlip();
  }

  setIncompatibleFootVectors(vectorsBodyRelMms) {
    this.incompatibleTestActive = true;
    this._ensureStanceAnchorsInitialized();
    this.mode = MOTION_MODE.DIRECT_LEGS;
    this.directLegMask = 0x0F;
    this.directMode = DIRECT_LEG_MODE.VEL_VECTOR;
    for (let i = 0; i < 4; i++) {
      this.directVectors[i] = {
        x: -(vectorsBodyRelMms[i]?.vx ?? 0),
        y: 0,
        z: -(vectorsBodyRelMms[i]?.vz ?? 0),
      };
    }
  }

  stop(immediate = false) {
    this.targetTwist = { vx: 0, vz: 0, omega: 0 };
    this.gotoState.remDxMm = 0;
    this.gotoState.remDzMm = 0;
    this.gotoState.remDpsiRad = 0;
    this.gotoState.targetWorld = null;

    if (
      immediate ||
      this.mode === MOTION_MODE.DIRECT_LEGS ||
      this.mode === MOTION_MODE.POSE_ANGLES ||
      this.mode === MOTION_MODE.IDLE
    ) {
      this.incompatibleTestActive = false;
      this.currentTwist = { vx: 0, vz: 0, omega: 0 };
      this.effectiveTwist = { vx: 0, vz: 0, omega: 0 };
      this.realizedTwistBody = { vx: 0, vz: 0, omega: 0 };
      this.mode = MOTION_MODE.IDLE;
      this.workspaceClamped = false;
      this.lambda = 1.0;
      this.pushState.transferLatched = false;
      this.pushState.hasLatchedStep = false;
      this.pushState.lastPushProgress = 0.5;
      for (let leg = 0; leg < 4; leg++) {
        const s = this.steerState[leg];
        const mn = getNeutralFootBody(this.mathLegs[leg], 0.0);
        s.currPhi0 = 0.0;
        s.targetPhi0 = 0.0;
        s.inSwing = false;
        s.lastPhiCmd = 0.0;
        s.lastFootX = mn.x;
        s.lastFootZ = mn.z;
        s.swingStartX = mn.x;
        s.swingStartZ = mn.z;
        // Re-lock current foot projection on floor as stance anchor
        if (this.legTelemetry[leg].jointsWorld) {
          const fw = this.legTelemetry[leg].jointsWorld.foot;
          s.anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
        }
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
    this.realizedTwistBody = { vx: 0, vz: 0, omega: 0 };
    this.bodyPose = { dx: 0, dy: 0, dz: 0, roll: 0, pitch: 0, yaw: 0 };
    this.gotoState = { remDxMm: 0, remDzMm: 0, remDpsiRad: 0, maxVMms: 80, targetWorld: null };
    this.phase = 0.0;
    this.simTimeS = 0.0;
    this.tickCount = 0;
    this.lambda = 1.0;
    this.workspaceClamped = false;
    this.pushState.transferLatched = false;
    this.pushState.lastPushProgress = 0.5;
    this.pushState.latchedDx = 0.0;
    this.pushState.latchedDz = 0.0;
    this.pushState.latchedDpsi = 0.0;
    this.mode = MOTION_MODE.IDLE;

    this.worldPose = {
      x: 0.0,
      y: -KINEMATICS_CONSTANTS.HOME_Y,
      z: 0.0,
      roll: 0.0,
      pitch: 0.0,
      psi: 0.0,
    };
    this.expectedOdomPose = { x: 0.0, z: 0.0, psi: 0.0 };

    this.bodyTrail = [{ x: 0, z: 0 }];
    this.expectedTrail = [{ x: 0, z: 0 }];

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
    this._rebuildWorkspaceEnvelopes();
    this._plantAllFeetAtNeutralAndSolve();
  }

  _ensureStanceAnchorsInitialized() {
    for (let leg = 0; leg < 4; leg++) {
      const st = this.steerState[leg];
      if (!st.inSwing && !st.anchorWorld && this.legTelemetry[leg].jointsWorld) {
        const fw = this.legTelemetry[leg].jointsWorld.foot;
        st.anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
      }
    }
  }

  // Pure rigid-body transformation from Body Frame K to World Frame O using solved worldPose!
  // Notice: NO fake bodyPose offsets are added here! If bodyPose commands legs to extend/retract,
  // solveFootDrivenBodyPose() NATURALLY tilts and shifts worldPose (x, y, z, roll, pitch, psi)!
  bodyToWorldPoint(ptBody) {
    const r = rotateBodyToWorldVec(ptBody, this.worldPose.roll, this.worldPose.pitch, this.worldPose.psi);
    return {
      x: this.worldPose.x + r.x,
      y: this.worldPose.y + r.y,
      z: this.worldPose.z + r.z,
    };
  }

  // Inverse rigid-body transformation from World Frame O to Body Frame K
  worldToBodyPoint(ptWorld) {
    const dx = ptWorld.x - this.worldPose.x;
    const dy = ptWorld.y - this.worldPose.y;
    const dz = ptWorld.z - this.worldPose.z;

    const cr = Math.cos(this.worldPose.roll), sr = Math.sin(this.worldPose.roll);
    const cp = Math.cos(this.worldPose.pitch), sp = Math.sin(this.worldPose.pitch);
    const cy = Math.cos(this.worldPose.psi), sy = Math.sin(this.worldPose.psi);

    // Inverse of step 3 (Yaw around +Y):
    const x2 =  dx * cy + dz * sy;
    const y2 =  dy;
    const z2 = -dx * sy + dz * cy;

    // Inverse of step 2 (Pitch around +X):
    const x1 = x2;
    const y1 =  y2 * cp + z2 * sp;
    const z1 = -y2 * sp + z2 * cp;

    // Inverse of step 1 (Roll around +Z):
    return {
      x:  x1 * cr + y1 * sr,
      y: -x1 * sr + y1 * cr,
      z:  z1,
    };
  }

  bodyVecToWorld(vx, vz) {
    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    return {
      x: vx * cPsi - vz * sPsi,
      z: vx * sPsi + vz * cPsi,
    };
  }

  _computeStaticLegKinematics() {
    // Mirrors firmware GaitController::applyBodyPoseStatic() in gait_controller.cpp!
    const { dx, dy, dz, roll, pitch, yaw } = this.bodyPose;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);

    for (let leg = 0; leg < 4; leg++) {
      const mathCfg = this.mathLegs[leg];
      const currPhi0 = this.steerState[leg].currPhi0;
      const neutral = getNeutralFootBody(mathCfg, currPhi0);

      const tx = neutral.x - dx;
      const tz = neutral.z - dz;
      const px =  tx * cy + tz * sy;
      const py = KINEMATICS_CONSTANTS.HOME_Y - dy;
      const pz = -tx * sy + tz * cy;

      const yRot = py * cr * cp - px * sr + pz * sp;
      const lp = bodyToLeg(mathCfg, { x: px, y: 0, z: pz });
      const rFromHip = clamp(Math.hypot(lp.x, lp.z), KINEMATICS_CONSTANTS.R_MIN, KINEMATICS_CONSTANTS.R_MAX);
      const phiFromHip = clamp(Math.atan2(lp.x, lp.z), this.legs[leg].phiMinRad, this.legs[leg].phiMaxRad);

      const yClamped = clamp(yRot, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX);
      const planar = solvePlanarIK(rFromHip - KINEMATICS_CONSTANTS.L0, yClamped);

      this.steerState[leg].inSwing = false;
      this.legTelemetry[leg].rCmd = rFromHip;
      this.legTelemetry[leg].yCmd = yClamped;
      this._commitLegAngles(
        leg,
        { phi: phiFromHip, alpha: planar.alpha, beta: planar.beta },
        planar.status
      );
    }
  }

  applyStaticPose() {
    this._ensureStanceAnchorsInitialized();
    this._computeStaticLegKinematics();
    this._solveBodyFromStanceFeet(null);
    this._refreshWorldPositionsAndSlip();
  }

  // Solve TRUE 6-DOF World Pose strictly from planted stance feet & their floor anchors!
  _solveBodyFromStanceFeet(dt) {
    const prevPose = { ...this.worldPose };
    const plantedPairs = [];

    for (let leg = 0; leg < 4; leg++) {
      const st = this.steerState[leg];
      const tel = this.legTelemetry[leg];
      if (!st.inSwing && st.anchorWorld && tel.jointsBody) {
        plantedPairs.push({
          legIndex: leg,
          bodyPt: tel.jointsBody.foot,
          worldAnchor: st.anchorWorld,
        });
      }
    }

    if (plantedPairs.length > 0) {
      this.worldPose = solveFootDrivenBodyPose(plantedPairs, prevPose);
    }

    // Prevent floor penetration if a "swing" foot dips below y_world = 0 (e.g. tilted body) — optional visual audit
    // Compute ACTUAL realized body velocity in body frame from true pose change over dt!
    if (dt && dt > 1e-5) {
      const dWx = this.worldPose.x - prevPose.x;
      const dWz = this.worldPose.z - prevPose.z;
      const dPsi = this.worldPose.psi - prevPose.psi;
      const midPsi = prevPose.psi + 0.5 * dPsi;
      const cM = Math.cos(midPsi);
      const sM = Math.sin(midPsi);
      // Project world displacement onto body axes e_x = (cos psi, sin psi), e_z = (-sin psi, cos psi):
      this.realizedTwistBody = {
        vx: (dWx * cM + dWz * sM) / dt,
        vz: (-dWx * sM + dWz * cM) / dt,
        omega: dPsi / dt,
      };
    } else {
      this.realizedTwistBody = { vx: 0, vz: 0, omega: 0 };
    }
  }

  stepTick(dt = GAIT_LIMITS.SUBOPERATION_TICK_S) {
    this.simTimeS += dt;
    this.tickCount += 1;

    if (this.mode === MOTION_MODE.IDLE || this.mode === MOTION_MODE.POSE_ANGLES) {
      this.realizedTwistBody = { vx: 0, vz: 0, omega: 0 };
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
    if (this.gaitType === GAIT_TYPES.PUSH) {
      this._executePushStep(dt);
    } else {
      this._executeContinuousStep(dt);
    }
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

  _commandLegBodyWithPose(leg, footX, footZ, comShiftX, baseY, rExtra, legPhase, uSub, transferVel, dt) {
    const cfg = this.legs[leg];
    const mathCfg = this.mathLegs[leg];
    const st = this.steerState[leg];
    const tel = this.legTelemetry[leg];
    const prevFootBody = tel.jointsBody ? { ...tel.jointsBody.foot } : null;

    const { dx, dz, roll, pitch, yaw } = this.bodyPose;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);

    const tx = (footX + comShiftX) - dx;
    const tz = footZ - dz;
    const cmdX = tx * cy + tz * sy;
    const cmdZ = -tx * sy + tz * cy;
    const lp = bodyToLeg(mathCfg, { x: cmdX, y: 0, z: cmdZ });

    const phiCmd = clamp(Math.atan2(lp.x, lp.z), cfg.phiMinRad, cfg.phiMaxRad);
    const rCmd = clamp(Math.hypot(lp.x, lp.z) + rExtra, KINEMATICS_CONSTANTS.R_MIN, KINEMATICS_CONSTANTS.R_MAX);
    const yCmd = clamp(baseY * cr * cp - cmdX * sr + cmdZ * sp, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX);

    st.lastPhiCmd = phiCmd;
    st.currPhi0 = 0.0;
    st.targetPhi0 = 0.0;

    const planar = solvePlanarIK(rCmd - KINEMATICS_CONSTANTS.L0, yCmd);

    tel.inSwing = st.inSwing;
    tel.legPhase = legPhase;
    tel.uSubPhase = uSub;
    tel.currPhi0 = 0.0;
    tel.targetPhi0 = 0.0;
    tel.signedDeltaPhi = 0.0;
    tel.effDeltaPhi = 0.0;
    tel.rCmd = rCmd;
    tel.yCmd = yCmd;
    tel.comShiftR = comShiftX;
    tel.transferVelBody = { x: transferVel.x, z: transferVel.z };
    tel.relVelBody = { x: -transferVel.x, z: -transferVel.z };

    this._commitLegAngles(
      leg,
      { phi: phiCmd, alpha: planar.alpha, beta: planar.beta },
      planar.status,
      true,
      dt
    );

    if (prevFootBody && dt > 1e-5) {
      tel.actualPushVelBody = {
        x: (tel.jointsBody.foot.x - prevFootBody.x) / dt,
        z: (tel.jointsBody.foot.z - prevFootBody.z) / dt,
      };
    }
    tel.prevFootBody = { ...tel.jointsBody.foot };
  }

  _finalizeStepPhysics(dt, stepDx, stepDz, stepDpsi, newlyLandedLegs) {
    // 1. Update MCU expected dead-reckoning odometry
    const midOdomPsi = this.expectedOdomPose.psi + 0.5 * stepDpsi;
    this.expectedOdomPose.x += stepDx * Math.cos(midOdomPsi) - stepDz * Math.sin(midOdomPsi);
    this.expectedOdomPose.z += stepDx * Math.sin(midOdomPsi) + stepDz * Math.cos(midOdomPsi);
    this.expectedOdomPose.psi += stepDpsi;

    if (this.tickCount % 3 === 0) {
      const lastExp = this.expectedTrail[this.expectedTrail.length - 1];
      if (!lastExp || Math.hypot(this.expectedOdomPose.x - lastExp.x, this.expectedOdomPose.z - lastExp.z) > 3.0) {
        this.expectedTrail.push({ x: this.expectedOdomPose.x, z: this.expectedOdomPose.z });
        if (this.expectedTrail.length > 600) this.expectedTrail.shift();
      }
    }

    // 2. Solve TRUE 6-DOF body pose from planted stance feet
    const continuingPlantedCount = [0, 1, 2, 3].filter(
      (i) => !this.steerState[i].inSwing && this.steerState[i].anchorWorld && !newlyLandedLegs.includes(i)
    ).length;

    if (continuingPlantedCount > 0) {
      this._solveBodyFromStanceFeet(dt);
      for (const leg of newlyLandedLegs) {
        const fw = this.bodyToWorldPoint(this.legTelemetry[leg].jointsBody.foot);
        this.steerState[leg].anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
      }
      if (newlyLandedLegs.length > 0) {
        const savedTwist = { ...this.realizedTwistBody };
        this._solveBodyFromStanceFeet(null);
        this.realizedTwistBody = savedTwist;
      }
    } else {
      for (const leg of newlyLandedLegs) {
        const fw = this.bodyToWorldPoint(this.legTelemetry[leg].jointsBody.foot);
        this.steerState[leg].anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
      }
      this._solveBodyFromStanceFeet(dt);
    }

    if (this.tickCount % 3 === 0) {
      const last = this.bodyTrail[this.bodyTrail.length - 1];
      if (!last || Math.hypot(this.worldPose.x - last.x, this.worldPose.z - last.z) > 2.0) {
        this.bodyTrail.push({ x: this.worldPose.x, z: this.worldPose.z });
        if (this.bodyTrail.length > 600) this.bodyTrail.shift();
      }
    }

    // 3. Update GOTO_DELTA remaining displacement
    if (this.mode === MOTION_MODE.GOTO_DELTA) {
      const nx = this.gotoState.remDxMm - stepDx;
      const nz = this.gotoState.remDzMm - stepDz;
      const c = Math.cos(stepDpsi);
      const s = Math.sin(stepDpsi);
      this.gotoState.remDxMm = nx * c + nz * s;
      this.gotoState.remDzMm = -nx * s + nz * c;
      this.gotoState.remDpsiRad -= stepDpsi;
    }

    this._computeActualStanceCompatibilityReport();
    this._refreshWorldPositionsAndSlip();
  }

  _executePushStep(dt) {
    const P_PUSH_END = GAIT_LIMITS.PUSH_DUTY_RATIO; // 0.28
    const P_SHIFT1_END = 0.32;
    const P_LEG0_END = 0.47;
    const P_LEG1_END = 0.62;
    const P_SHIFT2_END = 0.66;
    const P_LEG2_END = 0.81;
    const P_LEG3_END = 0.96;
    const LEG_SWING_W = 0.15;

    const cycleSec = this.cycleMs * 0.001;
    const baseY = KINEMATICS_CONSTANTS.HOME_Y - this.bodyPose.dy;
    const effComShift = this.ablations.comShiftEnabled ? this.comShiftMm : 0.0;

    this.phase += dt / cycleSec;
    const wrapped = this.phase >= 1.0;
    if (wrapped) this.phase = this.phase % 1.0;

    const stoppingZero =
      this.mode === MOTION_MODE.STOPPING &&
      Math.abs(this.currentTwist.vx) < 1.0 &&
      Math.abs(this.currentTwist.vz) < 1.0 &&
      Math.abs(this.currentTwist.omega) < 0.01;

    if (
      wrapped &&
      stoppingZero &&
      this.pushState.transferLatched &&
      Math.abs(this.pushState.latchedDx) < 0.5 &&
      Math.abs(this.pushState.latchedDz) < 0.5 &&
      Math.abs(this.pushState.latchedDpsi) < 0.005
    ) {
      this.stop(true);
      return;
    }

    const newlyLandedLegs = [];

    if (this.phase < P_PUSH_END) {
      // ======================================================================
      // STAGE 1: SYNCHRONOUS 4-LEG BODY PROPULSION
      // ======================================================================
      if (wrapped) {
        this.pushState.lastPushProgress = 0.0;
        this.pushState.transferLatched = false;
      }

      let pushDx = 0.0;
      let pushDz = 0.0;
      let pushDpsi = 0.0;
      if (this.pushState.hasLatchedStep) {
        pushDx = this.pushState.latchedDx;
        pushDz = this.pushState.latchedDz;
        pushDpsi = this.pushState.latchedDpsi;
      } else if (!stoppingZero) {
        const rawDx = this.currentTwist.vx * cycleSec;
        const rawDz = this.currentTwist.vz * cycleSec;
        const rawDpsi = this.currentTwist.omega * cycleSec;
        const swingSec = LEG_SWING_W * cycleSec;
        const lambda = this.ablations.workspaceScaling
          ? computeAnalyticalStepLambda(this.mathLegs, rawDx, rawDz, rawDpsi, swingSec, effComShift)
          : 1.0;
        this.lambda = lambda;
        this.workspaceClamped = lambda < 0.99;
        pushDx = lambda * rawDx;
        pushDz = lambda * rawDz;
        pushDpsi = lambda * rawDpsi;
      }

      const uPush = this.phase / P_PUSH_END;
      const currProgress = roundedRamp01(uPush);
      const dS = Math.max(0.0, currProgress - this.pushState.lastPushProgress);
      this.pushState.lastPushProgress = currProgress;

      const stepDx = dS * pushDx;
      const stepDz = dS * pushDz;
      const stepDpsi = dS * pushDpsi;
      const cosStep = Math.cos(stepDpsi);
      const sinStep = Math.sin(stepDpsi);

      this.effectiveTwist = {
        vx: stepDx / dt,
        vz: stepDz / dt,
        omega: stepDpsi / dt,
      };

      for (let leg = 0; leg < 4; leg++) {
        const st = this.steerState[leg];
        if (st.inSwing) {
          st.inSwing = false;
          newlyLandedLegs.push(leg);
        }
        const rx = st.lastFootX - stepDx;
        const rz = st.lastFootZ - stepDz;
        st.lastFootX = rx * cosStep + rz * sinStep;
        st.lastFootZ = -rx * sinStep + rz * cosStep;

        const n = getNeutralFootBody(this.mathLegs[leg], 0.0);
        const wBody = {
          x: this.effectiveTwist.vx - this.effectiveTwist.omega * n.z,
          z: this.effectiveTwist.vz + this.effectiveTwist.omega * n.x,
        };
        this._commandLegBodyWithPose(leg, st.lastFootX, st.lastFootZ, 0.0, baseY, 0.0, this.phase, uPush, wBody, dt);
      }

      this._finalizeStepPhysics(dt, stepDx, stepDz, stepDpsi, newlyLandedLegs);
    } else {
      // ======================================================================
      // STAGE 2: SEQUENTIAL 1-BY-1 LEG STEPPING (BODY STATIONARY ON 3 LEGS)
      // ======================================================================
      if (!this.pushState.transferLatched) {
        this.pushState.lastPushProgress = 1.0;
        if (stoppingZero) {
          this.pushState.latchedDx = 0.0;
          this.pushState.latchedDz = 0.0;
          this.pushState.latchedDpsi = 0.0;
          this.lambda = 1.0;
          this.workspaceClamped = false;
        } else {
          const rawDx = this.currentTwist.vx * cycleSec;
          const rawDz = this.currentTwist.vz * cycleSec;
          const rawDpsi = this.currentTwist.omega * cycleSec;
          const swingSec = LEG_SWING_W * cycleSec;
          const lambda = this.ablations.workspaceScaling
            ? computeAnalyticalStepLambda(this.mathLegs, rawDx, rawDz, rawDpsi, swingSec, effComShift)
            : 1.0;
          this.lambda = lambda;
          this.workspaceClamped = lambda < 0.99;
          this.pushState.latchedDx = lambda * rawDx;
          this.pushState.latchedDz = lambda * rawDz;
          this.pushState.latchedDpsi = lambda * rawDpsi;
        }

        const rightNeutral = getNeutralFootBody(this.mathLegs[LEG_ID.RF], 0.0);
        const firstRight = this.pushState.latchedDx <= 0.0;
        const rearRight = (this.pushState.latchedDz + this.pushState.latchedDpsi * rightNeutral.x) >= 0.0;
        const rearLeft = (this.pushState.latchedDz - this.pushState.latchedDpsi * rightNeutral.x) >= 0.0;
        const rPair = rearRight ? [LEG_ID.RB, LEG_ID.RF] : [LEG_ID.RF, LEG_ID.RB];
        const lPair = rearLeft ? [LEG_ID.LB, LEG_ID.LF] : [LEG_ID.LF, LEG_ID.LB];
        this.pushState.firstRight = firstRight;
        this.pushState.order = firstRight ? [...rPair, ...lPair] : [...lPair, ...rPair];
        this.pushState.transferLatched = true;
        this.pushState.hasLatchedStep = true;
      } else if (stoppingZero && this.phase < P_SHIFT1_END) {
        this.pushState.latchedDx = 0.0;
        this.pushState.latchedDz = 0.0;
        this.pushState.latchedDpsi = 0.0;
      }

      this.effectiveTwist = { vx: 0.0, vz: 0.0, omega: 0.0 };

      const shift1 = this.pushState.firstRight ? effComShift : -effComShift;
      const shift2 = -shift1;
      let comShiftX = 0.0;
      let activeSlot = -1;
      let uSwing = 0.0;

      if (this.phase < P_SHIFT1_END) {
        comShiftX = smoothstep01((this.phase - P_PUSH_END) / (P_SHIFT1_END - P_PUSH_END)) * shift1;
      } else if (this.phase < P_LEG0_END) {
        comShiftX = shift1;
        activeSlot = 0;
        uSwing = (this.phase - P_SHIFT1_END) / LEG_SWING_W;
      } else if (this.phase < P_LEG1_END) {
        comShiftX = shift1;
        activeSlot = 1;
        uSwing = (this.phase - P_LEG0_END) / LEG_SWING_W;
      } else if (this.phase < P_SHIFT2_END) {
        comShiftX = shift1 + smoothstep01((this.phase - P_LEG1_END) / (P_SHIFT2_END - P_LEG1_END)) * (shift2 - shift1);
      } else if (this.phase < P_LEG2_END) {
        comShiftX = shift2;
        activeSlot = 2;
        uSwing = (this.phase - P_SHIFT2_END) / LEG_SWING_W;
      } else if (this.phase < P_LEG3_END) {
        comShiftX = shift2;
        activeSlot = 3;
        uSwing = (this.phase - P_LEG2_END) / LEG_SWING_W;
      } else {
        comShiftX = shift2 * (1.0 - smoothstep01((this.phase - P_LEG3_END) / (1.0 - P_LEG3_END)));
      }

      for (let leg = 0; leg < 4; leg++) {
        const st = this.steerState[leg];
        const mathCfg = this.mathLegs[leg];
        const tgt = se2FootFromNeutral(
          mathCfg,
          +0.5,
          this.pushState.latchedDx,
          this.pushState.latchedDz,
          this.pushState.latchedDpsi
        );

        if (activeSlot >= 0 && this.pushState.order[activeSlot] === leg) {
          if (!st.inSwing) {
            st.inSwing = true;
            st.swingStartX = st.lastFootX;
            st.swingStartZ = st.lastFootZ;
            st.anchorWorld = null;
          }
          const lift = this.ablations.trapezoidSwing ? swingLiftTrapezoid(uSwing) : swingLiftSin2(uSwing);
          const h = this.ablations.trapezoidSwing ? swingSweepHermite(uSwing) : smoothstep01(uSwing);
          st.lastFootX = st.swingStartX + h * (tgt.x - st.swingStartX);
          st.lastFootZ = st.swingStartZ + h * (tgt.z - st.swingStartZ);

          this._commandLegBodyWithPose(
            leg,
            st.lastFootX,
            st.lastFootZ,
            comShiftX,
            baseY + this.liftHeightMm * lift,
            KINEMATICS_CONSTANTS.SWING_RADIAL_CLEARANCE * lift,
            this.phase,
            uSwing,
            { x: 0, z: 0 },
            dt
          );
        } else {
          if (st.inSwing) {
            st.inSwing = false;
            st.lastFootX = tgt.x;
            st.lastFootZ = tgt.z;
            newlyLandedLegs.push(leg);
          }
          this._commandLegBodyWithPose(
            leg,
            st.lastFootX,
            st.lastFootZ,
            comShiftX,
            baseY,
            0.0,
            this.phase,
            0.0,
            { x: 0, z: 0 },
            dt
          );
        }
      }

      this._finalizeStepPhysics(dt, 0.0, 0.0, 0.0, newlyLandedLegs);
    }
  }

  _executeContinuousStep(dt) {
    const cycleSec = this.cycleMs * 0.001;
    const stanceSec = (1.0 - this.swingRatio) * cycleSec;
    const swingSec = this.swingRatio * cycleSec;
    const baseY = KINEMATICS_CONSTANTS.HOME_Y - this.bodyPose.dy;

    this.phase = (this.phase + dt / cycleSec) % 1.0;

    const stoppingZero =
      this.mode === MOTION_MODE.STOPPING &&
      Math.abs(this.currentTwist.vx) < 1.0 &&
      Math.abs(this.currentTwist.vz) < 1.0 &&
      Math.abs(this.currentTwist.omega) < 0.01;

    const rawDx = this.currentTwist.vx * stanceSec;
    const rawDz = this.currentTwist.vz * stanceSec;
    const rawDpsi = this.currentTwist.omega * stanceSec;
    const comMargin = this.ablations.comShiftEnabled && this.swingRatio < 0.40 ? this.comShiftMm : 0.0;

    let lambda = 1.0;
    if (stoppingZero) {
      lambda = 0.0;
    } else if (this.ablations.workspaceScaling) {
      lambda = computeAnalyticalStepLambda(this.mathLegs, rawDx, rawDz, rawDpsi, swingSec, comMargin);
    }
    this.lambda = lambda;
    this.workspaceClamped = !stoppingZero && lambda < 0.99;

    const effVx = this.currentTwist.vx * lambda;
    const effVz = this.currentTwist.vz * lambda;
    const effOmega = this.currentTwist.omega * lambda;
    this.effectiveTwist = { vx: effVx, vz: effVz, omega: effOmega };

    const stepDx = effVx * dt;
    const stepDz = effVz * dt;
    const stepDpsi = effOmega * dt;
    const cosStep = Math.cos(stepDpsi);
    const sinStep = Math.sin(stepDpsi);

    const stanceDx = effVx * stanceSec;
    const stanceDz = effVz * stanceSec;
    const stanceDpsi = effOmega * stanceSec;

    const comShiftX =
      this.ablations.comShiftEnabled && this.swingRatio < 0.40 && this.comShiftMm > 0.1
        ? this.comShiftMm * creepComWave(this.phase)
        : 0.0;

    const newlyLandedLegs = [];
    let allNearNeutral = true;

    for (let leg = 0; leg < 4; leg++) {
      const mathCfg = this.mathLegs[leg];
      const st = this.steerState[leg];
      const legPhase = (this.phase + this.legPhaseOffsets[leg]) % 1.0;
      const n = getNeutralFootBody(mathCfg, 0.0);
      const wBody = {
        x: effVx - effOmega * n.z,
        z: effVz + effOmega * n.x,
      };

      if (legPhase < this.swingRatio) {
        if (!st.inSwing) {
          st.inSwing = true;
          st.swingStartX = st.lastFootX;
          st.swingStartZ = st.lastFootZ;
          st.anchorWorld = null;
        }
        const u = legPhase / this.swingRatio;
        const lift = this.ablations.trapezoidSwing ? swingLiftTrapezoid(u) : swingLiftSin2(u);
        const h = this.ablations.trapezoidSwing ? swingSweepHermite(u) : smoothstep01(u);
        const tgt = se2FootFromNeutral(mathCfg, +0.5, stanceDx, stanceDz, stanceDpsi);

        st.lastFootX = st.swingStartX + h * (tgt.x - st.swingStartX);
        st.lastFootZ = st.swingStartZ + h * (tgt.z - st.swingStartZ);

        this._commandLegBodyWithPose(
          leg,
          st.lastFootX,
          st.lastFootZ,
          comShiftX,
          baseY + this.liftHeightMm * lift,
          KINEMATICS_CONSTANTS.SWING_RADIAL_CLEARANCE * lift,
          legPhase,
          u,
          wBody,
          dt
        );
        allNearNeutral = false;
      } else {
        if (st.inSwing) {
          st.inSwing = false;
          newlyLandedLegs.push(leg);
        }
        const u = (legPhase - this.swingRatio) / (1.0 - this.swingRatio);
        if (this.ablations.continuousStanceInteg) {
          const rx = st.lastFootX - stepDx;
          const rz = st.lastFootZ - stepDz;
          st.lastFootX = rx * cosStep + rz * sinStep;
          st.lastFootZ = -rx * sinStep + rz * cosStep;
        } else {
          const pTau = se2FootFromNeutral(mathCfg, 0.5 - u, stanceDx, stanceDz, stanceDpsi);
          st.lastFootX = pTau.x;
          st.lastFootZ = pTau.z;
        }

        this._commandLegBodyWithPose(leg, st.lastFootX, st.lastFootZ, comShiftX, baseY, 0.0, legPhase, u, wBody, dt);

        if (Math.abs(st.lastFootX - n.x) > 2.5 || Math.abs(st.lastFootZ - n.z) > 2.5) {
          allNearNeutral = false;
        }
      }
    }

    this._finalizeStepPhysics(dt, stepDx, stepDz, stepDpsi, newlyLandedLegs);

    if (stoppingZero && allNearNeutral && Math.abs(comShiftX) < 1.5) {
      this.stop(true);
    }
  }

  _executeDirectLegsStep(dt) {
    const cycleSec = this.cycleMs * 0.001;
    const stanceSec = (1.0 - this.swingRatio) * cycleSec;
    this.phase = (this.phase + dt / cycleSec) % 1.0;

    const newlyLandedLegs = [];

    for (let leg = 0; leg < 4; leg++) {
      const cfg = this.legs[leg];
      const st = this.steerState[leg];
      const tel = this.legTelemetry[leg];
      const prevFootBody = tel.jointsBody ? { ...tel.jointsBody.foot } : null;
      const vec = this.directVectors[leg];

      const res = solveLegSteerAndSweep(cfg, vec.x, vec.z, st.currPhi0, stanceSec, {
        enableSteering: this.ablations.adaptiveSteering,
        enableSplay: this.ablations.splayPreference,
        maxSteerPhi: this.chassisParams.maxSteerPhiRad,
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
        if (st.inSwing) {
          st.inSwing = false;
          st.currPhi0 = st.targetPhi0;
          newlyLandedLegs.push(leg);
        }
        const u = (legPhase - this.swingRatio) / (1.0 - this.swingRatio);
        uSub = u;
        phiCmd = clamp(st.currPhi0 + (1.0 - 2.0 * u) * dPhi, cfg.phiMinRad, cfg.phiMaxRad);
      }

      st.lastPhiCmd = phiCmd;
      if (this.ablations.chordCompensation) {
        const cosSweep = Math.cos(phiCmd - st.currPhi0);
        if (cosSweep > 0.7) rCmd /= cosSweep;
      }

      const planar = solvePlanarIK(
        rCmd - KINEMATICS_CONSTANTS.L0,
        clamp(yCmd, KINEMATICS_CONSTANTS.Y_MIN, KINEMATICS_CONSTANTS.Y_MAX)
      );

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

      this._commitLegAngles(leg, { phi: phiCmd, alpha: planar.alpha, beta: planar.beta }, planar.status, true, dt);

      if (prevFootBody && dt > 1e-5) {
        tel.actualPushVelBody = {
          x: (tel.jointsBody.foot.x - prevFootBody.x) / dt,
          z: (tel.jointsBody.foot.z - prevFootBody.z) / dt,
        };
      }
      tel.prevFootBody = { ...tel.jointsBody.foot };
    }

    // Solve true body motion purely from planted feet!
    const startPose = { ...this.worldPose };
    const continuingPlantedCount = [0, 1, 2, 3].filter(
      (i) => !this.steerState[i].inSwing && this.steerState[i].anchorWorld && !newlyLandedLegs.includes(i)
    ).length;

    if (continuingPlantedCount > 0) {
      this._solveBodyFromStanceFeet(dt);
      for (const leg of newlyLandedLegs) {
        const fw = this.bodyToWorldPoint(this.legTelemetry[leg].jointsBody.foot);
        this.steerState[leg].anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
      }
      if (newlyLandedLegs.length > 0) {
        this._solveBodyFromStanceFeet(null);
      }
    } else {
      for (const leg of newlyLandedLegs) {
        const fw = this.bodyToWorldPoint(this.legTelemetry[leg].jointsBody.foot);
        this.steerState[leg].anchorWorld = { x: fw.x, y: 0.0, z: fw.z };
      }
      this._solveBodyFromStanceFeet(dt);
    }

    // Recompute realized velocity over the full tick
    const dWx = this.worldPose.x - startPose.x;
    const dWz = this.worldPose.z - startPose.z;
    const dPsi = this.worldPose.psi - startPose.psi;
    const midPsi = startPose.psi + 0.5 * dPsi;
    this.realizedTwistBody = {
      vx: (dWx * Math.cos(midPsi) + dWz * Math.sin(midPsi)) / dt,
      vz: (-dWx * Math.sin(midPsi) + dWz * Math.cos(midPsi)) / dt,
      omega: dPsi / dt,
    };
    this.effectiveTwist = { ...this.realizedTwistBody };

    if (this.tickCount % 3 === 0) {
      this.bodyTrail.push({ x: this.worldPose.x, z: this.worldPose.z });
      if (this.bodyTrail.length > 600) this.bodyTrail.shift();
    }

    this._computeActualStanceCompatibilityReport();
    this._refreshWorldPositionsAndSlip();
  }

  _commitLegAngles(legIndex, cmdAngles, ikStatus, applySlewLimit = false, dt = GAIT_LIMITS.SUBOPERATION_TICK_S) {
    const cfg = this.legs[legIndex];
    const tel = this.legTelemetry[legIndex];
    tel.commandedAngles = { ...cmdAngles };
    tel.ikStatus = ikStatus;

    let rateLimitedCmd = { ...cmdAngles };
    if (applySlewLimit && this.ablations.hardwareServoClamp && tel.actualAngles && dt > 1e-5) {
      rateLimitedCmd = {
        phi: moveTowards(tel.actualAngles.phi, cmdAngles.phi, GAIT_LIMITS.FS90_SLEW_RADS * dt),
        alpha: moveTowards(tel.actualAngles.alpha, cmdAngles.alpha, GAIT_LIMITS.ALPHA_SLEW_RADS * dt),
        beta: moveTowards(tel.actualAngles.beta, cmdAngles.beta, GAIT_LIMITS.BETA_SLEW_RADS * dt),
      };
    }

    let actualAngles = { ...rateLimitedCmd };
    if (this.ablations.hardwareServoClamp) {
      const hw = emulateHardwareServos(cfg, rateLimitedCmd, true);
      actualAngles = hw.actualAngles;
      tel.servoDeg = hw.servoDeg;
      tel.pulseUs = hw.pulseUs;
      tel.clampedFlags = hw.clampedFlags;
    } else {
      const hw = emulateHardwareServos(cfg, rateLimitedCmd, false);
      tel.servoDeg = hw.servoDeg;
      tel.pulseUs = hw.pulseUs;
      tel.clampedFlags = { phi: false, alpha: false, beta: false };
    }

    tel.actualAngles = actualAngles;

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

  // Evaluate LSQ compatibility on ACTUAL physical foot velocities in body frame (actualPushVelBody)!
  // This reveals real incompatibility even in TWIST mode when phi_0 is clamped to 22.9 deg during pure crab strafe!
  _computeActualStanceCompatibilityReport() {
    const stanceItems = [];
    for (let leg = 0; leg < 4; leg++) {
      const tel = this.legTelemetry[leg];
      if (!tel.inSwing && tel.jointsBody) {
        stanceItems.push({
          legIndex: leg,
          x: tel.jointsBody.foot.x,
          z: tel.jointsBody.foot.z,
          vx: tel.actualPushVelBody.x,
          vz: tel.actualPushVelBody.z,
        });
      }
    }
    this.lsqResult = solveLeastSquaresBodyTwist(stanceItems);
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

      if (!tel.inSwing && st.anchorWorld) {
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

      if (this.tickCount % 2 === 0 && this.mode !== MOTION_MODE.IDLE) {
        const last = st.footTrail[st.footTrail.length - 1];
        if (!last || Math.hypot(fw.x - last.x, fw.y - last.y, fw.z - last.z) > 1.5) {
          st.footTrail.push({ x: fw.x, y: fw.y, z: fw.z, inSwing: tel.inSwing });
          if (st.footTrail.length > 180) st.footTrail.shift();
        }
      }
    }
  }

  // Exact floor intersection contour of leg i's TRUE 3D joint-limit workspace with y_world = 0!
  // Accounts for current body height, roll, and pitch!
  computeLegTrueFloorSliceWorld(legIndex, phiSamples = 28) {
    const cfg = this.legs[legIndex];
    const env = this.workspaceEnvelopes[legIndex];
    if (!env) return null;
    const lim = env.limits;

    const phiLo = this.ablations.hardwareServoClamp ? lim.phiMin : KINEMATICS_CONSTANTS.PHI_MIN;
    const phiHi = this.ablations.hardwareServoClamp ? lim.phiMax : KINEMATICS_CONSTANTS.PHI_MAX;

    // In Body Frame, floor y_world = 0 satisfies:
    // worldPose.y + r_world.y(x_k, y_k, z_k) = 0!
    // Let's find y_н(phi, R) on the floor plane! Since y_world is linear in y_н:
    //   y_world(R, y_н) = y_w0(R) + k_y * y_н = 0  =>  y_н_floor(R) = -y_w0(R) / k_y!
    // One fixed-point iteration on R gives exact tilted-plane intersection to < 0.05 mm!
    const eyWorld = rotateBodyToWorldVec({ x: 0, y: 1, z: 0 }, this.worldPose.roll, this.worldPose.pitch, this.worldPose.psi);
    const ky = eyWorld.y;
    if (Math.abs(ky) < 0.2) return null;

    const outerArc = [];
    const innerArc = [];

    for (let k = 0; k <= phiSamples; k++) {
      const phi = phiLo + (k / phiSamples) * (phiHi - phiLo);
      const cp = Math.cos(phi);
      const sp = Math.sin(phi);

      // Estimate floor height y_н at nominal R = 70 mm, then refine at rMin & rMax
      const evalFloorYAtR = (R) => {
        const ptB0 = legToBody(cfg, { x: R * sp, y: 0, z: R * cp });
        const w0 = this.bodyToWorldPoint(ptB0);
        return -w0.y / ky;
      };

      const yFloorMid = evalFloorYAtR(KINEMATICS_CONSTANTS.HOME_R);
      const b0 = computeTrueRadialBoundsAtY(yFloorMid, lim);
      if (!b0) continue;

      const bMinRef = computeTrueRadialBoundsAtY(evalFloorYAtR(b0.rMin), lim) || b0;
      const bMaxRef = computeTrueRadialBoundsAtY(evalFloorYAtR(b0.rMax), lim) || b0;

      const rInner = bMinRef.rMin;
      const rOuter = bMaxRef.rMax;
      if (rOuter <= rInner + 0.5) continue;

      const wOuter = this.bodyToWorldPoint(legToBody(cfg, { x: rOuter * sp, y: evalFloorYAtR(rOuter), z: rOuter * cp }));
      const wInner = this.bodyToWorldPoint(legToBody(cfg, { x: rInner * sp, y: evalFloorYAtR(rInner), z: rInner * cp }));

      outerArc.push({ x: wOuter.x, y: 0.35, z: wOuter.z });
      innerArc.push({ x: wInner.x, y: 0.35, z: wInner.z });
    }

    if (outerArc.length < 2) return null;
    const contour = [...outerArc, ...innerArc.reverse(), outerArc[0]];
    return { contour, phiLo, phiHi };
  }

  // Instantaneous Center of Velocity (МЦС C) computed from ACTUAL realized body twist!
  getInstantaneousCenterWorld() {
    const { vx, vz, omega } = this.realizedTwistBody;
    if (Math.abs(omega) < 0.03) return null;
    const rCx = -vz / omega;
    const rCz = vx / omega;
    if (Math.hypot(rCx, rCz) > 1500) return null;

    const cPsi = Math.cos(this.worldPose.psi);
    const sPsi = Math.sin(this.worldPose.psi);
    return {
      bodyX: rCx,
      bodyZ: rCz,
      worldX: this.worldPose.x + (rCx * cPsi - rCz * sPsi),
      worldZ: this.worldPose.z + (rCx * sPsi + rCz * cPsi),
    };
  }

  getSupportPolygonAndCoM() {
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

    let inside = false;
    let minEdgeDistMm = 0;

    if (polygon.length >= 3) {
      let minSigned = Infinity;
      for (let i = 0; i < polygon.length; i++) {
        const a = polygon[i];
        const b = polygon[(i + 1) % polygon.length];
        const ex = b.x - a.x;
        const ez = b.z - a.z;
        const len = Math.hypot(ex, ez);
        if (len > 1e-3) {
          const signedDist = -(ex * (comProj.z - a.z) - ez * (comProj.x - a.x)) / len;
          if (signedDist < minSigned) minSigned = signedDist;
        }
      }
      minEdgeDistMm = minSigned;
      inside = minSigned >= -0.5;
    } else if (polygon.length === 2) {
      const [a, b] = polygon;
      const len = Math.hypot(b.x - a.x, b.z - a.z);
      const dist = len > 1e-3 ? Math.abs((b.x - a.x) * (comProj.z - a.z) - (b.z - a.z) * (comProj.x - a.x)) / len : 0;
      minEdgeDistMm = -dist;
      inside = dist < 8.0;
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
      h.detJ[i].push(Math.abs(tel.jacobianDet) / 1000.0);
      h.slipMm[i].push(tel.slipNormMm);
      h.liftMm[i].push(tel.jointsWorld ? tel.jointsWorld.foot.y : 0);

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

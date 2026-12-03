// ============================================================================
// SPImulaDOR — Three.js 3D Kinematic Stick-and-Box Visualizer (v2)
// Features:
//   - Honest Foot-Driven 6-DOF Body Pose rendering
//   - TRUE 3D Joint-Space FK Reachability Cage (4 circular arcs in vertical
//     planes phi_min, phi_curr, phi_max + exact analytical floor slice y_world=0)
//   - Ghost Odometry Marker & Dashed Trail (shows what MCU thinks vs where legs
//     actually pushed the robot!)
// ============================================================================

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { KINEMATICS_CONSTANTS, legToBody } from './kinematics.js';

export function toThreeVec(pt, yOffset = 0) {
  return new THREE.Vector3(pt.x, (pt.y ?? 0) + yOffset, -pt.z);
}

export class SpidorScene3D {
  constructor(container, engine) {
    this.container = container;
    this.engine = engine;

    this.followCamera = true;
    this.showWorkspaceSectors = true; // True floor slice + current leg vertical 4-arc envelope
    this.show3DWorkspaceCage = false; // Full 3D swept wireframe cage for all 4 legs
    this.showVelocityVectors = true;
    this.showSupportPolygon = true;
    this.showTrails = true;
    this.showGhostOdom = true;
    this.showICM = true;

    this._initRendererAndScene();
    this._buildFloor();
    this._buildRobotStickAndBox();
    this._buildOverlays();
    this._bindResize();
  }

  _initRendererAndScene() {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0b101b);
    this.scene.fog = new THREE.FogExp2(0x0b101b, 0.00045);

    const w = this.container.clientWidth || 800;
    const h = this.container.clientHeight || 600;
    this.camera = new THREE.PerspectiveCamera(44, w / h, 2, 8000);
    this.camera.position.set(260, 230, 290);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(w, h);
    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.set(0, 45, 0);
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.minDistance = 80;
    this.controls.maxDistance = 2400;

    const ambient = new THREE.AmbientLight(0xdbeafe, 0.78);
    this.scene.add(ambient);

    const dirLight = new THREE.DirectionalLight(0xffffff, 1.15);
    dirLight.position.set(220, 450, 250);
    this.scene.add(dirLight);

    const backLight = new THREE.DirectionalLight(0x60a5fa, 0.4);
    backLight.position.set(-200, 180, -220);
    this.scene.add(backLight);

    this._lastFollowTarget = new THREE.Vector3(0, 0, 0);
  }

  _buildFloor() {
    const minorGrid = new THREE.GridHelper(4000, 200, 0x1e293b, 0x131c2e);
    minorGrid.position.y = -0.2;
    this.scene.add(minorGrid);

    const majorGrid = new THREE.GridHelper(4000, 40, 0x334155, 0x1e293b);
    majorGrid.position.y = 0.0;
    this.scene.add(majorGrid);

    // World origin axes O: +X_world (Right = Red), +Y_world (Up = Green), +Z_world (Forward = Blue)
    const originAxes = new THREE.Group();
    originAxes.add(this._makeLine([new THREE.Vector3(0, 0.5, 0), new THREE.Vector3(120, 0.5, 0)], 0xef4444));
    originAxes.add(this._makeLine([new THREE.Vector3(0, 0.5, 0), new THREE.Vector3(0, 120, 0)], 0x22c55e));
    originAxes.add(this._makeLine([new THREE.Vector3(0, 0.5, 0), new THREE.Vector3(0, 0.5, -120)], 0x3b82f6));
    this.scene.add(originAxes);
  }

  _makeLine(points, colorHex, opacity = 1.0, dashed = false) {
    const geom = new THREE.BufferGeometry().setFromPoints(points);
    const mat = dashed
      ? new THREE.LineDashedMaterial({ color: colorHex, dashSize: 5, gapSize: 4, transparent: opacity < 1, opacity })
      : new THREE.LineBasicMaterial({ color: colorHex, transparent: opacity < 1, opacity });
    const line = new THREE.Line(geom, mat);
    if (dashed) line.computeLineDistances();
    return line;
  }

  _createStickCylinder(radius, colorHex) {
    const geom = new THREE.CylinderGeometry(radius, radius, 1.0, 12);
    geom.translate(0, 0.5, 0);
    const mat = new THREE.MeshStandardMaterial({
      color: colorHex,
      roughness: 0.35,
      metalness: 0.25,
    });
    return new THREE.Mesh(geom, mat);
  }

  _orientStick(mesh, pA, pB) {
    const dir = new THREE.Vector3().subVectors(pB, pA);
    const len = dir.length();
    mesh.position.copy(pA);
    if (len < 1e-4) {
      mesh.visible = false;
      return;
    }
    mesh.visible = true;
    mesh.scale.set(1, len, 1);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
  }

  _buildRobotStickAndBox() {
    // Rectangular chassis body
    this.chassisMeshGroup = new THREE.Group();
    this.scene.add(this.chassisMeshGroup);

    this.chassisBoxGeom = new THREE.BoxGeometry(1, 1, 1);
    const boxMat = new THREE.MeshStandardMaterial({
      color: 0x1d4ed8,
      transparent: true,
      opacity: 0.32,
      roughness: 0.4,
      metalness: 0.2,
    });
    this.chassisBox = new THREE.Mesh(this.chassisBoxGeom, boxMat);
    this.chassisMeshGroup.add(this.chassisBox);

    this.chassisEdges = new THREE.LineSegments(
      new THREE.EdgesGeometry(this.chassisBoxGeom),
      new THREE.LineBasicMaterial({ color: 0x60a5fa })
    );
    this.chassisMeshGroup.add(this.chassisEdges);

    this.noseArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, -1),
      new THREE.Vector3(0, 0, 0),
      55,
      0x38bdf8,
      12,
      7
    );
    this.chassisMeshGroup.add(this.noseArrow);

    const poleSphere = new THREE.Mesh(
      new THREE.SphereGeometry(3.5, 14, 14),
      new THREE.MeshBasicMaterial({ color: 0xffffff })
    );
    this.chassisMeshGroup.add(poleSphere);

    // Ghost wireframe frame showing Controller's Expected Dead-Reckoning Odometry!
    this.ghostChassisGroup = new THREE.Group();
    this.ghostEdges = new THREE.LineSegments(
      new THREE.EdgesGeometry(this.chassisBoxGeom),
      new THREE.LineDashedMaterial({ color: 0xa855f7, dashSize: 6, gapSize: 4, transparent: true, opacity: 0.55 })
    );
    this.ghostEdges.computeLineDistances();
    this.ghostChassisGroup.add(this.ghostEdges);
    this.ghostNoseArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, -1),
      new THREE.Vector3(0, 0, 0),
      48,
      0xa855f7,
      9,
      5
    );
    this.ghostChassisGroup.add(this.ghostNoseArrow);
    this.scene.add(this.ghostChassisGroup);

    // 4 Three-DOF "Stick" Legs + True Reachability Envelopes
    this.legVisuals = [];
    for (let i = 0; i < 4; i++) {
      const cfg = this.engine.legs[i];
      const col = new THREE.Color(cfg.color).getHex();

      const coxaStick = this._createStickCylinder(2.6, 0x6366f1);   // L0 = 25 mm
      const femurStick = this._createStickCylinder(2.4, 0xe2e8f0);  // L1 = 70 mm
      const tibiaStick = this._createStickCylinder(2.2, col);       // L2 = 70 mm

      const jointMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.3 });
      const hipJoint = new THREE.Mesh(new THREE.SphereGeometry(4.0, 12, 12), new THREE.MeshStandardMaterial({ color: col }));
      const alphaJoint = new THREE.Mesh(new THREE.SphereGeometry(3.4, 12, 12), jointMat);
      const kneeJoint = new THREE.Mesh(new THREE.SphereGeometry(3.4, 12, 12), jointMat);
      const footTip = new THREE.Mesh(
        new THREE.SphereGeometry(4.2, 14, 14),
        new THREE.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: 0.35 })
      );

      const anchorRing = new THREE.Mesh(
        new THREE.RingGeometry(4.5, 7.0, 20),
        new THREE.MeshBasicMaterial({ color: col, side: THREE.DoubleSide, transparent: true, opacity: 0.85 })
      );
      anchorRing.rotation.x = -Math.PI / 2;
      anchorRing.visible = false;

      const slipLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0xef4444);
      slipLine.visible = false;

      const steerAxisLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], col, 0.5, true);

      // Actual physical push velocity arrow of foot in body frame (orange)
      const footVelArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 30, 0xf97316, 8, 5);

      // 1) TRUE floor intersection contour (exact slice of 3D FK joint limits with y_world = 0)
      const floorSliceLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], col, 0.55);

      // 2) TRUE vertical 4-arc planar reachability profile in the leg's CURRENT phi_i plane!
      const currPlaneEnvelope = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], col, 0.32, true);

      // 3) Full 3D swept reachability cage (end-cap 4-arc loops at phi_min & phi_max + 4 swept corner arcs)
      const cageLines = Array.from({ length: 6 }, () => this._makeLine([new THREE.Vector3(), new THREE.Vector3()], col, 0.24));

      const trailLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], col, 0.65);

      this.scene.add(
        coxaStick,
        femurStick,
        tibiaStick,
        hipJoint,
        alphaJoint,
        kneeJoint,
        footTip,
        anchorRing,
        slipLine,
        steerAxisLine,
        footVelArrow,
        floorSliceLine,
        currPlaneEnvelope,
        trailLine,
        ...cageLines
      );

      this.legVisuals.push({
        coxaStick,
        femurStick,
        tibiaStick,
        hipJoint,
        alphaJoint,
        kneeJoint,
        footTip,
        anchorRing,
        slipLine,
        steerAxisLine,
        footVelArrow,
        floorSliceLine,
        currPlaneEnvelope,
        cageLines,
        trailLine,
      });
    }
  }

  _buildOverlays() {
    this.supportOutline = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0x22c55e, 0.9);
    this.scene.add(this.supportOutline);

    this.supportMeshGeom = new THREE.BufferGeometry();
    this.supportMeshMat = new THREE.MeshBasicMaterial({
      color: 0x22c55e,
      transparent: true,
      opacity: 0.13,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.supportMesh = new THREE.Mesh(this.supportMeshGeom, this.supportMeshMat);
    this.scene.add(this.supportMesh);

    this.comPlumbLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0xfacc15, 0.7, true);
    this.comFloorDot = new THREE.Mesh(
      new THREE.SphereGeometry(4.5, 14, 14),
      new THREE.MeshBasicMaterial({ color: 0xfacc15 })
    );
    this.scene.add(this.comPlumbLine, this.comFloorDot);

    // Actual realized body velocity arrow (cyan) & Commanded target velocity arrow (purple)
    this.bodyVelArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), 40, 0x38bdf8, 11, 6);
    this.cmdVelArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), 40, 0xa855f7, 9, 5);
    this.scene.add(this.bodyVelArrow, this.cmdVelArrow);

    // Actual foot-driven body trail (bright cyan-white) & Expected controller odometry trail (purple dashed)
    this.bodyTrailLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0x38bdf8, 0.85);
    this.expectedTrailLine = this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0xa855f7, 0.65, true);
    this.scene.add(this.bodyTrailLine, this.expectedTrailLine);

    this.icmGroup = new THREE.Group();
    const icmPole = new THREE.Mesh(
      new THREE.CylinderGeometry(2.0, 2.0, 45, 12),
      new THREE.MeshBasicMaterial({ color: 0xf43f5e })
    );
    icmPole.position.y = 22.5;
    this.icmGroup.add(icmPole);
    this.icmRays = [0, 1, 2, 3].map(() => this._makeLine([new THREE.Vector3(), new THREE.Vector3()], 0xf43f5e, 0.35, true));
    this.icmRays.forEach((r) => this.icmGroup.add(r));
    this.icmGroup.visible = false;
    this.scene.add(this.icmGroup);

    this.gotoMarker = new THREE.Mesh(
      new THREE.RingGeometry(10, 14, 24),
      new THREE.MeshBasicMaterial({ color: 0xa855f7, side: THREE.DoubleSide })
    );
    this.gotoMarker.rotation.x = -Math.PI / 2;
    this.gotoMarker.position.y = 0.8;
    this.gotoMarker.visible = false;
    this.scene.add(this.gotoMarker);
  }

  _updateGeometryPoints(lineObj, points3D) {
    if (!points3D || points3D.length < 2) {
      lineObj.visible = false;
      return;
    }
    lineObj.visible = true;
    lineObj.geometry.dispose();
    lineObj.geometry = new THREE.BufferGeometry().setFromPoints(points3D);
    if (lineObj.material.isLineDashedMaterial) {
      lineObj.computeLineDistances();
    }
  }

  setCameraPreset(preset) {
    const center = toThreeVec(this.engine.bodyToWorldPoint({ x: 0, y: 0, z: 0 }));
    this.controls.target.set(center.x, 35, center.z);
    if (preset === 'top') {
      this.camera.position.set(center.x, 480, center.z + 0.01);
    } else if (preset === 'side') {
      this.camera.position.set(center.x + 390, 95, center.z);
    } else if (preset === 'front') {
      this.camera.position.set(center.x, 110, center.z - 370);
    } else {
      this.camera.position.set(center.x + 250, 220, center.z + 270);
    }
    this.controls.update();
  }

  syncWithEngine() {
    const eng = this.engine;

    // 1. Update True Foot-Driven Rectangular Chassis Box
    const widthX = Math.max(26, eng.chassisParams.hipOffsetX * 2.0);
    const lengthZ = Math.max(38, eng.chassisParams.hipOffsetZ * 2.0);
    const thickY = eng.chassisParams.bodyThicknessY;

    this.chassisBox.scale.set(widthX, thickY, lengthZ);
    this.chassisEdges.scale.set(widthX, thickY, lengthZ);

    const originW = toThreeVec(eng.bodyToWorldPoint({ x: 0, y: 0, z: 0 }));
    const exW = toThreeVec(eng.bodyToWorldPoint({ x: 1, y: 0, z: 0 })).sub(originW).normalize();
    const eyW = toThreeVec(eng.bodyToWorldPoint({ x: 0, y: 1, z: 0 })).sub(originW).normalize();
    const ezMinusW = originW.clone().sub(toThreeVec(eng.bodyToWorldPoint({ x: 0, y: 0, z: 1 }))).normalize();

    const rotMat = new THREE.Matrix4().makeBasis(exW, eyW, ezMinusW);
    this.chassisMeshGroup.position.copy(originW);
    this.chassisMeshGroup.quaternion.setFromRotationMatrix(rotMat);
    this.noseArrow.setLength(Math.max(45, lengthZ * 0.5 + 28), 12, 7);

    // Update Ghost Expected Odometry Box (shows divergence when legs slip or steer clamps!)
    const odomDist = Math.hypot(eng.expectedOdomPose.x - eng.worldPose.x, eng.expectedOdomPose.z - eng.worldPose.z);
    const odomYawDiff = Math.abs(eng.expectedOdomPose.psi - eng.worldPose.psi);
    if (this.showGhostOdom && (odomDist > 4.0 || odomYawDiff > 0.04)) {
      this.ghostEdges.scale.set(widthX, thickY, lengthZ);
      this.ghostChassisGroup.position.set(eng.expectedOdomPose.x, -KINEMATICS_CONSTANTS.HOME_Y, -eng.expectedOdomPose.z);
      this.ghostChassisGroup.rotation.set(0, eng.expectedOdomPose.psi, 0);
      this.ghostChassisGroup.visible = true;
    } else {
      this.ghostChassisGroup.visible = false;
    }

    if (this.followCamera) {
      const delta = new THREE.Vector3(originW.x - this._lastFollowTarget.x, 0, originW.z - this._lastFollowTarget.z);
      this.camera.position.add(delta);
      this.controls.target.add(delta);
    }
    this._lastFollowTarget.copy(originW);

    // 2. Update 4 Stick Legs & True FK Reachability Boundaries
    for (let i = 0; i < 4; i++) {
      const cfg = eng.legs[i];
      const tel = eng.legTelemetry[i];
      const st = eng.steerState[i];
      const vis = this.legVisuals[i];
      const jw = tel.jointsWorld;

      const pHip = toThreeVec(jw.hip);
      const pCoxa = toThreeVec(jw.coxa);
      const pKnee = toThreeVec(jw.knee);
      const pFoot = toThreeVec(jw.foot);

      this._orientStick(vis.coxaStick, pHip, pCoxa);
      this._orientStick(vis.femurStick, pCoxa, pKnee);
      this._orientStick(vis.tibiaStick, pKnee, pFoot);

      vis.hipJoint.position.copy(pHip);
      vis.alphaJoint.position.copy(pCoxa);
      vis.kneeJoint.position.copy(pKnee);
      vis.footTip.position.copy(pFoot);

      const anyClamp = tel.ikStatus !== 'OK' || tel.clampedFlags.phi || tel.clampedFlags.alpha || tel.clampedFlags.beta;
      vis.tibiaStick.material.color.set(anyClamp ? 0xef4444 : cfg.color);

      // Stance anchor & ground-truth slip vector
      if (tel.anchorWorld) {
        const pAnc = toThreeVec(tel.anchorWorld, 0.5);
        vis.anchorRing.position.copy(pAnc);
        vis.anchorRing.visible = true;

        if (tel.slipNormMm > 0.3) {
          this._updateGeometryPoints(vis.slipLine, [pAnc, new THREE.Vector3(pFoot.x, 0.9, pFoot.z)]);
        } else {
          vis.slipLine.visible = false;
        }
      } else {
        vis.anchorRing.visible = false;
        vis.slipLine.visible = false;
      }

      // TRUE FK Workspace Visualization
      const env = eng.workspaceEnvelopes[i];
      if (this.showWorkspaceSectors && env) {
        // Steered base axis on floor along currPhi0
        const nb = {
          x: cfg.hipX + cfg.s * (KINEMATICS_CONSTANTS.HOME_R + 25) * Math.cos(tel.currPhi0),
          y: 0,
          z: cfg.hipZ + (KINEMATICS_CONSTANTS.HOME_R + 25) * Math.sin(tel.currPhi0),
        };
        const pHipFloor = new THREE.Vector3(pHip.x, 0.6, pHip.z);
        const pSteerEnd = toThreeVec(eng.bodyToWorldPoint(nb));
        pSteerEnd.y = 0.6;
        this._updateGeometryPoints(vis.steerAxisLine, [pHipFloor, pSteerEnd]);

        // (A) Exact intersection contour of true 3D joint-limit volume with floor y_world = 0
        const slice = eng.computeLegTrueFloorSliceWorld(i, 28);
        if (slice && slice.contour.length >= 3) {
          const pts3D = slice.contour.map((p) => toThreeVec(p));
          this._updateGeometryPoints(vis.floorSliceLine, pts3D);
        } else {
          vis.floorSliceLine.visible = false;
        }

        // (B) Exact 4-arc curvilinear reachability boundary in the leg's CURRENT vertical plane phi_i!
        const curPhi = tel.actualAngles.phi;
        const sp = Math.sin(curPhi);
        const cp = Math.cos(curPhi);
        const planePts = env.loop.map((ry) => {
          const bPt = legToBody(cfg, { x: ry.R * sp, y: ry.y, z: ry.R * cp });
          return toThreeVec(eng.bodyToWorldPoint(bPt));
        });
        this._updateGeometryPoints(vis.currPlaneEnvelope, planePts);
      } else {
        vis.steerAxisLine.visible = false;
        vis.floorSliceLine.visible = false;
        vis.currPlaneEnvelope.visible = false;
      }

      // Optional Full 3D Reachability Swept Cage (end-cap 4-arc loops at phiMin & phiMax + 4 corner arcs)
      if (this.show3DWorkspaceCage && env) {
        const lim = env.limits;
        const phiLo = eng.ablations.hardwareServoClamp ? lim.phiMin : KINEMATICS_CONSTANTS.PHI_MIN;
        const phiHi = eng.ablations.hardwareServoClamp ? lim.phiMax : KINEMATICS_CONSTANTS.PHI_MAX;

        const buildPlaneLoopAtPhi = (phiVal) => {
          const sp = Math.sin(phiVal), cp = Math.cos(phiVal);
          return env.loop.map((ry) => toThreeVec(eng.bodyToWorldPoint(legToBody(cfg, { x: ry.R * sp, y: ry.y, z: ry.R * cp }))));
        };

        this._updateGeometryPoints(vis.cageLines[0], buildPlaneLoopAtPhi(phiLo));
        this._updateGeometryPoints(vis.cageLines[1], buildPlaneLoopAtPhi(phiHi));

        // 4 corner/extremum points of env.loop swept across [phiLo..phiHi]
        const nArc = 26; // matches samplesPerArc in _rebuildWorkspaceEnvelopes
        const cornerIndices = [0, nArc, 2 * nArc, 3 * nArc];
        for (let cIdx = 0; cIdx < 4; cIdx++) {
          const ry = env.loop[cornerIndices[cIdx]] || env.loop[0];
          const arcPts = [];
          for (let s = 0; s <= 18; s++) {
            const phi = phiLo + (s / 18) * (phiHi - phiLo);
            const bPt = legToBody(cfg, { x: ry.R * Math.sin(phi), y: ry.y, z: ry.R * Math.cos(phi) });
            arcPts.push(toThreeVec(eng.bodyToWorldPoint(bPt)));
          }
          this._updateGeometryPoints(vis.cageLines[2 + cIdx], arcPts);
        }
      } else {
        vis.cageLines.forEach((l) => { l.visible = false; });
      }

      // Actual physical foot velocity arrow in body frame
      const vMag = Math.hypot(tel.actualPushVelBody.x, tel.actualPushVelBody.z);
      if (this.showVelocityVectors && vMag > 1.5 && !tel.inSwing) {
        const vw = eng.bodyVecToWorld(tel.actualPushVelBody.x, tel.actualPushVelBody.z);
        const dir3 = new THREE.Vector3(vw.x, 0, -vw.z).normalize();
        vis.footVelArrow.position.set(pFoot.x, Math.max(2.0, pFoot.y), pFoot.z);
        vis.footVelArrow.setDirection(dir3);
        vis.footVelArrow.setLength(Math.min(75, vMag * 0.48), 8, 5);
        vis.footVelArrow.visible = true;
      } else {
        vis.footVelArrow.visible = false;
      }

      if (this.showTrails && st.footTrail.length >= 2) {
        const pts = st.footTrail.map((pt) => toThreeVec(pt));
        this._updateGeometryPoints(vis.trailLine, pts);
      } else {
        vis.trailLine.visible = false;
      }
    }

    // 3. Support Polygon & CoM Projection
    const sup = eng.getSupportPolygonAndCoM();
    if (this.showSupportPolygon && sup.polygon.length >= 2) {
      const poly3D = sup.polygon.map((p) => new THREE.Vector3(p.x, 0.45, -p.z));
      poly3D.push(poly3D[0].clone());
      this._updateGeometryPoints(this.supportOutline, poly3D);

      const okColor = sup.inside ? 0x22c55e : 0xef4444;
      this.supportOutline.material.color.setHex(okColor);
      this.supportMeshMat.color.setHex(okColor);

      if (sup.polygon.length >= 3) {
        const verts = [];
        for (let k = 1; k < sup.polygon.length - 1; k++) {
          const p0 = sup.polygon[0];
          const p1 = sup.polygon[k];
          const p2 = sup.polygon[k + 1];
          verts.push(p0.x, 0.35, -p0.z, p1.x, 0.35, -p1.z, p2.x, 0.35, -p2.z);
        }
        this.supportMeshGeom.dispose();
        this.supportMeshGeom = new THREE.BufferGeometry();
        this.supportMeshGeom.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
        this.supportMesh.geometry = this.supportMeshGeom;
        this.supportMesh.visible = true;
      } else {
        this.supportMesh.visible = false;
      }

      const pComFloor = new THREE.Vector3(sup.comProj.x, 0.9, -sup.comProj.z);
      this.comFloorDot.position.copy(pComFloor);
      this.comFloorDot.material.color.setHex(sup.inside ? 0xfacc15 : 0xef4444);
      this.comFloorDot.visible = true;
      this._updateGeometryPoints(this.comPlumbLine, [originW, pComFloor]);
    } else {
      this.supportOutline.visible = false;
      this.supportMesh.visible = false;
      this.comFloorDot.visible = false;
      this.comPlumbLine.visible = false;
    }

    // 4. Realized Body Velocity Arrow (Cyan) vs Commanded Velocity Arrow (Purple) & Trails
    const realVMag = Math.hypot(eng.realizedTwistBody.vx, eng.realizedTwistBody.vz);
    if (this.showVelocityVectors && realVMag > 1.5) {
      const bvw = eng.bodyVecToWorld(eng.realizedTwistBody.vx, eng.realizedTwistBody.vz);
      this.bodyVelArrow.position.copy(originW);
      this.bodyVelArrow.setDirection(new THREE.Vector3(bvw.x, 0, -bvw.z).normalize());
      this.bodyVelArrow.setLength(Math.min(100, realVMag * 0.7), 11, 6);
      this.bodyVelArrow.visible = true;
    } else {
      this.bodyVelArrow.visible = false;
    }

    const cmdVMag = Math.hypot(eng.effectiveTwist.vx, eng.effectiveTwist.vz);
    if (this.showVelocityVectors && this.showGhostOdom && cmdVMag > 1.5) {
      const cvw = eng.bodyVecToWorld(eng.effectiveTwist.vx, eng.effectiveTwist.vz);
      this.cmdVelArrow.position.copy(originW).add(new THREE.Vector3(0, 4, 0));
      this.cmdVelArrow.setDirection(new THREE.Vector3(cvw.x, 0, -cvw.z).normalize());
      this.cmdVelArrow.setLength(Math.min(100, cmdVMag * 0.7), 9, 5);
      this.cmdVelArrow.visible = true;
    } else {
      this.cmdVelArrow.visible = false;
    }

    if (this.showTrails && eng.bodyTrail.length >= 2) {
      const bPts = eng.bodyTrail.map((p) => new THREE.Vector3(p.x, 0.5, -p.z));
      this._updateGeometryPoints(this.bodyTrailLine, bPts);
    } else {
      this.bodyTrailLine.visible = false;
    }

    if (this.showTrails && this.showGhostOdom && eng.expectedTrail.length >= 2) {
      const ePts = eng.expectedTrail.map((p) => new THREE.Vector3(p.x, 0.4, -p.z));
      this._updateGeometryPoints(this.expectedTrailLine, ePts);
    } else {
      this.expectedTrailLine.visible = false;
    }

    // 5. Instantaneous Center of Velocity (МЦС C)
    const icm = eng.getInstantaneousCenterWorld();
    if (this.showICM && icm) {
      const icmPos = new THREE.Vector3(icm.worldX, 0, -icm.worldZ);
      this.icmGroup.position.copy(icmPos);
      this.icmGroup.visible = true;
      for (let i = 0; i < 4; i++) {
        const tel = eng.legTelemetry[i];
        if (!tel.inSwing) {
          const fw = toThreeVec(tel.jointsWorld.foot);
          const localFoot = new THREE.Vector3(fw.x - icmPos.x, 0.7, fw.z - icmPos.z);
          this._updateGeometryPoints(this.icmRays[i], [new THREE.Vector3(0, 0.7, 0), localFoot]);
        } else {
          this.icmRays[i].visible = false;
        }
      }
    } else {
      this.icmGroup.visible = false;
    }

    if (eng.gotoState.targetWorld) {
      this.gotoMarker.position.set(eng.gotoState.targetWorld.x, 0.8, -eng.gotoState.targetWorld.z);
      this.gotoMarker.visible = true;
    } else {
      this.gotoMarker.visible = false;
    }
  }

  render() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  _bindResize() {
    const onResize = () => {
      const w = this.container.clientWidth || 800;
      const h = this.container.clientHeight || 600;
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h);
    };
    window.addEventListener('resize', onResize);
  }
}

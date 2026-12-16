/**
 * NSDS Platform Kinematics Engine
 * 2-Axis Central-Pivot Mechanism
 * Author: NSDS Stabilization Simulation
 *
 * Mechanical Spec:
 * - Center pivot height (Z_pivot): 170 mm
 * - Upper Heim joint radius (R): 175 mm
 * - Motor shaft height (Z_shaft): 35 mm
 * - Crank arm radius (r): 40 mm
 * - Pushrod length (L): 135 mm
 * - Motor shaft offset (X_off, Y_off): 135 mm
 * - Gearbox: 5.18:1 planetary reduction on NEMA 17 (200 steps/rev, 1/16 microstepping = 3200 steps/rev)
 */

(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.NSDSKinematics = factory();
  }
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // Constants (in millimeters and radians)
  const SPEC = {
    Z_PIVOT: 170.0,        // mm: Height of U-joint center above base
    Z_SHAFT: 35.0,         // mm: Height of motor output shaft
    R_UPPER: 175.0,        // mm: Radial distance of upper Heim ball joints from center
    R_CRANK: 40.0,         // mm: Center-to-center crank arm radius
    L_PUSHROD: 135.0,      // mm: Center-to-center pushrod length
    MOTOR_OFFSET: 135.0,   // mm: Radial offset of motor shaft center from base origin
    HARD_STOP_ANGLE_DEG: 15.0,
    MAX_OPERATIONAL_DEG: 13.0,
    MAX_CRANK_ANGLE_DEG: 85.0,
    GEAR_RATIO: 5.18,
    STEPS_PER_REV: 200 * 16 * 5.18 // 16,576 microsteps per output shaft revolution
  };

  /**
   * Vector3 helper utilities
   */
  const V3 = {
    create: (x = 0, y = 0, z = 0) => [x, y, z],
    copy: (out, a) => { out[0] = a[0]; out[1] = a[1]; out[2] = a[2]; return out; },
    sub: (out, a, b) => { out[0] = a[0] - b[0]; out[1] = a[1] - b[1]; out[2] = a[2] - b[2]; return out; },
    add: (out, a, b) => { out[0] = a[0] + b[0]; out[1] = a[1] + b[1]; out[2] = a[2] + b[2]; return out; },
    length: (a) => Math.hypot(a[0], a[1], a[2]),
    distance: (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]),
    dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
    scale: (out, a, s) => { out[0] = a[0] * s; out[1] = a[1] * s; out[2] = a[2] * s; return out; },
    normalize: (out, a) => {
      const len = Math.hypot(a[0], a[1], a[2]) || 1;
      out[0] = a[0] / len; out[1] = a[1] / len; out[2] = a[2] / len;
      return out;
    }
  };

  /**
   * Calculates Platform Rotation Matrix R_plat(roll, pitch)
   * roll (phi): rotation about Y-axis (tilts left/right at X = +R)
   * pitch (theta): rotation about X-axis (tilts nose up/down at Y = +R)
   *
   * Convention:
   * +Pitch tilts +Y up (nose up)
   * +Roll tilts +X up (right wing up)
   */
  function getPlatformRotationMatrix(rollRad, pitchRad) {
    const cp = Math.cos(pitchRad);
    const sp = Math.sin(pitchRad);
    const cr = Math.cos(rollRad);
    const sr = Math.sin(rollRad);

    // R = Rx(pitch) * Ry(-roll)
    // Rx(pitch):
    // [ 1    0    0   ]
    // [ 0    cp  -sp  ]
    // [ 0    sp   cp  ]
    // Ry(-roll):
    // [ cr   0  -sr   ]
    // [ 0    1    0   ]
    // [ sr   0   cr   ]
    return [
      cr,            0,   -sr,
      -sp * sr,     cp,   -sp * cr,
      cp * sr,      sp,    cp * cr
    ];
  }

  /**
   * Applies 3x3 rotation matrix to local vector [lx, ly, lz]
   */
  function transformVector(out, R, v) {
    const x = v[0], y = v[1], z = v[2];
    out[0] = R[0] * x + R[1] * y + R[2] * z;
    out[1] = R[3] * x + R[4] * y + R[5] * z;
    out[2] = R[6] * x + R[7] * y + R[8] * z;
    return out;
  }

  /**
   * Computes 3D coordinates of Upper Heim Ball Joints under platform
   * @param {number} rollRad
   * @param {number} pitchRad
   * @returns {{ pitchUpper: [number,number,number], rollUpper: [number,number,number], normal: [number,number,number] }}
   */
  function getUpperAttachmentPoints(rollRad, pitchRad) {
    const R = getPlatformRotationMatrix(rollRad, pitchRad);

    // Local upper mounts relative to U-joint center (0, 0, Z_PIVOT)
    // Pitch Upper mount is at 12 o'clock: [0, +R_UPPER, 0]
    // Roll Upper mount is at 3 o'clock: [+R_UPPER, 0, 0]
    const pLocalPitch = [0, SPEC.R_UPPER, 0];
    const pLocalRoll = [SPEC.R_UPPER, 0, 0];
    const pLocalNormal = [0, 0, 1];

    const pitchUpper = [0, 0, 0];
    const rollUpper = [0, 0, 0];
    const normal = [0, 0, 0];

    transformVector(pitchUpper, R, pLocalPitch);
    transformVector(rollUpper, R, pLocalRoll);
    transformVector(normal, R, pLocalNormal);

    // Translate to world/base coordinates
    pitchUpper[2] += SPEC.Z_PIVOT;
    rollUpper[2] += SPEC.Z_PIVOT;

    return { pitchUpper, rollUpper, normal, rotationMatrix: R };
  }

  /**
   * Computes 3D coordinates of Lower Crank Tip Ball Joints given crank angles
   * @param {number} crankPitchRad - Angle of pitch crank arm from horizontal (rad)
   * @param {number} crankRollRad - Angle of roll crank arm from horizontal (rad)
   */
  function getLowerAttachmentPoints(crankPitchRad, crankRollRad) {
    // Pitch motor sits on Y axis at Y = +MOTOR_OFFSET (135mm), shaft at Z_SHAFT (35mm)
    // Crank rotates in Y-Z plane. At angle 0, crank extends +Y to Y = 135 + 40 = 175mm.
    const pitchLower = [
      0,
      SPEC.MOTOR_OFFSET + SPEC.R_CRANK * Math.cos(crankPitchRad),
      SPEC.Z_SHAFT + SPEC.R_CRANK * Math.sin(crankPitchRad)
    ];

    // Roll motor sits on X axis at X = +MOTOR_OFFSET (135mm), shaft at Z_SHAFT (35mm)
    // Crank rotates in X-Z plane. At angle 0, crank extends +X to X = 135 + 40 = 175mm.
    const rollLower = [
      SPEC.MOTOR_OFFSET + SPEC.R_CRANK * Math.cos(crankRollRad),
      0,
      SPEC.Z_SHAFT + SPEC.R_CRANK * Math.sin(crankRollRad)
    ];

    return { pitchLower, rollLower };
  }

  /**
   * Analytical Inverse Kinematics (IK)
   * Given desired Platform Roll and Pitch angles, calculates the required
   * Crank Arm angles (alpha_pitch, alpha_roll) to satisfy pushrod length L = 135 mm.
   *
   * @param {number} rollRad - Desired platform roll (radians)
   * @param {number} pitchRad - Desired platform pitch (radians)
   * @returns {{
   *   crankPitchRad: number,
   *   crankRollRad: number,
   *   crankPitchDeg: number,
   *   crankRollDeg: number,
   *   valid: boolean,
   *   warning: string|null
   * }}
   */
  function solveInverseKinematics(rollRad, pitchRad) {
    // 1. Get Upper Heim points
    const { pitchUpper, rollUpper } = getUpperAttachmentPoints(rollRad, pitchRad);

    const r = SPEC.R_CRANK;
    const L = SPEC.L_PUSHROD;
    const yOff = SPEC.MOTOR_OFFSET;
    const xOff = SPEC.MOTOR_OFFSET;
    const zShaft = SPEC.Z_SHAFT;

    // --- Pitch Linkage Solution ---
    // Lower ball joint C_p = [0, yOff + r*cos(alpha_p), zShaft + r*sin(alpha_p)]
    // Upper ball joint P_p = [P_x, P_y, P_z]
    // Constraint: (P_x - 0)^2 + (P_y - (yOff + r*cos(a)))^2 + (P_z - (zShaft + r*sin(a)))^2 = L^2
    const deltaY_p = pitchUpper[1] - yOff;
    const deltaZ_p = pitchUpper[2] - zShaft;
    const K1_p = 2 * r * deltaY_p;
    const K2_p = 2 * r * deltaZ_p;
    const K3_p = Math.pow(pitchUpper[0], 2) + Math.pow(deltaY_p, 2) + Math.pow(deltaZ_p, 2) + Math.pow(r, 2) - Math.pow(L, 2);

    const rho_p = Math.hypot(K1_p, K2_p);
    let validPitch = true;
    let crankPitchRad = 0;

    if (rho_p < 1e-6 || Math.abs(K3_p / rho_p) > 1.0) {
      validPitch = false;
    } else {
      const psi_p = Math.atan2(K2_p, K1_p);
      const ac_p = Math.acos(Math.max(-1, Math.min(1, K3_p / rho_p)));
      crankPitchRad = psi_p - ac_p;
    }

    // --- Roll Linkage Solution ---
    // Lower ball joint C_r = [xOff + r*cos(alpha_r), 0, zShaft + r*sin(alpha_r)]
    // Upper ball joint P_r = [P_x, P_y, P_z]
    const deltaX_r = rollUpper[0] - xOff;
    const deltaZ_r = rollUpper[2] - zShaft;
    const K1_r = 2 * r * deltaX_r;
    const K2_r = 2 * r * deltaZ_r;
    const K3_r = Math.pow(rollUpper[1], 2) + Math.pow(deltaX_r, 2) + Math.pow(deltaZ_r, 2) + Math.pow(r, 2) - Math.pow(L, 2);

    const rho_r = Math.hypot(K1_r, K2_r);
    let validRoll = true;
    let crankRollRad = 0;

    if (rho_r < 1e-6 || Math.abs(K3_r / rho_r) > 1.0) {
      validRoll = false;
    } else {
      const psi_r = Math.atan2(K2_r, K1_r);
      const ac_r = Math.acos(Math.max(-1, Math.min(1, K3_r / rho_r)));
      crankRollRad = psi_r - ac_r;
    }

    const crankPitchDeg = crankPitchRad * (180 / Math.PI);
    const crankRollDeg = crankRollRad * (180 / Math.PI);

    let warning = null;
    const maxCrank = SPEC.MAX_CRANK_ANGLE_DEG;
    if (Math.abs(crankPitchDeg) > maxCrank || Math.abs(crankRollDeg) > maxCrank) {
      warning = 'Actuator stroke limit exceeded (>85°)';
    }

    return {
      crankPitchRad,
      crankRollRad,
      crankPitchDeg,
      crankRollDeg,
      valid: validPitch && validRoll,
      warning
    };
  }

  /**
   * Forward Kinematics (FK) via fast 2D Newton-Raphson Solver
   * Given crank arm angles, computes the resulting platform roll & pitch angles.
   *
   * @param {number} crankPitchRad
   * @param {number} crankRollRad
   * @param {number} [initialRoll=0]
   * @param {number} [initialPitch=0]
   * @returns {{ rollRad: number, pitchRad: number, rollDeg: number, pitchDeg: number, converged: boolean }}
   */
  function solveForwardKinematics(crankPitchRad, crankRollRad, initialRoll = 0, initialPitch = 0) {
    const { pitchLower, rollLower } = getLowerAttachmentPoints(crankPitchRad, crankRollRad);
    const targetL2 = SPEC.L_PUSHROD * SPEC.L_PUSHROD;

    let roll = initialRoll;
    let pitch = initialPitch;
    const maxIter = 10;
    const tol = 1e-6;
    let converged = false;

    for (let i = 0; i < maxIter; i++) {
      const { pitchUpper, rollUpper } = getUpperAttachmentPoints(roll, pitch);

      const dPitch = V3.distance(pitchUpper, pitchLower);
      const dRoll = V3.distance(rollUpper, rollLower);

      const f1 = dRoll * dRoll - targetL2;
      const f2 = dPitch * dPitch - targetL2;

      if (Math.abs(f1) < tol && Math.abs(f2) < tol) {
        converged = true;
        break;
      }

      // Numerical Jacobian df/d[roll, pitch]
      const eps = 1e-4;
      const upRollEps = getUpperAttachmentPoints(roll + eps, pitch);
      const upPitchEps = getUpperAttachmentPoints(roll, pitch + eps);

      const J11 = (Math.pow(V3.distance(upRollEps.rollUpper, rollLower), 2) - (dRoll * dRoll)) / eps;
      const J12 = (Math.pow(V3.distance(upPitchEps.rollUpper, rollLower), 2) - (dRoll * dRoll)) / eps;
      const J21 = (Math.pow(V3.distance(upRollEps.pitchUpper, pitchLower), 2) - (dPitch * dPitch)) / eps;
      const J22 = (Math.pow(V3.distance(upPitchEps.pitchUpper, pitchLower), 2) - (dPitch * dPitch)) / eps;

      const det = J11 * J22 - J12 * J21;
      if (Math.abs(det) < 1e-8) break;

      const deltaRoll = (J22 * f1 - J12 * f2) / det;
      const deltaPitch = (-J21 * f1 + J11 * f2) / det;

      roll -= deltaRoll;
      pitch -= deltaPitch;

      if (Math.hypot(deltaRoll, deltaPitch) < tol) {
        converged = true;
        break;
      }
    }

    return {
      rollRad: roll,
      pitchRad: pitch,
      rollDeg: roll * (180 / Math.PI),
      pitchDeg: pitch * (180 / Math.PI),
      converged
    };
  }

  /**
   * Complete Kinematic State: returns exact 3D coordinates for all moving parts
   */
  function computeFullAssemblyState(rollRad, pitchRad) {
    const ik = solveInverseKinematics(rollRad, pitchRad);
    const upper = getUpperAttachmentPoints(rollRad, pitchRad);
    const lower = getLowerAttachmentPoints(ik.crankPitchRad, ik.crankRollRad);

    const pitchPushrodVec = [0, 0, 0];
    const rollPushrodVec = [0, 0, 0];
    V3.sub(pitchPushrodVec, upper.pitchUpper, lower.pitchLower);
    V3.sub(rollPushrodVec, upper.rollUpper, lower.rollLower);

    const pitchLen = V3.length(pitchPushrodVec);
    const rollLen = V3.length(rollPushrodVec);

    // Motor shaft centers
    const pitchMotorShaft = [0, SPEC.MOTOR_OFFSET, SPEC.Z_SHAFT];
    const rollMotorShaft = [SPEC.MOTOR_OFFSET, 0, SPEC.Z_SHAFT];

    return {
      rollRad,
      pitchRad,
      rollDeg: rollRad * (180 / Math.PI),
      pitchDeg: pitchRad * (180 / Math.PI),
      ik,
      upper,
      lower,
      pitchPushrodVec,
      rollPushrodVec,
      pitchPushrodLength: pitchLen,
      rollPushrodLength: rollLen,
      lengthErrorPitch: Math.abs(pitchLen - SPEC.L_PUSHROD),
      lengthErrorRoll: Math.abs(rollLen - SPEC.L_PUSHROD),
      pitchMotorShaft,
      rollMotorShaft,
      uJointCenter: [0, 0, SPEC.Z_PIVOT]
    };
  }

  return {
    SPEC,
    V3,
    getPlatformRotationMatrix,
    getUpperAttachmentPoints,
    getLowerAttachmentPoints,
    solveInverseKinematics,
    solveForwardKinematics,
    computeFullAssemblyState
  };
});

/**
 * NSDS Platform Simulation Engine
 * Maritime Wave Environment, Dual-IMU Active Stabilization Controller,
 * and Autonomous Drone Landing Dynamics.
 */

(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./kinematics'));
  } else {
    root.NSDSSimulation = factory(root.NSDSKinematics);
  }
})(typeof self !== 'undefined' ? self : this, function (Kinematics) {
  'use strict';

  // Sea State Presets
  const SEA_STATES = {
    calm: {
      name: 'Calm Harbor (Beaufort 1)',
      rollAmp: 1.5,
      pitchAmp: 1.0,
      heaveAmp: 0.05,
      period: 7.0
    },
    moderate: {
      name: 'Moderate Chop (Beaufort 3)',
      rollAmp: 5.0,
      pitchAmp: 3.5,
      heaveAmp: 0.15,
      period: 5.0
    },
    rough: {
      name: 'Rough Sea (Beaufort 5)',
      rollAmp: 9.5,
      pitchAmp: 6.5,
      heaveAmp: 0.30,
      period: 4.2
    },
    extreme: {
      name: 'Storm Swell (Beaufort 6)',
      rollAmp: 13.0,
      pitchAmp: 9.0,
      heaveAmp: 0.45,
      period: 3.5
    }
  };

  /**
   * Main Simulation Manager
   */
  class SimulationEngine {
    constructor() {
      // Simulation Time
      this.time = 0;
      this.dt = 1 / 60;
      this.isPaused = false;
      this.timeScale = 1.0;

      // Operating Mode: 'stabilize' | 'manual_platform' | 'manual_actuators' | 'sine_sweep'
      this.mode = 'stabilize';
      this.stabilizerEnabled = true;

      // Vessel Wave Disturbance State
      this.waveParams = {
        enabled: true,
        rollAmpDeg: 6.0,
        pitchAmpDeg: 4.0,
        heaveAmpMeters: 0.15,
        periodSec: 5.0,
        frequencyRad: (2 * Math.PI) / 5.0,
        irregularity: 0.35 // secondary harmonic ratio
      };

      // Vessel Current State (World frame)
      this.vessel = {
        rollRad: 0,
        pitchRad: 0,
        rollDeg: 0,
        pitchDeg: 0,
        heaveMeters: 0,
        rollVel: 0,
        pitchVel: 0
      };

      // Manual User Overrides (when in manual mode)
      this.manualPlatform = {
        rollDeg: 0,
        pitchDeg: 0
      };
      this.manualActuators = {
        crankPitchDeg: 0,
        crankRollDeg: 0
      };

      // Platform State (Relative to Vessel & World)
      this.platform = {
        // Relative to vessel deck
        relRollRad: 0,
        relPitchRad: 0,
        relRollDeg: 0,
        relPitchDeg: 0,
        // World absolute (what the drone sees & what IMU2 measures)
        worldRollRad: 0,
        worldPitchRad: 0,
        worldRollDeg: 0,
        worldPitchDeg: 0,
        // Residual tracking error
        errorRollDeg: 0,
        errorPitchDeg: 0,
        rmsErrorDeg: 0
      };

      // Full Kinematic Assembly State
      this.assemblyState = null;

      // Controller Parameters (Dual-IMU Feedforward + PID)
      this.controller = {
        feedforwardGain: 1.0,
        kp: 1.4,
        ki: 0.15,
        kd: 0.08,
        filterCutoffHz: 25.0,
        integralRoll: 0,
        integralPitch: 0,
        lastErrorRoll: 0,
        lastErrorPitch: 0,
        // Stepper Limits (planetary geared NEMA 17)
        maxShaftSpeedDegS: 120.0, // deg/s
        maxShaftAccelDegS2: 800.0,
        actualCrankPitchDeg: 0,
        actualCrankRollDeg: 0,
        crankPitchVel: 0,
        crankRollVel: 0
      };

      // Drone Flight & Autonomous Landing State
      this.drone = {
        enabled: true,
        state: 'IDLE', // 'IDLE', 'HOVER', 'APPROACH', 'DESCEND', 'LANDED', 'ABORTED'
        pos: [0, 0, 1.2], // meters in world [X, Y, Z]
        vel: [0, 0, 0],
        attitude: [0, 0, 0], // roll, pitch, yaw
        rotorSpeed: 0, // rad/s
        rotorAngle: 0,
        cameraLocked: false,
        landingProgress: 0,
        altitudeAbovePad: 1.2,
        landingPadOffset: [0, 0],
        touchdownTimer: 0,
        statusMessage: 'Ready on Standby'
      };

      // Performance Metrics Buffer
      this.metrics = {
        rmsWindow: [],
        peakError: 0,
        totalCycles: 0,
        powerDrawEstimateWatts: 12.5
      };

      this.init();
    }

    init() {
      this.applySeaState('moderate');
      this.resetController();
    }

    applySeaState(key) {
      if (!SEA_STATES[key]) return;
      const s = SEA_STATES[key];
      this.waveParams.rollAmpDeg = s.rollAmp;
      this.waveParams.pitchAmpDeg = s.pitchAmp;
      this.waveParams.heaveAmpMeters = s.heaveAmp;
      this.waveParams.periodSec = s.period;
      this.waveParams.frequencyRad = (2 * Math.PI) / s.period;
    }

    resetController() {
      this.controller.integralRoll = 0;
      this.controller.integralPitch = 0;
      this.controller.lastErrorRoll = 0;
      this.controller.lastErrorPitch = 0;
      this.controller.actualCrankPitchDeg = 0;
      this.controller.actualCrankRollDeg = 0;
      this.controller.crankPitchVel = 0;
      this.controller.crankRollVel = 0;
      this.metrics.rmsWindow = [];
      this.metrics.peakError = 0;
    }

    /**
     * Updates Vessel Wave Disturbances
     */
    updateVesselMotion(dt) {
      if (!this.waveParams.enabled) {
        this.vessel.rollRad = 0;
        this.vessel.pitchRad = 0;
        this.vessel.heaveMeters = 0;
        this.vessel.rollDeg = 0;
        this.vessel.pitchDeg = 0;
        return;
      }

      const t = this.time;
      const w = this.waveParams.frequencyRad;
      const rollAmp = (this.waveParams.rollAmpDeg * Math.PI) / 180;
      const pitchAmp = (this.waveParams.pitchAmpDeg * Math.PI) / 180;
      const heaveAmp = this.waveParams.heaveAmpMeters;
      const r = this.waveParams.irregularity;

      // Multi-harmonic ocean swell (synthesizing realistic sea surface dynamics)
      const roll1 = rollAmp * Math.sin(w * t);
      const roll2 = rollAmp * r * Math.sin(1.68 * w * t + 0.85);
      const roll3 = rollAmp * 0.15 * Math.cos(2.4 * w * t + 1.8);
      this.vessel.rollRad = roll1 + roll2 + roll3;

      const pitch1 = pitchAmp * Math.cos(w * 0.92 * t + 0.4);
      const pitch2 = pitchAmp * r * Math.sin(1.47 * w * t + 1.3);
      this.vessel.pitchRad = pitch1 + pitch2;

      this.vessel.heaveMeters = heaveAmp * Math.sin(w * t - Math.PI / 4) + (heaveAmp * 0.3 * Math.cos(1.8 * w * t));

      this.vessel.rollDeg = this.vessel.rollRad * (180 / Math.PI);
      this.vessel.pitchDeg = this.vessel.pitchRad * (180 / Math.PI);
    }

    /**
     * Executes Active Stabilization Loop
     */
    updateStabilization(dt) {
      const vRoll = this.vessel.rollRad;
      const vPitch = this.vessel.pitchRad;

      let targetRelRollRad = 0;
      let targetRelPitchRad = 0;

      if (this.mode === 'stabilize') {
        if (this.stabilizerEnabled) {
          // Feedforward: to keep the platform level relative to world horizon (world roll/pitch = 0),
          // the relative tilt of the platform relative to vessel must counteract vessel tilt!
          // relRoll = -vesselRoll, relPitch = -vesselPitch
          const ffRoll = -this.controller.feedforwardGain * vRoll;
          const ffPitch = -this.controller.feedforwardGain * vPitch;

          // Feedback PID on residual world error
          const worldErrorRoll = -(this.platform.worldRollRad || 0);
          const worldErrorPitch = -(this.platform.worldPitchRad || 0);

          this.controller.integralRoll += worldErrorRoll * dt;
          this.controller.integralPitch += worldErrorPitch * dt;

          // Anti-windup
          this.controller.integralRoll = Math.max(-0.2, Math.min(0.2, this.controller.integralRoll));
          this.controller.integralPitch = Math.max(-0.2, Math.min(0.2, this.controller.integralPitch));

          const dRoll = (worldErrorRoll - this.controller.lastErrorRoll) / dt;
          const dPitch = (worldErrorPitch - this.controller.lastErrorPitch) / dt;
          this.controller.lastErrorRoll = worldErrorRoll;
          this.controller.lastErrorPitch = worldErrorPitch;

          const pidRoll = this.controller.kp * worldErrorRoll + this.controller.ki * this.controller.integralRoll + this.controller.kd * dRoll;
          const pidPitch = this.controller.kp * worldErrorPitch + this.controller.ki * this.controller.integralPitch + this.controller.kd * dPitch;

          targetRelRollRad = ffRoll + pidRoll;
          targetRelPitchRad = ffPitch + pidPitch;
        } else {
          // Stabilizer OFF: Platform rests aligned with vessel deck (rel = 0)
          targetRelRollRad = 0;
          targetRelPitchRad = 0;
        }
      } else if (this.mode === 'manual_platform') {
        targetRelRollRad = (this.manualPlatform.rollDeg * Math.PI) / 180;
        targetRelPitchRad = (this.manualPlatform.pitchDeg * Math.PI) / 180;
      } else if (this.mode === 'sine_sweep') {
        const sweepFreq = 0.5 + 0.1 * this.time;
        const amp = 8.0 * (Math.PI / 180);
        targetRelRollRad = amp * Math.sin(2 * Math.PI * sweepFreq * this.time);
        targetRelPitchRad = amp * Math.cos(2 * Math.PI * sweepFreq * this.time);
      }

      // Hard conical limits on relative angles (13.0° max operational envelope)
      const maxRel = (Kinematics.SPEC.MAX_OPERATIONAL_DEG * Math.PI) / 180;
      const combinedRel = Math.hypot(targetRelRollRad, targetRelPitchRad);
      if (combinedRel > maxRel) {
        const scale = maxRel / combinedRel;
        targetRelRollRad *= scale;
        targetRelPitchRad *= scale;
      }

      // Solve Inverse Kinematics for target crank angles
      const ik = Kinematics.solveInverseKinematics(targetRelRollRad, targetRelPitchRad);

      // Model Stepper Motor Dynamic Lag & Velocity/Accel Limits
      const maxVel = (this.controller.maxShaftSpeedDegS * Math.PI) / 180;
      const targetCrankPitchRad = ik.crankPitchRad;
      const targetCrankRollRad = ik.crankRollRad;

      // Simple 2nd-order dynamic response for realistic motor motion
      const currentCrankPitchRad = (this.controller.actualCrankPitchDeg * Math.PI) / 180;
      const currentCrankRollRad = (this.controller.actualCrankRollDeg * Math.PI) / 180;

      const deltaPitch = targetCrankPitchRad - currentCrankPitchRad;
      const deltaRoll = targetCrankRollRad - currentCrankRollRad;

      const stepPitch = Math.max(-maxVel * dt, Math.min(maxVel * dt, deltaPitch * 15 * dt));
      const stepRoll = Math.max(-maxVel * dt, Math.min(maxVel * dt, deltaRoll * 15 * dt));

      const newCrankPitchRad = currentCrankPitchRad + stepPitch;
      const newCrankRollRad = currentCrankRollRad + stepRoll;

      this.controller.actualCrankPitchDeg = newCrankPitchRad * (180 / Math.PI);
      this.controller.actualCrankRollDeg = newCrankRollRad * (180 / Math.PI);

      // Solve Forward Kinematics to find actual achieved relative platform angles
      const fk = Kinematics.solveForwardKinematics(newCrankPitchRad, newCrankRollRad, targetRelRollRad, targetRelPitchRad);

      this.platform.relRollRad = fk.rollRad;
      this.platform.relPitchRad = fk.pitchRad;
      this.platform.relRollDeg = fk.rollDeg;
      this.platform.relPitchDeg = fk.pitchDeg;

      // World Platform Angles = Vessel Orientation + Platform Relative Orientation
      // For small to moderate angles: world = vessel + rel
      this.platform.worldRollRad = this.vessel.rollRad + this.platform.relRollRad;
      this.platform.worldPitchRad = this.vessel.pitchRad + this.platform.relPitchRad;
      this.platform.worldRollDeg = this.platform.worldRollRad * (180 / Math.PI);
      this.platform.worldPitchDeg = this.platform.worldPitchRad * (180 / Math.PI);

      // Error relative to horizontal (0, 0)
      this.platform.errorRollDeg = this.platform.worldRollDeg;
      this.platform.errorPitchDeg = this.platform.worldPitchDeg;

      // Update full 3D assembly coordinates for renderer
      this.assemblyState = Kinematics.computeFullAssemblyState(this.platform.relRollRad, this.platform.relPitchRad);

      // Compute RMS error over a sliding window
      const combinedError = Math.hypot(this.platform.errorRollDeg, this.platform.errorPitchDeg);
      this.metrics.rmsWindow.push(combinedError);
      if (this.metrics.rmsWindow.length > 180) this.metrics.rmsWindow.shift();

      let sumSq = 0;
      for (let i = 0; i < this.metrics.rmsWindow.length; i++) {
        sumSq += this.metrics.rmsWindow[i] * this.metrics.rmsWindow[i];
      }
      this.platform.rmsErrorDeg = Math.sqrt(sumSq / this.metrics.rmsWindow.length);

      if (combinedError > this.metrics.peakError) {
        this.metrics.peakError = combinedError;
      }
    }

    /**
     * Autonomous Quadcopter Guidance & Landing Simulation
     */
    updateDrone(dt) {
      if (!this.drone.enabled) return;

      const d = this.drone;
      // Landing Pad Target position in world coordinates
      // The platform center is at:
      // X = 0, Y = 0 (relative to vessel origin)
      // Height = vessel.heave + (Z_PIVOT + DeckThickness) = vessel.heave + (0.170 + 0.019) = vessel.heave + 0.189m
      const padWorldZ = this.vessel.heaveMeters + 0.189;
      const padWorldX = 0;
      const padWorldY = 0;

      // Check current pad tilt in world frame
      const currentTiltDeg = Math.hypot(this.platform.worldRollDeg, this.platform.worldPitchDeg);

      // Spinning rotors animation
      d.rotorAngle += d.rotorSpeed * dt;

      switch (d.state) {
        case 'IDLE':
          d.rotorSpeed = 50;
          d.pos[0] = 0;
          d.pos[1] = 0;
          d.pos[2] = 1.4;
          d.statusMessage = 'Hovering over deck — ready to command landing';
          break;

        case 'HOVER':
          d.rotorSpeed = 220;
          // Hold station at 1.2 m
          d.pos[0] += (padWorldX - d.pos[0]) * 3.0 * dt;
          d.pos[1] += (padWorldY - d.pos[1]) * 3.0 * dt;
          d.pos[2] += (padWorldZ + 1.0 - d.pos[2]) * 2.5 * dt;
          d.cameraLocked = true;
          d.statusMessage = 'Visual servo locked on AprilTag';
          break;

        case 'APPROACH':
          d.rotorSpeed = 240;
          // Align precisely with AprilTag
          d.pos[0] += (padWorldX - d.pos[0]) * 4.0 * dt;
          d.pos[1] += (padWorldY - d.pos[1]) * 4.0 * dt;
          d.pos[2] += (padWorldZ + 0.45 - d.pos[2]) * 2.0 * dt;
          d.statusMessage = 'Descending toward target center...';

          if (Math.abs(d.pos[2] - (padWorldZ + 0.45)) < 0.05) {
            d.state = 'DESCEND';
          }
          break;

        case 'DESCEND':
          d.rotorSpeed = 210;
          // Slower descent to touchdown
          d.pos[0] += (padWorldX - d.pos[0]) * 5.0 * dt;
          d.pos[1] += (padWorldY - d.pos[1]) * 5.0 * dt;
          d.pos[2] -= 0.18 * dt; // descent rate 18 cm/s

          const altitude = d.pos[2] - padWorldZ;
          d.statusMessage = `Final touchdown approach: ${(altitude * 100).toFixed(0)} cm`;

          // Touchdown threshold
          if (altitude <= 0.03) {
            d.pos[2] = padWorldZ + 0.03;

            // Touchdown criteria evaluation:
            // If the landing pad tilt is low (stabilized), landing succeeds!
            // If platform is tilting heavily (> 4.5°), drone tips over or slips!
            if (currentTiltDeg < 4.0) {
              d.state = 'LANDED';
              d.rotorSpeed = 40;
              d.statusMessage = '✓ TOUCHDOWN SUCCESSFUL! Deck stabilized.';
            } else {
              // Unstable deck!
              if (currentTiltDeg > 8.0) {
                d.state = 'ABORTED';
                d.statusMessage = '⚠ EMERGENCY ABORT! Deck tilt > 8° (Slip / Tip hazard)';
              } else {
                d.state = 'LANDED';
                d.rotorSpeed = 40;
                d.statusMessage = '⚠ Rough landing: Deck tilt ' + currentTiltDeg.toFixed(1) + '°';
              }
            }
          }
          break;

        case 'LANDED':
          // Firmly anchored to platform surface
          d.pos[0] = padWorldX;
          d.pos[1] = padWorldY;
          d.pos[2] = padWorldZ + 0.03;
          d.attitude[0] = (this.platform.worldRollDeg * Math.PI) / 180;
          d.attitude[1] = (this.platform.worldPitchDeg * Math.PI) / 180;
          d.rotorSpeed = Math.max(0, d.rotorSpeed - 60 * dt);
          break;

        case 'ABORTED':
          // Full throttle wave-off
          d.rotorSpeed = 350;
          d.pos[2] += 1.2 * dt;
          d.statusMessage = 'Wave-off: Climbing to safety altitude';
          if (d.pos[2] > padWorldZ + 1.2) {
            d.state = 'HOVER';
          }
          break;
      }

      d.altitudeAbovePad = Math.max(0, d.pos[2] - padWorldZ);
      d.landingPadOffset = [d.pos[0] - padWorldX, d.pos[1] - padWorldY];
    }

    /**
     * Step the Entire Simulation Forward
     */
    step(customDt) {
      if (this.isPaused) return;

      const dt = (customDt || this.dt) * this.timeScale;
      this.time += dt;

      this.updateVesselMotion(dt);
      this.updateStabilization(dt);
      this.updateDrone(dt);
    }
  }

  return {
    SEA_STATES,
    SimulationEngine
  };
});

/**
 * NSDS Platform Telemetry & Avionics Instrumentation
 * Canvas-based Artificial Horizon (PFD) Gauges, Real-Time Dual-Channel
 * Strip Charts, and Web Audio API Mechanical Sound Synthesizer.
 */

(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.NSDSTelemetry = factory();
  }
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  class TelemetryManager {
    constructor() {
      // Canvas Elements
      this.baseGaugeCanvas = document.getElementById('gauge-base');
      this.platGaugeCanvas = document.getElementById('gauge-platform');
      this.stripChartCanvas = document.getElementById('chart-attitude');
      this.errorChartCanvas = document.getElementById('chart-error');

      this.ctxBase = this.baseGaugeCanvas ? this.baseGaugeCanvas.getContext('2d') : null;
      this.ctxPlat = this.platGaugeCanvas ? this.platGaugeCanvas.getContext('2d') : null;
      this.ctxAttitude = this.stripChartCanvas ? this.stripChartCanvas.getContext('2d') : null;
      this.ctxError = this.errorChartCanvas ? this.errorChartCanvas.getContext('2d') : null;

      // History Buffers for Charts (rolling window of 250 data points)
      this.historyCapacity = 250;
      this.historyTime = [];
      this.historyVesselRoll = [];
      this.historyVesselPitch = [];
      this.historyPlatRoll = [];
      this.historyPlatPitch = [];
      this.historyError = [];

      // Audio Engine
      this.audioCtx = null;
      this.isAudioEnabled = false;
      this.stepperPitchOsc = null;
      this.stepperRollOsc = null;
      this.stepperGain = null;
      this.oceanNoiseNode = null;

      this.initCanvases();
    }

    initCanvases() {
      // Handle high-DPI scaling
      [this.baseGaugeCanvas, this.platGaugeCanvas].forEach(c => {
        if (!c) return;
        c.width = 120;
        c.height = 120;
      });

      this.resizeCharts();
      window.addEventListener('resize', () => this.resizeCharts());
    }

    resizeCharts() {
      if (this.stripChartCanvas) {
        this.stripChartCanvas.width = this.stripChartCanvas.parentElement.clientWidth;
        this.stripChartCanvas.height = this.stripChartCanvas.parentElement.clientHeight;
      }
      if (this.errorChartCanvas) {
        this.errorChartCanvas.width = this.errorChartCanvas.parentElement.clientWidth;
        this.errorChartCanvas.height = this.errorChartCanvas.parentElement.clientHeight;
      }
    }

    /**
     * Initializes Web Audio API for motor & sea sound effects
     */
    initAudio() {
      if (this.audioCtx) return;
      try {
        const AudioContext = window.AudioContext || window.webkitAudioContext;
        this.audioCtx = new AudioContext();

        // Stepper motor tone generator
        this.stepperPitchOsc = this.audioCtx.createOscillator();
        this.stepperRollOsc = this.audioCtx.createOscillator();
        this.stepperGain = this.audioCtx.createGain();

        this.stepperPitchOsc.type = 'sawtooth';
        this.stepperRollOsc.type = 'triangle';

        this.stepperPitchOsc.frequency.setValueAtTime(100, this.audioCtx.currentTime);
        this.stepperRollOsc.frequency.setValueAtTime(120, this.audioCtx.currentTime);

        this.stepperGain.gain.setValueAtTime(0, this.audioCtx.currentTime);

        this.stepperPitchOsc.connect(this.stepperGain);
        this.stepperRollOsc.connect(this.stepperGain);
        this.stepperGain.connect(this.audioCtx.destination);

        this.stepperPitchOsc.start();
        this.stepperRollOsc.start();
        this.isAudioEnabled = true;
      } catch (e) {
        console.warn('Web Audio not available:', e);
      }
    }

    toggleAudio() {
      if (!this.audioCtx) {
        this.initAudio();
        return true;
      }
      if (this.audioCtx.state === 'suspended') {
        this.audioCtx.resume();
        this.isAudioEnabled = true;
      } else if (this.isAudioEnabled) {
        this.stepperGain.gain.setValueAtTime(0, this.audioCtx.currentTime);
        this.isAudioEnabled = false;
      } else {
        this.isAudioEnabled = true;
      }
      return this.isAudioEnabled;
    }

    /**
     * Updates Sound Pitch & Volume based on Actuator Velocity
     */
    updateAudio(simEngine) {
      if (!this.audioCtx || !this.isAudioEnabled) return;

      const spdPitch = Math.abs(simEngine.controller.crankPitchVel || 0);
      const spdRoll = Math.abs(simEngine.controller.crankRollVel || 0);
      const avgSpeed = (spdPitch + spdRoll) / 2;

      // Frequency corresponds to microstepping pulse rate (100 Hz to 900 Hz)
      const freqPitch = 120 + Math.min(800, spdPitch * 12);
      const freqRoll = 140 + Math.min(800, spdRoll * 12);
      const vol = Math.min(0.08, avgSpeed * 0.003);

      this.stepperPitchOsc.frequency.setTargetAtTime(freqPitch, this.audioCtx.currentTime, 0.05);
      this.stepperRollOsc.frequency.setTargetAtTime(freqRoll, this.audioCtx.currentTime, 0.05);
      this.stepperGain.gain.setTargetAtTime(vol, this.audioCtx.currentTime, 0.05);
    }

    /**
     * Draws an Aviation-style Attitude Indicator (Artificial Horizon)
     */
    drawAttitudeIndicator(ctx, rollDeg, pitchDeg, label) {
      if (!ctx) return;
      const w = ctx.canvas.width;
      const h = ctx.canvas.height;
      const cx = w / 2;
      const cy = h / 2;
      const radius = w / 2 - 4;

      ctx.save();
      ctx.clearRect(0, 0, w, h);

      // Clip to circular gauge boundary
      ctx.beginPath();
      ctx.arc(cx, cy, radius, 0, Math.PI * 2);
      ctx.clip();

      // Transform for Roll and Pitch
      // Pitch shifts horizon up/down (pixels per degree)
      const pitchPxPerDeg = 2.4;
      const pitchOffset = Math.max(-radius * 0.8, Math.min(radius * 0.8, pitchDeg * pitchPxPerDeg));

      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate((-rollDeg * Math.PI) / 180);
      ctx.translate(0, pitchOffset);

      // Sky (Top Blue)
      ctx.fillStyle = '#0284c7';
      ctx.fillRect(-w, -h * 2, w * 2, h * 2);

      // Ground (Bottom Brown/Slate)
      ctx.fillStyle = '#78350f';
      ctx.fillRect(-w, 0, w * 2, h * 2);

      // Horizon line
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(-w, 0);
      ctx.lineTo(w, 0);
      ctx.stroke();

      // Pitch Ladder Marks (+/- 5°, 10°, 15°)
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.8)';
      ctx.lineWidth = 1.5;
      ctx.font = '8px monospace';
      ctx.fillStyle = '#fff';
      ctx.textAlign = 'center';

      for (let p = -15; p <= 15; p += 5) {
        if (p === 0) continue;
        const py = -p * pitchPxPerDeg;
        const len = (Math.abs(p) % 10 === 0) ? 24 : 14;
        ctx.beginPath();
        ctx.moveTo(-len / 2, py);
        ctx.lineTo(len / 2, py);
        ctx.stroke();
        if (Math.abs(p) % 10 === 0) {
          ctx.fillText(Math.abs(p).toString(), len / 2 + 8, py + 3);
        }
      }

      ctx.restore();

      // Fixed Aircraft / Pad Reticle (crosshairs in yellow)
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(cx - 20, cy);
      ctx.lineTo(cx - 6, cy);
      ctx.lineTo(cx - 6, cy + 4);
      ctx.moveTo(cx + 20, cy);
      ctx.lineTo(cx + 6, cy);
      ctx.lineTo(cx + 6, cy + 4);
      ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
      ctx.stroke();

      // Outer bezel ring
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.2)';
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.arc(cx, cy, radius, 0, Math.PI * 2);
      ctx.stroke();

      ctx.restore();
    }

    /**
     * Appends live telemetry sample to rolling history buffers
     */
    pushTelemetry(time, simEngine) {
      const v = simEngine.vessel;
      const p = simEngine.platform;

      this.historyTime.push(time);
      this.historyVesselRoll.push(v.rollDeg);
      this.historyVesselPitch.push(v.pitchDeg);
      this.historyPlatRoll.push(p.worldRollDeg);
      this.historyPlatPitch.push(p.worldPitchDeg);

      const err = Math.hypot(p.worldRollDeg, p.worldPitchDeg);
      this.historyError.push(err);

      if (this.historyTime.length > this.historyCapacity) {
        this.historyTime.shift();
        this.historyVesselRoll.shift();
        this.historyVesselPitch.shift();
        this.historyPlatRoll.shift();
        this.historyPlatPitch.shift();
        this.historyError.shift();
      }
    }

    /**
     * Draws Real-Time Strip Chart (Attitude: Vessel Wave vs Platform Stabilized)
     */
    drawAttitudeChart() {
      const ctx = this.ctxAttitude;
      if (!ctx || this.historyTime.length < 2) return;

      const w = ctx.canvas.width;
      const h = ctx.canvas.height;
      const cy = h / 2;
      const degScale = (h / 2) / 16.0; // +/-16 deg full scale

      ctx.clearRect(0, 0, w, h);

      // Grid lines
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
      ctx.lineWidth = 1;

      // 0 deg center line
      ctx.beginPath();
      ctx.moveTo(0, cy); ctx.lineTo(w, cy);
      ctx.stroke();

      // +/- 10 deg reference lines
      const y10Pos = cy - 10 * degScale;
      const y10Neg = cy + 10 * degScale;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(0, y10Pos); ctx.lineTo(w, y10Pos);
      ctx.moveTo(0, y10Neg); ctx.lineTo(w, y10Neg);
      ctx.stroke();
      ctx.setLineDash([]);

      const len = this.historyTime.length;
      const dx = w / (this.historyCapacity - 1);

      // 1. Draw Vessel Roll (Amber)
      this.drawSeries(ctx, this.historyVesselRoll, cy, degScale, dx, 'rgba(245, 158, 11, 0.7)', 1.5);

      // 2. Draw Vessel Pitch (Rose)
      this.drawSeries(ctx, this.historyVesselPitch, cy, degScale, dx, 'rgba(244, 63, 94, 0.6)', 1.2);

      // 3. Draw Platform World Roll (Cyan, stabilized)
      this.drawSeries(ctx, this.historyPlatRoll, cy, degScale, dx, '#06b6d4', 2.0);

      // 4. Draw Platform World Pitch (Emerald, stabilized)
      this.drawSeries(ctx, this.historyPlatPitch, cy, degScale, dx, '#10b981', 2.0);
    }

    /**
     * Draws Residual Error Chart
     */
    drawErrorChart() {
      const ctx = this.ctxError;
      if (!ctx || this.historyError.length < 2) return;

      const w = ctx.canvas.width;
      const h = ctx.canvas.height;
      const maxErr = 12.0; // deg scale
      const yScale = (h - 20) / maxErr;

      ctx.clearRect(0, 0, w, h);

      // Threshold line at 2.0° (Safe Drone Touchdown Limit)
      const yThresh = h - (2.0 * yScale);
      ctx.strokeStyle = 'rgba(16, 185, 129, 0.5)';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(0, yThresh); ctx.lineTo(w, yThresh);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.fillStyle = 'rgba(16, 185, 129, 0.8)';
      ctx.font = '9px monospace';
      ctx.fillText('2° SAFE LANDING ZONE', 6, yThresh - 4);

      // Plot Error Series
      const dx = w / (this.historyCapacity - 1);
      ctx.strokeStyle = '#38bdf8';
      ctx.fillStyle = 'rgba(56, 189, 248, 0.15)';
      ctx.lineWidth = 2;
      ctx.beginPath();

      for (let i = 0; i < this.historyError.length; i++) {
        const x = i * dx;
        const y = h - (this.historyError[i] * yScale);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();

      // Close polygon for area fill
      ctx.lineTo((this.historyError.length - 1) * dx, h);
      ctx.lineTo(0, h);
      ctx.closePath();
      ctx.fill();
    }

    drawSeries(ctx, data, cy, scale, dx, color, lineWidth) {
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      ctx.beginPath();
      for (let i = 0; i < data.length; i++) {
        const x = i * dx;
        const y = cy - (data[i] * scale);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    /**
     * Master render telemetry update
     */
    update(simEngine) {
      const v = simEngine.vessel;
      const p = simEngine.platform;

      // 1. Draw PFD Artificial Horizon Gauges
      this.drawAttitudeIndicator(this.ctxBase, v.rollDeg, v.pitchDeg, 'VESSEL IMU');
      this.drawAttitudeIndicator(this.ctxPlat, p.worldRollDeg, p.worldPitchDeg, 'PLATFORM IMU');

      // 2. Append history and draw strip-charts
      this.pushTelemetry(simEngine.time, simEngine);
      this.drawAttitudeChart();
      this.drawErrorChart();

      // 3. Audio update
      this.updateAudio(simEngine);
    }
  }

  return {
    TelemetryManager
  };
});

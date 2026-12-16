/**
 * NSDS Platform Application Main Controller
 * Event orchestration, UI bindings, and real-time animation loop.
 */

(function () {
  'use strict';

  // Instantiate Subsystems
  const viewportElem = document.getElementById('viewport-container');
  const sim = new NSDSSimulation.SimulationEngine();
  const scene = new NSDSScene.SceneManager(viewportElem);
  const telemetry = new NSDSTelemetry.TelemetryManager();

  // DOM Elements: Header & Status
  const statusIndicator = document.getElementById('status-indicator');
  const statusText = document.getElementById('status-text');
  const stabilizerToggle = document.getElementById('stabilizer-toggle');
  const soundToggleBtn = document.getElementById('btn-sound-toggle');
  const specsModalBtn = document.getElementById('btn-specs-modal');
  const specsModal = document.getElementById('specs-modal');
  const closeSpecsBtn = document.getElementById('close-specs-btn');

  // DOM Elements: Tabs & Panels
  const tabButtons = document.querySelectorAll('.tab-btn');
  const tabPanels = {
    stabilize: document.getElementById('tab-panel-stabilize'),
    manual: document.getElementById('tab-panel-manual'),
    drone: document.getElementById('tab-panel-drone'),
    cad: document.getElementById('tab-panel-cad')
  };

  // DOM Elements: Sliders & Controls
  const seaStateChips = document.querySelectorAll('.chip[data-sea-state]');
  const waveRollSlider = document.getElementById('slider-wave-roll');
  const waveRollVal = document.getElementById('val-wave-roll');
  const wavePitchSlider = document.getElementById('slider-wave-pitch');
  const wavePitchVal = document.getElementById('val-wave-pitch');
  const wavePeriodSlider = document.getElementById('slider-wave-period');
  const wavePeriodVal = document.getElementById('val-wave-period');

  const manualRollSlider = document.getElementById('slider-manual-roll');
  const manualRollVal = document.getElementById('val-manual-roll');
  const manualPitchSlider = document.getElementById('slider-manual-pitch');
  const manualPitchVal = document.getElementById('val-manual-pitch');

  const explodedSlider = document.getElementById('slider-exploded-view');
  const explodedVal = document.getElementById('val-exploded-view');
  const wireframeToggle = document.getElementById('wireframe-toggle');

  // Camera buttons
  const camButtons = document.querySelectorAll('.cam-btn[data-cam]');

  // Drone Controls
  const btnDroneDeploy = document.getElementById('btn-drone-deploy');
  const btnDroneLand = document.getElementById('btn-drone-land');
  const btnDroneAbort = document.getElementById('btn-drone-abort');
  const droneStatusBadge = document.getElementById('drone-status-tag');
  const droneMessage = document.getElementById('drone-status-msg');
  const droneAltReadout = document.getElementById('drone-alt-val');

  // Telemetry HUD readouts
  const readoutVesselRoll = document.getElementById('hud-vessel-roll');
  const readoutVesselPitch = document.getElementById('hud-vessel-pitch');
  const readoutPlatRoll = document.getElementById('hud-plat-roll');
  const readoutPlatPitch = document.getElementById('hud-plat-pitch');
  const readoutCrankPitch = document.getElementById('hud-crank-pitch');
  const readoutCrankRoll = document.getElementById('hud-crank-roll');
  const readoutRmsError = document.getElementById('hud-rms-error');
  const readoutPeakError = document.getElementById('hud-peak-error');

  const btnExportCsv = document.getElementById('btn-export-csv');
  const btnResetNeutral = document.getElementById('btn-reset-neutral');
  const toggleSidebarBtn = document.getElementById('btn-toggle-sidebar');
  const sidebar = document.querySelector('.sidebar');

  // -------------------------------------------------------------
  // UI Event Handlers
  // -------------------------------------------------------------

  // Stabilizer Enable / Disable Toggle
  stabilizerToggle.addEventListener('change', (e) => {
    sim.stabilizerEnabled = e.target.checked;
    updateStatusHUD();
  });

  function updateStatusHUD() {
    if (sim.stabilizerEnabled) {
      statusIndicator.querySelector('.status-dot').className = 'status-dot';
      statusText.textContent = 'STABILIZER ACTIVE (DUAL-IMU CLOSED-LOOP)';
    } else {
      statusIndicator.querySelector('.status-dot').className = 'status-dot inactive';
      statusText.textContent = 'STABILIZER OFF (VESSEL COUPLED)';
    }
  }

  // Tabs Switching
  tabButtons.forEach(btn => {
    btn.addEventListener('click', () => {
      tabButtons.forEach(b => b.classList.remove('active'));
      btn.classList.add('active');

      const targetTab = btn.getAttribute('data-tab');
      Object.keys(tabPanels).forEach(k => {
        if (tabPanels[k]) tabPanels[k].style.display = (k === targetTab) ? 'flex' : 'none';
      });

      // Update simulation operating mode
      if (targetTab === 'stabilize') {
        sim.mode = 'stabilize';
      } else if (targetTab === 'manual') {
        sim.mode = 'manual_platform';
      } else if (targetTab === 'drone') {
        sim.mode = 'stabilize'; // Drone tests active stabilization
      } else if (targetTab === 'cad') {
        sim.mode = 'manual_platform';
      }
    });
  });

  // Sea State Presets
  seaStateChips.forEach(chip => {
    chip.addEventListener('click', () => {
      seaStateChips.forEach(c => c.classList.remove('active'));
      chip.classList.add('active');

      const preset = chip.getAttribute('data-sea-state');
      sim.applySeaState(preset);

      // Sync sliders
      waveRollSlider.value = sim.waveParams.rollAmpDeg;
      waveRollVal.textContent = sim.waveParams.rollAmpDeg.toFixed(1) + '°';
      wavePitchSlider.value = sim.waveParams.pitchAmpDeg;
      wavePitchVal.textContent = sim.waveParams.pitchAmpDeg.toFixed(1) + '°';
      wavePeriodSlider.value = sim.waveParams.periodSec;
      wavePeriodVal.textContent = sim.waveParams.periodSec.toFixed(1) + 's';
    });
  });

  // Wave Sliders
  waveRollSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    sim.waveParams.rollAmpDeg = val;
    waveRollVal.textContent = val.toFixed(1) + '°';
  });

  wavePitchSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    sim.waveParams.pitchAmpDeg = val;
    wavePitchVal.textContent = val.toFixed(1) + '°';
  });

  wavePeriodSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    sim.waveParams.periodSec = val;
    sim.waveParams.frequencyRad = (2 * Math.PI) / val;
    wavePeriodVal.textContent = val.toFixed(1) + 's';
  });

  // Manual Platform Sliders
  manualRollSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    sim.manualPlatform.rollDeg = val;
    manualRollVal.textContent = val.toFixed(1) + '°';
  });

  manualPitchSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    sim.manualPlatform.pitchDeg = val;
    manualPitchVal.textContent = val.toFixed(1) + '°';
  });

  // CAD Inspection Controls
  explodedSlider.addEventListener('input', (e) => {
    const val = parseFloat(e.target.value);
    scene.explodedViewFactor = val / 100;
    explodedVal.textContent = val + '%';
  });

  wireframeToggle.addEventListener('change', (e) => {
    scene.setWireframe(e.target.checked);
  });

  // Camera Presets
  camButtons.forEach(btn => {
    btn.addEventListener('click', () => {
      camButtons.forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      const preset = btn.getAttribute('data-cam');
      scene.setCameraPreset(preset);
    });
  });

  // Drone Mission Actions
  btnDroneDeploy.addEventListener('click', () => {
    sim.drone.state = 'HOVER';
  });

  btnDroneLand.addEventListener('click', () => {
    sim.drone.state = 'APPROACH';
  });

  btnDroneAbort.addEventListener('click', () => {
    sim.drone.state = 'ABORTED';
  });

  // Reset to Neutral
  btnResetNeutral.addEventListener('click', () => {
    sim.resetController();
    sim.manualPlatform.rollDeg = 0;
    sim.manualPlatform.pitchDeg = 0;
    manualRollSlider.value = 0;
    manualPitchSlider.value = 0;
    manualRollVal.textContent = '0.0°';
    manualPitchVal.textContent = '0.0°';
  });

  // Audio Toggle
  soundToggleBtn.addEventListener('click', () => {
    const enabled = telemetry.toggleAudio();
    soundToggleBtn.style.color = enabled ? '#06b6d4' : '#9ca3af';
    soundToggleBtn.title = enabled ? 'Sound FX: ON' : 'Sound FX: MUTED';
  });

  // Specs Modal
  specsModalBtn.addEventListener('click', () => {
    specsModal.classList.add('open');
  });

  closeSpecsBtn.addEventListener('click', () => {
    specsModal.classList.remove('open');
  });

  specsModal.addEventListener('click', (e) => {
    if (e.target === specsModal) specsModal.classList.remove('open');
  });

  // Toggle Sidebar
  toggleSidebarBtn.addEventListener('click', () => {
    sidebar.classList.toggle('collapsed');
  });

  // Export CSV Data
  btnExportCsv.addEventListener('click', () => {
    exportTelemetryCsv();
  });

  function exportTelemetryCsv() {
    const headers = ['Time(s)', 'VesselRoll(deg)', 'VesselPitch(deg)', 'PlatformWorldRoll(deg)', 'PlatformWorldPitch(deg)', 'TotalError(deg)'];
    const rows = [headers.join(',')];

    for (let i = 0; i < telemetry.historyTime.length; i++) {
      const row = [
        telemetry.historyTime[i].toFixed(3),
        telemetry.historyVesselRoll[i].toFixed(2),
        telemetry.historyVesselPitch[i].toFixed(2),
        telemetry.historyPlatRoll[i].toFixed(2),
        telemetry.historyPlatPitch[i].toFixed(2),
        telemetry.historyError[i].toFixed(2)
      ];
      rows.push(row.join(','));
    }

    const blob = new Blob([rows.join('\n')], { type: 'text/csv' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `nsds_stabilization_telemetry_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  }

  // -------------------------------------------------------------
  // Master Animation & Simulation Loop (60 FPS)
  // -------------------------------------------------------------
  let lastTimestamp = performance.now();

  function animate(timestamp) {
    requestAnimationFrame(animate);

    const rawDt = (timestamp - lastTimestamp) / 1000;
    lastTimestamp = timestamp;
    const dt = Math.min(0.05, Math.max(0.001, rawDt));

    // 1. Step Kinematics & Physics
    sim.step(dt);

    // 2. Update 3D Visualizer Scene
    scene.update(sim);

    // 3. Update 2D Avionics Gauges & Strip Charts
    telemetry.update(sim);

    // 4. Update HUD text values
    updateHUD();
  }

  function updateHUD() {
    const v = sim.vessel;
    const p = sim.platform;
    const c = sim.controller;
    const d = sim.drone;

    readoutVesselRoll.textContent = `${v.rollDeg >= 0 ? '+' : ''}${v.rollDeg.toFixed(1)}°`;
    readoutVesselPitch.textContent = `${v.pitchDeg >= 0 ? '+' : ''}${v.pitchDeg.toFixed(1)}°`;

    readoutPlatRoll.textContent = `${p.worldRollDeg >= 0 ? '+' : ''}${p.worldRollDeg.toFixed(1)}°`;
    readoutPlatPitch.textContent = `${p.worldPitchDeg >= 0 ? '+' : ''}${p.worldPitchDeg.toFixed(1)}°`;

    readoutCrankPitch.textContent = `${c.actualCrankPitchDeg >= 0 ? '+' : ''}${c.actualCrankPitchDeg.toFixed(1)}°`;
    readoutCrankRoll.textContent = `${c.actualCrankRollDeg >= 0 ? '+' : ''}${c.actualCrankRollDeg.toFixed(1)}°`;

    readoutRmsError.textContent = `${p.rmsErrorDeg.toFixed(2)}°`;
    readoutPeakError.textContent = `${sim.metrics.peakError.toFixed(1)}°`;

    // Drone HUD update
    if (droneStatusBadge && d) {
      droneStatusBadge.textContent = d.state;
      droneStatusBadge.className = 'drone-status-tag tag-' + d.state.toLowerCase();
      droneMessage.textContent = d.statusMessage;
      droneAltReadout.textContent = `${(d.altitudeAbovePad * 100).toFixed(0)} cm`;
    }
  }

  // Start simulation loop
  requestAnimationFrame(animate);

})();

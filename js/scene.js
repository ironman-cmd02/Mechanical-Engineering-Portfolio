/**
 * NSDS Platform 3D Scene Engine (Three.js)
 * High-fidelity 3D CAD visualization with parametric mechanical components,
 * ocean wave simulation, dynamic linkages, and quadcopter drone.
 */

(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./kinematics'));
  } else {
    root.NSDSScene = factory(root.NSDSKinematics);
  }
})(typeof self !== 'undefined' ? self : this, function (Kinematics) {
  'use strict';

  class SceneManager {
    constructor(containerElement) {
      this.container = containerElement;
      this.width = containerElement.clientWidth;
      this.height = containerElement.clientHeight;

      // Three.js Core
      this.scene = null;
      this.camera = null;
      this.renderer = null;
      this.controls = null;

      // 3D Groups
      this.worldGroup = null;
      this.vesselGroup = null;
      this.basePlateGroup = null;
      this.uJointBaseFork = null;
      this.uJointCrossPin = null;
      this.uJointTopFork = null;
      this.platformGroup = null;

      // Actuators & Linkages
      this.pitchMotorGroup = null;
      this.pitchCrankGroup = null;
      this.pitchPushrodMesh = null;
      this.pitchHeimLower = null;
      this.pitchHeimUpper = null;

      this.rollMotorGroup = null;
      this.rollCrankGroup = null;
      this.rollPushrodMesh = null;
      this.rollHeimLower = null;
      this.rollHeimUpper = null;

      // Environment & Drone
      this.oceanMesh = null;
      this.droneGroup = null;
      this.dronePropellers = [];
      this.targetReticle = null;

      // Visualization Toggles
      this.wireframeMode = false;
      this.showKinematicVectors = false;
      this.showDimensions = false;
      this.explodedViewFactor = 0; // 0 = fully assembled, 1 = exploded

      // Vector Helpers
      this.kinematicArrows = [];

      // Active Camera Preset
      this.currentCamPreset = 'orbit';

      this.init();
    }

    init() {
      // 1. Scene setup
      this.scene = new THREE.Scene();
      this.scene.background = new THREE.Color(0x0a0e17);
      this.scene.fog = new THREE.FogExp2(0x0a0e17, 0.08);

      // 2. Camera setup (zoomed out for full platform & ocean visibility)
      this.camera = new THREE.PerspectiveCamera(45, this.width / this.height, 0.02, 100);
      this.camera.position.set(1.5, 1.2, 1.5);

      // 3. Renderer setup
      this.renderer = new THREE.WebGLRenderer({
        antialias: true,
        alpha: false,
        powerPreference: 'high-performance'
      });
      this.renderer.setSize(this.width, this.height);
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
      this.renderer.shadowMap.enabled = true;
      this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
      this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
      this.renderer.toneMappingExposure = 1.1;
      this.container.appendChild(this.renderer.domElement);

      // 4. OrbitControls
      if (typeof THREE.OrbitControls !== 'undefined') {
        this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
        this.controls.enableDamping = true;
        this.controls.dampingFactor = 0.05;
        this.controls.maxPolarAngle = Math.PI / 2 + 0.1;
        this.controls.minDistance = 0.2;
        this.controls.maxDistance = 6.0;
        this.controls.target.set(0, 0.17, 0); // Focus on U-joint center
      }

      // 5. Lighting
      this.setupLighting();

      // 6. Build 3D Models
      this.createMaterials();
      this.buildOceanEnvironment();
      this.buildVesselDeck();
      this.buildNSDSPlatformAssembly();
      this.buildDrone();

      // Resize listener
      window.addEventListener('resize', () => this.onWindowResize());
    }

    setupLighting() {
      const ambientLight = new THREE.AmbientLight(0xddeeff, 0.6);
      this.scene.add(ambientLight);

      // Main Sun / Key Light
      const dirLight = new THREE.DirectionalLight(0xffffff, 1.2);
      dirLight.position.set(2.5, 4.0, 2.0);
      dirLight.castShadow = true;
      dirLight.shadow.mapSize.width = 2048;
      dirLight.shadow.mapSize.height = 2048;
      dirLight.shadow.camera.near = 0.5;
      dirLight.shadow.camera.far = 10;
      dirLight.shadow.camera.left = -1.2;
      dirLight.shadow.camera.right = 1.2;
      dirLight.shadow.camera.top = 1.2;
      dirLight.shadow.camera.bottom = -1.2;
      dirLight.shadow.bias = -0.0005;
      this.scene.add(dirLight);

      // Blue fill light from ocean
      const oceanBounceLight = new THREE.DirectionalLight(0x0284c7, 0.4);
      oceanBounceLight.position.set(-2, -1, -2);
      this.scene.add(oceanBounceLight);

      // Subtle cyan rim light
      const rimLight = new THREE.DirectionalLight(0x06b6d4, 0.5);
      rimLight.position.set(-2, 2, -2);
      this.scene.add(rimLight);
    }

    createMaterials() {
      // PBR Materials for realistic engineering finish
      this.materials = {
        aluminumAnodized: new THREE.MeshStandardMaterial({
          color: 0x475569,
          roughness: 0.35,
          metalness: 0.85
        }),
        aluminumBright: new THREE.MeshStandardMaterial({
          color: 0xd1d5db,
          roughness: 0.25,
          metalness: 0.9
        }),
        chromeSteel: new THREE.MeshStandardMaterial({
          color: 0xffffff,
          roughness: 0.1,
          metalness: 0.98
        }),
        brassBronze: new THREE.MeshStandardMaterial({
          color: 0xd97706,
          roughness: 0.3,
          metalness: 0.8
        }),
        motorBlack: new THREE.MeshStandardMaterial({
          color: 0x18181b,
          roughness: 0.6,
          metalness: 0.4
        }),
        rubberBlack: new THREE.MeshStandardMaterial({
          color: 0x1f2937,
          roughness: 0.9,
          metalness: 0.05
        }),
        evaFoam: new THREE.MeshStandardMaterial({
          color: 0x1e293b,
          roughness: 0.95,
          metalness: 0.0
        }),
        pcbPurple: new THREE.MeshStandardMaterial({
          color: 0x581c87,
          roughness: 0.4,
          metalness: 0.2
        }),
        goldPad: new THREE.MeshStandardMaterial({
          color: 0xf59e0b,
          roughness: 0.2,
          metalness: 0.9
        }),
        marinePlywood: this.createProceduralWoodMaterial(),
        aprilTagPlate: this.createAprilTagMaterial(),
        acrylicClear: new THREE.MeshPhysicalMaterial({
          color: 0xffffff,
          transmission: 0.9,
          opacity: 1,
          transparent: true,
          roughness: 0.1,
          ior: 1.49
        })
      };
    }

    createProceduralWoodMaterial() {
      const canvas = document.createElement('canvas');
      canvas.width = 512;
      canvas.height = 512;
      const ctx = canvas.getContext('2d');

      // Base wood tone
      ctx.fillStyle = '#b45309';
      ctx.fillRect(0, 0, 512, 512);

      // Fine grain streaks
      for (let i = 0; i < 500; i++) {
        const y = Math.random() * 512;
        const h = Math.random() * 3 + 1;
        ctx.fillStyle = Math.random() > 0.5 ? 'rgba(146, 64, 14, 0.4)' : 'rgba(217, 119, 6, 0.3)';
        ctx.fillRect(0, y, 512, h);
      }

      const texture = new THREE.CanvasTexture(canvas);
      texture.wrapS = THREE.RepeatWrapping;
      texture.wrapT = THREE.RepeatWrapping;
      texture.repeat.set(2, 2);

      return new THREE.MeshStandardMaterial({
        map: texture,
        roughness: 0.6,
        metalness: 0.05
      });
    }

    createAprilTagMaterial() {
      const canvas = document.createElement('canvas');
      canvas.width = 1024;
      canvas.height = 1024;
      const ctx = canvas.getContext('2d');

      // White target plate background
      ctx.fillStyle = '#ffffff';
      ctx.fillRect(0, 0, 1024, 1024);

      // Outer border frame (350x350 mm plate)
      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = 12;
      ctx.strokeRect(30, 30, 964, 964);

      // Alignment crosshairs and fiducial markings
      ctx.strokeStyle = 'rgba(2, 132, 199, 0.5)';
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.moveTo(512, 30); ctx.lineTo(512, 160);
      ctx.moveTo(512, 864); ctx.lineTo(512, 994);
      ctx.moveTo(30, 512); ctx.lineTo(160, 512);
      ctx.moveTo(864, 512); ctx.lineTo(994, 512);
      ctx.stroke();

      // Outer AprilTag (300mm outer) - Matrix pattern (tagCustom48h12 / tag36h11 layout)
      const tagSize = 680;
      const startX = (1024 - tagSize) / 2;
      const startY = (1024 - tagSize) / 2;

      // Solid black outer border of AprilTag
      ctx.fillStyle = '#000000';
      ctx.fillRect(startX, startY, tagSize, tagSize);

      // Grid of 8x8 cells for AprilTag matrix
      const cells = 8;
      const cellSize = tagSize / cells;

      // Inner white boundary
      ctx.fillStyle = '#ffffff';
      ctx.fillRect(startX + cellSize, startY + cellSize, tagSize - 2 * cellSize, tagSize - 2 * cellSize);

      // High-contrast data bit payload pattern
      ctx.fillStyle = '#000000';
      const matrixPattern = [
        [1, 0, 1, 1, 0, 1],
        [0, 1, 0, 0, 1, 0],
        [1, 1, 0, 0, 1, 1],
        [0, 0, 1, 1, 0, 0],
        [1, 0, 1, 0, 1, 1],
        [0, 1, 1, 0, 0, 1]
      ];

      for (let r = 0; r < 6; r++) {
        for (let c = 0; c < 6; c++) {
          if (matrixPattern[r][c] === 1) {
            ctx.fillRect(startX + (c + 1) * cellSize, startY + (r + 1) * cellSize, cellSize, cellSize);
          }
        }
      }

      // Inner Nested AprilTag (60mm inner) centered at (512, 512)
      const innerSize = 140;
      const innerX = 512 - innerSize / 2;
      const innerY = 512 - innerSize / 2;

      ctx.fillStyle = '#ffffff';
      ctx.fillRect(innerX - 8, innerY - 8, innerSize + 16, innerSize + 16);
      ctx.fillStyle = '#000000';
      ctx.fillRect(innerX, innerY, innerSize, innerSize);

      ctx.fillStyle = '#ffffff';
      ctx.fillRect(innerX + 20, innerY + 20, innerSize - 40, innerSize - 40);

      // Inner bits
      ctx.fillStyle = '#000000';
      ctx.fillRect(innerX + 35, innerY + 35, 30, 30);
      ctx.fillRect(innerX + 75, innerY + 75, 30, 30);

      // Text ID
      ctx.fillStyle = '#475569';
      ctx.font = 'bold 24px monospace';
      ctx.textAlign = 'center';
      ctx.fillText('NSDS-TAG-01 | 300mm / 60mm NESTED', 512, 1000);

      const texture = new THREE.CanvasTexture(canvas);
      texture.anisotropy = 8;

      return new THREE.MeshStandardMaterial({
        map: texture,
        roughness: 0.3,
        metalness: 0.1
      });
    }

    buildOceanEnvironment() {
      // Animated water surface
      const waterGeo = new THREE.PlaneGeometry(30, 30, 64, 64);
      const waterMat = new THREE.MeshStandardMaterial({
        color: 0x0f2d4a,
        roughness: 0.1,
        metalness: 0.8,
        transparent: true,
        opacity: 0.88,
        wireframe: false
      });
      this.oceanMesh = new THREE.Mesh(waterGeo, waterMat);
      this.oceanMesh.rotation.x = -Math.PI / 2;
      this.oceanMesh.position.y = -0.4;
      this.oceanMesh.receiveShadow = true;
      this.scene.add(this.oceanMesh);
    }

    buildVesselDeck() {
      // Main Vessel Group (moves under ocean waves)
      this.vesselGroup = new THREE.Group();
      this.scene.add(this.vesselGroup);

      // Vessel hull / deck section
      const hullGeo = new THREE.BoxGeometry(2.0, 0.3, 2.6);
      const hullMat = new THREE.MeshStandardMaterial({
        color: 0x1e293b,
        roughness: 0.7,
        metalness: 0.3
      });
      const hullMesh = new THREE.Mesh(hullGeo, hullMat);
      hullMesh.position.y = -0.15;
      hullMesh.receiveShadow = true;
      this.vesselGroup.add(hullMesh);

      // Teak Wood Planking Top Deck
      const deckGeo = new THREE.BoxGeometry(1.9, 0.02, 2.5);
      const deckMat = new THREE.MeshStandardMaterial({
        color: 0x334155,
        roughness: 0.8,
        metalness: 0.1
      });
      const deckMesh = new THREE.Mesh(deckGeo, deckMat);
      deckMesh.position.y = 0.005;
      deckMesh.receiveShadow = true;
      this.vesselGroup.add(deckMesh);

      // Deck safety markings
      const circleGeo = new THREE.RingGeometry(0.55, 0.58, 48);
      const markMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b, side: THREE.DoubleSide });
      const circleMark = new THREE.Mesh(circleGeo, markMat);
      circleMark.rotation.x = -Math.PI / 2;
      circleMark.position.y = 0.016;
      this.vesselGroup.add(circleMark);

      // Deck Railings
      this.buildDeckRailings();
    }

    buildDeckRailings() {
      const railMat = this.materials.aluminumBright;
      const postGeo = new THREE.CylinderGeometry(0.01, 0.01, 0.35, 12);

      const positions = [
        [-0.9, 0.175, -1.2], [0.9, 0.175, -1.2],
        [-0.9, 0.175, 1.2], [0.9, 0.175, 1.2],
        [-0.9, 0.175, 0], [0.9, 0.175, 0]
      ];

      positions.forEach(pos => {
        const post = new THREE.Mesh(postGeo, railMat);
        post.position.set(pos[0], pos[1], pos[2]);
        this.vesselGroup.add(post);
      });
    }

    /**
     * Builds the Complete NSDS Stabilizing Platform Mechanical Assembly
     * Exactly matching CAD dimensions from Gemini Chat.pdf!
     */
    buildNSDSPlatformAssembly() {
      // Base plate sits on the vessel deck
      this.basePlateGroup = new THREE.Group();
      this.basePlateGroup.position.set(0, 0.02, 0); // Mounted 20mm above deck
      this.vesselGroup.add(this.basePlateGroup);

      // 1. Base Plate: 400 x 400 x 6.35 mm (0.400 x 0.400 x 0.00635 m)
      const basePlateGeo = new THREE.BoxGeometry(0.400, 0.00635, 0.400);
      const basePlateMesh = new THREE.Mesh(basePlateGeo, this.materials.aluminumAnodized);
      basePlateMesh.position.y = 0.00635 / 2;
      basePlateMesh.castShadow = true;
      basePlateMesh.receiveShadow = true;
      this.basePlateGroup.add(basePlateMesh);

      // Corner mounting bolts
      const boltGeo = new THREE.CylinderGeometry(0.006, 0.006, 0.012, 12);
      const boltPositions = [
        [0.175, 0.01, 0.175], [-0.175, 0.01, 0.175],
        [0.175, 0.01, -0.175], [-0.175, 0.01, -0.175]
      ];
      boltPositions.forEach(p => {
        const bolt = new THREE.Mesh(boltGeo, this.materials.chromeSteel);
        bolt.position.set(p[0], p[1], p[2]);
        this.basePlateGroup.add(bolt);
      });

      // 2. Central Support Pillar: 40 x 40 mm tube, height 130 mm (0.130 m)
      // Base flange: 80 x 80 x 6 mm
      const pillarGroup = new THREE.Group();
      this.basePlateGroup.add(pillarGroup);

      const baseFlangeGeo = new THREE.BoxGeometry(0.080, 0.006, 0.080);
      const baseFlange = new THREE.Mesh(baseFlangeGeo, this.materials.aluminumBright);
      baseFlange.position.y = 0.00635 + 0.003;
      pillarGroup.add(baseFlange);

      const tubeGeo = new THREE.BoxGeometry(0.040, 0.130, 0.040);
      const pillarTube = new THREE.Mesh(tubeGeo, this.materials.aluminumAnodized);
      pillarTube.position.y = 0.00635 + 0.065;
      pillarTube.castShadow = true;
      pillarGroup.add(pillarTube);

      const topFlangeGeo = new THREE.BoxGeometry(0.080, 0.006, 0.080);
      const topFlange = new THREE.Mesh(topFlangeGeo, this.materials.aluminumBright);
      topFlange.position.y = 0.00635 + 0.130 + 0.003;
      pillarGroup.add(topFlange);

      // 3. Central Universal Joint (U-Joint) at height Z = 170 mm (0.170 m)
      // Composed of Lower Yoke, Cross-Pin Spider, Upper Yoke
      this.buildUniversalJoint();

      // 4. Actuator 1: Pitch Stepper Motor + Gearbox (Y = 135 mm, Z = 35 mm)
      this.buildPitchActuator();

      // 5. Actuator 2: Roll Stepper Motor + Gearbox (X = 135 mm, Z = 35 mm)
      this.buildRollActuator();

      // 6. Hard-Stop Rubber Bumpers (4x at R = 190 mm along +/-X and +/-Y, height 135 mm)
      this.buildHardStops();

      // 6b. 4x Calibration Limit Switches at polar ends of Pitch & Roll stepper range of motion
      this.buildLimitSwitches();

      // 7. Base IMU (BNO085) Breakout Board on base plate
      this.buildBaseIMU();

      // 8. IP67 Enclosure with Teensy 4.1 & Stepper Drivers
      this.buildElectronicsBox();

      // 9. Top Landing Platform (Octagonal Plywood + EVA Foam + AprilTag + Clevises + Platform IMU)
      this.buildTopLandingPlatform();
    }

    buildUniversalJoint() {
      // Lower Yoke (attached to pillar top at Z = 140 to 170 mm)
      const uJointGroup = new THREE.Group();
      uJointGroup.position.set(0, 0.170, 0); // Center of U-joint pivot
      this.basePlateGroup.add(uJointGroup);

      // Lower Yoke Fork
      this.uJointBaseFork = new THREE.Group();
      uJointGroup.add(this.uJointBaseFork);

      const lowerForkGeo = new THREE.CylinderGeometry(0.016, 0.016, 0.030, 16);
      const lowerForkStem = new THREE.Mesh(lowerForkGeo, this.materials.chromeSteel);
      lowerForkStem.position.y = -0.015;
      this.uJointBaseFork.add(lowerForkStem);

      const earGeo = new THREE.BoxGeometry(0.006, 0.024, 0.014);
      const ear1 = new THREE.Mesh(earGeo, this.materials.chromeSteel);
      ear1.position.set(0.011, 0, 0);
      const ear2 = new THREE.Mesh(earGeo, this.materials.chromeSteel);
      ear2.position.set(-0.011, 0, 0);
      this.uJointBaseFork.add(ear1);
      this.uJointBaseFork.add(ear2);

      // Cross-Pin Spider (Cardan Cross)
      this.uJointCrossPin = new THREE.Group();
      uJointGroup.add(this.uJointCrossPin);

      const pinGeoX = new THREE.CylinderGeometry(0.004, 0.004, 0.028, 12);
      pinGeoX.rotateZ(Math.PI / 2);
      const pinX = new THREE.Mesh(pinGeoX, this.materials.brassBronze);
      this.uJointCrossPin.add(pinX);

      const pinGeoZ = new THREE.CylinderGeometry(0.004, 0.004, 0.028, 12);
      pinGeoZ.rotateX(Math.PI / 2);
      const pinZ = new THREE.Mesh(pinGeoZ, this.materials.brassBronze);
      this.uJointCrossPin.add(pinZ);

      // Upper Yoke Fork (bolted to platform underside)
      this.uJointTopFork = new THREE.Group();
      uJointGroup.add(this.uJointTopFork);

      const topEar1 = new THREE.Mesh(earGeo, this.materials.chromeSteel);
      topEar1.position.set(0, 0, 0.011);
      topEar1.rotation.y = Math.PI / 2;
      const topEar2 = new THREE.Mesh(earGeo, this.materials.chromeSteel);
      topEar2.position.set(0, 0, -0.011);
      topEar2.rotation.y = Math.PI / 2;
      this.uJointTopFork.add(topEar1);
      this.uJointTopFork.add(topEar2);

      const upperFlangeGeo = new THREE.BoxGeometry(0.050, 0.005, 0.050);
      const upperFlange = new THREE.Mesh(upperFlangeGeo, this.materials.aluminumBright);
      upperFlange.position.y = 0.014;
      this.uJointTopFork.add(upperFlange);
    }

    buildPitchActuator() {
      // Actuator 1: Located at (X = 0, Y = 0.135 m, Z = 0.035 m)
      this.pitchMotorGroup = new THREE.Group();
      this.pitchMotorGroup.position.set(0, 0.035, 0.135);
      this.basePlateGroup.add(this.pitchMotorGroup);

      // Stepper Motor body (42.3 x 42.3 x 40 mm)
      const motorGeo = new THREE.BoxGeometry(0.0423, 0.0423, 0.040);
      const motorBody = new THREE.Mesh(motorGeo, this.materials.motorBlack);
      motorBody.castShadow = true;
      this.pitchMotorGroup.add(motorBody);

      // Planetary Gearbox head (Dia 42 mm x 27.3 mm)
      const gearboxGeo = new THREE.CylinderGeometry(0.021, 0.021, 0.0273, 20);
      gearboxGeo.rotateZ(Math.PI / 2);
      const gearboxMesh = new THREE.Mesh(gearboxGeo, this.materials.aluminumBright);
      gearboxMesh.position.set(0.025, 0, 0);
      this.pitchMotorGroup.add(gearboxMesh);

      // Steel L-bracket mount (50 x 50 x 54 mm, 3mm steel)
      const bracketGeo = new THREE.BoxGeometry(0.050, 0.054, 0.050);
      const bracketMesh = new THREE.Mesh(bracketGeo, this.materials.aluminumAnodized);
      bracketMesh.position.set(-0.01, -0.008, 0);
      this.pitchMotorGroup.add(bracketMesh);

      // Output Shaft: Dia 8mm x 20mm with D-cut, along X-axis
      const shaftGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.020, 16);
      shaftGeo.rotateZ(Math.PI / 2);
      const shaftMesh = new THREE.Mesh(shaftGeo, this.materials.chromeSteel);
      shaftMesh.position.set(0.045, 0, 0);
      this.pitchMotorGroup.add(shaftMesh);

      // Crank Arm (r = 40 mm center-to-center)
      this.pitchCrankGroup = new THREE.Group();
      this.pitchCrankGroup.position.set(0.045, 0, 0); // Position on shaft
      this.pitchMotorGroup.add(this.pitchCrankGroup);

      // Crank arm body
      const crankGeo = new THREE.BoxGeometry(0.008, 0.016, 0.048);
      const crankMesh = new THREE.Mesh(crankGeo, this.materials.aluminumBright);
      crankMesh.position.set(0, 0, 0.020);
      this.pitchCrankGroup.add(crankMesh);

      // Lower Heim Joint outer eyelet at crank tip
      const heimEyeletGeo = new THREE.CylinderGeometry(0.009, 0.009, 0.008, 16);
      heimEyeletGeo.rotateZ(Math.PI / 2);
      this.pitchHeimLower = new THREE.Mesh(heimEyeletGeo, this.materials.chromeSteel);
      this.pitchHeimLower.position.set(0, 0, 0.040); // 40 mm from shaft
      this.pitchCrankGroup.add(this.pitchHeimLower);

      // Pushrod (L = 135 mm): center tube + M5 threaded ends
      this.pitchPushrodMesh = this.createPushrodMesh();
      this.basePlateGroup.add(this.pitchPushrodMesh);
    }

    buildRollActuator() {
      // Actuator 2: Located at (X = 0.135 m, Y = 0, Z = 0.035 m)
      this.rollMotorGroup = new THREE.Group();
      this.rollMotorGroup.position.set(0.135, 0.035, 0);
      this.basePlateGroup.add(this.rollMotorGroup);

      // Stepper Motor body
      const motorGeo = new THREE.BoxGeometry(0.040, 0.0423, 0.0423);
      const motorBody = new THREE.Mesh(motorGeo, this.materials.motorBlack);
      motorBody.castShadow = true;
      this.rollMotorGroup.add(motorBody);

      // Planetary Gearbox head
      const gearboxGeo = new THREE.CylinderGeometry(0.021, 0.021, 0.0273, 20);
      gearboxGeo.rotateX(Math.PI / 2);
      const gearboxMesh = new THREE.Mesh(gearboxGeo, this.materials.aluminumBright);
      gearboxMesh.position.set(0, 0, 0.025);
      this.rollMotorGroup.add(gearboxMesh);

      // Mounting bracket
      const bracketGeo = new THREE.BoxGeometry(0.050, 0.054, 0.050);
      const bracketMesh = new THREE.Mesh(bracketGeo, this.materials.aluminumAnodized);
      bracketMesh.position.set(0, -0.008, -0.01);
      this.rollMotorGroup.add(bracketMesh);

      // Output Shaft along Z-axis
      const shaftGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.020, 16);
      shaftGeo.rotateX(Math.PI / 2);
      const shaftMesh = new THREE.Mesh(shaftGeo, this.materials.chromeSteel);
      shaftMesh.position.set(0, 0, 0.045);
      this.rollMotorGroup.add(shaftMesh);

      // Crank Arm (r = 40 mm)
      this.rollCrankGroup = new THREE.Group();
      this.rollCrankGroup.position.set(0, 0, 0.045);
      this.rollMotorGroup.add(this.rollCrankGroup);

      // Crank arm body
      const crankGeo = new THREE.BoxGeometry(0.048, 0.016, 0.008);
      const crankMesh = new THREE.Mesh(crankGeo, this.materials.aluminumBright);
      crankMesh.position.set(0.020, 0, 0);
      this.rollCrankGroup.add(crankMesh);

      // Lower Heim Joint eyelet
      const heimEyeletGeo = new THREE.CylinderGeometry(0.009, 0.009, 0.008, 16);
      heimEyeletGeo.rotateX(Math.PI / 2);
      this.rollHeimLower = new THREE.Mesh(heimEyeletGeo, this.materials.chromeSteel);
      this.rollHeimLower.position.set(0.040, 0, 0);
      this.rollCrankGroup.add(this.rollHeimLower);

      // Pushrod (L = 135 mm)
      this.rollPushrodMesh = this.createPushrodMesh();
      this.basePlateGroup.add(this.rollPushrodMesh);
    }

    createPushrodMesh() {
      const rodGroup = new THREE.Group();

      // Center stiffening sleeve (Dia 8mm x 73mm aluminum tube)
      const sleeveGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.073, 16);
      const sleeveMesh = new THREE.Mesh(sleeveGeo, this.materials.aluminumBright);
      rodGroup.add(sleeveMesh);

      // Threaded rod ends
      const threadGeo = new THREE.CylinderGeometry(0.0025, 0.0025, 0.120, 12);
      const threadMesh = new THREE.Mesh(threadGeo, this.materials.chromeSteel);
      rodGroup.add(threadMesh);

      // Spherical Heim Ball Joint Heads on both ends
      const ballGeo = new THREE.SphereGeometry(0.006, 16, 16);
      const ballTop = new THREE.Mesh(ballGeo, this.materials.brassBronze);
      ballTop.position.y = 0.0675; // L/2 = 67.5 mm
      rodGroup.add(ballTop);

      const ballBot = new THREE.Mesh(ballGeo, this.materials.brassBronze);
      ballBot.position.y = -0.0675;
      rodGroup.add(ballBot);

      return rodGroup;
    }

    buildHardStops() {
      // 4 rubber bumpers at R = 190 mm (0.190 m)
      const bumperGeo = new THREE.CylinderGeometry(0.0125, 0.0125, 0.135, 16);
      const positions = [
        [0.190, 0.135 / 2, 0],
        [-0.190, 0.135 / 2, 0],
        [0, 0.135 / 2, 0.190],
        [0, 0.135 / 2, -0.190]
      ];

      positions.forEach(p => {
        const bumper = new THREE.Mesh(bumperGeo, this.materials.rubberBlack);
        bumper.position.set(p[0], p[1], p[2]);
        this.basePlateGroup.add(bumper);
      });
    }

    buildLimitSwitches() {
      // 4x Calibration Limit Switches at polar ends (±80° crank travel) of Pitch & Roll steppers
      const switchBodyGeo = new THREE.BoxGeometry(0.014, 0.008, 0.008);
      const leverGeo = new THREE.BoxGeometry(0.016, 0.0015, 0.004);
      const ledGeo = new THREE.BoxGeometry(0.0025, 0.002, 0.0025);
      const ledMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });

      // Polar end positions for Pitch stepper (at Z=0.135) and Roll stepper (at X=0.135)
      const switchConfigs = [
        { pos: [0.042, 0.072, 0.135], rotY: 0 },           // Pitch +Max polar end
        { pos: [0.042, 0.008, 0.135], rotY: 0 },           // Pitch -Min polar end
        { pos: [0.135, 0.072, 0.042], rotY: Math.PI / 2 }, // Roll +Max polar end
        { pos: [0.135, 0.008, 0.042], rotY: Math.PI / 2 }  // Roll -Min polar end
      ];

      switchConfigs.forEach(cfg => {
        const swGroup = new THREE.Group();
        swGroup.position.set(cfg.pos[0], cfg.pos[1], cfg.pos[2]);
        swGroup.rotation.y = cfg.rotY;

        const body = new THREE.Mesh(switchBodyGeo, this.materials.motorBlack);
        swGroup.add(body);

        const lever = new THREE.Mesh(leverGeo, this.materials.chromeSteel);
        lever.position.set(0, 0.005, 0);
        lever.rotation.z = 0.22;
        swGroup.add(lever);

        const led = new THREE.Mesh(ledGeo, ledMat);
        led.position.set(-0.004, 0.0045, 0);
        swGroup.add(led);

        this.basePlateGroup.add(swGroup);
      });
    }

    buildBaseIMU() {
      // BNO085 IMU #1 on base plate
      const imuGroup = new THREE.Group();
      imuGroup.position.set(-0.120, 0.009, 0);
      this.basePlateGroup.add(imuGroup);

      const pcbGeo = new THREE.BoxGeometry(0.0254, 0.0016, 0.0178);
      const pcb = new THREE.Mesh(pcbGeo, this.materials.pcbPurple);
      imuGroup.add(pcb);

      const chipGeo = new THREE.BoxGeometry(0.005, 0.0015, 0.005);
      const chip = new THREE.Mesh(chipGeo, this.materials.motorBlack);
      chip.position.y = 0.0015;
      imuGroup.add(chip);

      // Glowing LED
      const ledGeo = new THREE.BoxGeometry(0.0015, 0.001, 0.0015);
      const ledMat = new THREE.MeshBasicMaterial({ color: 0x06b6d4 });
      const led = new THREE.Mesh(ledGeo, ledMat);
      led.position.set(0.008, 0.0015, 0.005);
      imuGroup.add(led);
    }

    buildElectronicsBox() {
      // IP67 enclosure (220 x 170 x 110 mm)
      const boxGroup = new THREE.Group();
      boxGroup.position.set(-0.090, 0.055, -0.090);
      this.basePlateGroup.add(boxGroup);

      const boxGeo = new THREE.BoxGeometry(0.120, 0.090, 0.100);
      const boxMesh = new THREE.Mesh(boxGeo, this.materials.aluminumAnodized);
      boxGroup.add(boxMesh);

      // Transparent lid
      const lidGeo = new THREE.BoxGeometry(0.122, 0.008, 0.102);
      const lid = new THREE.Mesh(lidGeo, this.materials.acrylicClear);
      lid.position.y = 0.046;
      boxGroup.add(lid);

      // Inside: Teensy 4.1 microcontroller
      const teensyGeo = new THREE.BoxGeometry(0.061, 0.003, 0.018);
      const teensy = new THREE.Mesh(teensyGeo, this.materials.pcbPurple);
      teensy.position.set(0, 0.02, 0);
      boxGroup.add(teensy);
    }

    buildTopLandingPlatform() {
      // Platform Group: pivots at Universal Joint center (0, 0.170, 0)
      this.platformGroup = new THREE.Group();
      this.platformGroup.position.set(0, 0.170, 0);
      this.basePlateGroup.add(this.platformGroup);

      // 1. Marine Plywood Sub-Base: 762 mm (30.00") Square, thickness 6.35 mm
      const halfSq = 0.381;
      const octShape = new THREE.Shape();
      octShape.moveTo(-halfSq, -halfSq);
      octShape.lineTo(halfSq, -halfSq);
      octShape.lineTo(halfSq, halfSq);
      octShape.lineTo(-halfSq, halfSq);
      octShape.closePath();

      // 8x Weight-relief cutouts (Dia 80 mm on R = 260 mm bolt circle)
      for (let i = 0; i < 8; i++) {
        const holeAngle = i * (Math.PI / 4);
        const hx = 0.260 * Math.cos(holeAngle);
        const hy = 0.260 * Math.sin(holeAngle);
        const holePath = new THREE.Path();
        holePath.absarc(hx, hy, 0.040, 0, Math.PI * 2, true);
        octShape.holes.push(holePath);
      }

      const extrudeSettings = {
        depth: 0.00635,
        bevelEnabled: true,
        bevelSegments: 2,
        steps: 1,
        bevelSize: 0.001,
        bevelThickness: 0.001
      };
      const plywoodGeo = new THREE.ExtrudeGeometry(octShape, extrudeSettings);
      plywoodGeo.rotateX(Math.PI / 2);
      const plywoodMesh = new THREE.Mesh(plywoodGeo, this.materials.marinePlywood);
      plywoodMesh.position.y = 0.005; // 5mm above U-joint mounting flange
      plywoodMesh.castShadow = true;
      plywoodMesh.receiveShadow = true;
      this.platformGroup.add(plywoodMesh);

      // 2. EVA Foam Perimeter Cushion Ring (12.7 mm / 0.50" thickness)
      const foamShape = new THREE.Shape();
      foamShape.moveTo(-halfSq, -halfSq);
      foamShape.lineTo(halfSq, -halfSq);
      foamShape.lineTo(halfSq, halfSq);
      foamShape.lineTo(-halfSq, halfSq);
      foamShape.closePath();

      // Center square cutout: 350 x 350 mm
      const innerCutout = new THREE.Path();
      innerCutout.moveTo(-0.175, -0.175);
      innerCutout.lineTo(0.175, -0.175);
      innerCutout.lineTo(0.175, 0.175);
      innerCutout.lineTo(-0.175, 0.175);
      innerCutout.closePath();
      foamShape.holes.push(innerCutout);

      const foamExtrude = {
        depth: 0.0127,
        bevelEnabled: true,
        bevelSegments: 2,
        bevelSize: 0.002,
        bevelThickness: 0.002
      };
      const foamGeo = new THREE.ExtrudeGeometry(foamShape, foamExtrude);
      foamGeo.rotateX(Math.PI / 2);
      const foamMesh = new THREE.Mesh(foamGeo, this.materials.evaFoam);
      foamMesh.position.y = 0.005 + 0.00635;
      foamMesh.receiveShadow = true;
      this.platformGroup.add(foamMesh);

      // 3. Center AprilTag Target Plate (350 x 350 x 3 mm rigid plate flush with foam)
      const tagPlateGeo = new THREE.BoxGeometry(0.350, 0.003, 0.350);
      const tagPlateMesh = new THREE.Mesh(tagPlateGeo, this.materials.aprilTagPlate);
      tagPlateMesh.position.y = 0.005 + 0.00635 + 0.0015;
      tagPlateMesh.receiveShadow = true;
      this.platformGroup.add(tagPlateMesh);

      // 4. Upper Clevis Mounts under Platform (at R = 175 mm, 12 o'clock and 3 o'clock)
      this.buildUpperClevisMounts();

      // 5. Platform IMU (BNO085 #2) mounted under platform
      const platIMU = new THREE.Group();
      platIMU.position.set(0, 0, -0.120);
      const imuPcbGeo = new THREE.BoxGeometry(0.0254, 0.0016, 0.0178);
      const pcb = new THREE.Mesh(imuPcbGeo, this.materials.pcbPurple);
      platIMU.add(pcb);
      const ledGeo = new THREE.BoxGeometry(0.0015, 0.001, 0.0015);
      const led = new THREE.Mesh(ledGeo, new THREE.MeshBasicMaterial({ color: 0x10b981 }));
      led.position.set(0.008, -0.0015, 0.005);
      platIMU.add(led);
      this.platformGroup.add(platIMU);
    }

    buildUpperClevisMounts() {
      // Upper clevis brackets (40 x 40 x 4 mm base with 8.2 mm gap ears)
      const clevisGeo = new THREE.BoxGeometry(0.040, 0.015, 0.040);

      // Pitch Upper Clevis: at (0, 0, 0.175) relative to platform
      // Note: in platform local space, 12 o'clock is along +Z (or +Y in 2D math)
      const pitchClevis = new THREE.Mesh(clevisGeo, this.materials.aluminumBright);
      pitchClevis.position.set(0, -0.004, 0.175);
      this.platformGroup.add(pitchClevis);

      // Roll Upper Clevis: at (0.175, 0, 0)
      const rollClevis = new THREE.Mesh(clevisGeo, this.materials.aluminumBright);
      rollClevis.position.set(0.175, -0.004, 0);
      this.platformGroup.add(rollClevis);
    }

    buildDrone() {
      this.droneGroup = new THREE.Group();
      this.droneGroup.position.set(0, 1.2, 0);
      this.scene.add(this.droneGroup);

      // Drone Central Carbon-Fiber Body
      const bodyGeo = new THREE.BoxGeometry(0.12, 0.035, 0.12);
      const bodyMat = new THREE.MeshStandardMaterial({
        color: 0x0f172a,
        roughness: 0.3,
        metalness: 0.7
      });
      const bodyMesh = new THREE.Mesh(bodyGeo, bodyMat);
      bodyMesh.castShadow = true;
      this.droneGroup.add(bodyMesh);

      // Navigation Dome / GPS Puck
      const domeGeo = new THREE.CylinderGeometry(0.025, 0.025, 0.012, 16);
      const domeMat = new THREE.MeshStandardMaterial({ color: 0x3b82f6, roughness: 0.2 });
      const dome = new THREE.Mesh(domeGeo, domeMat);
      dome.position.y = 0.022;
      this.droneGroup.add(dome);

      // 4 Carbon Arms & Motors
      const armGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.16, 12);
      armGeo.rotateZ(Math.PI / 2);
      const armMat = this.materials.aluminumAnodized;

      const propGeo = new THREE.BoxGeometry(0.14, 0.002, 0.015);
      const propMat = new THREE.MeshStandardMaterial({
        color: 0x06b6d4,
        roughness: 0.2,
        transparent: true,
        opacity: 0.8
      });

      const motorBellGeo = new THREE.CylinderGeometry(0.012, 0.012, 0.014, 16);

      const motorAngles = [Math.PI / 4, 3 * Math.PI / 4, 5 * Math.PI / 4, 7 * Math.PI / 4];
      const armLength = 0.13;

      this.dronePropellers = [];

      motorAngles.forEach((angle, idx) => {
        const mx = armLength * Math.cos(angle);
        const mz = armLength * Math.sin(angle);

        // Arm
        const arm = new THREE.Mesh(armGeo, armMat);
        arm.position.set(mx / 2, 0, mz / 2);
        arm.rotation.y = -angle;
        this.droneGroup.add(arm);

        // Motor Bell
        const bell = new THREE.Mesh(motorBellGeo, this.materials.chromeSteel);
        bell.position.set(mx, 0.01, mz);
        this.droneGroup.add(bell);

        // Propeller
        const prop = new THREE.Mesh(propGeo, propMat);
        prop.position.set(mx, 0.02, mz);
        this.droneGroup.add(prop);
        this.dronePropellers.push(prop);

        // Navigation LEDs (Front Green, Rear Red)
        const ledCol = (angle < Math.PI) ? 0x10b981 : 0xf43f5e;
        const navLed = new THREE.PointLight(ledCol, 0.8, 0.4);
        navLed.position.set(mx, -0.01, mz);
        this.droneGroup.add(navLed);
      });

      // Landing Skids
      const skidGeo = new THREE.BoxGeometry(0.006, 0.050, 0.16);
      const skidMat = this.materials.aluminumBright;
      const skidLeft = new THREE.Mesh(skidGeo, skidMat);
      skidLeft.position.set(-0.06, -0.03, 0);
      const skidRight = new THREE.Mesh(skidGeo, skidMat);
      skidRight.position.set(0.06, -0.03, 0);
      this.droneGroup.add(skidLeft);
      this.droneGroup.add(skidRight);

      // Downward Camera Visual Frustum Cone (AprilTag tracking beam)
      const coneGeo = new THREE.ConeGeometry(0.35, 1.0, 16, 1, true);
      coneGeo.rotateX(Math.PI);
      const coneMat = new THREE.MeshBasicMaterial({
        color: 0x06b6d4,
        transparent: true,
        opacity: 0.12,
        side: THREE.DoubleSide
      });
      this.targetReticle = new THREE.Mesh(coneGeo, coneMat);
      this.targetReticle.position.set(0, -0.5, 0);
      this.droneGroup.add(this.targetReticle);
    }

    /**
     * Updates Dynamic Mechanism Linkages Each Frame
     */
    update(simEngine) {
      const v = simEngine.vessel;
      const p = simEngine.platform;
      const assembly = simEngine.assemblyState;
      const drone = simEngine.drone;

      // 1. Vessel Wave Motion (Pitch = rotation about X, Roll = rotation about Z, Heave = position.y)
      if (this.vesselGroup) {
        this.vesselGroup.rotation.x = -v.pitchRad;
        this.vesselGroup.rotation.z = v.rollRad;
        this.vesselGroup.position.y = v.heaveMeters;
      }

      // 2. Platform Relative Tilt (Pivoting at Universal Joint Z = 0.170 m)
      if (this.platformGroup && assembly) {
        // Platform tilts relative to base plate:
        // Three.js Y is UP (CAD Z), Three.js Z is CAD Y (Pitch), Three.js X is CAD X (Roll)
        this.platformGroup.rotation.x = -p.relPitchRad;
        this.platformGroup.rotation.z = p.relRollRad;

        // Animate Universal Joint Cross-Pin articulation
        if (this.uJointCrossPin) {
          this.uJointCrossPin.rotation.x = -p.relPitchRad;
          this.uJointTopFork.rotation.z = p.relRollRad;
        }
      }

      // 3. Actuator 1: Pitch Crank Arm & Pushrod
      if (this.pitchCrankGroup && assembly) {
        const crankPitchRad = (simEngine.controller.actualCrankPitchDeg * Math.PI) / 180;
        this.pitchCrankGroup.rotation.x = -crankPitchRad;

        // Position and Orient Pushrod between Lower Heim and Upper Heim
        const pLower = [
          0,
          assembly.lower.pitchLower[2] * 0.001, // Three.js Y is CAD Z (up)
          assembly.lower.pitchLower[1] * 0.001  // Three.js Z is CAD Y (pitch)
        ];
        const pUpper = [
          assembly.upper.pitchUpper[0] * 0.001, // Three.js X is CAD X
          assembly.upper.pitchUpper[2] * 0.001, // Three.js Y is CAD Z
          assembly.upper.pitchUpper[1] * 0.001  // Three.js Z is CAD Y
        ];

        this.orientPushrod(this.pitchPushrodMesh, pLower, pUpper);
      }

      // 4. Actuator 2: Roll Crank Arm & Pushrod
      if (this.rollCrankGroup && assembly) {
        const crankRollRad = (simEngine.controller.actualCrankRollDeg * Math.PI) / 180;
        this.rollCrankGroup.rotation.z = crankRollRad;

        const rLower = [
          assembly.lower.rollLower[0] * 0.001, // Three.js X is CAD X (roll)
          assembly.lower.rollLower[2] * 0.001, // Three.js Y is CAD Z (up)
          assembly.lower.rollLower[1] * 0.001  // Three.js Z is CAD Y
        ];
        const rUpper = [
          assembly.upper.rollUpper[0] * 0.001,
          assembly.upper.rollUpper[2] * 0.001,
          assembly.upper.rollUpper[1] * 0.001
        ];

        this.orientPushrod(this.rollPushrodMesh, rLower, rUpper);
      }

      // 5. Quadcopter Drone Simulation
      if (this.droneGroup && drone) {
        this.droneGroup.position.set(drone.pos[0], drone.pos[2], drone.pos[1]);
        this.droneGroup.rotation.x = drone.attitude[1];
        this.droneGroup.rotation.z = drone.attitude[0];

        // Spin propellers
        for (let i = 0; i < this.dronePropellers.length; i++) {
          const dir = (i % 2 === 0) ? 1 : -1;
          this.dronePropellers[i].rotation.y = drone.rotorAngle * dir;
        }

        // Camera cone visualizer
        if (this.targetReticle) {
          this.targetReticle.visible = (drone.state === 'HOVER' || drone.state === 'APPROACH' || drone.state === 'DESCEND');
          const dist = Math.max(0.1, drone.altitudeAbovePad);
          this.targetReticle.scale.set(dist, dist, dist);
          this.targetReticle.position.y = -dist / 2;
        }
      }

      // 6. Camera Follow Drone Mode
      if (this.currentCamPreset === 'drone_fpv' && drone) {
        this.camera.position.set(drone.pos[0], drone.pos[2] + 0.02, drone.pos[1]);
        this.camera.lookAt(0, 0.18, 0); // Looking straight down at AprilTag
      }

      // 7. Exploded View Offsets
      if (this.explodedViewFactor > 0) {
        this.applyExplodedView(this.explodedViewFactor);
      }

      // 8. Render
      if (this.controls && this.currentCamPreset !== 'drone_fpv') {
        this.controls.update();
      }
      this.renderer.render(this.scene, this.camera);
    }

    /**
     * Orients and scales a pushrod mesh to connect lower & upper Heim joints
     */
    orientPushrod(rodMesh, p1, p2) {
      if (!rodMesh) return;
      const v1 = new THREE.Vector3(p1[0], p1[1], p1[2]);
      const v2 = new THREE.Vector3(p2[0], p2[1], p2[2]);

      const mid = new THREE.Vector3().addVectors(v1, v2).multiplyScalar(0.5);
      rodMesh.position.copy(mid);

      const dir = new THREE.Vector3().subVectors(v2, v1);
      const len = dir.length();
      dir.normalize();

      // Default cylinder orientation is along Y-axis (0, 1, 0)
      const up = new THREE.Vector3(0, 1, 0);
      const quat = new THREE.Quaternion().setFromUnitVectors(up, dir);
      rodMesh.quaternion.copy(quat);

      // Scale to exact distance (nominal 0.135m)
      rodMesh.scale.set(1, len / 0.135, 1);
    }

    applyExplodedView(factor) {
      if (!this.platformGroup) return;
      // Vertically elevate platform components
      this.platformGroup.position.y = 0.170 + factor * 0.15;
      if (this.pitchMotorGroup) this.pitchMotorGroup.position.z = 0.135 + factor * 0.08;
      if (this.rollMotorGroup) this.rollMotorGroup.position.x = 0.135 + factor * 0.08;
    }

    setCameraPreset(preset) {
      this.currentCamPreset = preset;
      if (!this.controls) return;

      this.controls.enabled = (preset !== 'drone_fpv');

      switch (preset) {
        case 'orbit':
          this.camera.position.set(0.85, 0.75, 0.85);
          this.controls.target.set(0, 0.17, 0);
          break;
        case 'pitch_view': // Side view along X
          this.camera.position.set(0.9, 0.25, 0);
          this.controls.target.set(0, 0.17, 0);
          break;
        case 'roll_view': // Front view along Z
          this.camera.position.set(0, 0.25, 0.9);
          this.controls.target.set(0, 0.17, 0);
          break;
        case 'top_view': // Top down
          this.camera.position.set(0.001, 1.4, 0);
          this.controls.target.set(0, 0.17, 0);
          break;
        case 'deck_view': // Eye-level on ship deck
          this.camera.position.set(-0.6, 0.15, -0.6);
          this.controls.target.set(0, 0.17, 0);
          break;
        case 'drone_fpv':
          // Handled in update loop
          break;
      }
    }

    setWireframe(enabled) {
      this.wireframeMode = enabled;
      this.scene.traverse(obj => {
        if (obj.isMesh && obj !== this.oceanMesh) {
          obj.material.wireframe = enabled;
        }
      });
    }

    onWindowResize() {
      this.width = this.container.clientWidth;
      this.height = this.container.clientHeight;
      this.camera.aspect = this.width / this.height;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(this.width, this.height);
    }
  }

  return {
    SceneManager
  };
});

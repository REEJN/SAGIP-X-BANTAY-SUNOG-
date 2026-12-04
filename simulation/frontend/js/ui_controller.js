/**
 * BANTAY-SUNOG UI Controller & Telemetry Engine
 * Manages dashboard HUD, WASD teleop, sync modes (HW->Sim, Sim->HW, SIL Autonomous),
 * and WebSocket bridge connectivity.
 */

class UIController {
  constructor(simWorld) {
    this.sim = simWorld;
    this.robot = simWorld.robot;
    this.sensors = simWorld.sensors;
    this.fireSystem = simWorld.fireSystem;
    this.obstacleManager = simWorld.obstacleManager;
    this.assetLoader = simWorld.assetLoader;

    // Modes: 'neural' (TinyML navigation policy), 'sil' (Legacy Rule-Based FSM), 'teleop' (Manual WASD), 'sim2hw', 'hw2sim'
    this.syncMode = 'hw2sim';
    this.sim2hwPolicy = 'neural'; // 'neural', 'sil', 'teleop' for Sim2HW dispatch
    this.navModel = (typeof NavModelRunner !== 'undefined') ? new NavModelRunner() : null;

    // Simulated FSM State (matches bantay_sunog_esp32 types.h)
    this.robotState = 'SEARCHING';
    this.stateTimer = 0;
    this.roamTurnDir = 1;

    // --- Improved Autonomous Navigation State ---
    // Zigzag scan
    this.scanPhase = 'SWEEP';     // 'SWEEP','TURN_90_OUT','SHIFT_LANE','TURN_90_IN'
    this.scanDirection = 1;        // +1 right, -1 left
    this.phaseTimer = 0;
    this.turretSweepTimer = 0;

    // Yaw-based precise turning (replaces hardcoded timers)
    this.targetYaw = null;         // radians — target heading for current turn
    this.turnTolerance = 0.08;     // ~4.5 degrees

    // Multi-behavior obstacle avoidance
    this.avoidPhase = 'NONE';      // 'NONE','BACKOUT','PIVOT','WALL_FOLLOW','ESCAPE'
    this.avoidTimer = 0;
    this.avoidTurnLeft = true;
    this.avoidMaxTimer = 0;        // absolute timeout for entire avoid sequence
    this.avoidAttempts = 0;        // escalating recovery counter

    // Stuck detection
    this.prevPosX = 0;
    this.prevPosZ = 0;
    this.stuckTimer = 0;           // accumulates time when robot hasn't moved
    this.stuckThreshold = 1.5;     // seconds before declaring stuck
    this.posCheckTimer = 0;        // sample position every N seconds

    // Optical flame proximity estimator & 2D radar mapper
    this.recentBboxAreas = [];
    this.mapper = (typeof UltrasonicMapper !== 'undefined') ? new UltrasonicMapper('dashboard-map-canvas') : null;

    // Dashboard & Page Navigation
    this.activePage = 'dashboard';
    this.piLogs = [];
    this.espLogs = [];
    this.maxLogs = 120;
    this.missionStartTime = Date.now();
    this.firesExtinguishedCount = 0;
    this.telemetryHistory = [];
    this.activeChartChannel = 'sensors';
    this.chartTimer = 0;
    this.minimapTimer = 0;

    // Physical Hardware Connection Status
    this.physicalHardwareConnected = false;
    this.physicalHardwarePort = null;
    this.physicalHardwareBaud = 115200;
    this.lastPhysicalTelem = null;
    this.lastPhysicalTelemTime = 0;

    this.cameraStreamEnabled = true;
    this.activeKeys = new Set();
    this._wasTeleopActive = false;

    if (typeof history !== 'undefined' && 'scrollRestoration' in history) {
      history.scrollRestoration = 'manual';
    }

    this.bindDomElements();
    this.bindKeyboard();
    this.initWebSocket();
    this.initCameraStreamControls();
    this.initDetectorControls();
    this.initCockpitAnimations();
    this.initTabNavigation();
    this.initStaticRobotInspector();
    this.updatePhysicalHardwareStatus(false, null, 115200);
    this.renderPiLogs();
    this.renderEspLogs();
  }

  initCockpitAnimations() {
    this.waveformPhase = 0;
    this.bandwidthPoints = [2.5, 2.7, 3.1, 2.8, 2.4, 2.9, 3.2, 3.0, 3.5, 3.1];
  }

  updateCockpitAnimations(dt, telem) {
    // 1. Live UTC Clock (throttled to 1 Hz)
    this.utcClockTimer = (this.utcClockTimer || 0) + dt;
    if (this.utcClockTimer >= 1.0) {
      this.utcClockTimer = 0;
      const now = new Date();
      const utcHours = String(now.getUTCHours()).padStart(2, '0');
      const utcMin = String(now.getUTCMinutes()).padStart(2, '0');
      const utcSec = String(now.getUTCSeconds()).padStart(2, '0');
      const utcEl = document.getElementById('cockpit-utc-time');
      if (utcEl) utcEl.textContent = `${utcHours}:${utcMin}:${utcSec}`;
    }

    // Throttle cosmetic canvas animations to 10 Hz (every 100ms) to save CPU/GPU
    this.canvasAnimTimer = (this.canvasAnimTimer || 0) + dt;
    if (this.canvasAnimTimer >= 0.1) {
      this.canvasAnimTimer = 0;

      // 2. Waveform Visualizer
      const waveCanvas = document.getElementById('secure-waveform-canvas');
      if (waveCanvas) {
        const ctx = waveCanvas.getContext('2d');
        if (ctx) {
          ctx.clearRect(0, 0, waveCanvas.width, waveCanvas.height);
          this.waveformPhase = (this.waveformPhase || 0) + 0.6;
          const bars = 18;
          const barWidth = 3;
          const gap = 2;
          ctx.fillStyle = '#00ff88';
          for (let i = 0; i < bars; i++) {
            const h = 4 + Math.abs(Math.sin(this.waveformPhase + (i * 0.45))) * 16;
            ctx.fillRect(i * (barWidth + gap), (waveCanvas.height - h) / 2, barWidth, h);
          }
        }
      }

      // 3. Telemetry Bandwidth Area Graph
      const bwCanvas = document.getElementById('bandwidth-canvas');
      if (bwCanvas) {
        const ctx = bwCanvas.getContext('2d');
        if (ctx) {
          ctx.clearRect(0, 0, bwCanvas.width, bwCanvas.height);
          const w = bwCanvas.width;
          const h = bwCanvas.height;

          this.bwTimer = (this.bwTimer || 0) + 0.1;
          if (this.bwTimer >= 0.25) {
            this.bwTimer = 0;
            const noise = (Math.random() - 0.48) * 0.4;
            const nextVal = Math.max(1.2, Math.min(4.5, (this.bandwidthPoints[this.bandwidthPoints.length - 1] || 3.1) + noise));
            this.bandwidthPoints.push(nextVal);
            if (this.bandwidthPoints.length > 28) this.bandwidthPoints.shift();
          }

          const pts = this.bandwidthPoints;
          const step = w / Math.max(1, pts.length - 1);

          ctx.beginPath();
          ctx.moveTo(0, h);
          for (let i = 0; i < pts.length; i++) {
            const y = h - ((pts[i] / 5.0) * (h - 10));
            ctx.lineTo(i * step, y);
          }
          ctx.lineTo(w, h);
          ctx.closePath();

          const grad = ctx.createLinearGradient(0, 0, 0, h);
          grad.addColorStop(0, 'rgba(0, 255, 136, 0.45)');
          grad.addColorStop(1, 'rgba(0, 255, 136, 0.0)');
          ctx.fillStyle = grad;
          ctx.fill();

          ctx.strokeStyle = '#00ff88';
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          for (let i = 0; i < pts.length; i++) {
            const y = h - ((pts[i] / 5.0) * (h - 10));
            if (i === 0) ctx.moveTo(0, y);
            else ctx.lineTo(i * step, y);
          }
          ctx.stroke();
        }
      }

      // 4. Battery Sparkline
      const sparkCanvas = document.getElementById('battery-sparkline-canvas');
      if (sparkCanvas) {
        const ctx = sparkCanvas.getContext('2d');
        if (ctx) {
          ctx.clearRect(0, 0, sparkCanvas.width, sparkCanvas.height);
          const w = sparkCanvas.width;
          const h = sparkCanvas.height;
          ctx.strokeStyle = '#00ff88';
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          const pts = [2, 5, 3, 8, 12, 10, 14, 11, 16];
          const step = w / (pts.length - 1);
          for (let i = 0; i < pts.length; i++) {
            const y = h - (pts[i] / 20) * h;
            if (i === 0) ctx.moveTo(0, y);
            else ctx.lineTo(i * step, y);
          }
          ctx.stroke();
        }
      }
    }

    // 5. Spectrum Histogram Deck
    const spectrumDeck = document.getElementById('spectrum-deck');
    if (spectrumDeck) {
      this.spectrumTimer = (this.spectrumTimer || 0) + dt;
      if (this.spectrumTimer >= 0.12) {
        this.spectrumTimer = 0;
        const bars = spectrumDeck.children;
        const pwmMag = Math.max(Math.abs(telem?.left_pwm || 0), Math.abs(telem?.right_pwm || 0)) / 255.0;
        for (let i = 0; i < bars.length; i++) {
          const base = 25 + Math.sin((i / bars.length) * Math.PI) * 55;
          const jitter = (Math.random() - 0.5) * 20;
          const heightPct = Math.max(15, Math.min(95, base * (0.6 + (pwmMag * 0.5)) + jitter));
          bars[i].style.height = `${heightPct}%`;
          if (heightPct > 80) {
            bars[i].className = 'spectrum-bar hot-red';
          } else if (heightPct > 65) {
            bars[i].className = 'spectrum-bar warm-yellow';
          } else {
            bars[i].className = 'spectrum-bar';
          }
        }
      }
    }

    // 6. Motor RPM & Power Output calculation
    const rpmEl = document.getElementById('dash-motor-rpm');
    const pwrEl = document.getElementById('dash-motor-pwr');
    if (rpmEl && pwrEl && telem) {
      const avgPwm = (Math.abs(telem.left_pwm || 0) + Math.abs(telem.right_pwm || 0)) / 2.0;
      const rpm = Math.round(2800 + (avgPwm / 255.0) * 1200);
      const kw = (14.0 + (avgPwm / 255.0) * 7.5).toFixed(1);
      rpmEl.textContent = rpm.toLocaleString();
      pwrEl.textContent = `${kw} kW`;
    }
  }

  updateStaticInspection(dt, telem) {
    if (!this.staticRobot) return;

    // 1. Smooth, gentle turntable auto-rotation
    if (this.staticAutoRotate) {
      this.staticRobot.yaw = (this.staticRobot.yaw || 0) + (dt * 0.12);
      this.staticRobot.root.rotation.y = this.staticRobot.yaw;
    }

    // 2. Articulated Tilt Gimbal (smoothly match target tilt from telemetry)
    const targetTilt = telem ? (telem.tilt_angle !== undefined ? telem.tilt_angle : 90) : 90;
    this.staticRobot.currentTiltDeg = (this.staticRobot.currentTiltDeg || 90) + (targetTilt - (this.staticRobot.currentTiltDeg || 90)) * Math.min(1.0, dt * 6.0);
    if (this.staticRobot.tiltGimbal) {
      this.staticRobot.tiltGimbal.rotation.x = (this.staticRobot.currentTiltDeg - 90.0) * (Math.PI / 180.0);
    }

    // 3. Wheel Spin Animations
    if (telem) {
      const avgPwm = (Math.abs(telem.left_pwm || 0) + Math.abs(telem.right_pwm || 0)) / 2.0;
      const spinSpeed = (avgPwm / 255.0) * 12.0 * dt;
      if (this.staticRobot.wheels) {
        this.staticRobot.wheels.forEach(w => {
          w.angle = (w.angle || 0) + ((telem.left_pwm >= 0 ? 1 : -1) * spinSpeed);
          w.group.rotation.x = w.angle;
        });
      }
    }

    // 4. Amber Beacon Dome Alert Pulse
    if (this.staticRobot.beaconMat) {
      const isAlert = !!(telem && (telem.flame_detected || telem.solenoid_active));
      const pulseSpeed = isAlert ? 12.0 : 3.5;
      const intensity = 0.35 + 0.65 * (0.5 + 0.5 * Math.sin(Date.now() * 0.001 * pulseSpeed));
      this.staticRobot.beaconMat.emissiveIntensity = intensity;
    }

    // 5. Spotlight Ring decay
    if (this.staticRobot.spotlightRing && this.staticRobot.spotlightAnim > 0) {
      this.staticRobot.spotlightAnim = Math.max(0, this.staticRobot.spotlightAnim - (dt * 0.5));
      this.staticRobot.spotlightRing.material.opacity = this.staticRobot.spotlightAnim;
      const s = 1.0 + (1.0 - this.staticRobot.spotlightAnim) * 0.5;
      this.staticRobot.spotlightRing.scale.set(s, s, s);
    }
  }

  initTabNavigation() {
    this.currentTab = 'telemetry';

    const tabTelem = document.getElementById('tab-nav-telemetry');
    const tabSim = document.getElementById('tab-nav-simulation');
    const viewTelem = document.getElementById('view-telemetry-cockpit');
    const viewSim = document.getElementById('view-simulation-arena');

    const switchTab = (tabName) => {
      this.currentTab = tabName;
      if (tabTelem) tabTelem.classList.toggle('active', tabName === 'telemetry');
      if (tabSim) tabSim.classList.toggle('active', tabName === 'simulation');

      if (viewTelem) viewTelem.classList.toggle('active', tabName === 'telemetry');
      if (viewSim) viewSim.classList.toggle('active', tabName === 'simulation');

      if (tabName === 'simulation') {
        if (this.sim && this.sim.onWindowResize) {
          this.sim.onWindowResize();
        }
      } else {
        const canvas = document.getElementById('dashboard-robot-canvas');
        if (canvas && this.staticCamera && this.staticRenderer) {
          this.staticCamera.aspect = canvas.clientWidth / canvas.clientHeight;
          this.staticCamera.updateProjectionMatrix();
          this.staticRenderer.setSize(canvas.clientWidth, canvas.clientHeight);
        }
      }
    };

    tabTelem?.addEventListener('click', () => switchTab('telemetry'));
    tabSim?.addEventListener('click', () => switchTab('simulation'));
  }

  initStaticRobotInspector() {
    if (typeof THREE === 'undefined') return;
    const canvas = document.getElementById('dashboard-robot-canvas');
    if (!canvas) return;

    this.staticScene = new THREE.Scene();
    this.staticScene.background = new THREE.Color(0x06090e);

    // Subtle polar grid under the robot
    const polarGrid = new THREE.PolarGridHelper(0.32, 8, 8, 36, 0x00f0ff, 0x162233);
    polarGrid.position.y = 0.001;
    this.staticScene.add(polarGrid);

    // Studio Lighting
    const ambientLight = new THREE.AmbientLight(0x4b5563, 1.4);
    this.staticScene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0xfff5ea, 1.6);
    dirLight.position.set(3, 5, 4);
    this.staticScene.add(dirLight);

    const rimLight = new THREE.DirectionalLight(0x00f0ff, 1.2);
    rimLight.position.set(-3, 2, -3);
    this.staticScene.add(rimLight);

    // Camera
    const aspect = (canvas.clientWidth || 600) / (canvas.clientHeight || 450);
    this.staticCamera = new THREE.PerspectiveCamera(38, aspect, 0.05, 20.0);
    this.staticCamera.position.set(0.55, 0.36, 0.55);

    // WebGL Renderer
    this.staticRenderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true, alpha: true });
    this.staticRenderer.setSize(canvas.clientWidth, canvas.clientHeight);
    this.staticRenderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    this.staticRenderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.staticRenderer.toneMappingExposure = 1.15;

    // OrbitControls
    if (typeof THREE.OrbitControls !== 'undefined') {
      this.staticControls = new THREE.OrbitControls(this.staticCamera, canvas);
      this.staticControls.enableDamping = true;
      this.staticControls.dampingFactor = 0.08;
      this.staticControls.target.set(0, 0.11, 0);
      this.staticControls.minDistance = 0.25;
      this.staticControls.maxDistance = 2.5;
      this.staticControls.maxPolarAngle = Math.PI / 2 + 0.05;
    }

    // Static Robot Model
    this.staticRobot = new RobotModel(this.staticScene);
    this.staticRobot.position.set(0, 0, 0);
    this.staticRobot.yaw = Math.PI * 0.35;
    this.staticRobot.root.rotation.y = this.staticRobot.yaw;
    this.staticAutoRotate = false;

    // Showcase the supplied rescue-bot STL as the centerpiece of this stage
    this.loadShowcaseRobot();

    // Auto-Rotate Button
    document.getElementById('btn-toggle-autorotate')?.addEventListener('click', () => {
      this.staticAutoRotate = !this.staticAutoRotate;
      const btn = document.getElementById('btn-toggle-autorotate');
      if (btn) btn.classList.toggle('active', this.staticAutoRotate);
    });

    // Render Mode Switchers
    document.getElementById('btn-render-solid')?.addEventListener('click', () => {
      document.querySelectorAll('.inspector-btn[id^="btn-render-"]').forEach(b => b.classList.remove('active'));
      document.getElementById('btn-render-solid')?.classList.add('active');
      this.staticRobot.setRenderMode('solid');
    });

    document.getElementById('btn-render-hologram')?.addEventListener('click', () => {
      document.querySelectorAll('.inspector-btn[id^="btn-render-"]').forEach(b => b.classList.remove('active'));
      document.getElementById('btn-render-hologram')?.classList.add('active');
      this.staticRobot.setRenderMode('hologram');
    });

    document.getElementById('btn-render-labels')?.addEventListener('click', () => {
      const btn = document.getElementById('btn-render-labels');
      const isVisible = this.staticRobot.labelsGroup && this.staticRobot.labelsGroup.visible;
      if (isVisible) {
        btn?.classList.remove('active');
        if (this.staticRobot.labelsGroup) this.staticRobot.labelsGroup.visible = false;
      } else {
        btn?.classList.add('active');
        if (this.staticRobot.labelsGroup) this.staticRobot.labelsGroup.visible = true;
      }
    });

    // Camera View Presets
    document.querySelectorAll('.view-preset-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.view-preset-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        const camMode = btn.dataset.cam;

        if (camMode === 'iso') {
          this.staticCamera.position.set(0.55, 0.36, 0.55);
          if (this.staticControls) this.staticControls.target.set(0, 0.11, 0);
        } else if (camMode === 'front') {
          this.staticCamera.position.set(0, 0.26, 0.68);
          if (this.staticControls) this.staticControls.target.set(0, 0.11, 0.06);
        } else if (camMode === 'top') {
          this.staticCamera.position.set(0.001, 0.90, 0);
          if (this.staticControls) this.staticControls.target.set(0, 0.10, 0);
        } else if (camMode === 'turret') {
          this.staticCamera.position.set(0.18, 0.30, 0.34);
          if (this.staticControls) this.staticControls.target.set(0, 0.16, 0.06);
        }
      });
    });

    // Sensor Hotspots Selector
    const sensorSelect = document.getElementById('select-sensor-hotspot');
    if (sensorSelect) {
      sensorSelect.addEventListener('change', (e) => {
        const val = e.target.value;
        if (val) {
          this.staticRobot.highlightHotspot(val);

          // Card spotlight pulse
          if (val.includes('sonar')) {
            const card = document.getElementById('card-sonar-perception');
            if (card) {
              card.style.boxShadow = '0 0 24px rgba(0, 255, 136, 0.6)';
              setTimeout(() => { card.style.boxShadow = ''; }, 1800);
            }
          } else if (val === 'imu') {
            const card = document.getElementById('card-imu-telemetry');
            if (card) {
              card.style.boxShadow = '0 0 24px rgba(0, 240, 255, 0.6)';
              setTimeout(() => { card.style.boxShadow = ''; }, 1800);
            }
          }
        }
      });
    }

    // Resize Handler
    window.addEventListener('resize', () => {
      if (canvas.clientWidth && canvas.clientHeight) {
        this.staticCamera.aspect = canvas.clientWidth / canvas.clientHeight;
        this.staticCamera.updateProjectionMatrix();
        this.staticRenderer.setSize(canvas.clientWidth, canvas.clientHeight);
      }
    });
  }

  /**
   * Load robot.glb and place it, centered, on the telemetry turntable.
   * Falls back silently to the procedural robot if the model cannot load.
   */
  loadShowcaseRobot() {
    if (typeof THREE.GLTFLoader === 'undefined' || !this.staticRobot) return;

    const loader = new THREE.GLTFLoader();
    loader.load(
      'assets/robot.glb',
      (gltf) => {
        const showcase = gltf.scene;

        // The GLB is already Y-up and in metres. Scale it to a compact
        // showcase footprint (~260 mm max dimension) to fit the stage.
        showcase.updateMatrixWorld(true);
        const rawBox = new THREE.Box3().setFromObject(showcase);
        const rawSize = rawBox.getSize(new THREE.Vector3());
        const maxDim = Math.max(rawSize.x, rawSize.y, rawSize.z) || 1;
        const displayScale = 0.26 / maxDim;
        showcase.scale.setScalar(displayScale);

        // Center on the turntable and rest the lowest point on the grid.
        showcase.updateMatrixWorld(true);
        const box = new THREE.Box3().setFromObject(showcase);
        const center = box.getCenter(new THREE.Vector3());
        showcase.position.x -= center.x;
        showcase.position.y -= box.min.y;
        showcase.position.z -= center.z;

        showcase.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
          }
        });

        this.staticRobot.replaceWithCustomMesh(showcase);
        // The GLB has no animated gimbal/beacon hooks.
        this.staticRobot.tiltGimbal = null;
        this.staticRobot.beaconMat = null;

        if (this.staticCamera) {
          this.staticCamera.position.set(0.55, 0.36, 0.55);
          this.staticCamera.lookAt(0, 0.11, 0);
        }
        if (this.staticControls) {
          this.staticControls.target.set(0, 0.11, 0);
          this.staticControls.update();
        }
      },
      undefined,
      (err) => console.warn('[Showcase] robot.glb load failed; using procedural robot.', err)
    );
  }

  updateCockpitHud(dt, telem) {
    if (!telem) return;

    // 0. Uptime Clock (HH:MM:SS)
    const uptimeMs = telem.uptime || (Date.now() - this.missionStartTime);
    const totSec = Math.floor(uptimeMs / 1000);
    const hh = String(Math.floor(totSec / 3600)).padStart(2, '0');
    const mm = String(Math.floor((totSec % 3600) / 60)).padStart(2, '0');
    const ss = String(totSec % 60).padStart(2, '0');
    const upEl = document.getElementById('cockpit-uptime');
    if (upEl) upEl.textContent = `${hh}:${mm}:${ss}`;

    // 1. Robot Subsystem Health & Diagnostics
    const readinessScoreEl = document.getElementById('hud-readiness-score');
    const segMeter = document.getElementById('segmented-readiness-meter');
    const isPhysical = !!this.physicalHardwareConnected;
    const hasImu = isPhysical ? (telem.imu_connected !== false && telem.mpu_connected !== false) : true;
    const hasSonar = (telem.dist_front !== undefined && telem.dist_front > 0);
    const isEstop = (this.robotState === 'EMERGENCY_STOP');

    let readiness = 95;
    if (!hasImu) readiness -= 20;
    if (!hasSonar) readiness -= 15;
    if (isEstop) readiness = 15;

    if (readinessScoreEl) readinessScoreEl.textContent = `${readiness}%`;
    if (segMeter) {
      const segs = segMeter.children;
      const litCount = Math.round((readiness / 100) * segs.length);
      for (let i = 0; i < segs.length; i++) {
        segs[i].className = i < litCount ? 'bar-deck-seg lit-green' : 'bar-deck-seg';
      }
    }

    // 7-Item Subsystem Checklist
    const updateChecklistRow = (statusId, dotId, label, isOk, isWarn = false) => {
      const statusEl = document.getElementById(statusId);
      const dotEl = document.getElementById(dotId);
      if (statusEl) {
        statusEl.textContent = label;
        statusEl.className = `checklist-badge ${isOk ? 'txt-nominal' : (isWarn ? 'txt-warn' : 'txt-warn')}`;
      }
      if (dotEl) {
        dotEl.className = `status-dot-sm ${isOk ? '' : 'dot-warn'}`;
      }
    };

    updateChecklistRow('chk-imu-status', 'chk-imu-dot', hasImu ? (isPhysical ? (telem.imu_calibrated ? 'CALIBRATED' : 'ONLINE') : 'ONLINE') : 'ERROR (I2C)', hasImu);
    updateChecklistRow('chk-sonar-status', 'chk-sonar-dot', hasSonar ? 'ACTIVE PING' : 'NO ECHO', hasSonar);
    const flameDetected = !!(telem.flame_detected || (this.latestCameraStatus && this.latestCameraStatus.flame_detected));
    updateChecklistRow('chk-flame-status', 'chk-flame-dot', flameDetected ? 'TRIP DETECTED' : 'ARMED', !flameDetected, flameDetected);
    updateChecklistRow('chk-motor-status', 'chk-motor-dot', isEstop ? 'DISABLED' : 'STBY HIGH', !isEstop);
    const tiltVal = Math.round(telem.tilt_angle !== undefined ? telem.tilt_angle : 100);
    this.latestTiltDeg = tiltVal;
    const calLiveTiltEl = document.getElementById('cal-live-tilt');
    if (calLiveTiltEl) calLiveTiltEl.textContent = `${tiltVal}°`;
    updateChecklistRow('chk-turret-status', 'chk-turret-dot', `${tiltVal}°`, true);
    const solActive = !!telem.solenoid_active;
    updateChecklistRow('chk-extinguisher-status', 'chk-extinguisher-dot', solActive ? 'DISCHARGING (90°)' : 'STANDBY (0°)', !solActive, solActive);
    updateChecklistRow('chk-pi-status', 'chk-pi-dot', isPhysical ? 'CONNECTED' : 'SIMULATED LINK', true);

    // 2. HC-SR04 Tri-Sonic Perception Gauges
    const updateSonarRow = (cmId, inId, barId, distCm) => {
      const cmEl = document.getElementById(cmId);
      const inEl = document.getElementById(inId);
      const barEl = document.getElementById(barId);
      const cm = (distCm !== undefined) ? Number(distCm) : 150.0;
      const inches = (cm / 2.54).toFixed(1);

      if (cmEl) cmEl.textContent = cm.toFixed(1);
      if (inEl) inEl.textContent = inches;
      if (barEl) {
        const pct = Math.min(100, Math.max(4, Math.round((cm / 300.0) * 100)));
        barEl.style.width = `${pct}%`;
        if (cm < 30.0) {
          barEl.className = 'sonar-gauge-fill danger';
        } else if (cm < 60.0) {
          barEl.className = 'sonar-gauge-fill warning';
        } else {
          barEl.className = 'sonar-gauge-fill';
        }
      }
    };

    updateSonarRow('sonar-val-cm-front', 'sonar-val-in-front', 'sonar-gauge-front', telem.dist_front);
    updateSonarRow('sonar-val-cm-left', 'sonar-val-in-left', 'sonar-gauge-left', telem.dist_left);
    updateSonarRow('sonar-val-cm-right', 'sonar-val-in-right', 'sonar-gauge-right', telem.dist_right);

    // 3. MPU-6050 6-Axis Inertial Telemetry
    const ax = telem.accel_x !== undefined ? telem.accel_x : (telem.ax !== undefined ? telem.ax : 0.01);
    const ay = telem.accel_y !== undefined ? telem.accel_y : (telem.ay !== undefined ? telem.ay : -0.02);
    const az = telem.accel_z !== undefined ? telem.accel_z : (telem.az !== undefined ? telem.az : 0.98);

    const gx = telem.gyro_x !== undefined ? telem.gyro_x : (telem.gx !== undefined ? telem.gx : 0.1);
    const gy = telem.gyro_y !== undefined ? telem.gyro_y : (telem.gy !== undefined ? telem.gy : -0.3);
    const gz = telem.gyro_z !== undefined ? telem.gyro_z : (telem.gz !== undefined ? telem.gz : 0.0);

    const pitch = telem.pitch !== undefined ? telem.pitch : (telem.pitch_deg || -0.6);
    const roll = telem.roll !== undefined ? telem.roll : (telem.roll_deg || 1.2);
    const dieTemp = telem.temp_c !== undefined ? telem.temp_c : (telem.imu_temp || 28.4);

    const axEl = document.getElementById('imu-val-ax');
    const ayEl = document.getElementById('imu-val-ay');
    const azEl = document.getElementById('imu-val-az');
    if (axEl) axEl.textContent = `${ax >= 0 ? '+' : ''}${Number(ax).toFixed(2)} g`;
    if (ayEl) ayEl.textContent = `${ay >= 0 ? '+' : ''}${Number(ay).toFixed(2)} g`;
    if (azEl) azEl.textContent = `${az >= 0 ? '+' : ''}${Number(az).toFixed(2)} g`;

    const gxEl = document.getElementById('imu-val-gx');
    const gyEl = document.getElementById('imu-val-gy');
    const gzEl = document.getElementById('imu-val-gz');
    if (gxEl) gxEl.textContent = `${gx >= 0 ? '+' : ''}${Number(gx).toFixed(1)} °/s`;
    if (gyEl) gyEl.textContent = `${gy >= 0 ? '+' : ''}${Number(gy).toFixed(1)} °/s`;
    if (gzEl) gzEl.textContent = `${gz >= 0 ? '+' : ''}${Number(gz).toFixed(1)} °/s`;

    const pitchEl = document.getElementById('imu-val-pitch');
    const rollEl = document.getElementById('imu-val-roll');
    const tempEl = document.getElementById('imu-val-temp');
    if (pitchEl) pitchEl.textContent = `${pitch >= 0 ? '+' : ''}${Number(pitch).toFixed(1)}°`;
    if (rollEl) rollEl.textContent = `${roll >= 0 ? '+' : ''}${Number(roll).toFixed(1)}°`;
    if (tempEl) tempEl.textContent = `${Number(dieTemp).toFixed(1)} °C`;

    // Compass Rose Needle & Cardinal Indicator
    const headingDeg = Math.round(telem.yaw !== undefined ? Number(telem.yaw) : ((this.robot ? this.robot.yaw : 0) * 180 / Math.PI));
    const normDeg = ((headingDeg % 360) + 360) % 360;
    const headingEl = document.getElementById('dash-compass-heading');
    const cardinalEl = document.getElementById('dash-compass-cardinal');
    const needleEl = document.getElementById('dash-compass-needle');

    if (headingEl) headingEl.textContent = String(normDeg).padStart(3, '0');
    if (needleEl) needleEl.style.transform = `translate(-50%, -100%) rotate(${normDeg}deg)`;
    if (cardinalEl) {
      const cardinals = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
      const idx = Math.round(normDeg / 45) % 8;
      cardinalEl.textContent = `[${cardinals[idx]}]`;
    }

    // 4. Compute & Link Telemetry
    const piMetrics = telem.pi_metrics || {};
    const piCpuEl = document.getElementById('pi-cpu-val');
    const piTempEl = document.getElementById('pi-temp-val');
    const piRamEl = document.getElementById('pi-ram-val');
    if (piCpuEl) piCpuEl.textContent = piMetrics.cpu || '18.4%';
    if (piTempEl) piTempEl.textContent = piMetrics.temp || '48.2°C';
    if (piRamEl) piRamEl.textContent = piMetrics.ram || '210 MB';

    // 5. 3S LiPo Battery Pack (11.1V - 12.6V)
    const baseVolt = telem.battery_v !== undefined ? Number(telem.battery_v) : (12.2 - (uptimeMs / 3600000) * 0.8);
    const clampedVolt = Math.max(10.5, Math.min(12.6, baseVolt));
    const batPct = Math.round(((clampedVolt - 10.5) / (12.6 - 10.5)) * 100);

    const batPctEl = document.getElementById('dash-battery-pct');
    const batVoltEl = document.getElementById('dash-battery-volt');
    if (batPctEl) batPctEl.textContent = `${batPct} %`;
    if (batVoltEl) batVoltEl.textContent = `${clampedVolt.toFixed(2)} V`;

    // 3 Individual Cells
    const c1 = (clampedVolt / 3.0 + 0.01).toFixed(2);
    const c2 = (clampedVolt / 3.0).toFixed(2);
    const c3 = (clampedVolt / 3.0 - 0.01).toFixed(2);

    const setCell = (valId, barId, cellVolt) => {
      const vEl = document.getElementById(valId);
      const bEl = document.getElementById(barId);
      if (vEl) vEl.textContent = `${cellVolt} V`;
      if (bEl) {
        const p = Math.round(((Number(cellVolt) - 3.5) / (4.2 - 3.5)) * 100);
        bEl.style.width = `${Math.min(100, Math.max(5, p))}%`;
      }
    };
    setCell('cell-volt-1', 'cell-bar-1', c1);
    setCell('cell-volt-2', 'cell-bar-2', c2);
    setCell('cell-volt-3', 'cell-bar-3', c3);

    // Current draw dynamically based on active motors + servos
    const avgPwm = (Math.abs(telem.left_pwm || 0) + Math.abs(telem.right_pwm || 0)) / 2.0;
    const motorCurrent = (avgPwm / 255.0) * 1.8;
    const servoCurrent = solActive ? 0.9 : 0.08;
    const totalCurrent = (0.55 + motorCurrent + servoCurrent).toFixed(2);
    const totalWatt = (clampedVolt * totalCurrent).toFixed(1);

    const ampEl = document.getElementById('dash-battery-amp');
    const wattEl = document.getElementById('dash-battery-watt');
    const endurEl = document.getElementById('battery-endurance-val');
    if (ampEl) ampEl.textContent = `${totalCurrent} A`;
    if (wattEl) wattEl.textContent = `${totalWatt} W`;
    if (endurEl) {
      const remainingHours = (2.2 * (batPct / 100.0)) / Number(totalCurrent);
      const remH = Math.floor(remainingHours);
      const remM = Math.floor((remainingHours - remH) * 60);
      endurEl.textContent = `${remH}h ${remM}m`;
    }

    // 6. TB6612 Drive & Turret Actuators
    const rpmEl = document.getElementById('dash-motor-rpm');
    if (rpmEl) {
      const rpm = Math.round((avgPwm / 255.0) * 220);
      rpmEl.textContent = `${rpm} RPM`;
    }

    const turretEl = document.getElementById('dash-turret-pitch');
    if (turretEl) {
      turretEl.textContent = `${tiltVal}° ${tiltVal === 90 ? '(LEVEL)' : (tiltVal < 90 ? '(DOWN)' : '(UP)')}`;
    }

    const extEl = document.getElementById('dash-extinguisher-status');
    if (extEl) {
      extEl.textContent = solActive ? 'DISCHARGING (90°)' : 'STANDBY (0°)';
      extEl.style.color = solActive ? '#ffb800' : '#00ff88';
    }

    const pwmTxt = document.getElementById('hud-pwm-txt');
    if (pwmTxt) {
      pwmTxt.textContent = `L:${telem.left_pwm ?? 0} | R:${telem.right_pwm ?? 0}`;
    }

    const wheels = document.querySelectorAll('.wheel-drive-disc');
    if (wheels.length >= 2) {
      this.wheelRotL = (this.wheelRotL || 0) + (telem.left_pwm || 0) * dt * 0.08;
      this.wheelRotR = (this.wheelRotR || 0) + (telem.right_pwm || 0) * dt * 0.08;
      wheels[0].style.transform = `rotate(${this.wheelRotL}rad)`;
      wheels[1].style.transform = `rotate(${this.wheelRotR}rad)`;
    }

    // 7. Fire Threat & Spectrum
    const fireBadge = document.getElementById('dash-fire-badge');
    const fireConfEl = document.getElementById('dash-fire-conf');
    const irTripEl = document.getElementById('dash-ir-trip');
    const target = this.realVisionTarget || telem.target;
    const confPct = target && target.confidence ? Math.round(target.confidence * 100) : (flameDetected ? 94 : 0);

    if (fireConfEl) fireConfEl.textContent = `${confPct}%`;
    if (irTripEl) {
      irTripEl.textContent = flameDetected ? 'YES (TRIP)' : 'NO';
      irTripEl.style.color = flameDetected ? '#ff3344' : '#8b949e';
    }
    if (fireBadge) {
      if (flameDetected || confPct > 50) {
        fireBadge.textContent = '🔥 FLAME LOCKED';
        fireBadge.className = 'status-pill-outline pill-red-outline';
      } else {
        fireBadge.textContent = 'CLEAR';
        fireBadge.className = 'status-pill-outline pill-green-outline';
      }
    }

    // Dynamic Spectrum Histogram Deck
    const spectrumDeck = document.getElementById('spectrum-deck');
    if (spectrumDeck) {
      const bars = spectrumDeck.children;
      const baseActivity = (avgPwm / 255.0) * 0.7 + (flameDetected ? 0.3 : 0.05);
      for (let i = 0; i < bars.length; i++) {
        const factor = 0.2 + 0.8 * Math.abs(Math.sin((Date.now() * 0.003) + (i * 0.35)));
        const heightPct = Math.min(95, Math.max(15, Math.round((baseActivity * factor + 0.15) * 100)));
        bars[i].style.height = `${heightPct}%`;
      }
    }

    // 8. Top Autopilot Pill
    const autoPill = document.getElementById('cockpit-autopilot-pill');
    if (autoPill) {
      const stateName = (this.robotState || 'SEARCHING').replace(/_/g, ' ');
      autoPill.textContent = stateName;
      if (this.robotState === 'EMERGENCY_STOP') {
        autoPill.className = 'status-pill-outline pill-red-outline';
      } else {
        autoPill.className = 'status-pill-outline pill-green-outline';
      }
    }

    // 9. Expanded Cards: Motor Direction, Turret Arc Bar, Mission Log
    const dirEl = document.getElementById('dash-motor-dir');
    if (dirEl) {
      const lp = telem.left_pwm || 0;
      const rp = telem.right_pwm || 0;
      if (lp === 0 && rp === 0) dirEl.textContent = 'STOPPED';
      else if (lp > 0 && rp > 0) dirEl.textContent = 'FORWARD';
      else if (lp < 0 && rp < 0) dirEl.textContent = 'REVERSE';
      else if (lp > rp) dirEl.textContent = 'PIVOT RIGHT';
      else dirEl.textContent = 'PIVOT LEFT';
    }

    const tBar = document.getElementById('dash-turret-bar');
    if (tBar) {
      const tiltClamped = Math.max(45, Math.min(135, tiltVal));
      const pct = Math.round(((tiltClamped - 45) / 90.0) * 100);
      tBar.style.width = `${pct}%`;
    }

    // Append state transition to mission log
    if (this.lastLoggedState !== this.robotState) {
      this.lastLoggedState = this.robotState;
      const logBox = document.getElementById('dock-mission-log');
      if (logBox) {
        const timeStr = new Date().toTimeString().slice(0, 8);
        const entry = document.createElement('div');
        entry.innerHTML = `<span style="color:#00ff88;">[${timeStr}]</span> FSM -> <b style="color:#00f0ff;">${this.robotState}</b>`;
        logBox.appendChild(entry);
        if (logBox.children.length > 25) logBox.removeChild(logBox.children[0]);
        logBox.scrollTop = logBox.scrollHeight;
      }
    }
  }

  initDetectorControls() {
    const detSelect = document.getElementById('select-detector-backend');
    const modelEl = document.getElementById('dash-cam-model');
    if (!detSelect) return;

    const applyDetectorUI = (state) => {
      if (!state) return;
      if (state.backend_id) detSelect.value = state.backend_id;
      if (modelEl && state.backend) {
        modelEl.textContent = state.fallback_reason ? `${state.backend} (Fallback)` : state.backend;
        modelEl.title = state.fallback_reason || '';
      }
    };

    fetch('/api/detector', { cache: 'no-store' })
      .then((r) => r.json())
      .then((state) => applyDetectorUI(state))
      .catch(() => {});

    detSelect.addEventListener('change', async () => {
      const requested = detSelect.value;
      try {
        const res = await fetch('/api/detector', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ backend: requested })
        });
        const state = await res.json();
        applyDetectorUI(state);
        if (state.fallback_reason || state.pi_fallback_reason) {
          const reason = state.pi_fallback_reason || state.fallback_reason;
          this.appendPiLog({
            source: 'VISION',
            level: 'WARN',
            message: `INT8 TFLite requested -> Fallback to HSV (${reason})`,
            timestamp: Date.now() / 1000
          });
        }
      } catch (e) {}
    });
  }

  initCameraStreamControls() {
    this.cameraStreamEnabled = true;
    const btn = document.getElementById('btn-toggle-cam-stream');
    const txt = document.getElementById('stream-btn-text');
    const streamImg = document.getElementById('dashboard-cam-mjpeg');
    const pausedBanner = document.getElementById('dash-cam-paused-banner');
    const offlineBanner = document.getElementById('dash-cam-offline-banner');

    if (streamImg) {
      this._lastStreamReconnectMs = 0;
      const reconnectStream = (force = false) => {
        const now = Date.now();
        if (!force && (now - this._lastStreamReconnectMs) < 1500) return;
        this._lastStreamReconnectMs = now;
        if (this.cameraStreamEnabled) {
          streamImg.src = `/video_feed?t=${now}`;
        }
      };

      // Reconnect watchdog if stream drops
      streamImg.onerror = () => {
        if (this.cameraStreamEnabled && this.activePage === 'dashboard') {
          if (offlineBanner) offlineBanner.style.display = 'flex';
          setTimeout(() => {
            if (this.cameraStreamEnabled && streamImg) {
              reconnectStream(true);
            }
          }, 1500);
        }
      };

      streamImg.onload = () => {
        if (offlineBanner && this.cameraStreamEnabled) {
          offlineBanner.style.display = 'none';
        }
      };

      // Periodic watchdog: recover if stream lost or hung without firing onerror
      if (!this._camWatchdogTimer) {
        this._camWatchdogTimer = setInterval(() => {
          if (!this.cameraStreamEnabled || this.activePage !== 'dashboard') return;
          if ((Date.now() - this._lastStreamReconnectMs) < 4500) return;
          const camUp = !!(this.latestCameraStatus && this.latestCameraStatus.connected);
          if (camUp && (!streamImg.src || streamImg.naturalWidth === 0)) {
            reconnectStream(true);
          }
        }, 4500);
      }
      this._reconnectCamStream = reconnectStream;

      // Release open MJPEG HTTP socket on page refresh/unload so Firefox never blocks reload
      if (!this._unloadCleanupBound) {
        this._unloadCleanupBound = true;
        const releaseMedia = () => {
          try { streamImg.src = ''; } catch (e) {}
          try { if (this.socket) this.socket.close(); } catch (e) {}
        };
        window.addEventListener('beforeunload', releaseMedia);
        window.addEventListener('pagehide', releaseMedia);
      }
    }

    if (btn) {
      btn.addEventListener('click', (e) => {
        e.preventDefault();
        e.stopPropagation();
        this.cameraStreamEnabled = !this.cameraStreamEnabled;

        if (this.cameraStreamEnabled) {
          btn.classList.remove('paused');
          btn.classList.add('active');
          if (txt) txt.textContent = '📹 Stream: ON';
          if (pausedBanner) pausedBanner.style.display = 'none';
          if (streamImg) {
            streamImg.src = `/video_feed?t=${Date.now()}`;
            streamImg.style.display = 'block';
          }
        } else {
          btn.classList.add('paused');
          btn.classList.remove('active');
          if (txt) txt.textContent = '📹 Stream: OFF';
          if (pausedBanner) pausedBanner.style.display = 'flex';
          if (streamImg) {
            streamImg.src = '';
            streamImg.style.display = 'none';
          }
        }
      });
    }
  }

  bindDomElements() {
    // Session Telemetry Log Download Trigger
    document.getElementById('btn-download-logs')?.addEventListener('click', () => {
      this.downloadSessionLogs();
    });

    // Tactical SLAM Mini-Map Reset Trigger
    document.getElementById('btn-reset-map')?.addEventListener('click', () => {
      if (this.mapper) {
        this.mapper.resetMap();
        this.drawTacticalMiniMap();
      }
    });

    // Center Top Mode Switcher (3D VIEW, SYSTEM, SCHEMATIC)
    const modeBtns = document.querySelectorAll('.mode-switch-btn');
    const modalSchematic = document.getElementById('modal-schematic-slam');
    const modalSystem = document.getElementById('modal-system-vision');
    const modalConsole = document.getElementById('modal-engineering-console');
    const modalBench = document.getElementById('modal-bench-test');

    modeBtns.forEach((btn) => {
      btn.addEventListener('click', () => {
        modeBtns.forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        const mode = btn.dataset.mode;

        if (mode === '3d') {
          if (modalSchematic) modalSchematic.style.display = 'none';
          if (modalSystem) modalSystem.style.display = 'none';
        } else if (mode === 'system') {
          if (modalSchematic) modalSchematic.style.display = 'none';
          if (modalSystem) modalSystem.style.display = 'flex';
        } else if (mode === 'schematic') {
          if (modalSystem) modalSystem.style.display = 'none';
          if (modalSchematic) {
            modalSchematic.style.display = 'flex';
            this.drawTacticalMiniMap();
          }
        }
      });
    });

    // Close buttons for modals
    document.getElementById('btn-close-schematic')?.addEventListener('click', () => {
      if (modalSchematic) modalSchematic.style.display = 'none';
      document.getElementById('btn-mode-3d')?.click();
    });

    document.getElementById('btn-close-vision')?.addEventListener('click', () => {
      if (modalSystem) modalSystem.style.display = 'none';
      document.getElementById('btn-mode-3d')?.click();
    });

    document.getElementById('btn-close-console')?.addEventListener('click', () => {
      if (modalConsole) modalConsole.style.display = 'none';
    });

    document.getElementById('btn-close-bench')?.addEventListener('click', () => {
      if (modalBench) modalBench.style.display = 'none';
    });

    // Header toggles
    document.getElementById('btn-cockpit-menu')?.addEventListener('click', () => {
      if (modalConsole) modalConsole.style.display = (modalConsole.style.display === 'flex') ? 'none' : 'flex';
    });

    document.getElementById('btn-toggle-cam-modal')?.addEventListener('click', () => {
      const m = document.getElementById('modal-system-vision');
      if (m) m.style.display = (m.style.display === 'flex') ? 'none' : 'flex';
    });

    document.getElementById('btn-toggle-slam-modal')?.addEventListener('click', () => {
      const m = document.getElementById('modal-schematic-slam');
      if (m) {
        m.style.display = (m.style.display === 'flex') ? 'none' : 'flex';
        if (m.style.display === 'flex') this.drawTacticalMiniMap();
      }
    });

    document.getElementById('btn-toggle-term-modal')?.addEventListener('click', () => {
      if (modalConsole) modalConsole.style.display = (modalConsole.style.display === 'flex') ? 'none' : 'flex';
    });

    document.getElementById('btn-toggle-bench-modal')?.addEventListener('click', () => {
      if (modalBench) modalBench.style.display = (modalBench.style.display === 'flex') ? 'none' : 'flex';
    });

    // Bench test buttons
    document.querySelectorAll('.bench-btn[data-cmd]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const cmd = btn.dataset.cmd;
        this.dispatchBenchCommand(cmd);
      });
    });

    // Navigation Tabs (Main Dashboard vs 3D Simulation Sub-Page)
    document.querySelectorAll('.nav-tab').forEach((tab) => {
      tab.addEventListener('click', () => {
        const page = tab.dataset.page;
        this.switchPage(page);
      });
    });

    // Global E-Stop Button
    document.getElementById('btn-global-estop')?.addEventListener('click', () => {
      this.emergencyStop();
    });

    // FSM Mission Controls (Autonomous Patrol vs Standby IDLE)
    document.getElementById('btn-mission-start')?.addEventListener('click', () => {
      this.dispatchBenchCommand('start');
    });

    document.getElementById('btn-mission-pause')?.addEventListener('click', () => {
      this.dispatchBenchCommand('pause');
    });

    // Terminal Pi Controls
    document.getElementById('btn-clear-pi')?.addEventListener('click', () => {
      this.piLogs = [];
      this.renderPiLogs();
    });

    document.getElementById('btn-copy-pi')?.addEventListener('click', () => {
      const text = this.piLogs.map(e => `[${new Date(e.timestamp * 1000).toLocaleTimeString()}] [${e.source}] ${e.message}`).join('\n');
      navigator.clipboard.writeText(text).then(() => alert('Pi console logs copied to clipboard!'));
    });

    document.getElementById('sel-filter-pi')?.addEventListener('change', () => {
      this.renderPiLogs();
    });

    // Terminal ESP32 Controls
    document.getElementById('btn-clear-esp')?.addEventListener('click', () => {
      this.espLogs = [];
      this.renderEspLogs();
    });

    document.getElementById('btn-copy-esp')?.addEventListener('click', () => {
      const text = this.espLogs.map(e => `[${new Date(e.timestamp * 1000).toLocaleTimeString()}] ${e.message}`).join('\n');
      navigator.clipboard.writeText(text).then(() => alert('ESP32 console logs copied to clipboard!'));
    });

    document.getElementById('inp-filter-esp')?.addEventListener('input', () => {
      this.renderEspLogs();
    });

    // Chart Channel Pills
    document.querySelectorAll('.chart-pill').forEach((pill) => {
      pill.addEventListener('click', () => {
        document.querySelectorAll('.chart-pill').forEach(p => p.classList.remove('active'));
        pill.classList.add('active');
        this.activeChartChannel = pill.dataset.channel;
        this.renderTelemetryChart();
      });
    });

    // Bench Test Buttons
    document.querySelectorAll('.bench-btn[data-cmd]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const cmd = btn.dataset.cmd;
        this.dispatchBenchCommand(cmd);
      });
    });

    // Persistent NVS Calibration Controls
    this.initCalibrationControls();

    // Dashboard Policy Selectors
    const btnDashNeural = document.getElementById('btn-dash-policy-neural');
    const btnDashSil = document.getElementById('btn-dash-policy-sil');
    if (btnDashNeural && btnDashSil) {
      btnDashNeural.addEventListener('click', () => {
        this._userExplicitSyncMode = true;
        this.syncMode = 'neural';
        if (this.sensors) this.sensors.usePhysicalSensors = false;
        btnDashNeural.style.background = 'var(--accent-cyan)';
        btnDashNeural.style.color = '#000';
        btnDashSil.style.background = 'rgba(255,255,255,0.05)';
        btnDashSil.style.color = '#fff';
        document.querySelectorAll('.mode-radio').forEach(r => {
          r.classList.toggle('selected', r.dataset.mode === 'neural');
        });
      });

      btnDashSil.addEventListener('click', () => {
        this._userExplicitSyncMode = true;
        this.syncMode = 'sil';
        if (this.sensors) this.sensors.usePhysicalSensors = false;
        btnDashSil.style.background = 'var(--accent-cyan)';
        btnDashSil.style.color = '#000';
        btnDashNeural.style.background = 'rgba(255,255,255,0.05)';
        btnDashNeural.style.color = '#fff';
        document.querySelectorAll('.mode-radio').forEach(r => {
          r.classList.toggle('selected', r.dataset.mode === 'sil');
        });
      });
    }

    // View Buttons
    document.querySelectorAll('.view-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.view-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        const mode = btn.dataset.view;
        this.sim.setViewMode(mode);
      });
    });

    // Placement Tools
    const hint = document.getElementById('placement-hint');

    document.getElementById('btn-add-fire')?.addEventListener('click', () => {
      this.sim.setPlacementMode('fire');
      if (hint) {
        hint.textContent = 'Click anywhere on the arena floor to ignite a fire';
        hint.style.display = 'block';
      }
    });

    document.getElementById('btn-add-box')?.addEventListener('click', () => {
      this.sim.setPlacementMode('box');
      if (hint) {
        hint.textContent = 'Click anywhere on the floor to drop a crate obstacle';
        hint.style.display = 'block';
      }
    });

    document.getElementById('btn-add-wall')?.addEventListener('click', () => {
      this.sim.setPlacementMode('wall');
      if (hint) {
        hint.textContent = 'Click on the floor to build a divider wall';
        hint.style.display = 'block';
      }
    });

    document.getElementById('btn-add-cylinder')?.addEventListener('click', () => {
      this.sim.setPlacementMode('cylinder');
      if (hint) {
        hint.textContent = 'Click on the floor to place a barrel obstacle';
        hint.style.display = 'block';
      }
    });

    this.sim.onPlacementComplete = () => {
      if (hint) hint.style.display = 'none';
    };

    this.sim.onFireSpawned = () => {
      if (this.robotState === 'TASK_COMPLETE' || this.robotState === 'IDLE') {
        this.robotState = 'SEARCHING';
        this.scanPhase = 'SWEEP';
        this.phaseTimer = 0;
        this.stateTimer = 0;
      }
    };

    document.getElementById('btn-clear-fires')?.addEventListener('click', () => {
      this.fireSystem.clearAllFires();
      if (this.robotState !== 'MANUAL_TEST' && this.syncMode === 'sil') {
        this.robotState = 'TASK_COMPLETE';
        this.robot.setMotorPwm(0, 0);
      }
    });

    document.getElementById('btn-randomize-arena')?.addEventListener('click', () => {
      this.obstacleManager.randomizeLayout();
      this.fireSystem.clearAllFires();
      this.fireSystem.spawnFire(1.5, 1.5, 1.0);
      if (this.mapper) this.mapper.resetMap();
      this.robotState = 'SEARCHING';
      this.scanPhase = 'SWEEP';
      this.phaseTimer = 0;
      this.stateTimer = 0;
    });

    document.getElementById('btn-reset-robot')?.addEventListener('click', () => {
      this.robot.reset(0, 0, 0);
      if (this.mapper) this.mapper.resetMap();
      this.robotState = 'SEARCHING';
      this.scanPhase = 'SWEEP';
      this.phaseTimer = 0;
      this.stateTimer = 0;
    });

    // Environment Layout Selector
    const layoutSelect = document.getElementById('select-arena-layout');
    if (layoutSelect) {
      layoutSelect.addEventListener('change', (e) => {
        const layout = e.target.value;
        this.sim.setLayout(layout);
        if (this.mapper) this.mapper.resetMap();
        this.robotState = 'SEARCHING';
        this.scanPhase = 'SWEEP';
        this.phaseTimer = 0;
        this.stateTimer = 0;
      });
    }

    // Obstacle Inspector Card Wiring
    const inspectorCard = document.getElementById('obstacle-inspector-card');
    const inpObsId = document.getElementById('inspector-obs-id');
    const inpX = document.getElementById('inp-obs-x');
    const inpZ = document.getElementById('inp-obs-z');
    const boxDims = document.getElementById('inspector-box-dims');
    const cylDims = document.getElementById('inspector-cyl-dims');
    const inpW = document.getElementById('inp-obs-w');
    const inpD = document.getElementById('inp-obs-d');
    const inpR = document.getElementById('inp-obs-r');
    const inpH = document.getElementById('inp-obs-h');
    const inpRot = document.getElementById('inp-obs-rot');
    const txtRot = document.getElementById('txt-obs-rot');
    const btnDup = document.getElementById('btn-obs-duplicate');
    const btnDel = document.getElementById('btn-obs-delete');
    const btnDeselect = document.getElementById('btn-obs-deselect');

    const updateInspectorUI = (mesh) => {
      if (!mesh || !mesh.userData) return;
      const d = mesh.userData;
      if (inpObsId) inpObsId.textContent = `#${d.id} ${d.type.toUpperCase()}`;
      if (inpX) inpX.value = mesh.position.x.toFixed(2);
      if (inpZ) inpZ.value = mesh.position.z.toFixed(2);

      const deg = Math.round(((mesh.rotation.y * 180 / Math.PI) % 360 + 360) % 360);
      if (inpRot) inpRot.value = deg;
      if (txtRot) txtRot.textContent = `${deg}°`;

      if (d.type === 'cylinder') {
        if (boxDims) boxDims.style.display = 'none';
        if (cylDims) cylDims.style.display = 'block';
        if (inpR) inpR.value = (d.radius || 0.35).toFixed(2);
        if (inpH) inpH.value = (d.height || 0.8).toFixed(2);
      } else {
        if (boxDims) boxDims.style.display = 'flex';
        if (cylDims) cylDims.style.display = 'none';
        if (inpW) inpW.value = (d.width || 0.6).toFixed(2);
        if (inpD) inpD.value = (d.depth || 0.6).toFixed(2);
        if (inpH) inpH.value = (d.height || 0.5).toFixed(2);
      }
    };

    this.sim.onObstacleSelected = (mesh) => {
      if (inspectorCard) inspectorCard.style.display = 'block';
      updateInspectorUI(mesh);
    };

    this.sim.onObstacleDeselected = () => {
      if (inspectorCard) inspectorCard.style.display = 'none';
    };

    this.sim.onObstacleModified = (mesh) => {
      updateInspectorUI(mesh);
    };

    if (inpX && inpZ) {
      const onPosChange = () => {
        if (this.sim.selectedObstacle) {
          const id = this.sim.selectedObstacle.userData.id;
          const x = parseFloat(inpX.value) || 0;
          const z = parseFloat(inpZ.value) || 0;
          this.obstacleManager.updateObstaclePosition(id, x, z);
          if (this.sim.selectionHelper) this.sim.selectionHelper.update();
        }
      };
      inpX.addEventListener('input', onPosChange);
      inpZ.addEventListener('input', onPosChange);
    }

    const onDimsChange = () => {
      if (this.sim.selectedObstacle) {
        const id = this.sim.selectedObstacle.userData.id;
        const dims = {
          width: inpW ? parseFloat(inpW.value) : undefined,
          depth: inpD ? parseFloat(inpD.value) : undefined,
          height: inpH ? parseFloat(inpH.value) : undefined,
          radius: inpR ? parseFloat(inpR.value) : undefined
        };
        this.obstacleManager.updateObstacleDimensions(id, dims);
        if (this.sim.selectionHelper) this.sim.selectionHelper.update();
      }
    };
    if (inpW) inpW.addEventListener('input', onDimsChange);
    if (inpD) inpD.addEventListener('input', onDimsChange);
    if (inpR) inpR.addEventListener('input', onDimsChange);
    if (inpH) inpH.addEventListener('input', onDimsChange);

    if (inpRot) {
      inpRot.addEventListener('input', () => {
        if (this.sim.selectedObstacle) {
          const id = this.sim.selectedObstacle.userData.id;
          const deg = parseFloat(inpRot.value) || 0;
          const rad = deg * Math.PI / 180;
          if (txtRot) txtRot.textContent = `${deg}°`;
          this.obstacleManager.updateObstacleRotation(id, rad);
          if (this.sim.selectionHelper) this.sim.selectionHelper.update();
        }
      });
    }

    if (btnDup) {
      btnDup.addEventListener('click', () => {
        if (this.sim.selectedObstacle) {
          const newMesh = this.obstacleManager.duplicateObstacle(this.sim.selectedObstacle.userData.id);
          if (newMesh) {
            this.sim.selectObstacle(newMesh);
          }
        }
      });
    }

    if (btnDel) {
      btnDel.addEventListener('click', () => {
        if (this.sim.selectedObstacle) {
          this.obstacleManager.removeObstacle(this.sim.selectedObstacle.userData.id);
          this.sim.deselectObstacle();
        }
      });
    }

    if (btnDeselect) {
      btnDeselect.addEventListener('click', () => {
        this.sim.deselectObstacle();
      });
    }

    // Sync Mode Radio Buttons
    const sim2hwGroup = document.getElementById('sim2hw-policy-group');
    document.querySelectorAll('.mode-radio').forEach((radio) => {
      radio.addEventListener('click', () => {
        this._userExplicitSyncMode = true;
        document.querySelectorAll('.mode-radio').forEach(r => r.classList.remove('selected'));
        radio.classList.add('selected');
        this.syncMode = radio.dataset.mode;
        if (this.syncMode !== 'hw2sim' && this.sensors) {
          this.sensors.usePhysicalSensors = false;
        }
        if (sim2hwGroup) {
          sim2hwGroup.style.display = (this.syncMode === 'sim2hw') ? 'block' : 'none';
        }
        console.log(`[UI] Sync Mode Changed: ${this.syncMode}`);
      });
    });

    // Sim2HW Policy Pills
    document.querySelectorAll('.policy-pill').forEach((pill) => {
      pill.addEventListener('click', (e) => {
        e.stopPropagation();
        document.querySelectorAll('.policy-pill').forEach(p => {
          p.classList.remove('active');
          p.style.background = 'rgba(255,255,255,0.1)';
          p.style.color = '#fff';
        });
        pill.classList.add('active');
        pill.style.background = 'var(--accent-cyan)';
        pill.style.color = '#000';
        this.sim2hwPolicy = pill.dataset.policy;
        console.log(`[UI] Sim2HW Policy Changed: ${this.sim2hwPolicy}`);
      });
    });

    // 3D Model File Input
    const fileInput = document.getElementById('model-file-input');
    document.getElementById('btn-upload-model')?.addEventListener('click', () => {
      if (fileInput) fileInput.click();
    });

    if (fileInput) {
      fileInput.addEventListener('change', (e) => {
        if (e.target.files.length > 0) {
          const file = e.target.files[0];
          this.assetLoader.loadFromFile(
            file,
            (model) => {
              alert(`Custom 3D model loaded: ${file.name}`);
            },
            (err) => {
              alert(`Error loading 3D model: ${err.message}`);
            }
          );
        }
      });
    }

    // Teleop On-Screen Keypad
    document.querySelectorAll('.key-btn').forEach((k) => {
      const code = k.dataset.key;
      if (!code) return;

      const press = () => {
        this.activeKeys.add(code);
        k.classList.add('pressed');
      };
      const release = () => {
        this.activeKeys.delete(code);
        k.classList.remove('pressed');
      };

      k.addEventListener('mousedown', press);
      k.addEventListener('mouseup', release);
      k.addEventListener('mouseleave', release);
      k.addEventListener('touchstart', (e) => { e.preventDefault(); press(); });
      k.addEventListener('touchend', (e) => { e.preventDefault(); release(); });
    });
  }

  bindKeyboard() {
    const keyMap = {
      'ArrowUp': 'KeyW',
      'ArrowDown': 'KeyS',
      'ArrowLeft': 'KeyA',
      'ArrowRight': 'KeyD'
    };

    window.addEventListener('keydown', (e) => {
      if (['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;

      const code = keyMap[e.code] || e.code;
      if (['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyU', 'KeyJ', 'KeyH', 'KeyF'].includes(code)) {
        if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].includes(e.code)) {
          e.preventDefault();
        }
        this.activeKeys.add(code);
        const btn = document.querySelector(`.key-btn[data-key="${code}"]`);
        if (btn) btn.classList.add('pressed');
      }
    });

    window.addEventListener('keyup', (e) => {
      if (['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName)) return;

      const code = keyMap[e.code] || e.code;
      if (this.activeKeys.has(code)) {
        this.activeKeys.delete(code);
        const btn = document.querySelector(`.key-btn[data-key="${code}"]`);
        if (btn) btn.classList.remove('pressed');
      }
    });

    window.addEventListener('blur', () => {
      this.activeKeys.clear();
      document.querySelectorAll('.key-btn').forEach(btn => btn.classList.remove('pressed'));
    });
  }

  initWebSocket() {
    const urlParams = new URLSearchParams(window.location.search);
    const wsPort = urlParams.get('ws_port') || window.WS_PORT || 8765;
    const host = window.location.hostname || 'localhost';
    const wsUrl = `ws://${host}:${wsPort}/ws/telemetry`;
    try {
      this.socket = new WebSocket(wsUrl);

      this.socket.onopen = () => {
        this.wsConnected = true;
        this.updateSyncBadge(true);
        console.log('[WS] Connected to BANTAY-SUNOG sync server');
        setTimeout(() => this.dispatchBenchCommand('cal get'), 600);
      };

      this.socket.onmessage = (event) => {
        try {
          const msg = JSON.parse(event.data);
          this.handleIncomingTelemetry(msg);
        } catch (err) {
          console.error('[WS] Parse error:', err);
        }
      };

      this.socket.onclose = () => {
        this.wsConnected = false;
        this.updateSyncBadge(false);
        // Retry connection in 3 seconds
        setTimeout(() => this.initWebSocket(), 3000);
      };

      this.socket.onerror = () => {
        this.wsConnected = false;
        this.updateSyncBadge(false);
      };
    } catch (e) {
      this.updateSyncBadge(false);
    }
  }

  updateSyncBadge(connected) {
    const dot = document.getElementById('ws-status-dot');
    const label = document.getElementById('ws-status-text');
    if (dot && label) {
      if (connected) {
        dot.classList.add('connected');
        label.textContent = 'BRIDGE ONLINE';
      } else {
        dot.classList.remove('connected');
        label.textContent = 'STANDALONE (LOCAL)';
      }
    }
  }

  handleIncomingTelemetry(data) {
    if (data.type === 'HARDWARE_STATUS') {
      if (data.camera) {
        const wasCamConnected = !!(this.latestCameraStatus && this.latestCameraStatus.connected);
        this.latestCameraStatus = data.camera;
        const fpsStr = (data.camera.fps !== undefined) ? data.camera.fps.toFixed(1) : '10.0';
        const fpsEl = document.getElementById('dash-cam-fps');
        if (fpsEl) fpsEl.textContent = `${fpsStr} FPS`;
        const piFpsEl = document.getElementById('pi-stat-fps');
        if (piFpsEl) piFpsEl.textContent = `${fpsStr} FPS`;
        const modelEl = document.getElementById('dash-cam-model');
        if (modelEl && data.camera.backend) {
          modelEl.textContent = data.camera.fallback_reason ? `${data.camera.backend} (Fallback)` : data.camera.backend;
          modelEl.title = data.camera.fallback_reason || '';
        }
        const detSelect = document.getElementById('select-detector-backend');
        if (detSelect && data.camera.backend_id && document.activeElement !== detSelect) {
          detSelect.value = data.camera.backend_id;
        }
        const banner = document.getElementById('dash-cam-offline-banner');
        if (banner) {
          banner.style.display = data.camera.connected ? 'none' : 'flex';
        }
        if (!wasCamConnected && data.camera.connected && this._reconnectCamStream) {
          this._reconnectCamStream(true);
        }
      }
      if (data.pi_metrics) {
        const cpuEl = document.getElementById('pi-stat-cpu');
        const tempEl = document.getElementById('pi-stat-temp');
        const ramEl = document.getElementById('pi-stat-ram');
        if (cpuEl && data.pi_metrics.cpu) cpuEl.textContent = data.pi_metrics.cpu;
        if (tempEl && data.pi_metrics.temp) tempEl.textContent = data.pi_metrics.temp;
        if (ramEl && data.pi_metrics.ram) ramEl.textContent = data.pi_metrics.ram;
      }
      this.updatePhysicalHardwareStatus(data.connected, data.port, data.baudrate, data.available_ports, data.pi_metrics);
      return;
    }
    if (data.type === 'PI_LOG' && data.data) {
      this.appendPiLog(data.data);
      return;
    }
    if (data.type === 'ESP32_LOG' && data.data) {
      this.appendEspLog(data.data);
      if (typeof data.data.message === 'string' && data.data.message.includes('"CAL_DATA"')) {
        try {
          const cal = JSON.parse(data.data.message);
          this.updateCalibrationUI(cal);
        } catch (e) {}
      }
      return;
    }
    if (data.type === 'INFERENCE_RESULT') {
      this.handleInferenceResult(data);
      return;
    }
    if (data.type === 'CAL_DATA') {
      this.updateCalibrationUI(data);
      return;
    }

    // ESP32 Boot Beacon Handshake Handling
    if (data.type === 'ESP32_BOOT' || (data.state && data.state === 'WAITING_FOR_PI')) {
      const bootPkt = {
        is_physical: true,
        robot_state: 'WAITING_FOR_PI',
        left_pwm: 0,
        right_pwm: 0,
        tilt_angle: 90,
        dist_front: 0,
        dist_left: 0,
        dist_right: 0,
        flame_detected: false,
        solenoid_active: false
      };
      this.lastPhysicalTelem = bootPkt;
      this.lastPhysicalTelemTime = Date.now();
      if (!this.physicalHardwareConnected) {
        this.physicalHardwareConnected = true;
        this.updatePhysicalHardwareStatus(true, this.physicalHardwarePort || 'Raspberry Pi 3B (/dev/serial0)', this.physicalHardwareBaud);
      }
      this.updateDashboardHud(0.016, bootPkt);
      this.appendEspLog({
        source: 'BOOT',
        level: 'INFO',
        message: '⚡ ESP32 Booted: Waiting for Raspberry Pi 3B Linux boot & vision ready...',
        timestamp: Date.now() / 1000
      });
      return;
    }

    // ESP32 Handshake Confirmation
    if (data.type === 'ESP32_ACK') {
      const ackPkt = {
        is_physical: true,
        robot_state: data.new_state || 'IDLE',
        left_pwm: 0,
        right_pwm: 0,
        tilt_angle: 90,
        dist_front: 0,
        dist_left: 0,
        dist_right: 0,
        flame_detected: false,
        solenoid_active: false
      };
      this.lastPhysicalTelem = ackPkt;
      this.lastPhysicalTelemTime = Date.now();
      this.updateDashboardHud(0.016, ackPkt);
      this.appendEspLog({
        source: 'HANDSHAKE',
        level: 'INFO',
        message: `🤝 Handshake confirmed! Robot entered ${data.new_state || 'IDLE'} safe standby.`,
        timestamp: Date.now() / 1000
      });
      return;
    }

    // Physical Hardware Telemetry: ONLY ingest real physical packets for the dashboard
    if (data.is_physical === true) {
      this.lastPhysicalTelem = data;
      this.lastPhysicalTelemTime = Date.now();
      if (!this.physicalHardwareConnected) {
        this.physicalHardwareConnected = true;
        this.updatePhysicalHardwareStatus(true, this.physicalHardwarePort || data.port, this.physicalHardwareBaud);
      }
      this.updateDashboardHud(0.016, data);
      this.updateCockpitHud(0.016, data);
      this.updateDashboardCamera(0.016, data);

      // Auto-activate Hardware ➔ Simulation Digital Twin mode on hardware connection (unless user picked a different mode)
      if (!this._userExplicitSyncMode && this.syncMode !== 'hw2sim') {
        this.syncMode = 'hw2sim';
        document.querySelectorAll('.mode-radio').forEach(r => {
          r.classList.toggle('selected', r.dataset.mode === 'hw2sim');
        });
        const sim2hwGroup = document.getElementById('sim2hw-policy-group');
        if (sim2hwGroup) sim2hwGroup.style.display = 'none';
        console.log('[Digital Twin] Physical hardware connected -> Auto-activated hw2sim Digital Twin Mode');
      }
    }

    if (this.syncMode === 'hw2sim' && (data.is_physical === true || data.robot_state)) {
      // Physical ESP32 drives the simulated robot twin!
      if (data.robot_state) {
        this.robotState = data.robot_state;
        const topStateBadge = document.getElementById('hud-state-badge');
        if (topStateBadge) {
          const st = data.robot_state.replace(/_/g, ' ');
          topStateBadge.textContent = st;
          topStateBadge.className = `state-badge ${data.robot_state.toLowerCase()}`;
        }
      }
      if (data.tilt_angle !== undefined) this.robot.setTiltAngle(data.tilt_angle);
      if (data.solenoid_active !== undefined) this.robot.solenoidActive = !!data.solenoid_active;
      if (data.left_pwm !== undefined && data.right_pwm !== undefined) {
        if (!this.activeKeys || this.activeKeys.size === 0) {
          this.robot.setMotorPwm(data.left_pwm, data.right_pwm);
        }
      }
      if (this.sensors) {
        this.sensors.setFromPhysicalTelemetry(data);
      }
      // Keep tactical SLAM mapper synchronized with real physical telemetry & MPU-6050 heading
      if (this.mapper) {
        this.mapper.ingestPhysicalTelemetry(
          data.dist_front,
          data.dist_left,
          data.dist_right,
          data.yaw !== undefined ? data.yaw : (data.yaw_deg !== undefined ? data.yaw_deg : 0),
          data.left_pwm,
          data.right_pwm
        );
      }
      this.updateRadarMap({
        dist_front: data.dist_front,
        dist_left: data.dist_left,
        dist_right: data.dist_right,
        flame_detected: !!data.flame_detected,
        target: this.realVisionTarget || null
      });
    }
  }

  updatePhysicalHardwareStatus(connected, port, baud, availablePorts, piMetrics) {
    const wasConnected = !!this.physicalHardwareConnected;
    this.physicalHardwareConnected = !!connected;
    if (port) {
      this.physicalHardwarePort = port;
    }
    if (baud) this.physicalHardwareBaud = baud;

    const isWifiBridge = this.physicalHardwarePort && (this.physicalHardwarePort.includes('Wi-Fi') || this.physicalHardwarePort.includes('serial0') || this.physicalHardwarePort.includes('192.168.'));
    const displayPort = this.physicalHardwarePort
      ? this.physicalHardwarePort.replace('Raspberry Pi 3B (', '').replace(' -> /dev/serial0)', '')
      : '--';
    
    // Header Pill
    const dot = document.getElementById('hw-status-dot');
    const label = document.getElementById('hw-status-text');
    if (dot && label) {
      if (this.physicalHardwareConnected) {
        dot.classList.add('connected');
        label.textContent = isWifiBridge ? 'CONNECTED (PI WI-FI -> /dev/serial0)' : `CONNECTED (${this.physicalHardwarePort || 'UART'})`;
      } else {
        dot.classList.remove('connected');
        label.textContent = 'DISCONNECTED';
      }
    }

    // Cockpit Top Status Indicators
    const cockHw = document.getElementById('cockpit-hw-status');
    const cockPort = document.getElementById('cockpit-port-val');
    if (cockHw) {
      cockHw.textContent = this.physicalHardwareConnected ? 'LINKED' : 'OFFLINE';
      cockHw.className = this.physicalHardwareConnected ? 'status-pill-outline pill-green-outline' : 'status-pill-outline pill-red-outline';
    }
    if (cockPort) {
      cockPort.textContent = displayPort;
    }

    // KPI Card 4
    const kpiStatus = document.getElementById('kpi-hw-status');
    const kpiPort = document.getElementById('kpi-hw-port');
    const kpiBaud = document.getElementById('kpi-hw-baud');
    if (kpiStatus) {
      if (this.physicalHardwareConnected) {
        kpiStatus.textContent = isWifiBridge ? 'CONNECTED (WI-FI)' : 'CONNECTED';
        kpiStatus.style.color = 'var(--accent-green)';
      } else {
        kpiStatus.textContent = 'DISCONNECTED';
        kpiStatus.style.color = 'var(--accent-red)';
      }
    }
    if (kpiPort) {
      if (this.physicalHardwareConnected) {
        kpiPort.textContent = isWifiBridge ? `Pi 3B (${displayPort})` : (this.physicalHardwarePort || 'Serial Port');
      } else {
        kpiPort.textContent = isWifiBridge ? `Pi 3B (${displayPort}) - ESP32 Waiting` : 'None Detected';
      }
    }
    if (kpiBaud) {
      kpiBaud.textContent = isWifiBridge ? '115200 (UART RX/TX)' : `${this.physicalHardwareBaud || 115200}`;
    }

    // Hardware Alert Banner
    const banner = document.getElementById('hw-alert-banner');
    const bTitle = document.getElementById('hw-banner-title');
    const bSub = document.getElementById('hw-banner-sub');
    if (banner && bTitle && bSub) {
      if (this.physicalHardwareConnected) {
        banner.className = 'hw-banner online';
        const icon = banner.querySelector('.hw-banner-icon');
        if (icon) icon.textContent = '🟢';
        bTitle.textContent = isWifiBridge ? 'ESP32 & RASPBERRY PI 3B LINKED OVER WI-FI' : 'PHYSICAL HARDWARE CONNECTED';
        bSub.textContent = isWifiBridge 
          ? `Streaming live physical telemetry: ESP32 [UART Pins 8/10] ➔ Raspberry Pi 3B [/dev/serial0] ➔ Laptop Wi-Fi [${displayPort}]`
          : `Streaming live physical telemetry from ESP32 on ${this.physicalHardwarePort || 'UART'} @ ${this.physicalHardwareBaud} 8-N-1`;
      } else {
        banner.className = 'hw-banner offline';
        const icon = banner.querySelector('.hw-banner-icon');
        if (icon) icon.textContent = '⚠️';
        bTitle.textContent = 'PHYSICAL HARDWARE DISCONNECTED';
        bSub.textContent = 'Dashboard readings are reserved strictly for physical hardware. Connect your ESP32-WROOM via USB/UART (/dev/ttyAMA0 or COM port) to view live sensor telemetry.';
      }
    }

    // Update Bench Buttons Visual Disabled/Active state
    document.querySelectorAll('.bench-btn[data-cmd]').forEach((btn) => {
      if (this.physicalHardwareConnected) {
        btn.classList.remove('disabled');
      } else {
        btn.classList.add('disabled');
      }
    });

    // Real Pi Metrics (keep showing whenever Pi bridge reports them, even while waiting on ESP32 UART)
    if (piMetrics && (piMetrics.cpu !== '--' || piMetrics.temp !== '--' || piMetrics.ram !== '--')) {
      if (document.getElementById('pi-stat-cpu')) document.getElementById('pi-stat-cpu').textContent = piMetrics.cpu || '--';
      if (document.getElementById('pi-stat-temp')) document.getElementById('pi-stat-temp').textContent = piMetrics.temp || '--';
      if (document.getElementById('pi-stat-ram')) document.getElementById('pi-stat-ram').textContent = piMetrics.ram || '--';
    } else if (!this.physicalHardwareConnected) {
      if (document.getElementById('pi-stat-cpu')) document.getElementById('pi-stat-cpu').textContent = '--';
      if (document.getElementById('pi-stat-temp')) document.getElementById('pi-stat-temp').textContent = '--';
      if (document.getElementById('pi-stat-ram')) document.getElementById('pi-stat-ram').textContent = '--';
    }

    // Pi Console Status LED
    const piLed = document.getElementById('pi-led');
    if (piLed) {
      if (this.physicalHardwareConnected) {
        piLed.style.background = 'var(--accent-green)';
        piLed.style.boxShadow = '0 0 8px var(--accent-green)';
      } else {
        piLed.style.background = 'var(--accent-red)';
        piLed.style.boxShadow = '0 0 8px var(--accent-red)';
      }
    }

    // ESP32 Console Footer
    const espSafety = document.getElementById('esp-stat-safety');
    if (espSafety) {
      if (this.physicalHardwareConnected) {
        espSafety.textContent = 'HARDWARE LINKED';
        espSafety.style.color = 'var(--accent-green)';
      } else {
        espSafety.textContent = 'OFFLINE (WAITING)';
        espSafety.style.color = 'var(--accent-red)';
      }
    }

    if (wasConnected && !this.physicalHardwareConnected) {
      this.updateDashboardHud(0.016, null);
      this.updateDashboardCamera(0.016, null);
    }
  }

  /**
   * Dedicated Dashboard-only update when on the Operations Dashboard page.
   * Simulation physics & 3D rendering are completely STOPPED.
   */
  updateDashboardOnly(dt) {
    if (this.physicalHardwareConnected && (Date.now() - this.lastPhysicalTelemTime > 3500)) {
      this.physicalHardwareConnected = false;
      this.updatePhysicalHardwareStatus(false, null, 115200);
    }

    // Allow teleop keyboard controls while on the operations dashboard
    if (this.activeKeys.size > 0) {
      this._wasTeleopActive = true;
      this.handleTeleopControls();
      const telem = this.sensors.getTelemetry();
      this.broadcastTelemetry(telem);
    } else if (this._wasTeleopActive) {
      this._wasTeleopActive = false;
      this.handleTeleopControls();
      const telem = this.sensors.getTelemetry();
      this.broadcastTelemetry(telem);
    }

    if (this.physicalHardwareConnected && this.lastPhysicalTelem) {
      this.updateDashboardHud(dt, this.lastPhysicalTelem);
      this.updateDashboardCamera(dt, this.lastPhysicalTelem);
    } else {
      this.updateDashboardHud(dt, null);
      this.updateDashboardCamera(dt, null);
    }
  }

  /**
   * Renders the Vision AI Camera Feed on the Operations Dashboard.
   * Displays optical reticle, live pitch indicators, flame bounding box, and target lock HUD.
   */
  updateDashboardCamera(dt, telem) {
    const canvas = document.getElementById('dashboard-cam-canvas');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;

    // 1. Manage Live Physical Webcam Stream vs Virtual Simulation Camera vs Paused
    const streamImg = document.getElementById('dashboard-cam-mjpeg');
    const offlineBanner = document.getElementById('dash-cam-offline-banner');
    const pausedBanner = document.getElementById('dash-cam-paused-banner');
    const srcBadge = document.getElementById('vision-cam-source-badge');
    const isLiveCam = !!(this.latestCameraStatus && this.latestCameraStatus.connected);

    if (this.activePage === 'dashboard') {
      if (!this.cameraStreamEnabled) {
        // Bandwidth Saving Mode (Wi-Fi packets stopped)
        if (streamImg) streamImg.style.display = 'none';
        if (offlineBanner) offlineBanner.style.display = 'none';
        if (pausedBanner) pausedBanner.style.display = 'flex';
        ctx.fillStyle = '#060a12';
        ctx.fillRect(0, 0, w, h);
        if (srcBadge) {
          srcBadge.textContent = '⏸️ STREAM PAUSED';
          srcBadge.style.color = 'var(--accent-yellow)';
          srcBadge.style.background = 'rgba(255, 214, 0, 0.15)';
        }
      } else if (isLiveCam) {
        if (pausedBanner) pausedBanner.style.display = 'none';
        if (streamImg) streamImg.style.display = 'block';
        if (offlineBanner) offlineBanner.style.display = 'none';
        // Clear canvas so the underlying hardware video stream shows through
        ctx.clearRect(0, 0, w, h);
        if (srcBadge) {
          srcBadge.textContent = '🔴 LIVE WEBCAM';
          srcBadge.style.color = 'var(--accent-green)';
          srcBadge.style.background = 'rgba(0, 230, 118, 0.15)';
        }
      } else {
        if (pausedBanner) pausedBanner.style.display = 'none';
        if (streamImg) streamImg.style.display = 'none';
        if (offlineBanner) offlineBanner.style.display = 'flex';
        ctx.fillStyle = '#060a12';
        ctx.fillRect(0, 0, w, h);
        if (srcBadge) {
          srcBadge.textContent = '📷 NO WEBCAM';
          srcBadge.style.color = 'var(--accent-yellow)';
          srcBadge.style.background = 'rgba(255, 214, 0, 0.15)';
        }
      }
    } else {
      // In Simulation View Mode: Hide physical stream image and draw 3D pipCanvas
      if (streamImg) streamImg.style.display = 'none';
      if (offlineBanner) offlineBanner.style.display = 'none';
      if (pausedBanner) pausedBanner.style.display = 'none';
      if (srcBadge) {
        srcBadge.textContent = '🎮 VIRTUAL SIM';
        srcBadge.style.color = 'var(--accent-cyan)';
        srcBadge.style.background = 'rgba(0, 210, 255, 0.15)';
      }
      if (this.sensors && this.sensors.pipCanvas) {
        try {
          this.sensors.renderPip();
          ctx.drawImage(this.sensors.pipCanvas, 0, 0, w, h);
        } catch (e) {
          ctx.fillStyle = '#060a12';
          ctx.fillRect(0, 0, w, h);
        }
      } else {
        ctx.fillStyle = '#060a12';
        ctx.fillRect(0, 0, w, h);
      }
    }

    // 2. Optical Reticle & Pitch Scale
    const tilt = (telem && telem.tilt_angle !== undefined) ? telem.tilt_angle : (this.robot ? this.robot.currentTiltDeg : 90);
    const pitchOffset = ((tilt - 90) / 45) * (h * 0.22);

    // Center pitch line
    ctx.strokeStyle = 'rgba(0, 210, 255, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(w * 0.35, h * 0.5 - pitchOffset);
    ctx.lineTo(w * 0.65, h * 0.5 - pitchOffset);
    ctx.stroke();

    // Corner brackets
    const bLen = 22;
    ctx.strokeStyle = 'rgba(0, 210, 255, 0.55)';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(14, 14 + bLen); ctx.lineTo(14, 14); ctx.lineTo(14 + bLen, 14); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(w - 14 - bLen, 14); ctx.lineTo(w - 14, 14); ctx.lineTo(w - 14, 14 + bLen); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(14, h - 14 - bLen); ctx.lineTo(14, h - 14); ctx.lineTo(14 + bLen, h - 14); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(w - 14 - bLen, h - 14); ctx.lineTo(w - 14, h - 14); ctx.lineTo(w - 14, h - 14 - bLen); ctx.stroke();

    // 3. Update HUD Stamps & Target Lock Overlays
    const pitchEl = document.getElementById('dash-hud-pitch');
    const irEl = document.getElementById('dash-hud-ir');
    const standoffEl = document.getElementById('dash-hud-standoff');
    const confEl = document.getElementById('dash-hud-conf');
    const statusLineEl = document.getElementById('dash-hud-status-line');
    const badgeEl = document.getElementById('vision-state-badge');
    const lockPill = document.getElementById('dash-cam-lock-pill');
    const crosshairEl = document.getElementById('dash-vision-crosshair');
    const bboxEl = document.getElementById('dash-vision-bbox');
    const confTagEl = document.getElementById('dash-vision-bbox-conf');

    const camTarget = this.latestCameraStatus ? this.latestCameraStatus.target : null;
    // Physical LM393 Optical IR sensor from ESP32:
    const irTriggered = telem ? !!telem.flame_detected : false;
    // Optical vision flame lock (confirmed by vision model / simulation target):
    const visualFlameLocked = !!(this.latestCameraStatus && this.latestCameraStatus.flame_detected && camTarget) ||
                             !!(this.realVisionTarget && this.realVisionTarget.isConfirmed);

    const standoffM = telem ? (telem.dist_front / 100).toFixed(2) : '--';

    if (pitchEl) pitchEl.textContent = `${Math.round(tilt)}°`;
    if (irEl) {
      irEl.textContent = irTriggered ? 'DETECTED' : 'CLEAR';
      irEl.style.color = irTriggered ? 'var(--accent-red)' : 'var(--accent-green)';
    }
    if (standoffEl) standoffEl.textContent = standoffM !== '--' ? `${standoffM} m` : '-- m';
    if (confEl) {
      const confVal = (camTarget && visualFlameLocked) ? Math.round(camTarget.confidence * 100) : 0;
      confEl.textContent = `${confVal}%`;
    }

    if (visualFlameLocked) {
      if (badgeEl) {
        badgeEl.textContent = '🔥 FLAME LOCK';
        badgeEl.style.background = 'rgba(255, 51, 75, 0.2)';
        badgeEl.style.color = 'var(--accent-red)';
      }
      if (lockPill) {
        lockPill.textContent = 'TARGET LOCKED';
        lockPill.style.color = 'var(--accent-red)';
      }
      if (statusLineEl) {
        statusLineEl.textContent = 'OPTICAL TARGET LOCKED [FIRE SUPPRESSION READY]';
        statusLineEl.style.color = 'var(--accent-red)';
      }
      if (crosshairEl) crosshairEl.classList.add('locked');

      if (bboxEl) {
        bboxEl.style.display = 'block';
        if (camTarget && camTarget.bbox) {
          const [bx, by, bw, bh] = camTarget.bbox;
          bboxEl.style.left = `${(bx / 640) * 100}%`;
          bboxEl.style.top = `${(by / 360) * 100}%`;
          bboxEl.style.width = `${(bw / 640) * 100}%`;
          bboxEl.style.height = `${(bh / 360) * 100}%`;
          if (confTagEl) confTagEl.textContent = `${Math.round(camTarget.confidence * 100)}%`;
        } else {
          const boxW = Math.max(90, Math.min(180, (w * 0.28)));
          const boxH = Math.max(100, Math.min(210, (h * 0.44)));
          const boxL = (w - boxW) / 2;
          const boxT = Math.max(10, Math.min(h - boxH - 10, (h - boxH) / 2 - pitchOffset * 0.6));
          bboxEl.style.left = `${(boxL / w) * 100}%`;
          bboxEl.style.top = `${(boxT / h) * 100}%`;
          bboxEl.style.width = `${(boxW / w) * 100}%`;
          bboxEl.style.height = `${(boxH / h) * 100}%`;
          if (confTagEl) confTagEl.textContent = '100%';
        }
      }
    } else {
      if (badgeEl) {
        badgeEl.textContent = 'PATROL SCAN';
        badgeEl.style.background = 'rgba(0, 210, 255, 0.15)';
        badgeEl.style.color = 'var(--accent-cyan)';
      }
      if (lockPill) {
        lockPill.textContent = 'SEARCHING';
        lockPill.style.color = 'var(--accent-yellow)';
      }
      if (statusLineEl) {
        if (!this.cameraStreamEnabled) {
          statusLineEl.textContent = 'AI VISION STREAM: PAUSED (BANDWIDTH SAVING MODE)';
          statusLineEl.style.color = 'var(--accent-yellow)';
        } else {
          statusLineEl.textContent = 'AI VISION SENSOR: OPTICAL SCANNING SECTOR';
          statusLineEl.style.color = 'var(--accent-cyan)';
        }
      }
      if (crosshairEl) crosshairEl.classList.remove('locked');
      if (bboxEl) bboxEl.style.display = 'none';
    }
  }

  /**
   * Processes real-time detection results returned from BANTAY-SUNOG Python AI model.
   */
  handleInferenceResult(res) {
    this.aiInferenceResult = res;

    if (res.best_target) {
      // Calculate normalized bounding box area (w*h / W*H)
      let bboxArea = 0;
      if (res.best_target.bbox && res.best_target.frame_dims) {
        const frameArea = (res.best_target.frame_dims[0] || 640) * (res.best_target.frame_dims[1] || 480);
        const w = res.best_target.bbox[2] || 0;
        const h = res.best_target.bbox[3] || 0;
        bboxArea = (w * h) / frameArea;
      }

      this.recentBboxAreas.push(bboxArea);
      if (this.recentBboxAreas.length > 5) this.recentBboxAreas.shift();
      const avgBboxArea = this.recentBboxAreas.reduce((a, b) => a + b, 0) / this.recentBboxAreas.length;

      // Estimate distance in cm from bounding box if missing or 0
      let estimatedDistCm = res.best_target.distanceCm;
      if (!estimatedDistCm || estimatedDistCm <= 0) {
        const currentTelem = this.sensors ? this.sensors.getTelemetry() : null;
        if (currentTelem && currentTelem.dist_front && currentTelem.dist_front < 280) {
          estimatedDistCm = Math.round(currentTelem.dist_front);
        } else if (avgBboxArea > 0.001) {
          // Empirical pinhole optical formula: d ~ k / sqrt(area)
          estimatedDistCm = Math.round(45.0 / Math.sqrt(avgBboxArea));
        }
      }

      this.realVisionTarget = {
        confidence: res.best_target.confidence,
        x: res.best_target.x,
        y: res.best_target.y,
        bbox: res.best_target.bbox,
        frame_dims: res.best_target.frame_dims,
        bbox_area: avgBboxArea,
        distanceCm: estimatedDistCm,
        isConfirmed: (res.state === 'FIRE_CONFIRMED'),
        backend: res.backend,
        inferenceMs: res.inference_ms
      };
    } else {
      this.recentBboxAreas = [];
      this.realVisionTarget = null;
    }

    // Update PIP header with live AI metrics
    const pipHeader = document.querySelector('.pip-header');
    if (pipHeader) {
      if (res.state === 'FIRE_CONFIRMED') {
        pipHeader.innerHTML = `<span>🔥 FIRE CONFIRMED</span><span style="color: var(--accent-orange);">${res.inference_ms}ms (${res.backend})</span>`;
      } else if (res.state === 'FIRE_CANDIDATE') {
        pipHeader.innerHTML = `<span>⚠️ CANDIDATE</span><span style="color: var(--accent-yellow);">${res.inference_ms}ms</span>`;
      } else {
        pipHeader.innerHTML = `<span>📷 VIRTUAL WEBCAM</span><span style="color: var(--accent-cyan);">${res.inference_ms}ms (AI ACTIVE)</span>`;
      }
    }
  }

  /**
   * Streams virtual camera frames to the Python detection model (~10 FPS).
   */
  sendCameraFrameForInference(dt) {
    if (!this.wsConnected || !this.socket || this.socket.readyState !== WebSocket.OPEN) return;

    // OPTIMIZATION: In hardware testing or when physical hardware is connected,
    // the Raspberry Pi USB webcam handles real-time video stream.
    // Skip virtual canvas GPU readbacks (toDataURL) to eliminate main-thread stutter.
    if (this.physicalHardwareConnected || this.syncMode === 'hw2sim' || this.currentTab !== 'simulation') return;

    this.frameStreamTimer = (this.frameStreamTimer || 0) + dt;
    if (this.frameStreamTimer >= 0.15) { // ~6.6 FPS for simulation
      this.frameStreamTimer = 0;
      try {
        const frameData = this.sensors.pipCanvas.toDataURL('image/jpeg', 0.5);
        this.socket.send(JSON.stringify({
          type: 'FRAME_INFERENCE_REQUEST',
          image: frameData,
          timestamp: Date.now()
        }));
      } catch (e) {}
    }
  }

  /**
   * Send simulated or teleop telemetry out to ESP32 / Pi bridge.
   */
  broadcastTelemetry(telem) {
    if (this.wsConnected && this.socket && this.socket.readyState === WebSocket.OPEN) {
      if ((this.syncMode === 'hw2sim' || this.physicalHardwareConnected) && this.activeKeys.size === 0 && !this._wasTeleopActive) {
        // In HW2SIM mode with no teleop keys held, physical hardware is the primary source of truth.
        // Do not broadcast virtual telemetry back to avoid fighting physical motors and flooding WebSocket.
        return;
      }
      telem.sync_mode = this.syncMode;
      telem.robot_state = this.robotState;
      this.socket.send(JSON.stringify(telem));
    }
  }

  /**
   * Main logic update: runs teleop or autonomous SIL state machine.
   */
  update(dt) {
    const telem = (this.lastPhysicalTelem && this.physicalHardwareConnected)
      ? this.lastPhysicalTelem
      : this.sensors.getTelemetry();

    // Stream Virtual Camera to Python Detection Model
    this.sendCameraFrameForInference(dt);

    // 1. Update 2D Radar Projection Mapping & Predict Avoidance Trajectory
    this.updateRadarMap(telem);

    // 2. Navigation Policies
    if (this.syncMode === 'teleop') {
      this.handleTeleopControls();
    } else if (this.syncMode === 'neural') {
      this.runNeuralSilNavigation(dt, telem);
    } else if (this.syncMode === 'sil') {
      this.runAutonomousSilFsm(dt, telem);
    } else if (this.syncMode === 'sim2hw') {
      if (this.sim2hwPolicy === 'neural') {
        this.runNeuralSilNavigation(dt, telem);
      } else if (this.sim2hwPolicy === 'sil') {
        this.runAutonomousSilFsm(dt, telem);
      } else {
        this.handleTeleopControls();
      }
    } else if (this.syncMode === 'hw2sim') {
      // In HW2SIM mode, physical ESP32 drives the virtual twin.
      // If user holds teleop keys, send commands and track when released:
      if (this.activeKeys.size > 0) {
        this._wasTeleopActive = true;
        this.handleTeleopControls();
      } else if (this._wasTeleopActive) {
        this._wasTeleopActive = false;
        this.handleTeleopControls();
      }
    }

    // 3. Visualization, Cockpit Telemetry HUD & Animations
    this.updateCockpitAnimations(dt, telem);

    // Throttle DOM HUD updates to 10 Hz (every 100ms) to eliminate layout thrashing
    this.hudUpdateTimer = (this.hudUpdateTimer || 0) + dt;
    if (this.hudUpdateTimer >= 0.1) {
      this.hudUpdateTimer = 0;
      this.updateCockpitHud(dt, telem);
    }

    // Static Robot 3D Inspector Render Loop
    if (this.currentTab === 'telemetry') {
      if (this.staticRenderer && this.staticScene && this.staticCamera) {
        if (this.staticControls) this.staticControls.update();
        if (this.staticRobot) {
          this.updateStaticInspection(dt, telem);
        }
        this.staticRenderer.render(this.staticScene, this.staticCamera);
      }
    }

    // 4. Update Modals if visible
    const modalSchematic = document.getElementById('modal-schematic-slam');
    if (modalSchematic && modalSchematic.style.display !== 'none') {
      this.drawTacticalMiniMap();
    }
    const modalSystem = document.getElementById('modal-system-vision');
    if (modalSystem && modalSystem.style.display !== 'none') {
      this.updateDashboardCamera(dt, telem);
    }

    // 5. Prediction Path & Telemetry Broadcast (only needed in simulation tab)
    if (this.currentTab === 'simulation') {
      this.computePredictionPath(telem);
      this.updateHud(telem);
    }
    this.broadcastTelemetry(telem);
  }

  updateRadarMap(telem) {
    const modalSchematic = document.getElementById('modal-schematic-slam');
    const isModalOpen = modalSchematic && modalSchematic.style.display !== 'none';
    if (!isModalOpen && this.currentTab !== 'simulation') {
      return;
    }

    if (!this.mapper && typeof UltrasonicMapper !== 'undefined') {
      this.mapper = new UltrasonicMapper('dashboard-map-canvas');
    }
    if (this.mapper) {
      const target = this.realVisionTarget || telem.target;
      const hasFire = !!(telem.flame_detected || (target && target.confidence > 0.4));

      this.latestAvoidance = this.mapper.update({
        robotPos: this.robot.position,
        robotYaw: this.robot.yaw,
        distF: telem.dist_front,
        distL: telem.dist_left,
        distR: telem.dist_right,
        hasFire: hasFire,
        target: target,
        goalPos: null,
        isSpraying: !!this.robot.solenoidActive,
        robotState: this.robotState
      });
    }
  }

  handleTeleopControls() {
    let left = 0;
    let right = 0;
    const speed = 160;
    const pivot = 130;

    if (this.activeKeys.has('KeyW')) {
      left += speed;
      right += speed;
    }
    if (this.activeKeys.has('KeyS')) {
      left -= speed;
      right -= speed;
    }
    if (this.activeKeys.has('KeyA')) {
      left -= pivot;
      right += pivot;
    }
    if (this.activeKeys.has('KeyD')) {
      left += pivot;
      right -= pivot;
    }

    this.robot.setMotorPwm(left, right);

    // Tilt controls with smooth rate limiting
    if (this.activeKeys.has('KeyU')) {
      this.robot.setTiltAngle(Math.min(135, this.robot.tiltAngleDeg + 1.2));
    }
    if (this.activeKeys.has('KeyJ')) {
      this.robot.setTiltAngle(Math.max(45, this.robot.tiltAngleDeg - 1.2));
    }
    if (this.activeKeys.has('KeyH')) {
      this.robot.setTiltAngle(90);
    }

    // Solenoid spray
    this.robot.solenoidActive = this.activeKeys.has('KeyF');
    this.robotState = this.robot.solenoidActive ? 'EXTINGUISHING' : (left || right ? 'MANUAL_TEST' : 'IDLE');
  }

  /**
   * Neural Local Navigation Policy (TinyML Sensor Policy)
   * Evaluates MLP local navigation model on continuous 7-input sensor space
   * for smooth obstacle avoidance, room sweep, and fire interception.
   */
  runNeuralSilNavigation(dt, telem) {
    if (!this.navModel && typeof NavModelRunner !== 'undefined') {
      this.navModel = new NavModelRunner();
    }
    if (!this.navModel) return;

    this.stateTimer += dt;
    const target = this.realVisionTarget || telem.target;
    const hasFire = !!(telem.flame_detected || (target && target.confidence > 0.4));

    // Convert cm to meters
    const distF = (telem.dist_front || 300.0) / 100.0;
    const distL = (telem.dist_left || 300.0) / 100.0;
    const distR = (telem.dist_right || 300.0) / 100.0;

    let targetRelYaw = 0.0;
    let targetDist = 5.0;

    if (hasFire && target) {
      // In camera normalized space (x in [0, 1], center is 0.5)
      // Camera FOV ~ 65 deg (1.13 rad), errX in [-0.5, 0.5] -> yaw error in [-0.56, +0.56] rad
      targetRelYaw = (target.x - 0.50) * 1.13;
      targetDist = (target.distanceCm && target.distanceCm > 0) ? (target.distanceCm / 100.0) : distF;

      // Turret vertical tilt servo centering
      const errY = target.y - 0.50;
      if (Math.abs(errY) > 0.04) {
        const tiltStep = errY > 0 ? -0.8 : 0.8;
        this.robot.setTiltAngle(this.robot.tiltAngleDeg + tiltStep);
      }
    } else {
      // Sweep tilt servo when searching
      this.turretSweepTimer += dt;
      const sweepAngle = 90.0 + Math.sin(this.turretSweepTimer * 1.5) * 20.0;
      this.robot.setTiltAngle(sweepAngle);
    }

    const headingRate = this.robot.currentAngularSpeed || 0.0;

    // Check standoff suppression zone (45 - 55 cm) with multi-signal proximity:
    // Standoff requires:
    // 1. Physical ultrasonic proximity: front ultrasonic distF <= 0.55m
    // OR 2. Close physical distance (distF <= 0.75m) coupled with optical confirmation (targetDist <= 0.55m or avgArea >= 0.18)
    const avgArea = (target && target.bbox_area !== undefined) ? target.bbox_area : 0;
    const isAtStandoffDistance = (distF <= 0.55) || (distF <= 0.75 && (targetDist <= 0.55 || avgArea >= 0.18));

    if (hasFire && isAtStandoffDistance) {
      this.robotState = 'EXTINGUISHING';
      this.robot.setMotorPwm(0, 0);
      this.robot.solenoidActive = true;

      if (this.stateTimer >= 2.0 && (!telem.flame_detected || this.stateTimer >= 4.0)) {
        this.robot.solenoidActive = false;
        this.robotState = 'SEARCHING';
        this.scanPhase = 'SWEEP';
        this.phaseTimer = 0;
        this.stateTimer = 0;
      }
    } else if (hasFire) {
      // Direct Fire Approach Mode
      this.robot.solenoidActive = false;
      this.robotState = 'APPROACHING';

      // 1. Stuck / Stall Detection
      this.posCheckTimer += dt;
      if (this.posCheckTimer >= 0.25) {
        this.posCheckTimer = 0;
        const dx = this.robot.position.x - this.prevPosX;
        const dz = this.robot.position.z - this.prevPosZ;
        const moved = Math.hypot(dx, dz);

        if (moved < 0.005) {
          this.stuckTimer += 0.25;
        } else {
          this.stuckTimer = 0;
        }
        this.prevPosX = this.robot.position.x;
        this.prevPosZ = this.robot.position.z;
      }

      const avoidance = this.latestAvoidance || (this.mapper ? this.mapper.findClearAvoidancePath(this.robot.position, this.robot.yaw, telem.dist_front, telem.dist_left, telem.dist_right, target) : null);

      if (avoidance && (avoidance.isObstacleAhead || avoidance.isPathLatched)) {
        targetRelYaw = avoidance.clearAngle;
      }

      // 2. Forward pass through Neural Local Navigation Model
      let { leftPwm, rightPwm } = this.navModel.step(
        distF,
        distL,
        distR,
        targetRelYaw,
        targetDist,
        hasFire,
        headingRate
      );

      // Deadband compensation & friction overcoming
      const overcomeFriction = (pwm) => {
        if (Math.abs(pwm) < 15) return 0;
        const sign = Math.sign(pwm);
        const mag = Math.min(255, Math.max(95, Math.round(Math.abs(pwm) * 1.5 + 30)));
        return sign * mag;
      };

      leftPwm = overcomeFriction(leftPwm);
      rightPwm = overcomeFriction(rightPwm);

      // Priority obstacle avoidance along bypass trajectory
      if (avoidance && (avoidance.isObstacleAhead || avoidance.isPathLatched)) {
        const rec = avoidance.recommendedPwm;
        leftPwm = rec.left;
        rightPwm = rec.right;
      } else if (avoidance && avoidance.recommendedPwm) {
        const rec = avoidance.recommendedPwm;
        leftPwm = Math.round(leftPwm * 0.40 + rec.left * 0.60);
        rightPwm = Math.round(rightPwm * 0.40 + rec.right * 0.60);
      }

      // Force recovery burst if stalled in front of an obstacle for > 0.35s
      if (this.stuckTimer >= 0.35) {
        this.stuckTimer = 0;
        const turnRight = (avoidance && avoidance.clearAngle > 0) || (distR >= distL);
        leftPwm = turnRight ? 165 : -35;
        rightPwm = turnRight ? -35 : 165;
      }

      this.robot.setMotorPwm(leftPwm, rightPwm);

    } else {
      // 100% Ego-Centric Sensor-Driven Boustrophedon Zigzag Room Sweep + Wall vs Obstacle Classifier
      this.robot.solenoidActive = false;
      this.robotState = 'SEARCHING';
      this.phaseTimer += dt;

      // Stuck detection
      this.posCheckTimer += dt;
      if (this.posCheckTimer >= 0.25) {
        this.posCheckTimer = 0;
        const dx = this.robot.position.x - this.prevPosX;
        const dz = this.robot.position.z - this.prevPosZ;
        const moved = Math.hypot(dx, dz);
        if (moved < 0.005) {
          this.stuckTimer += 0.25;
        } else {
          this.stuckTimer = 0;
        }
        this.prevPosX = this.robot.position.x;
        this.prevPosZ = this.robot.position.z;
      }

      const avoidance = this.latestAvoidance;
      const isLooping = avoidance && avoidance.isCirculating;

      if (isLooping) {
        this.robotState = 'LOOP_ESCAPE';
        if (avoidance && avoidance.recommendedPwm) {
          this.robot.setMotorPwm(avoidance.recommendedPwm.left, avoidance.recommendedPwm.right);
        } else {
          this.robot.setMotorPwm(150, 150);
        }
        return;
      }

      const classification = (avoidance && avoidance.classification)
        ? avoidance.classification
        : { type: 'CLEAR', flankClearSide: (distR >= distL ? 'RIGHT' : 'LEFT') };

      // Wall & Dead-End Detection:
      // Uses 10-12 inch collision trigger (~0.30m / 30cm) to guarantee sharp corner & wall standoff
      if (classification.type === 'WALL' && (distF < 0.32 || telem.dist_front < 32.0)) {
        if (this.scanPhase === 'ROOM_EXPLORE' || this.scanPhase === 'SWEEP') {
          this.phaseTimer = 0;
          const isDeadEnd = avoidance && (avoidance.isDeadEnd || (avoidance.frontierGoal && avoidance.frontierGoal.isCurrentRoomExplored));

          if (isDeadEnd) {
            // Dead-End or Room Fully Explored: Execute 180deg U-Turn Backtrack to find undiscovered room!
            this.scanPhase = 'DEADEND_TURN_BACK';
            const turnSign = (distR >= distL) ? 1 : -1;
            this.targetYaw = this._normalizeAngle(this.robot.yaw + turnSign * Math.PI); // Exact 180° turnaround
            this.robot.setMotorPwm(0, 0);
          } else {
            // Uncompleted room: contour turn along clearer flank
            this.scanPhase = 'CONTOUR_TURN';
            let chosenDir = (classification.flankClearSide === 'RIGHT') ? 1 : -1;
            if (avoidance && avoidance.frontierGoal) {
              const dx = avoidance.frontierGoal.x - this.robot.position.x;
              const dz = avoidance.frontierGoal.z - this.robot.position.z;
              const goalBearing = Math.atan2(dx, dz);
              let diff = this._normalizeAngle(goalBearing - this.robot.yaw);
              if (Math.abs(diff) > 0.2) chosenDir = (diff >= 0) ? 1 : -1;
            }
            this.scanDirection = chosenDir;
            this.targetYaw = this._normalizeAngle(this.robot.yaw + this.scanDirection * (Math.PI / 2));
            this.robot.setMotorPwm(0, 0);
          }
        }
      }

      switch (this.scanPhase) {
        case 'ROOM_EXPLORE':
        case 'SWEEP':
          if (avoidance && (avoidance.isObstacleAhead || avoidance.isPathLatched)) {
            // Priority obstacle & wall avoidance along safe standoff trajectory!
            const rec = avoidance.recommendedPwm;
            this.robot.setMotorPwm(rec.left, rec.right);
          } else if (avoidance && avoidance.frontierGoal && Math.abs(avoidance.clearAngle) > 0.15) {
            // Actively steering along predicted path towards room frontier area!
            const rec = avoidance.recommendedPwm;
            this.robot.setMotorPwm(rec.left, rec.right);
          } else {
            // Cruising along room corridor adapting directly to mapped undiscovered frontier
            let targetYawBias = 0.0;
            let targetDistM = 5.0;
            if (avoidance && avoidance.frontierGoal) {
              const dx = avoidance.frontierGoal.x - this.robot.position.x;
              const dz = avoidance.frontierGoal.z - this.robot.position.z;
              const goalBearing = Math.atan2(dx, dz);
              targetYawBias = this._normalizeAngle(goalBearing - this.robot.yaw);
              targetDistM = Math.hypot(dx, dz);
            } else if (avoidance) {
              targetYawBias = avoidance.clearAngle;
            }

            let { leftPwm, rightPwm } = this.navModel.step(
              distF,
              distL,
              distR,
              targetYawBias,
              targetDistM,
              false,
              headingRate
            );
            leftPwm = Math.round(leftPwm * 0.45 + 140 * 0.55);
            rightPwm = Math.round(rightPwm * 0.45 + 140 * 0.55);
            this.robot.setMotorPwm(leftPwm, rightPwm);
          }
          break;

        case 'DEADEND_TURN_BACK': {
          // Intentional 180deg U-Turn: Turn back away from dead-end wall toward exit doorway
          const yawErr = this._normalizeAngle(this.targetYaw - this.robot.yaw);
          if (Math.abs(yawErr) < this.turnTolerance || this.phaseTimer > 2.5) {
            // Turnaround complete! Facing exit corridor / doorway -> transit to new room!
            this.scanPhase = 'ROOM_TRANSIT';
            this.phaseTimer = 0;
            this.robot.setMotorPwm(140, 140);
          } else {
            const speed = 155;
            if (yawErr > 0) {
              this.robot.setMotorPwm(speed, -speed);
            } else {
              this.robot.setMotorPwm(-speed, speed);
            }
          }
          break;
        }

        case 'CONTOUR_TURN': {
          const yawErr = this._normalizeAngle(this.targetYaw - this.robot.yaw);
          if (Math.abs(yawErr) < this.turnTolerance || distF > 0.45 || this.phaseTimer > 2.2) {
            this.scanPhase = 'ROOM_EXPLORE';
            this.phaseTimer = 0;
            this.robot.setMotorPwm(140, 140);
          } else {
            const speed = 145;
            if (yawErr > 0) {
              this.robot.setMotorPwm(speed, -speed);
            } else {
              this.robot.setMotorPwm(-speed, speed);
            }
          }
          break;
        }

        case 'ROOM_TRANSIT': {
          // Transiting through doorway into undiscovered room
          if (avoidance && (avoidance.isObstacleAhead || avoidance.isPathLatched)) {
            const rec = avoidance.recommendedPwm;
            this.robot.setMotorPwm(rec.left, rec.right);
          } else if (avoidance && avoidance.frontierGoal) {
            const rec = avoidance.recommendedPwm;
            this.robot.setMotorPwm(rec.left, rec.right);

            // Reached new room with fresh local frontiers!
            if (!avoidance.frontierGoal.isCurrentRoomExplored && avoidance.frontierGoal.dist < 2.2) {
              this.scanPhase = 'ROOM_EXPLORE';
              this.phaseTimer = 0;
            }
          } else {
            this.robot.setMotorPwm(140, 140);
          }

          if (this.phaseTimer > 4.5) {
            this.scanPhase = 'ROOM_EXPLORE';
            this.phaseTimer = 0;
          }
          break;
        }
      }

      // Stuck recovery guard if stalled in any phase
      if (this.stuckTimer >= 0.40) {
        this.stuckTimer = 0;
        this.scanPhase = 'DEADEND_TURN_BACK';
        this.phaseTimer = 0;
        this.targetYaw = this._normalizeAngle(this.robot.yaw + Math.PI);
        this.robot.setMotorPwm(0, 0);
      }
    }
  }

  /**
   * Emulates the physical ESP32 Autonomous Firefighting FSM (v2 — IMPROVED):
   *
   * SEARCHING (Zigzag Lane Sweep with yaw-based turns)
   *   -> ALIGNING -> APPROACHING -> EXTINGUISHING -> COOLDOWN
   *
   * Multi-phase OBSTACLE_AVOID with escalating recovery:
   *   BACKOUT -> PIVOT -> WALL_FOLLOW -> ESCAPE (random large turn)
   *
   * Features:
   *   - Yaw-delta precise turns (no hardcoded timers for rotation)
   *   - Stuck detection with automatic recovery
   *   - Absolute timeout on all avoidance phases
   *   - Side-proximity only triggers avoidance when driving forward
   *   - Relaxed clearance thresholds so robot doesn't loop
   */
  runAutonomousSilFsm(dt, telem) {
    this.stateTimer += dt;
    this.phaseTimer += dt;

    const target = this.realVisionTarget || telem.target;
    const distF = telem.dist_front;
    const distL = telem.dist_left;
    const distR = telem.dist_right;
    const robotYaw = this.robot.yaw;

    // -------------------------------------------------------------------------
    // 0. Stuck Detection (works across all states except EXTINGUISHING/COOLDOWN/TASK_COMPLETE)
    // -------------------------------------------------------------------------
    const isSuppression = (
      this.robotState === 'EXTINGUISHING' ||
      this.robotState === 'COOLDOWN' ||
      this.robotState === 'TASK_COMPLETE'
    );

    if (!isSuppression) {
      this.posCheckTimer += dt;
      if (this.posCheckTimer >= 0.25) {
        this.posCheckTimer = 0;
        const dx = this.robot.position.x - this.prevPosX;
        const dz = this.robot.position.z - this.prevPosZ;
        const moved = Math.hypot(dx, dz);

        if (moved < 0.005) {
          // Robot barely moved in 0.25s
          this.stuckTimer += 0.25;
        } else {
          this.stuckTimer = 0;
        }

        this.prevPosX = this.robot.position.x;
        this.prevPosZ = this.robot.position.z;
      }

      // If stuck too long, force an escape maneuver
      if (this.stuckTimer >= this.stuckThreshold && this.robotState !== 'OBSTACLE_AVOID') {
        this.robotState = 'OBSTACLE_AVOID';
        this.stateTimer = 0;
        this.avoidPhase = 'ESCAPE';
        this.avoidTimer = 0.6;
        this.avoidMaxTimer = 0;
        this.avoidAttempts++;
        this.stuckTimer = 0;
        // Pick a random large turn direction
        this.avoidTurnLeft = Math.random() > 0.5;
      } else if (this.stuckTimer >= this.stuckThreshold && this.robotState === 'OBSTACLE_AVOID') {
        // Already avoiding but still stuck — force phase escalation
        this.stuckTimer = 0;
        this.avoidPhase = 'ESCAPE';
        this.avoidTimer = 0.8 + Math.random() * 0.5;
        this.avoidTurnLeft = !this.avoidTurnLeft; // try opposite direction
        this.avoidAttempts++;
      }
    }

    // -------------------------------------------------------------------------
    // 1. High-Priority Obstacle Avoidance Trigger
    // -------------------------------------------------------------------------
    if (!isSuppression && this.robotState !== 'OBSTACLE_AVOID') {
      const isTargetingFire = (this.robotState === 'APPROACHING' || this.robotState === 'ALIGNING') && target;

      let frontTrigger = false;
      let sideTrigger = false;

      if (!isTargetingFire) {
        // Standard cruising obstacle trigger
        frontTrigger = (distF < 26.0);
        const isMovingForward = (this.robot.leftPwm > 50 && this.robot.rightPwm > 50);
        sideTrigger = isMovingForward && (distL < 12.0 || distR < 12.0);
      } else {
        // While approaching/aligning with fire: front sensor measures distance to fire.
        // Only trigger avoidance for tight side corridor pinches (< 10cm)
        const isMovingForward = (this.robot.leftPwm > 50 && this.robot.rightPwm > 50);
        sideTrigger = isMovingForward && (distL < 10.0 || distR < 10.0);
      }

      if (frontTrigger || sideTrigger) {
        this.robotState = 'OBSTACLE_AVOID';
        this.stateTimer = 0;
        this.avoidMaxTimer = 0;
        this.robot.solenoidActive = false;

        if (distF < 18.0) {
          // Very close — back out first
          this.avoidPhase = 'BACKOUT';
          this.avoidTimer = 0.50;
        } else {
          // Moderate distance — pivot along the predicted clear angle from mapping!
          this.avoidPhase = 'PIVOT';
          this.avoidTimer = 0;
          const avoidance = this.latestAvoidance;
          let turnAngle = (avoidance && avoidance.isObstacleAhead)
            ? avoidance.clearAngle
            : ((distL >= distR ? -1 : 1) * (Math.PI / 2));
          this.targetYaw = this._normalizeAngle(robotYaw + turnAngle);
          this.avoidTurnLeft = (turnAngle < 0);
        }
      }
    }

    // -------------------------------------------------------------------------
    // 2. FSM Execution
    // -------------------------------------------------------------------------
    switch (this.robotState) {
      case 'OBSTACLE_AVOID':
        this.robot.solenoidActive = false;
        this.avoidMaxTimer += dt;

        // Absolute timeout: if avoidance takes > 5s, force escape
        if (this.avoidMaxTimer > 5.0 && this.avoidPhase !== 'ESCAPE') {
          this.avoidPhase = 'ESCAPE';
          this.avoidTimer = 0.7;
          this.avoidTurnLeft = !this.avoidTurnLeft;
          this.avoidAttempts++;
        }
        // Ultra-timeout: if > 8s total in avoidance, just resume scanning
        if (this.avoidMaxTimer > 8.0) {
          this.robotState = 'SEARCHING';
          this.scanPhase = 'SWEEP';
          this.phaseTimer = 0;
          this.avoidPhase = 'NONE';
          this.avoidAttempts = 0;
          this.stuckTimer = 0;
          break;
        }

        switch (this.avoidPhase) {
          case 'BACKOUT':
            // Phase 1: Reverse out
            this.robot.setMotorPwm(-140, -140);
            this.avoidTimer -= dt;
            if (this.avoidTimer <= 0) {
              // Transition to PIVOT — set a target yaw
              this.avoidPhase = 'PIVOT';
              this.avoidTimer = 0;
              const turnAngle = (Math.PI / 2) + (Math.random() * 0.4 - 0.2);
              if (distL >= distR) {
                this.targetYaw = robotYaw - turnAngle;
                this.avoidTurnLeft = true;
              } else {
                this.targetYaw = robotYaw + turnAngle;
                this.avoidTurnLeft = false;
              }
            }
            break;

          case 'PIVOT': {
            // Phase 2: Yaw-based pivot toward target heading
            const yawErr = this._normalizeAngle(this.targetYaw - robotYaw);
            if (Math.abs(yawErr) < this.turnTolerance) {
              // Turn complete — check if path is clear
              if (distF > 35.0) {
                // Clear! Resume scanning
                this.robotState = 'SEARCHING';
                this.scanPhase = 'SWEEP';
                this.phaseTimer = 0;
                this.avoidPhase = 'NONE';
                this.avoidAttempts = 0;
              } else {
                // Still blocked ahead — escalate to wall follow
                this.avoidPhase = 'WALL_FOLLOW';
                this.avoidTimer = 2.0; // follow for up to 2s
              }
            } else {
              // Pivot in the direction of yaw error
              const speed = 145;
              if (yawErr > 0) {
                this.robot.setMotorPwm(speed, -speed); // turn right (+yaw)
              } else {
                this.robot.setMotorPwm(-speed, speed); // turn left (-yaw)
              }
            }
            break;
          }

          case 'WALL_FOLLOW':
            // Phase 3: Drive forward while wall-following (curved path away from obstacle)
            this.avoidTimer -= dt;
            if (distF < 20.0) {
              // Front blocked again while wall-following — pivot more
              this.avoidPhase = 'PIVOT';
              const turnAngle = (Math.PI / 3) + Math.random() * 0.3;
              if (distL >= distR) {
                this.targetYaw = robotYaw - turnAngle;
              } else {
                this.targetYaw = robotYaw + turnAngle;
              }
              break;
            }
            if (this.avoidTimer <= 0 || distF > 60.0) {
              // Wall-follow done — resume scanning
              this.robotState = 'SEARCHING';
              this.scanPhase = 'SWEEP';
              this.phaseTimer = 0;
              this.avoidPhase = 'NONE';
              this.avoidAttempts = 0;
              break;
            }
            // Drive forward with slight turn away from closer side
            if (distL < distR) {
              this.robot.setMotorPwm(140, 110); // curve right
            } else {
              this.robot.setMotorPwm(110, 140); // curve left
            }
            break;

          case 'ESCAPE':
            // Phase 4: Emergency — large reverse + random big turn
            this.avoidTimer -= dt;
            if (this.avoidTimer > 0.35) {
              // First half: reverse
              this.robot.setMotorPwm(-155, -155);
            } else if (this.avoidTimer > 0) {
              // Second half: aggressive pivot
              const speed = 160;
              if (this.avoidTurnLeft) {
                this.robot.setMotorPwm(-speed, speed);
              } else {
                this.robot.setMotorPwm(speed, -speed);
              }
            } else {
              // Escape done — check clearance
              if (distF > 30.0) {
                this.robotState = 'SEARCHING';
                this.scanPhase = 'SWEEP';
                this.phaseTimer = 0;
                this.avoidPhase = 'NONE';
                this.avoidAttempts = 0;
              } else {
                // Still blocked — try another escape in opposite direction
                this.avoidPhase = 'ESCAPE';
                this.avoidTimer = 0.9;
                this.avoidTurnLeft = !this.avoidTurnLeft;
              }
            }
            break;
        }
        break;

      case 'SEARCHING':
      case 'IDLE':
        this.robot.solenoidActive = false;

        // Active Turret Vertical Scanning (sweep smoothly between 76deg and 104deg)
        this.turretSweepTimer += dt * 1.8;
        const tiltAngle = 90.0 + Math.sin(this.turretSweepTimer) * 14.0;
        this.robot.setTiltAngle(tiltAngle);

        // Immediate fire target detection check
        if (target && target.confidence > 0.65) {
          this.robotState = 'ALIGNING';
          this.stateTimer = 0;
          this.robot.setMotorPwm(0, 0);
          break;
        }

        // --- Structured Zigzag Scanning Pattern with Yaw-Based Turns ---
        switch (this.scanPhase) {
          case 'SWEEP':
            // Drive forward along current scan lane
            this.robot.setMotorPwm(140, 140);

            // Reached lane end / approaching perimeter boundary
            if (distF < 40.0 || this.phaseTimer > 5.0) {
              this.scanPhase = 'TURN_90_OUT';
              this.phaseTimer = 0;
              // Set target yaw for a precise 90deg turn
              this.targetYaw = robotYaw + this.scanDirection * (Math.PI / 2);
              this.robot.setMotorPwm(0, 0);
            }
            break;

          case 'TURN_90_OUT': {
            // Yaw-based 90deg pivot towards next lane
            const yawErr = this._normalizeAngle(this.targetYaw - robotYaw);
            if (Math.abs(yawErr) < this.turnTolerance) {
              // Turn complete — shift lane
              this.scanPhase = 'SHIFT_LANE';
              this.phaseTimer = 0;
            } else {
              const speed = 135;
              if (yawErr > 0) {
                this.robot.setMotorPwm(speed, -speed);
              } else {
                this.robot.setMotorPwm(-speed, speed);
              }
            }
            // Safety: if turn takes too long (>3s), force next phase
            if (this.phaseTimer > 3.0) {
              this.scanPhase = 'SHIFT_LANE';
              this.phaseTimer = 0;
            }
            break;
          }

          case 'SHIFT_LANE':
            // Drive forward by lane spacing (~0.5m)
            this.robot.setMotorPwm(135, 135);

            if (distF < 30.0 || this.phaseTimer >= 0.80) {
              this.scanPhase = 'TURN_90_IN';
              this.phaseTimer = 0;
              // Second 90deg turn to face reverse direction
              this.targetYaw = robotYaw + this.scanDirection * (Math.PI / 2);
              this.robot.setMotorPwm(0, 0);
            }
            break;

          case 'TURN_90_IN': {
            // Yaw-based second 90deg pivot
            const yawErr2 = this._normalizeAngle(this.targetYaw - robotYaw);
            if (Math.abs(yawErr2) < this.turnTolerance) {
              // Turn complete — reverse scan direction and sweep
              this.scanDirection = -this.scanDirection;
              this.scanPhase = 'SWEEP';
              this.phaseTimer = 0;
            } else {
              const speed = 135;
              if (yawErr2 > 0) {
                this.robot.setMotorPwm(speed, -speed);
              } else {
                this.robot.setMotorPwm(-speed, speed);
              }
            }
            // Safety timeout
            if (this.phaseTimer > 3.0) {
              this.scanDirection = -this.scanDirection;
              this.scanPhase = 'SWEEP';
              this.phaseTimer = 0;
            }
            break;
          }
        }
        break;

      case 'ALIGNING':
        this.robot.solenoidActive = false;
        if (!target) {
          if (this.stateTimer > 2.0) {
            this.robotState = 'SEARCHING';
            this.scanPhase = 'SWEEP';
            this.phaseTimer = 0;
          }
          this.robot.setMotorPwm(0, 0);
          break;
        }

        // Visual Servoing: Center normalized flame target (0.50, 0.50)
        const errX = target.x - 0.50;
        const errY = target.y - 0.50;

        let alignL = 0;
        let alignR = 0;
        if (Math.abs(errX) > 0.05) {
          // Proportional turn speed for smoother servoing
          const turnSpeed = Math.min(150, Math.max(90, Math.abs(errX) * 250));
          if (errX > 0) {
            alignL = turnSpeed;
            alignR = -turnSpeed;
          } else {
            alignL = -turnSpeed;
            alignR = turnSpeed;
          }
        }

        if (Math.abs(errY) > 0.04) {
          const tiltStep = errY > 0 ? -0.8 : 0.8;
          this.robot.setTiltAngle(this.robot.tiltAngleDeg + tiltStep);
        }

        this.robot.setMotorPwm(alignL, alignR);

        if (Math.abs(errX) <= 0.05 && Math.abs(errY) <= 0.06) {
          this.robotState = 'APPROACHING';
          this.stateTimer = 0;
        }
        break;

      case 'APPROACHING':
        this.robot.solenoidActive = false;
        if (!target) {
          if (this.stateTimer > 2.0) {
            this.robotState = 'SEARCHING';
            this.scanPhase = 'SWEEP';
            this.phaseTimer = 0;
            this.stateTimer = 0;
          }
          break;
        }

        // Standoff spray distance: stop at 45-55cm (extinguisher spray reaches 1.35m)
        const targetDist = (target.distanceCm && target.distanceCm > 0) ? target.distanceCm : distF;
        const avgArea = (target && target.bbox_area !== undefined) ? target.bbox_area : 0;
        if (targetDist <= 55.0 || distF <= 50.0 || avgArea >= 0.10) {
          this.robot.setMotorPwm(0, 0);
          this.robotState = 'EXTINGUISHING';
          this.stateTimer = 0;
        } else {
          // Centering trim during approach
          const trim = (target.x - 0.50) * 85;
          const speed = 135;
          this.robot.setMotorPwm(speed + trim, speed - trim);
        }
        break;

      case 'EXTINGUISHING':
        this.robot.setMotorPwm(0, 0);
        this.robot.solenoidActive = true;

        // Keep spraying until flame is extinguished (minimum 1.8s, max 3.5s)
        if (this.stateTimer >= 1.8) {
          if (!telem.flame_detected || this.stateTimer >= 3.5) {
            this.robot.solenoidActive = false;
            this.robotState = 'COOLDOWN';
            this.stateTimer = 0;
          }
        }
        break;

      case 'COOLDOWN':
        this.robot.solenoidActive = false;
        this.robot.setMotorPwm(0, 0);
        if (this.stateTimer > 1.6) {
          if (telem.flame_detected) {
            // Flame still burning here — re-align and spray again
            this.robotState = 'ALIGNING';
            this.stateTimer = 0;
          } else {
            // Check if any other active fires exist in the arena
            const activeFires = this.fireSystem.getActiveFires();
            if (activeFires.length > 0) {
              // More fires detected in the building — resume systematic scan
              this.robotState = 'SEARCHING';
              this.scanPhase = 'SWEEP';
              this.phaseTimer = 0;
              this.stateTimer = 0;
            } else {
              // ALL FIRES EXTINGUISHED! Mission Accomplished!
              this.robotState = 'TASK_COMPLETE';
              this.stateTimer = 0;
              this.robot.setMotorPwm(0, 0);
              this.robot.setTiltAngle(90.0);
            }
          }
        }
        break;

      case 'TASK_COMPLETE':
        this.robot.setMotorPwm(0, 0);
        this.robot.solenoidActive = false;
        this.robot.setTiltAngle(90.0);

        // If a new fire is ignited or detected, wake up and extinguish!
        const remainingFires = this.fireSystem.getActiveFires();
        if (remainingFires.length > 0 || (target && target.confidence > 0.65)) {
          this.robotState = 'SEARCHING';
          this.scanPhase = 'SWEEP';
          this.phaseTimer = 0;
          this.stateTimer = 0;
        }
        break;
    }
  }

  /**
   * Normalize angle to [-PI, +PI] range.
   */
  _normalizeAngle(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
  }

  /**
   * Computes 3D projected prediction trajectory in front of the robot.
   */
  computePredictionPath(telem) {
    if (!this.sim.predictionPath) return;

    // 1. Predictive Avoidance Path from Mapping: when obstacle is ahead, path is latched, or committing to bypass corridor!
    const avoidance = this.latestAvoidance;
    if (avoidance && (avoidance.isObstacleAhead || avoidance.isPathLatched || (avoidance.activeCorridor && avoidance.activeCorridor !== 'NONE')) && avoidance.worldPath && avoidance.worldPath.length > 1) {
      const avoid3DPoints = avoidance.worldPath.map(p => new THREE.Vector3(p.x, 0.015, p.z));
      this.sim.predictionPath.update(avoid3DPoints, 'avoid');
      return;
    }

    // 2. Continuous Trajectory: render smooth mapper trajectory towards goal destination
    if (avoidance && avoidance.worldPath && avoidance.worldPath.length > 1) {
      const path3D = avoidance.worldPath.map(p => new THREE.Vector3(p.x, 0.015, p.z));
      this.sim.predictionPath.update(path3D, 'scan');
      return;
    }

    const points = [];
    const robotPos = this.robot.position.clone();
    const yaw = this.robot.yaw;

    if (this.robotState === 'SEARCHING' || this.robotState === 'IDLE') {
      const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw)).normalize();
      // Forward path clamped strictly by physical distance to obstacle/wall so it never penetrates
      const rawDistM = (telem.dist_front / 100.0);
      const safeDistM = Math.max(0.12, Math.min(1.4, rawDistM - 0.20));

      points.push(robotPos.clone());
      const numFwd = 8;
      for (let i = 1; i <= numFwd; i++) {
        const step = (safeDistM / numFwd) * i;
        points.push(robotPos.clone().add(fwd.clone().multiplyScalar(step)));
      }

      this.sim.predictionPath.update(points, 'scan');

    } else if (this.robotState === 'OBSTACLE_AVOID') {
      points.push(robotPos.clone());
      const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw)).normalize();

      if (this.avoidPhase === 'BACKOUT' || this.avoidPhase === 'ESCAPE') {
        // Show reverse path
        for (let i = 1; i <= 8; i++) {
          points.push(robotPos.clone().sub(fwd.clone().multiplyScalar(i * 0.06)));
        }
        // Then show arc indicating upcoming turn
        const lastPt = points[points.length - 1].clone();
        const turnSign = this.avoidTurnLeft ? -1 : 1;
        for (let i = 1; i <= 8; i++) {
          const arcYaw = yaw + turnSign * (i * 0.15);
          const arcDir = new THREE.Vector3(Math.sin(arcYaw), 0, Math.cos(arcYaw)).normalize();
          points.push(lastPt.clone().add(arcDir.multiplyScalar(i * 0.06)));
        }
      } else if (this.avoidPhase === 'WALL_FOLLOW') {
        // Show curved forward path
        const curveBias = (telem.dist_left < telem.dist_right) ? 0.06 : -0.06;
        for (let i = 1; i <= 14; i++) {
          const curveYaw = yaw + curveBias * i;
          const curveDir = new THREE.Vector3(Math.sin(curveYaw), 0, Math.cos(curveYaw)).normalize();
          points.push(robotPos.clone().add(curveDir.multiplyScalar(i * 0.08)));
        }
      } else {
        // PIVOT: show turning arc
        const turnSign = this.avoidTurnLeft ? -1 : 1;
        for (let i = 1; i <= 14; i++) {
          const arcYaw = yaw + turnSign * (i * 0.12);
          const arcDir = new THREE.Vector3(Math.sin(arcYaw), 0, Math.cos(arcYaw)).normalize();
          points.push(robotPos.clone().add(arcDir.multiplyScalar(i * 0.05)));
        }
      }

      this.sim.predictionPath.update(points, 'avoid');

    } else if (this.robotState === 'ALIGNING' || this.robotState === 'APPROACHING') {
      points.push(robotPos.clone());
      const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw)).normalize();

      const fires = this.fireSystem.getActiveFires();
      if (fires.length > 0) {
        let closest = fires[0];
        let minDist = 999;
        fires.forEach(f => {
          const d = robotPos.distanceTo(f.position);
          if (d < minDist) { minDist = d; closest = f; }
        });

        const targetPos = closest.position.clone();
        const steps = 14;
        for (let i = 1; i <= steps; i++) {
          const t = i / steps;
          points.push(robotPos.clone().lerp(targetPos, t));
        }
      } else {
        for (let i = 1; i <= 12; i++) {
          points.push(robotPos.clone().add(fwd.clone().multiplyScalar(i * 0.15)));
        }
      }

      this.sim.predictionPath.update(points, 'target');

    } else {
      this.sim.predictionPath.update(null);
    }
  }

  updateHud(telem) {
    // Top State Badge
    const stateBadge = document.getElementById('hud-state-badge');
    if (stateBadge) {
      if (this.robotState === 'TASK_COMPLETE') {
        stateBadge.textContent = 'MISSION COMPLETED';
      } else {
        stateBadge.textContent = this.robotState.replace('_', ' ');
      }
      stateBadge.className = `state-badge ${this.robotState.toLowerCase()}`;
    }

    // Ultrasonic Radar Bars
    const updateGauge = (id, valCm) => {
      const bar = document.getElementById(`gauge-bar-${id}`);
      const txt = document.getElementById(`gauge-txt-${id}`);
      if (bar && txt) {
        const pct = Math.min(100, Math.max(0, (valCm / 300.0) * 100));
        bar.style.width = `${pct}%`;
        txt.textContent = `${valCm.toFixed(1)} cm`;

        if (valCm < 25.0) {
          bar.style.backgroundColor = 'var(--accent-red)';
        } else if (valCm < 40.0) {
          bar.style.backgroundColor = 'var(--accent-yellow)';
        } else {
          bar.style.backgroundColor = 'var(--accent-green)';
        }
      }
    };

    updateGauge('front', telem.dist_front);
    updateGauge('left', telem.dist_left);
    updateGauge('right', telem.dist_right);

    // Flame sensor indicator
    const flameDot = document.getElementById('flame-indicator-dot');
    const flameTxt = document.getElementById('flame-indicator-txt');
    if (flameDot && flameTxt) {
      if (telem.flame_detected) {
        flameDot.classList.add('active-flame');
        flameTxt.textContent = 'DETECTED';
        flameTxt.style.color = 'var(--accent-orange)';
      } else {
        flameDot.classList.remove('active-flame');
        flameTxt.textContent = 'CLEAR';
        flameTxt.style.color = '#fff';
      }
    }

    // Solenoid spray indicator
    const solDot = document.getElementById('solenoid-indicator-dot');
    const solTxt = document.getElementById('solenoid-indicator-txt');
    if (solDot && solTxt) {
      if (telem.solenoid_active) {
        solDot.classList.add('active-solenoid');
        solTxt.textContent = 'SPRAYING';
        solTxt.style.color = 'var(--accent-cyan)';
      } else {
        solDot.classList.remove('active-solenoid');
        solTxt.textContent = 'OFF';
        solTxt.style.color = '#fff';
      }
    }

    // Motor PWM & Tilt
    const pwmTxt = document.getElementById('hud-pwm-txt');
    if (pwmTxt) pwmTxt.textContent = `L:${telem.left_pwm} | R:${telem.right_pwm}`;

    const tiltTxt = document.getElementById('hud-tilt-txt');
    if (tiltTxt) tiltTxt.textContent = `${telem.tilt_angle}°`;

    // MPU-6050 Attitude in Simulation Tab
    if (document.getElementById('sim-imu-pitch')) {
      document.getElementById('sim-imu-pitch').textContent = (telem.pitch !== undefined) ? `${Number(telem.pitch).toFixed(1)}°` : '0.0°';
    }
    if (document.getElementById('sim-imu-roll')) {
      document.getElementById('sim-imu-roll').textContent = (telem.roll !== undefined) ? `${Number(telem.roll).toFixed(1)}°` : '0.0°';
    }
    if (document.getElementById('sim-imu-yaw')) {
      document.getElementById('sim-imu-yaw').textContent = (telem.yaw !== undefined) ? `${Number(telem.yaw).toFixed(1)}°` : '0.0°';
    }
    if (document.getElementById('sim-imu-gz')) {
      document.getElementById('sim-imu-gz').textContent = (telem.gyro_z !== undefined) ? `${Number(telem.gyro_z).toFixed(1)}°/s` : '0.0°/s';
    }
    if (document.getElementById('sim-imu-az')) {
      document.getElementById('sim-imu-az').textContent = (telem.accel_z !== undefined) ? `${Number(telem.accel_z).toFixed(2)}g` : '1.00g';
    }
    if (document.getElementById('sim-imu-temp')) {
      document.getElementById('sim-imu-temp').textContent = (telem.temp_c !== undefined) ? `${Number(telem.temp_c).toFixed(1)}°C` : '28.5°C';
    }
    const simImuStatus = document.getElementById('sim-imu-status');
    if (simImuStatus) {
      if (telem.mpu_connected === true) {
        simImuStatus.textContent = 'ACTIVE';
        simImuStatus.style.color = 'var(--accent-green)';
      } else if (telem.mpu_connected === false) {
        simImuStatus.textContent = 'FAULT (NACK)';
        simImuStatus.style.color = 'var(--accent-red)';
      } else {
        simImuStatus.textContent = 'NO TELEM';
        simImuStatus.style.color = '#ffb300';
      }
    }

    // Camera PIP Bounding Box
    const bboxEl = document.getElementById('pip-bbox');
    const target = this.realVisionTarget || telem.target;
    if (bboxEl) {
      if (target && target.bbox) {
        const [bx, by, bw, bh] = target.bbox;
        const frameW = target.frame_dims ? target.frame_dims[0] : 640;
        const frameH = target.frame_dims ? target.frame_dims[1] : 480;
        const scaleX = 250 / frameW;
        const scaleY = 187 / frameH;

        bboxEl.style.display = 'block';
        bboxEl.style.left = `${Math.max(0, bx * scaleX)}px`;
        bboxEl.style.top = `${Math.max(0, by * scaleY)}px`;
        bboxEl.style.width = `${Math.max(22, bw * scaleX)}px`;
        bboxEl.style.height = `${Math.max(22, bh * scaleY)}px`;

        const label = bboxEl.querySelector('.pip-bbox-label');
        if (label) {
          const confPct = Math.round(target.confidence * 100);
          label.textContent = target.backend ? `FIRE ${confPct}% (${target.backend})` : `FIRE ${confPct}%`;
          label.style.background = target.isConfirmed ? 'var(--accent-green)' : 'var(--accent-orange)';
        }
      } else {
        bboxEl.style.display = 'none';
      }
    }
  }

  // =========================================================================
  // MAIN OPERATIONS DASHBOARD LOGIC & HARDWARE TERMINALS
  // =========================================================================

  switchPage(page) {
    this.activePage = page;
    document.querySelectorAll('.nav-tab').forEach((t) => {
      t.classList.toggle('active', t.dataset.page === page);
    });

    const pageDash = document.getElementById('page-dashboard');
    const pageSim = document.getElementById('page-simulation');

    if (pageDash && pageSim) {
      if (page === 'dashboard') {
        pageDash.classList.add('active');
        pageDash.scrollTop = 0;
        pageSim.classList.remove('active');
        // Halt virtual simulation motors
        if (this.robot) {
          this.robot.setMotorPwm(0, 0);
          this.robot.solenoidActive = false;
        }
        if (!this.physicalHardwareConnected) {
          const topStateBadge = document.getElementById('hud-state-badge');
          if (topStateBadge) {
            topStateBadge.textContent = 'OFFLINE (NO HW)';
            topStateBadge.className = 'state-badge estop';
          }
          const topPwm = document.getElementById('hud-pwm-txt');
          if (topPwm) topPwm.textContent = 'L:0 | R:0';
        }
      } else {
        pageDash.classList.remove('active');
        pageSim.classList.add('active');
        // When entering simulation, reset clock delta and trigger canvas resize
        if (this.sim && this.sim.clock) {
          this.sim.clock.getDelta();
        }
        if (this.sim && this.sim.onWindowResize) {
          this.sim.onWindowResize();
        }
      }
    }
  }

  emergencyStop() {
    const wasAlreadyEstop = (this.robotState === 'ESTOP');
    this.robot.setMotorPwm(0, 0);
    this.robot.solenoidActive = false;
    this.robotState = 'ESTOP';
    this.dispatchBenchCommand('x');
    if (!wasAlreadyEstop) {
      this.appendPiLog({
        source: 'SAFETY',
        level: 'ERROR',
        message: '[SAFETY] EMERGENCY STOP ACTIVATED! Motors halted, command \'x\' dispatched to serial bridge.',
        timestamp: Date.now() / 1000
      });
    }
  }

  dispatchBenchCommand(cmd) {
    if (this.wsConnected && this.socket && this.socket.readyState === WebSocket.OPEN) {
      this.socket.send(JSON.stringify({
        type: 'BENCH_COMMAND',
        cmd: cmd
      }));
    }

    // Direct local simulation responses
    if (cmd === 'start') {
      this.robotState = 'SEARCHING';
      this.scanPhase = 'SWEEP';
      this.phaseTimer = 0;
      this.stateTimer = 0;
      const topStateBadge = document.getElementById('hud-state-badge');
      if (topStateBadge) {
        topStateBadge.textContent = 'SEARCHING';
        topStateBadge.className = 'state-badge searching';
      }
    } else if (cmd === 'pause' || cmd === 'idle' || cmd === 'stop') {
      this.robotState = 'IDLE';
      this.robot.setMotorPwm(0, 0);
      this.robot.solenoidActive = false;
      const topStateBadge = document.getElementById('hud-state-badge');
      if (topStateBadge) {
        topStateBadge.textContent = 'IDLE (STANDBY)';
        topStateBadge.className = 'state-badge idle';
      }
    } else if (cmd === 'handshake' || cmd === 'ready') {
      if (this.robotState === 'WAITING_FOR_PI' || !this.physicalHardwareConnected) {
        this.robotState = 'IDLE';
        const topStateBadge = document.getElementById('hud-state-badge');
        if (topStateBadge) {
          topStateBadge.textContent = 'IDLE (STANDBY)';
          topStateBadge.className = 'state-badge idle';
        }
      }
    } else if (cmd === 'w') {
      this.robot.setMotorPwm(150, 150);
      setTimeout(() => { if (this.robotState !== 'SEARCHING') this.robot.setMotorPwm(0, 0); }, 1000);
    } else if (cmd === 's') {
      this.robot.setMotorPwm(-150, -150);
      setTimeout(() => { if (this.robotState !== 'SEARCHING') this.robot.setMotorPwm(0, 0); }, 1000);
    } else if (cmd === 'a') {
      this.robot.setMotorPwm(-140, 140);
      setTimeout(() => { if (this.robotState !== 'SEARCHING') this.robot.setMotorPwm(0, 0); }, 800);
    } else if (cmd === 'd') {
      this.robot.setMotorPwm(140, -140);
      setTimeout(() => { if (this.robotState !== 'SEARCHING') this.robot.setMotorPwm(0, 0); }, 800);
    } else if (cmd === 'x') {
      this.robot.setMotorPwm(0, 0);
      this.robot.solenoidActive = false;
    } else if (cmd === 'f') {
      this.robot.solenoidActive = true;
      setTimeout(() => { this.robot.solenoidActive = false; }, 1000);
    } else if (cmd === 'sweep') {
      this.robot.setTiltAngle(45);
      setTimeout(() => this.robot.setTiltAngle(135), 400);
      setTimeout(() => this.robot.setTiltAngle(90), 800);
    } else if (cmd === 'u') {
      const cur = this.robot.tiltAngleDeg || 90;
      this.robot.setTiltAngle(Math.min(135, cur + 10));
    } else if (cmd === 'j') {
      const cur = this.robot.tiltAngleDeg || 90;
      this.robot.setTiltAngle(Math.max(45, cur - 10));
    } else if (cmd === 'h') {
      this.robot.setTiltAngle(90);
    } else if (cmd.startsWith('tilt ') || cmd.startsWith('TILT ')) {
      const deg = parseInt(cmd.substring(5), 10);
      if (!isNaN(deg)) this.robot.setTiltAngle(deg);
    } else if (cmd === 'sim') {
      const fwd = new THREE.Vector3(Math.sin(this.robot.yaw), 0, Math.cos(this.robot.yaw));
      const pos = this.robot.position.clone().add(fwd.multiplyScalar(1.5));
      this.fireSystem.addFire(pos.x, pos.z, 0.4);
    } else if (cmd === 'clear') {
      this.fireSystem.clearAllFires();
    }
  }

  appendPiLog(logEntry) {
    if (!logEntry) return;
    this.piLogs.push(logEntry);
    if (this.piLogs.length > this.maxLogs) this.piLogs.shift();
    this.renderPiLogs();
  }

  appendEspLog(logEntry) {
    // STRICT: Zero fake logs! Only accept lines from physical ESP32 UART
    if (!logEntry || logEntry.is_physical === false) {
      return;
    }
    this.espLogs.push(logEntry);
    if (this.espLogs.length > this.maxLogs) this.espLogs.shift();

    const msg = logEntry.message || '';
    if (msg.includes('uptime') || msg.includes('Uptime')) {
      const mUp = msg.match(/uptime[:\s]*(\d+)/i);
      if (mUp) {
        const sec = Math.floor(parseInt(mUp[1]) / 1000);
        const mm = String(Math.floor(sec / 60)).padStart(2, '0');
        const ss = String(sec % 60).padStart(2, '0');
        const hh = String(Math.floor(sec / 3600)).padStart(2, '0');
        const upEl = document.getElementById('esp-stat-uptime');
        if (upEl) upEl.textContent = `${hh}:${mm}:${ss}`;
      }
    }

    this.renderEspLogs();
  }

  renderPiLogs() {
    const term = document.getElementById('terminal-pi');
    if (!term) return;

    const filter = document.getElementById('sel-filter-pi')?.value || 'ALL';
    const autoscroll = document.getElementById('chk-autoscroll-pi')?.checked ?? true;

    const filtered = this.piLogs.filter((e) => {
      if (filter === 'ALL') return true;
      if (filter === 'WARN') return e.level === 'WARN' || e.level === 'ERROR';
      return e.source === filter;
    });

    if (filtered.length === 0) {
      term.innerHTML = `<div class="log-empty-state" style="color: var(--text-muted); padding: 24px 12px; font-style: italic; font-size: 0.82rem; text-align: center;">
        🍓 Awaiting live events from Raspberry Pi 3B over Wi-Fi...
      </div>`;
      return;
    }

    const displayPi = filtered.slice(-80);
    term.innerHTML = displayPi.map((e) => {
      const t = e.timestamp ? new Date(e.timestamp * 1000) : new Date();
      const timeStr = t.toLocaleTimeString();
      const badgeCls = (e.source || 'system').toLowerCase();
      const msgCls = (e.level || 'info').toLowerCase();
      return `<div class="log-entry">
        <span class="log-time">[${timeStr}]</span>
        <span class="log-badge ${badgeCls}">[${e.source || 'SYS'}]</span>
        <span class="log-msg ${msgCls}">${this.escapeHtml(e.message || '')}</span>
      </div>`;
    }).join('');

    if (autoscroll) {
      term.scrollTop = term.scrollHeight;
    }
  }

  renderEspLogs() {
    const term = document.getElementById('terminal-esp32');
    if (!term) return;

    const filterText = (document.getElementById('inp-filter-esp')?.value || '').toLowerCase();
    const autoscroll = document.getElementById('chk-autoscroll-esp')?.checked ?? true;

    const filtered = this.espLogs.filter((e) => {
      if (!filterText) return true;
      return (e.message || '').toLowerCase().includes(filterText);
    });

    if (filtered.length === 0) {
      term.innerHTML = `<div class="log-empty-state" style="color: var(--text-muted); padding: 24px 12px; font-style: italic; font-size: 0.82rem; text-align: center;">
        ⚡ Awaiting real UART transmission from physical ESP32...
      </div>`;
      return;
    }

    const displayEsp = filtered.slice(-80);
    term.innerHTML = displayEsp.map((e) => {
      const t = e.timestamp ? new Date(e.timestamp * 1000) : new Date();
      const timeStr = t.toLocaleTimeString();
      const msg = e.message || '';

      let badge = 'UART';
      let badgeCls = 'uart';
      if (msg.includes('[MOTORS]')) { badge = 'MOTORS'; badgeCls = 'motors'; }
      else if (msg.includes('[SENSORS]')) { badge = 'SENSORS'; badgeCls = 'vision'; }
      else if (msg.includes('[SOLENOID]')) { badge = 'SOLENOID'; badgeCls = 'solenoid'; }
      else if (msg.includes('[TINYML]')) { badge = 'TINYML'; badgeCls = 'vision'; }
      else if (msg.includes('[FSM]')) { badge = 'FSM'; badgeCls = 'fsm'; }

      const msgCls = (e.level || 'info').toLowerCase();
      return `<div class="log-entry">
        <span class="log-time">[${timeStr}]</span>
        <span class="log-badge ${badgeCls}">[${badge}]</span>
        <span class="log-msg ${msgCls}">${this.escapeHtml(msg)}</span>
      </div>`;
    }).join('');

    if (autoscroll) {
      term.scrollTop = term.scrollHeight;
    }
  }

  escapeHtml(str) {
    return str
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&#039;');
  }

  updateDashboardHud(dt, telem) {
    if (!this.physicalHardwareConnected || !telem) {
      // -----------------------------------------------------------------------
      // PHYSICAL HARDWARE OFFLINE / DISCONNECTED STATE:
      // Zero out all dashboard readings. Never display virtual simulation data!
      // -----------------------------------------------------------------------
      const kpiState = document.getElementById('kpi-robot-state');
      if (kpiState) {
        kpiState.textContent = 'OFFLINE (NO HW)';
        kpiState.style.color = 'var(--accent-red)';
      }
      const kpiMode = document.getElementById('kpi-sync-mode');
      if (kpiMode) kpiMode.textContent = 'Physical Serial (Disconnected)';

      if (this.activePage === 'dashboard') {
        const topStateBadge = document.getElementById('hud-state-badge');
        if (topStateBadge) {
          topStateBadge.textContent = 'OFFLINE (NO HW)';
          topStateBadge.className = 'state-badge estop';
        }
        const topPwm = document.getElementById('hud-pwm-txt');
        if (topPwm) topPwm.textContent = 'L:0 | R:0';
      }

      const kpiThreat = document.getElementById('kpi-fire-threat');
      const kpiThreatCard = document.getElementById('kpi-card-fire');
      if (kpiThreat && kpiThreatCard) {
        kpiThreat.textContent = 'STANDBY';
        kpiThreat.style.color = 'var(--text-muted)';
        kpiThreatCard.className = 'kpi-card';
      }

      const kpiConf = document.getElementById('kpi-fire-conf');
      if (kpiConf) kpiConf.textContent = '0%';
      const kpiDist = document.getElementById('kpi-standoff-dist');
      if (kpiDist) kpiDist.textContent = '-- m';
      const kpiSol = document.getElementById('kpi-solenoid-state');
      if (kpiSol) {
        kpiSol.textContent = 'OFF';
        kpiSol.style.color = 'var(--accent-green)';
      }
      const kpiPitch = document.getElementById('kpi-turret-pitch');
      if (kpiPitch) kpiPitch.textContent = '--°';
      const kpiOpt = document.getElementById('kpi-optical-status');
      if (kpiOpt) {
        kpiOpt.textContent = '--';
        kpiOpt.style.color = '#fff';
      }

      // Zero out HC-SR04 Dual cm / in gauges
      ['front', 'left', 'right'].forEach((prefix) => {
        const bar = document.getElementById(`dash-gauge-${prefix}`);
        const txtCm = document.getElementById(`dash-gauge-txt-${prefix}`);
        const txtIn = document.getElementById(`dash-gauge-in-${prefix}`);
        if (bar && txtCm && txtIn) {
          bar.style.width = '0%';
          bar.style.backgroundColor = 'rgba(255, 255, 255, 0.1)';
          txtCm.textContent = '-- cm';
          txtIn.textContent = '-- in';
        }
      });

      // Zero out TB6612 Motor Drive bars
      ['left', 'right'].forEach((side) => {
        const bar = document.getElementById(`dash-motor-bar-${side}`);
        const txt = document.getElementById(`dash-motor-txt-${side}`);
        if (bar && txt) {
          bar.style.width = '0%';
          txt.textContent = '0';
        }
      });

      const dFlameDot = document.getElementById('dash-flame-dot');
      const dFlameTxt = document.getElementById('dash-flame-txt');
      if (dFlameDot && dFlameTxt) {
        dFlameDot.classList.remove('active-flame');
        dFlameTxt.textContent = 'CLEAR';
        dFlameTxt.style.color = '#fff';
      }

      const dSolDot = document.getElementById('dash-solenoid-dot');
      const dSolTxt = document.getElementById('dash-solenoid-txt');
      if (dSolDot && dSolTxt) {
        dSolDot.classList.remove('active-solenoid');
        dSolTxt.textContent = 'OFF';
        dSolTxt.style.color = '#fff';
      }

      // Zero out MPU-6050 IMU readings
      const dImuStatus = document.getElementById('dash-imu-status');
      if (dImuStatus) {
        dImuStatus.textContent = 'OFFLINE';
        dImuStatus.style.color = 'var(--text-muted)';
        dImuStatus.style.background = 'rgba(255, 255, 255, 0.05)';
      }
      if (document.getElementById('dash-imu-pitch')) document.getElementById('dash-imu-pitch').textContent = '--°';
      if (document.getElementById('dash-imu-roll')) document.getElementById('dash-imu-roll').textContent = '--°';
      if (document.getElementById('dash-imu-yaw')) document.getElementById('dash-imu-yaw').textContent = '--°';
      if (document.getElementById('dash-imu-ax')) document.getElementById('dash-imu-ax').textContent = '--';
      if (document.getElementById('dash-imu-ay')) document.getElementById('dash-imu-ay').textContent = '--';
      if (document.getElementById('dash-imu-az')) document.getElementById('dash-imu-az').textContent = '--';
      if (document.getElementById('dash-imu-gx')) document.getElementById('dash-imu-gx').textContent = '--';
      if (document.getElementById('dash-imu-gy')) document.getElementById('dash-imu-gy').textContent = '--';
      if (document.getElementById('dash-imu-gz')) document.getElementById('dash-imu-gz').textContent = '--';
      if (document.getElementById('dash-imu-temp')) document.getElementById('dash-imu-temp').textContent = '-- °C';

      this.drawTacticalMiniMapOffline();
      this.renderTelemetryChartOffline();
      return;
    }

    // -----------------------------------------------------------------------
    // PHYSICAL HARDWARE ONLINE: Display Live Real Readings from ESP32
    // -----------------------------------------------------------------------

    // 1. KPI Cards
    const kpiState = document.getElementById('kpi-robot-state');
    if (kpiState) {
      const stateStr = (telem.robot_state || 'ONLINE').replace(/_/g, ' ');
      kpiState.textContent = stateStr;
      if (telem.robot_state === 'WAITING_FOR_PI') {
        kpiState.style.color = 'var(--accent-yellow)';
      } else if (telem.robot_state === 'IDLE') {
        kpiState.style.color = 'var(--accent-cyan)';
      } else {
        kpiState.style.color = 'var(--accent-green)';
      }
    }

    const kpiMode = document.getElementById('kpi-sync-mode');
    if (kpiMode) {
      kpiMode.textContent = `Physical UART (${this.physicalHardwarePort || 'Serial'})`;
    }

    if (this.activePage === 'dashboard') {
      const topStateBadge = document.getElementById('hud-state-badge');
      if (topStateBadge) {
        const st = (telem.robot_state || 'ONLINE').replace(/_/g, ' ');
        topStateBadge.textContent = st;
        topStateBadge.className = `state-badge ${(telem.robot_state || 'searching').toLowerCase()}`;
      }
      const topPwm = document.getElementById('hud-pwm-txt');
      if (topPwm) {
        topPwm.textContent = `L:${telem.left_pwm ?? 0} | R:${telem.right_pwm ?? 0}`;
      }
    }

    const camConfirmed = !!(this.latestCameraStatus && this.latestCameraStatus.flame_detected);
    const kpiThreat = document.getElementById('kpi-fire-threat');
    const kpiThreatCard = document.getElementById('kpi-card-fire');
    const kpiConf = document.getElementById('kpi-fire-conf');

    if (kpiThreat && kpiThreatCard) {
      if (camConfirmed) {
        kpiThreat.textContent = '🔥 FLAME LOCKED';
        kpiThreat.style.color = 'var(--accent-red)';
        kpiThreatCard.className = 'kpi-card danger';
        if (kpiConf) {
          const c = this.latestCameraStatus.target ? Math.round(this.latestCameraStatus.target.confidence * 100) : 95;
          kpiConf.textContent = `${c}%`;
        }
      } else if (telem.flame_detected) {
        kpiThreat.textContent = '⚠️ IR SENSOR TRIP';
        kpiThreat.style.color = 'var(--accent-orange)';
        kpiThreatCard.className = 'kpi-card';
        if (kpiConf) kpiConf.textContent = '50%';
      } else {
        kpiThreat.textContent = 'CLEAR';
        kpiThreat.style.color = 'var(--accent-green)';
        kpiThreatCard.className = 'kpi-card success';
        if (kpiConf) kpiConf.textContent = '0%';
      }
    }

    const kpiDist = document.getElementById('kpi-standoff-dist');
    if (kpiDist) {
      const d = (telem.dist_front !== undefined) ? (telem.dist_front / 100.0) : 0;
      kpiDist.textContent = `${d.toFixed(2)} m`;
    }

    const kpiSol = document.getElementById('kpi-solenoid-state');
    if (kpiSol) {
      kpiSol.textContent = telem.solenoid_active ? '💧 SPRAYING' : 'OFF';
      kpiSol.style.color = telem.solenoid_active ? 'var(--accent-cyan)' : 'var(--accent-green)';
    }

    const kpiPitch = document.getElementById('kpi-turret-pitch');
    if (kpiPitch) {
      kpiPitch.textContent = `${telem.tilt_angle || 90}°`;
    }

    const kpiOpt = document.getElementById('kpi-optical-status');
    if (kpiOpt) {
      kpiOpt.textContent = telem.flame_detected ? 'DETECTED' : 'Clear';
      kpiOpt.style.color = telem.flame_detected ? 'var(--accent-orange)' : '#fff';
    }

    // Mission Elapsed Time
    const kpiTime = document.getElementById('kpi-mission-time');
    if (kpiTime) {
      const elapsedSec = Math.floor((Date.now() - this.missionStartTime) / 1000);
      const mm = String(Math.floor(elapsedSec / 60)).padStart(2, '0');
      const ss = String(elapsedSec % 60).padStart(2, '0');
      kpiTime.textContent = `${mm}:${ss}`;
    }

    // 2. Sensor Gauges (dual cm / in)
    const updateDashGauge = (prefix, valCm) => {
      const bar = document.getElementById(`dash-gauge-${prefix}`);
      const txtCm = document.getElementById(`dash-gauge-txt-${prefix}`);
      const txtIn = document.getElementById(`dash-gauge-in-${prefix}`);

      if (bar && txtCm && txtIn) {
        const val = (valCm !== undefined) ? valCm : 0;
        const pct = Math.min(100, Math.max(0, (val / 300.0) * 100));
        bar.style.width = `${pct}%`;
        txtCm.textContent = `${val.toFixed(1)} cm`;
        txtIn.textContent = `${(val * 0.393701).toFixed(1)} in`;

        if (val < 25.4) { // < 10 inches
          bar.style.backgroundColor = 'var(--accent-red)';
        } else if (val < 45.0) {
          bar.style.backgroundColor = 'var(--accent-yellow)';
        } else {
          bar.style.backgroundColor = 'var(--accent-green)';
        }
      }
    };

    updateDashGauge('front', telem.dist_front);
    updateDashGauge('left', telem.dist_left);
    updateDashGauge('right', telem.dist_right);

    // Motor PWM bars
    const updateMotorBar = (side, pwm) => {
      const bar = document.getElementById(`dash-motor-bar-${side}`);
      const txt = document.getElementById(`dash-motor-txt-${side}`);
      if (bar && txt) {
        const val = pwm || 0;
        const pct = Math.min(100, Math.round((Math.abs(val) / 255.0) * 100));
        bar.style.width = `${pct}%`;
        bar.style.background = (val >= 0)
          ? 'linear-gradient(90deg, var(--accent-cyan), #3b82f6)'
          : 'linear-gradient(90deg, var(--accent-orange), var(--accent-red))';
        txt.textContent = `${val}`;
      }
    };

    updateMotorBar('left', telem.left_pwm);
    updateMotorBar('right', telem.right_pwm);

    // Flame & Solenoid Indicators in matrix
    const dFlameDot = document.getElementById('dash-flame-dot');
    const dFlameTxt = document.getElementById('dash-flame-txt');
    if (dFlameDot && dFlameTxt) {
      if (telem.flame_detected) {
        dFlameDot.classList.add('active-flame');
        dFlameTxt.textContent = 'DETECTED';
        dFlameTxt.style.color = 'var(--accent-orange)';
      } else {
        dFlameDot.classList.remove('active-flame');
        dFlameTxt.textContent = 'CLEAR';
        dFlameTxt.style.color = '#fff';
      }
    }

    const dSolDot = document.getElementById('dash-solenoid-dot');
    const dSolTxt = document.getElementById('dash-solenoid-txt');
    if (dSolDot && dSolTxt) {
      if (telem.solenoid_active) {
        dSolDot.classList.add('active-solenoid');
        dSolTxt.textContent = 'SPRAYING';
        dSolTxt.style.color = 'var(--accent-cyan)';
      } else {
        dSolDot.classList.remove('active-solenoid');
        dSolTxt.textContent = 'OFF';
        dSolTxt.style.color = '#fff';
      }
    }

    // MPU-6050 6-Axis Motion & Attitude Matrix
    const dImuStatus = document.getElementById('dash-imu-status');
    if (dImuStatus) {
      if (telem.mpu_connected === true) {
        dImuStatus.textContent = 'ONLINE (0x68)';
        dImuStatus.style.color = 'var(--accent-green)';
        dImuStatus.style.background = 'rgba(0, 230, 118, 0.15)';
      } else if (telem.mpu_connected === false) {
        dImuStatus.textContent = 'SENSOR FAULT (NACK)';
        dImuStatus.style.color = 'var(--accent-red)';
        dImuStatus.style.background = 'rgba(255, 51, 75, 0.15)';
      } else {
        dImuStatus.textContent = 'NO FIRMWARE DATA (REFLASH)';
        dImuStatus.style.color = '#ffb300';
        dImuStatus.style.background = 'rgba(255, 179, 0, 0.15)';
      }
    }
    const curPitch = (telem.pitch !== undefined) ? telem.pitch : telem.pitch_deg;
    const curRoll = (telem.roll !== undefined) ? telem.roll : telem.roll_deg;
    const curYaw = (telem.yaw !== undefined) ? telem.yaw : telem.yaw_deg;

    if (document.getElementById('dash-imu-pitch')) {
      document.getElementById('dash-imu-pitch').textContent = (curPitch !== undefined) ? `${Number(curPitch).toFixed(1)}°` : '--°';
    }
    if (document.getElementById('dash-imu-roll')) {
      document.getElementById('dash-imu-roll').textContent = (curRoll !== undefined) ? `${Number(curRoll).toFixed(1)}°` : '--°';
    }
    if (document.getElementById('dash-imu-yaw')) {
      document.getElementById('dash-imu-yaw').textContent = (curYaw !== undefined) ? `${Number(curYaw).toFixed(1)}°` : '--°';
    }
    if (document.getElementById('dash-imu-ax')) {
      document.getElementById('dash-imu-ax').textContent = (telem.accel_x !== undefined) ? Number(telem.accel_x).toFixed(2) : '--';
    }
    if (document.getElementById('dash-imu-ay')) {
      document.getElementById('dash-imu-ay').textContent = (telem.accel_y !== undefined) ? Number(telem.accel_y).toFixed(2) : '--';
    }
    if (document.getElementById('dash-imu-az')) {
      document.getElementById('dash-imu-az').textContent = (telem.accel_z !== undefined) ? Number(telem.accel_z).toFixed(2) : '--';
    }
    if (document.getElementById('dash-imu-gx')) {
      document.getElementById('dash-imu-gx').textContent = (telem.gyro_x !== undefined) ? Number(telem.gyro_x).toFixed(1) : '--';
    }
    if (document.getElementById('dash-imu-gy')) {
      document.getElementById('dash-imu-gy').textContent = (telem.gyro_y !== undefined) ? Number(telem.gyro_y).toFixed(1) : '--';
    }
    if (document.getElementById('dash-imu-gz')) {
      document.getElementById('dash-imu-gz').textContent = (telem.gyro_z !== undefined) ? Number(telem.gyro_z).toFixed(1) : '--';
    }
    if (document.getElementById('dash-imu-temp')) {
      document.getElementById('dash-imu-temp').textContent = (telem.temp_c !== undefined) ? `${Number(telem.temp_c).toFixed(1)} °C` : '-- °C';
    }

    // Update Compass Rose Needle & Cardinal Direction
    const compassNeedle = document.getElementById('dash-compass-needle');
    const compassHeading = document.getElementById('dash-compass-heading');
    const compassCardinal = document.getElementById('dash-compass-cardinal');
    if (compassNeedle) {
      const yawVal = (curYaw !== undefined && curYaw !== '--' && !isNaN(curYaw)) ? Number(curYaw) : 0;
      let norm = ((yawVal % 360) + 360) % 360;
      compassNeedle.style.transform = `rotate(${yawVal}deg)`;
      if (compassHeading) compassHeading.textContent = Math.round(norm).toString().padStart(3, '0');
      if (compassCardinal) {
        const directions = ['NORTH [N]', 'N-EAST [NE]', 'EAST [E]', 'S-EAST [SE]', 'SOUTH [S]', 'S-WEST [SW]', 'WEST [W]', 'N-WEST [NW]'];
        const idx = Math.round(norm / 45) % 8;
        compassCardinal.textContent = directions[idx];
      }
    }

    // Update Segmented Readiness Meter & Battery
    const scoreEl = document.getElementById('hud-readiness-score');
    const meterEl = document.getElementById('segmented-readiness-meter');
    if (scoreEl && meterEl) {
      let activeCount = 0;
      if (this.physicalHardwareConnected) activeCount += 4;
      if (telem.mpu_connected) activeCount += 2;
      if (this.latestCameraStatus && this.latestCameraStatus.connected !== false) activeCount += 2;
      if (telem.dist_front !== undefined && telem.dist_front > 0) activeCount += 2;
      activeCount = Math.min(10, activeCount);
      const pct = activeCount * 10;
      scoreEl.textContent = `${pct}%`;
      const segments = meterEl.children;
      for (let i = 0; i < segments.length; i++) {
        segments[i].className = i < activeCount ? (pct > 70 ? 'meter-segment active-green' : 'meter-segment active-amber') : 'meter-segment';
      }
    }

    // 3. Mini-Map Drawing (10 Hz)
    this.minimapTimer = (this.minimapTimer || 0) + (dt || 0.016);
    if (this.minimapTimer >= 0.10) {
      this.minimapTimer = 0;
      this.drawTacticalMiniMap();
    }

    // 4. Strip Chart (2 Hz)
    this.chartTimer = (this.chartTimer || 0) + (dt || 0.016);
    if (this.chartTimer >= 0.50) {
      this.chartTimer = 0;
      this.telemetryHistory.push({
        time: Date.now(),
        front: telem.dist_front || 0,
        left: telem.dist_left || 0,
        right: telem.dist_right || 0,
        leftPwm: telem.left_pwm || 0,
        rightPwm: telem.right_pwm || 0,
        flameConf: telem.flame_detected ? 100 : 0,
        pitch: (telem.pitch !== undefined) ? Number(telem.pitch) : 0,
        roll: (telem.roll !== undefined) ? Number(telem.roll) : 0,
        yaw: (telem.yaw !== undefined) ? Number(telem.yaw) : 0
      });
      if (this.telemetryHistory.length > 60) this.telemetryHistory.shift();
      this.renderTelemetryChart();
    }
  }

  drawTacticalMiniMapOffline() {
    const canvas = document.getElementById('dashboard-map-canvas');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const w = canvas.width;
    const h = canvas.height;

    ctx.fillStyle = '#05080e';
    ctx.fillRect(0, 0, w, h);

    // Subtle dark tactical grid lines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.04)';
    ctx.lineWidth = 1;
    for (let x = 0; x < w; x += 25) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }
    for (let y = 0; y < h; y += 25) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    // Centered tactical warning text
    ctx.fillStyle = 'rgba(255, 51, 75, 0.75)';
    ctx.font = 'bold 11px monospace';
    ctx.textAlign = 'center';
    ctx.fillText('PHYSICAL HARDWARE OFFLINE', w / 2, h / 2 - 8);
    ctx.fillStyle = 'rgba(255, 255, 255, 0.4)';
    ctx.font = '9px monospace';
    ctx.fillText('Waiting for ESP32 UART Telemetry', w / 2, h / 2 + 10);
  }

  renderTelemetryChartOffline() {
    const canvas = document.getElementById('dashboard-chart-canvas');
    if (!canvas) return;
    if (canvas.parentElement && canvas.parentElement.clientWidth > 0) {
      const targetW = canvas.parentElement.clientWidth - 32;
      if (Math.abs(canvas.width - targetW) > 5) canvas.width = targetW;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const w = canvas.width;
    const h = canvas.height;

    ctx.fillStyle = '#04070a';
    ctx.fillRect(0, 0, w, h);

    // Grid lines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.04)';
    ctx.lineWidth = 1;
    for (let y = 20; y < h; y += 30) {
      ctx.beginPath();
      ctx.moveTo(40, y);
      ctx.lineTo(w - 10, y);
      ctx.stroke();
    }

    ctx.fillStyle = 'rgba(255, 255, 255, 0.3)';
    ctx.font = '10px monospace';
    ctx.textAlign = 'center';
    ctx.fillText('WAITING FOR PHYSICAL HARDWARE TELEMETRY STREAM...', w / 2, h / 2);
  }

  drawTacticalMiniMap() {
    const canvas = document.getElementById('dashboard-map-canvas');
    if (!canvas) return;
    if (!this.mapper && typeof UltrasonicMapper !== 'undefined') {
      this.mapper = new UltrasonicMapper('dashboard-map-canvas');
    }
    if (!this.mapper || !this.mapper.explorationGrid) return;

    if (canvas.parentElement && canvas.parentElement.clientWidth > 0) {
      const targetW = Math.min(360, canvas.parentElement.clientWidth);
      if (Math.abs(canvas.width - targetW) > 5) canvas.width = targetW;
    }

    const isPhysical = !!this.physicalHardwareConnected;
    const telem = this.lastPhysicalTelem || {};
    const rpos = isPhysical ? (this.mapper.physicalPose || { x: 0, z: 0 }) : (this.robot ? this.robot.position : { x: 0, z: 0 });
    const ryaw = isPhysical ? (this.mapper.physicalPose ? this.mapper.physicalPose.yaw : 0) : (this.robot ? this.robot.yaw : 0);
    const distF = telem.dist_front !== undefined ? telem.dist_front : (this.sensors ? this.sensors.ultrasonicFront : 300);
    const distL = telem.dist_left !== undefined ? telem.dist_left : (this.sensors ? this.sensors.ultrasonicLeft : 300);
    const distR = telem.dist_right !== undefined ? telem.dist_right : (this.sensors ? this.sensors.ultrasonicRight : 300);
    const headingDeg = telem.yaw !== undefined ? Number(telem.yaw) : (ryaw * 180 / Math.PI);

    // Update coordinates badge
    const poseBadge = document.getElementById('dash-map-pose');
    if (poseBadge) {
      poseBadge.textContent = `X:${rpos.x.toFixed(1)} Z:${rpos.z.toFixed(1)} Y:${Math.round(headingDeg)}°`;
    }

    this.mapper.drawTacticalSLAM(canvas, rpos, ryaw, distF, distL, distR, isPhysical, headingDeg);
  }

  renderTelemetryChart() {
    const canvas = document.getElementById('dashboard-chart-canvas');
    if (!canvas || this.telemetryHistory.length === 0) return;
    if (canvas.parentElement && canvas.parentElement.clientWidth > 0) {
      const targetW = canvas.parentElement.clientWidth - 32;
      if (Math.abs(canvas.width - targetW) > 5) canvas.width = targetW;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.fillStyle = '#04070a';
    ctx.fillRect(0, 0, w, h);

    // Grid lines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.06)';
    ctx.lineWidth = 1;
    for (let y = 20; y < h; y += 30) {
      ctx.beginPath();
      ctx.moveTo(40, y);
      ctx.lineTo(w - 10, y);
      ctx.stroke();
    }

    const n = this.telemetryHistory.length;
    const stepX = (w - 60) / Math.max(1, n - 1);

    const drawLine = (prop, color, minVal, maxVal) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        const val = this.telemetryHistory[i][prop] || 0;
        const norm = Math.max(0, Math.min(1, (val - minVal) / (maxVal - minVal)));
        const x = 45 + i * stepX;
        const y = h - 20 - norm * (h - 40);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    };

    if (this.activeChartChannel === 'sensors') {
      drawLine('front', '#00d2ff', 0, 300);
      drawLine('left', '#00e676', 0, 300);
      drawLine('right', '#ffd600', 0, 300);

      // Y-axis labels
      ctx.fillStyle = '#8b949e';
      ctx.font = '10px monospace';
      ctx.fillText('300cm', 5, 25);
      ctx.fillText('150cm', 5, (h / 2) + 5);
      ctx.fillText('0cm', 12, h - 18);
    } else if (this.activeChartChannel === 'pwm') {
      drawLine('leftPwm', '#00d2ff', -255, 255);
      drawLine('rightPwm', '#ff7b00', -255, 255);

      ctx.fillStyle = '#8b949e';
      ctx.font = '10px monospace';
      ctx.fillText('+255', 10, 25);
      ctx.fillText('0', 25, (h / 2) + 5);
      ctx.fillText('-255', 10, h - 18);
    } else if (this.activeChartChannel === 'flame') {
      drawLine('flameConf', '#ff334b', 0, 100);

      ctx.fillStyle = '#8b949e';
      ctx.font = '10px monospace';
      ctx.fillText('100%', 10, 25);
      ctx.fillText('50%', 15, (h / 2) + 5);
      ctx.fillText('0%', 20, h - 18);
    } else if (this.activeChartChannel === 'imu') {
      drawLine('pitch', '#00d2ff', -90, 90);
      drawLine('roll', '#ffd600', -90, 90);
      drawLine('yaw', '#00e676', 0, 360);

      // Y-axis labels
      ctx.fillStyle = '#8b949e';
      ctx.font = '10px monospace';
      ctx.fillText('+90°/360°', 2, 25);
      ctx.fillText('0°/180°', 8, (h / 2) + 5);
      ctx.fillText('-90°/0°', 4, h - 18);

      // Chart Legend
      ctx.fillStyle = '#00d2ff';
      ctx.fillText('■ Pitch (-90°..+90°)', w - 240, 15);
      ctx.fillStyle = '#ffd600';
      ctx.fillText('■ Roll (-90°..+90°)', w - 145, 15);
      ctx.fillStyle = '#00e676';
      ctx.fillText('■ Yaw (0°..360°)', w - 65, 15);
    }
  }

  initCalibrationControls() {
    const getNum = (id, def) => {
      const el = document.getElementById(id);
      const v = el ? parseFloat(el.value) : NaN;
      return Number.isFinite(v) ? v : def;
    };
    const isChecked = (id) => {
      const el = document.getElementById(id);
      return !!(el && el.checked);
    };
    const syncAimToPi = async () => {
      try {
        await fetch('/api/camera_cal', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            tilt_home: Math.round(getNum('cal-in-tilt-home', 100)),
            tilt_min: Math.round(getNum('cal-in-tilt-min', 55)),
            tilt_max: Math.round(getNum('cal-in-tilt-max', 135)),
            opt_center_y: getNum('cal-in-opt-y', 0.50),
            tilt_invert: isChecked('cal-in-tilt-inv'),
            save_flash: false
          })
        });
      } catch (e) {}
    };
    const stageCommandsAndSave = (cmds) => {
      const badge = document.getElementById('cal-status-badge');
      if (badge) {
        badge.textContent = 'SAVING TO NVS...';
        badge.className = 'status-pill-outline pill-yellow-outline';
      }
      cmds.forEach((cmd, idx) => {
        setTimeout(() => this.dispatchBenchCommand(cmd), idx * 30);
      });
      syncAimToPi();
    };
    const aimStageCmds = () => [
      `cal stage tilt_home ${Math.round(getNum('cal-in-tilt-home', 100))}`,
      `cal stage tilt_min ${Math.round(getNum('cal-in-tilt-min', 55))}`,
      `cal stage tilt_max ${Math.round(getNum('cal-in-tilt-max', 135))}`,
      `cal stage opt_center_y ${getNum('cal-in-opt-y', 0.50)}`,
      `cal stage tilt_invert ${isChecked('cal-in-tilt-inv') ? 1 : 0}`,
    ];

    const btnImu = document.getElementById('btn-cal-imu');
    if (btnImu) {
      btnImu.addEventListener('click', () => {
        btnImu.disabled = true;
        btnImu.textContent = '⏳ Zeroing IMU... Keep Flat & Still';
        this.dispatchBenchCommand('cal imu');
        setTimeout(() => {
          btnImu.disabled = false;
          btnImu.textContent = '🎯 Auto-Zero IMU (Stationary)';
        }, 3000);
      });
    }

    const btnSave = document.getElementById('btn-cal-save');
    if (btnSave) {
      btnSave.addEventListener('click', () => {
        const cmds = [
          `cal stage us_front_offset ${getNum('cal-in-us-front', 0.0)}`,
          `cal stage us_left_offset ${getNum('cal-in-us-left', 0.0)}`,
          `cal stage us_right_offset ${getNum('cal-in-us-right', 0.0)}`,
          `cal stage obstacle_front_cm ${getNum('cal-in-obs-front', 25.0)}`,
          `cal stage trigger_engaged ${getNum('cal-in-trig-eng', -40)}`,
          `cal stage motor_left_trim ${getNum('cal-in-m-left', 1.0)}`,
          `cal stage motor_right_trim ${getNum('cal-in-m-right', 1.0)}`,
          ...aimStageCmds(),
          'cal save'
        ];
        stageCommandsAndSave(cmds);
      });
    }

    const btnSaveAim = document.getElementById('btn-cal-save-aim');
    if (btnSaveAim) {
      btnSaveAim.addEventListener('click', () => {
        stageCommandsAndSave([...aimStageCmds(), 'cal save']);
      });
    }

    // Aim jog & live capture/test helpers
    document.getElementById('btn-cal-jog-up')?.addEventListener('click', () => {
      const inv = isChecked('cal-in-tilt-inv');
      const next = Math.max(20, Math.min(165, Math.round((this.latestTiltDeg ?? getNum('cal-in-tilt-home', 100)) + (inv ? 5 : -5))));
      this.latestTiltDeg = next;
      this.dispatchBenchCommand(`tilt ${next}`);
    });
    document.getElementById('btn-cal-jog-down')?.addEventListener('click', () => {
      const inv = isChecked('cal-in-tilt-inv');
      const next = Math.max(20, Math.min(165, Math.round((this.latestTiltDeg ?? getNum('cal-in-tilt-home', 100)) + (inv ? -5 : 5))));
      this.latestTiltDeg = next;
      this.dispatchBenchCommand(`tilt ${next}`);
    });
    document.getElementById('btn-cal-jog-center')?.addEventListener('click', () => {
      const ang = Math.max(20, Math.min(165, Math.round(getNum('cal-in-tilt-home', 100))));
      this.latestTiltDeg = ang;
      this.dispatchBenchCommand(`tilt ${ang}`);
    });

    document.querySelectorAll('.cal-aim-preview').forEach((btn) => {
      btn.addEventListener('click', () => {
        const targetId = btn.getAttribute('data-target');
        const ang = Math.max(20, Math.min(165, Math.round(getNum(targetId, 100))));
        this.latestTiltDeg = ang;
        this.dispatchBenchCommand(`tilt ${ang}`);
      });
    });

    document.querySelectorAll('.cal-aim-capture').forEach((btn) => {
      btn.addEventListener('click', () => {
        const targetId = btn.getAttribute('data-target');
        const el = targetId ? document.getElementById(targetId) : null;
        if (el) {
          el.value = Math.round(this.latestTiltDeg !== undefined ? this.latestTiltDeg : getNum('cal-in-tilt-home', 100));
        }
      });
    });

    fetch('/api/camera_cal', { cache: 'no-store' })
      .then((r) => r.json())
      .then((c) => {
        if (c && c.ok) {
          this.updateCalibrationUI({
            tilt_home: (c.esp32_cal && c.esp32_cal.tilt_home !== undefined) ? c.esp32_cal.tilt_home : c.tilt_home,
            tilt_min: (c.esp32_cal && c.esp32_cal.tilt_min !== undefined) ? c.esp32_cal.tilt_min : c.tilt_min,
            tilt_max: (c.esp32_cal && c.esp32_cal.tilt_max !== undefined) ? c.esp32_cal.tilt_max : c.tilt_max,
            opt_center_y: (c.esp32_cal && c.esp32_cal.opt_center_y !== undefined) ? c.esp32_cal.opt_center_y : c.opt_center_y,
            tilt_invert: (c.esp32_cal && c.esp32_cal.tilt_invert !== undefined) ? c.esp32_cal.tilt_invert : c.tilt_invert,
          });
        }
      })
      .catch(() => {});

    const btnRefresh = document.getElementById('btn-cal-refresh');
    if (btnRefresh) {
      btnRefresh.addEventListener('click', () => {
        this.dispatchBenchCommand('cal get');
      });
    }

    const btnReset = document.getElementById('btn-cal-reset');
    if (btnReset) {
      btnReset.addEventListener('click', () => {
        if (confirm('Reset all calibration parameters to factory defaults?')) {
          this.dispatchBenchCommand('cal reset');
        }
      });
    }
  }

  updateCalibrationUI(data) {
    const setVal = (id, val) => {
      const el = document.getElementById(id);
      if (el && val !== undefined && document.activeElement !== el) el.value = val;
    };
    const setText = (id, txt) => {
      const el = document.getElementById(id);
      if (el && txt !== undefined) el.textContent = txt;
    };

    setVal('cal-in-us-front', data.us_front_offset);
    setVal('cal-in-us-left', data.us_left_offset);
    setVal('cal-in-us-right', data.us_right_offset);
    setVal('cal-in-obs-front', data.obstacle_front_cm);
    setVal('cal-in-tilt-home', data.tilt_home);
    setVal('cal-in-tilt-min', data.tilt_min);
    setVal('cal-in-tilt-max', data.tilt_max);
    setVal('cal-in-opt-y', data.opt_center_y);
    const invEl = document.getElementById('cal-in-tilt-inv');
    if (invEl && data.tilt_invert !== undefined && document.activeElement !== invEl) {
      invEl.checked = Boolean(data.tilt_invert);
    }
    setVal('cal-in-trig-eng', data.trigger_engaged);
    setVal('cal-in-m-left', data.motor_left_trim);
    setVal('cal-in-m-right', data.motor_right_trim);

    setText('cal-val-gx', (data.gyro_x_offset !== undefined) ? Number(data.gyro_x_offset).toFixed(1) : '0.0');
    setText('cal-val-gy', (data.gyro_y_offset !== undefined) ? Number(data.gyro_y_offset).toFixed(1) : '0.0');
    setText('cal-val-gz', (data.gyro_z_offset !== undefined) ? Number(data.gyro_z_offset).toFixed(1) : '0.0');
    setText('cal-val-pitch', (data.pitch_offset !== undefined) ? Number(data.pitch_offset).toFixed(1) : '0.0');
    setText('cal-val-roll', (data.roll_offset !== undefined) ? Number(data.roll_offset).toFixed(1) : '0.0');

    const badge = document.getElementById('cal-status-badge');
    if (badge) {
      badge.textContent = 'NVS SYNCED';
      badge.className = 'status-pill-outline pill-green-outline';
      setTimeout(() => { badge.textContent = 'NVS LOADED'; }, 3000);
    }
  }

  downloadSessionLogs() {
    const exportData = {
      generator: 'BANTAY-SUNOG SAGIP-X Telemetry Suite',
      sessionExportTime: new Date().toISOString(),
      hardwareLink: {
        connected: this.physicalHardwareConnected,
        port: this.physicalHardwarePort || 'None Detected',
        baud: this.physicalHardwareBaud
      },
      piLogsCount: this.piLogs.length,
      espLogsCount: this.espLogs.length,
      historyCount: this.telemetryHistory.length,
      piLogs: this.piLogs,
      espLogs: this.espLogs,
      telemetryHistory: this.telemetryHistory
    };

    const jsonStr = JSON.stringify(exportData, null, 2);
    const blob = new Blob([jsonStr], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    const d = new Date();
    const dateStr = d.toISOString().replace(/[:.]/g, '-').slice(0, 19);
    a.href = url;
    a.download = `bantay_sunog_telemetry_${dateStr}.json`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }
}


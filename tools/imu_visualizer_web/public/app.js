import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// ================== UI 元素 ==================
const elScene = document.getElementById('scene3d');
const elDot = document.getElementById('statusDot');
const elChip = document.getElementById('chipBadge');
const elFilterBadge = document.getElementById('filterBadge');
const elToast = document.getElementById('statusToast');
const elModeTip = document.getElementById('modeTip');
const elTemp = document.getElementById('tempVal');
const elFps = document.getElementById('fpsVal');

const elPitch = document.getElementById('valPitch');
const elRoll = document.getElementById('valRoll');
const elYaw = document.getElementById('valYaw');

const elAmag = document.getElementById('valAmag');
const elAx = document.getElementById('valAx');
const elAy = document.getElementById('valAy');
const elAz = document.getElementById('valAz');
const barAx = document.getElementById('barAx');
const barAy = document.getElementById('barAy');
const barAz = document.getElementById('barAz');

const elGx = document.getElementById('valGx');
const elGy = document.getElementById('valGy');
const elGz = document.getElementById('valGz');
const barGx = document.getElementById('barGx');
const barGy = document.getElementById('barGy');
const barGz = document.getElementById('barGz');

const btnZero = document.getElementById('btnZero');
const btnDemo = document.getElementById('btnDemo');
const btnSerial = document.getElementById('btnSerial');
const modeButtons = [...document.querySelectorAll('#modeGroup button')];
const accelCanvas = document.getElementById('accelChart');
const accelCtx = accelCanvas.getContext('2d');
const gyroCanvas = document.getElementById('gyroChart');
const gyroCtx = gyroCanvas.getContext('2d');

const MODE_TIPS = {
  raw_acc: '<strong>原始加速度计（零滤波 · 四元数无跳变）</strong>：直接用原始 <code>(ax, ay, az)</code> 对齐重力！立着/倒扣都不跳，用力晃动就能亲眼看到加速度计的原始噪声与晃动干扰。',
  raw_gyro: '<strong>原始陀螺仪积分（零滤波 · 四元数无万向锁）</strong>：直接对原始 <code>(gx, gy, gz)</code> 做 3D 旋转积分，极其跟手丝滑，但放着不动就能肉眼看到未校准零偏带来的漂移！',
  fused: '<strong>四元数互补滤波对比</strong>：98% 陀螺仪动态旋转 + 2% 加速度计重力拉正，对比一下就知道为什么飞控/手机一定要融合两者。',
};

// ================== Three.js 场景 + 你的真实桌面建模 ==================
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xdbe4f0);
scene.fog = new THREE.Fog(0xdbe4f0, 14, 28);

const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 100);
camera.position.set(1.2, 5.2, 6.4);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
elScene.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.2, 0.5, 0);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.49;
controls.minDistance = 2.4;
controls.maxDistance = 14;

// 明亮教室桌面光照
scene.add(new THREE.HemisphereLight(0xf8fafc, 0x94a3b8, 0.95));
const sun = new THREE.DirectionalLight(0xffffff, 1.15);
sun.position.set(4.5, 9, 5.5);
sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
sun.shadow.camera.near = 1;
sun.shadow.camera.far = 22;
const dCam = 7;
sun.shadow.camera.left = -dCam;
sun.shadow.camera.right = dCam;
sun.shadow.camera.top = dCam;
sun.shadow.camera.bottom = -dCam;
scene.add(sun);

// --- 1. 白色磨砂教室桌面 ---
const DESK_Y = 0;
const deskMesh = new THREE.Mesh(
  new THREE.BoxGeometry(16, 0.3, 11),
  new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.72, metalness: 0.02 })
);
deskMesh.position.set(0, DESK_Y - 0.15, -0.5);
deskMesh.receiveShadow = true;
scene.add(deskMesh);

const subtleGrid = new THREE.GridHelper(12, 24, 0xcbd5e1, 0xe2e8f0);
subtleGrid.position.set(0, DESK_Y + 0.003, -0.5);
scene.add(subtleGrid);

// --- 2. 右后方黑色游戏本（还原你桌上的笔记本位置） ---
const laptopGroup = new THREE.Group();
laptopGroup.position.set(3.8, DESK_Y, -2.5);
laptopGroup.rotation.y = -0.32;
scene.add(laptopGroup);

const laptopBase = new THREE.Mesh(
  new THREE.BoxGeometry(4.4, 0.22, 3.0),
  new THREE.MeshStandardMaterial({ color: 0x1e222a, roughness: 0.45, metalness: 0.35 })
);
laptopBase.position.y = 0.11;
laptopBase.castShadow = true;
laptopBase.receiveShadow = true;
laptopGroup.add(laptopBase);

// 键盘区凹槽示意
const kbDeck = new THREE.Mesh(
  new THREE.BoxGeometry(3.8, 0.02, 1.35),
  new THREE.MeshStandardMaterial({ color: 0x111318, roughness: 0.7 })
);
kbDeck.position.set(0, 0.225, -0.25);
laptopGroup.add(kbDeck);

// 触控板
const trackpad = new THREE.Mesh(
  new THREE.BoxGeometry(1.15, 0.015, 0.72),
  new THREE.MeshStandardMaterial({ color: 0x262b35, roughness: 0.35 })
);
trackpad.position.set(0, 0.225, 0.92);
laptopGroup.add(trackpad);

// 打开的笔记本屏幕
const screenPivot = new THREE.Group();
screenPivot.position.set(0, 0.22, -1.45);
screenPivot.rotation.x = -0.22;
laptopGroup.add(screenPivot);

const lid = new THREE.Mesh(
  new THREE.BoxGeometry(4.4, 2.7, 0.1),
  new THREE.MeshStandardMaterial({ color: 0x1a1e26, roughness: 0.4, metalness: 0.4 })
);
lid.position.set(0, 1.35, 0);
lid.castShadow = true;
screenPivot.add(lid);

const display = new THREE.Mesh(
  new THREE.PlaneGeometry(4.1, 2.35),
  new THREE.MeshStandardMaterial({ color: 0x0f172a, emissive: 0x1e3a5f, emissiveIntensity: 0.55, roughness: 0.2 })
);
display.position.set(0, 1.38, 0.055);
screenPivot.add(display);

// --- 3. 左侧黑色 STM32 PY_YSU_F411 主控板（平放桌面，USB线连向左下） ---
const mcuGroup = new THREE.Group();
mcuGroup.position.set(-2.9, DESK_Y, 0.35);
mcuGroup.rotation.y = 0.18;
scene.add(mcuGroup);

const mcuPcb = new THREE.Mesh(
  new THREE.BoxGeometry(1.5, 0.1, 3.1),
  new THREE.MeshStandardMaterial({ color: 0x151820, roughness: 0.45, metalness: 0.15 })
);
mcuPcb.position.y = 0.05;
mcuPcb.castShadow = true;
mcuPcb.receiveShadow = true;
mcuGroup.add(mcuPcb);

// MCU 旋转 45° 的 STM32 芯片
const stmChip = new THREE.Mesh(
  new THREE.BoxGeometry(0.45, 0.06, 0.45),
  new THREE.MeshStandardMaterial({ color: 0x22262e, roughness: 0.35 })
);
stmChip.position.set(0, 0.13, -0.1);
stmChip.rotation.y = Math.PI / 4;
mcuGroup.add(stmChip);

// Type-C 金属外壳 + 黑色 USB 线
const usbPort = new THREE.Mesh(
  new THREE.BoxGeometry(0.54, 0.18, 0.44),
  new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.85, roughness: 0.25 })
);
usbPort.position.set(-0.22, 0.15, 1.45);
mcuGroup.add(usbPort);

const usbPlug = new THREE.Mesh(
  new THREE.BoxGeometry(0.46, 0.22, 0.65),
  new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.5 })
);
usbPlug.position.set(-0.22, 0.15, 1.98);
mcuGroup.add(usbPlug);

const usbCableCurve = new THREE.CatmullRomCurve3([
  new THREE.Vector3(-0.22, 0.14, 2.3),
  new THREE.Vector3(-0.35, 0.1, 3.2),
  new THREE.Vector3(-0.9, 0.08, 4.3),
]);
const usbCable = new THREE.Mesh(
  new THREE.TubeGeometry(usbCableCurve, 16, 0.07, 8, false),
  new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.7 })
);
mcuGroup.add(usbCable);

// 主板红色 PWR 指示灯（常亮）
const pwrLed = new THREE.Mesh(
  new THREE.BoxGeometry(0.1, 0.05, 0.14),
  new THREE.MeshStandardMaterial({ color: 0xff2233, emissive: 0xff2233, emissiveIntensity: 2.2 })
);
pwrLed.position.set(-0.46, 0.12, -1.25);
mcuGroup.add(pwrLed);

// 主板左右两排排针
for (const sideX of [-0.62, 0.62]) {
  const row = new THREE.Mesh(
    new THREE.BoxGeometry(0.12, 0.16, 2.75),
    new THREE.MeshStandardMaterial({ color: 0x1f2430, roughness: 0.6 })
  );
  row.position.set(sideX, 0.16, 0.02);
  mcuGroup.add(row);
}

// --- 4. 桌面中央：可 360° 自由旋转的蓝色 MPU-9250/6500 小板 ---
const boardPivot = new THREE.Group();
boardPivot.position.set(0.15, 1.45, 0.25); // 略悬空于桌面上方，方便 360° 翻转不穿模
scene.add(boardPivot);

function makeSilkscreenTexture() {
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 850;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#0f4c9a';
  ctx.fillRect(0, 0, c.width, c.height);

  ctx.strokeStyle = 'rgba(90, 175, 255, 0.3)';
  ctx.lineWidth = 4;
  for (let i = 0; i < 10; i++) {
    const y = 70 + i * 74;
    ctx.beginPath();
    ctx.moveTo(42, y);
    ctx.lineTo(190, y);
    ctx.lineTo(240, 390 + (i - 4.5) * 14);
    ctx.stroke();
  }

  for (const hy of [96, 754]) {
    ctx.beginPath(); ctx.arc(428, hy, 54, 0, Math.PI * 2);
    ctx.fillStyle = '#d4af37'; ctx.fill();
    ctx.beginPath(); ctx.arc(428, hy, 35, 0, Math.PI * 2);
    ctx.fillStyle = '#e2e8f0'; ctx.fill();
  }

  const pinLabels = ['VCC', 'GND', 'SCL', 'SDA', 'EDA', 'ECL', 'AD0', 'INT', 'NCS', 'FSYNC'];
  ctx.font = 'bold 28px Consolas, monospace';
  ctx.textBaseline = 'middle';
  pinLabels.forEach((lbl, i) => {
    const y = 70 + i * 74;
    ctx.fillStyle = i < 4 ? '#fde68a' : '#e2e8f0';
    ctx.fillText(lbl, 68, y);
  });

  ctx.save();
  ctx.translate(458, 430);
  ctx.rotate(-Math.PI / 2);
  ctx.fillStyle = '#ffffff';
  ctx.font = 'bold 34px Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.fillText('MPU-9250/6500', 0, 0);
  ctx.restore();

  ctx.strokeStyle = '#ffffff';
  ctx.fillStyle = '#ffffff';
  ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(290, 748); ctx.lineTo(358, 748); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(358, 748); ctx.lineTo(344, 740); ctx.lineTo(344, 756); ctx.closePath(); ctx.fill();
  ctx.font = 'bold 26px Consolas, monospace';
  ctx.fillText('X', 354, 725);
  ctx.beginPath(); ctx.moveTo(290, 748); ctx.lineTo(290, 680); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(290, 680); ctx.lineTo(282, 694); ctx.lineTo(298, 694); ctx.closePath(); ctx.fill();
  ctx.fillText('Y', 260, 688);
  ctx.beginPath(); ctx.arc(290, 748, 8, 0, Math.PI * 2); ctx.stroke();
  ctx.fillText('Z', 256, 754);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

const PCB_W = 1.45;
const PCB_L = 2.4;
const PCB_T = 0.12;

const pcbMatSide = new THREE.MeshStandardMaterial({ color: 0x0d3f80, roughness: 0.45 });
const pcbMatTop = new THREE.MeshStandardMaterial({ map: makeSilkscreenTexture(), roughness: 0.38 });
const pcbMatBot = new THREE.MeshStandardMaterial({ color: 0x0b356e, roughness: 0.5 });

const pcb = new THREE.Mesh(
  new THREE.BoxGeometry(PCB_W, PCB_T, PCB_L),
  [pcbMatSide, pcbMatSide, pcbMatTop, pcbMatBot, pcbMatSide, pcbMatSide]
);
pcb.castShadow = true;
boardPivot.add(pcb);

const chip = new THREE.Mesh(
  new THREE.BoxGeometry(0.34, 0.07, 0.34),
  new THREE.MeshStandardMaterial({ color: 0x181b22, roughness: 0.35 })
);
chip.position.set(0.04, PCB_T / 2 + 0.035, 0.02);
boardPivot.add(chip);

const tantCap = new THREE.Mesh(
  new THREE.BoxGeometry(0.2, 0.12, 0.36),
  new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35 })
);
tantCap.position.set(0.44, PCB_T / 2 + 0.06, 0.02);
boardPivot.add(tantCap);

const ldo = new THREE.Mesh(
  new THREE.BoxGeometry(0.22, 0.09, 0.26),
  new THREE.MeshStandardMaterial({ color: 0x1f2430, roughness: 0.4 })
);
ldo.position.set(0.04, PCB_T / 2 + 0.045, -0.86);
boardPivot.add(ldo);

// 左侧 10P 排针 + 4 根动态连接到主控板的杜邦线锚点
const headerBar = new THREE.Mesh(
  new THREE.BoxGeometry(0.18, 0.2, 2.15),
  new THREE.MeshStandardMaterial({ color: 0x171920, roughness: 0.6 })
);
headerBar.position.set(-PCB_W / 2 + 0.09, PCB_T / 2 + 0.1, 0);
boardPivot.add(headerBar);

const pinMat = new THREE.MeshStandardMaterial({ color: 0xdbe3ee, metalness: 0.85, roughness: 0.2 });
const wireAnchorLocal = [];
for (let i = 0; i < 10; i++) {
  const z = -0.95 + i * 0.21;
  const pin = new THREE.Mesh(new THREE.BoxGeometry(0.44, 0.045, 0.045), pinMat);
  pin.position.set(-PCB_W / 2 - 0.13, PCB_T / 2 + 0.11, z);
  boardPivot.add(pin);
  if (i < 4) {
    const plug = new THREE.Mesh(
      new THREE.BoxGeometry(0.26, 0.11, 0.11),
      new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.55 })
    );
    plug.position.set(-PCB_W / 2 - 0.34, PCB_T / 2 + 0.11, z);
    boardPivot.add(plug);
    wireAnchorLocal.push(new THREE.Vector3(-PCB_W / 2 - 0.46, PCB_T / 2 + 0.11, z));
  }
}

// 4 根实时跟随板子摆动的杜邦线（连回桌面上的 STM32 主板）
const wireColors = [0xef4444, 0x1e293b, 0xeab308, 0x16a34a]; // VCC红, GND黑, SCL黄, SDA绿
const mcuPinTargets = [
  new THREE.Vector3(-2.35, 0.25, -0.55),
  new THREE.Vector3(-2.32, 0.25, -0.25),
  new THREE.Vector3(-2.22, 0.25, 0.55),
  new THREE.Vector3(-2.18, 0.25, 0.82),
];
const dynamicWires = wireColors.map((col) => {
  const geom = new THREE.BufferGeometry();
  const pts = new Float32Array(21 * 3);
  geom.setAttribute('position', new THREE.BufferAttribute(pts, 3));
  const mat = new THREE.LineBasicMaterial({ color: col, linewidth: 2 });
  const line = new THREE.Line(geom, mat);
  scene.add(line);
  return line;
});

function updateDynamicWires() {
  boardPivot.updateMatrixWorld();
  const tmpStart = new THREE.Vector3();
  const tmpMid = new THREE.Vector3();
  for (let i = 0; i < 4; i++) {
    tmpStart.copy(wireAnchorLocal[i]).applyMatrix4(boardPivot.matrixWorld);
    const end = mcuPinTargets[i];
    tmpMid.addVectors(tmpStart, end).multiplyScalar(0.5);
    tmpMid.y = Math.max(0.22, Math.min(tmpStart.y, end.y) + 0.35 + i * 0.06);
    const curve = new THREE.QuadraticBezierCurve3(tmpStart, tmpMid, end);
    const sampled = curve.getPoints(20);
    const attr = dynamicWires[i].geometry.attributes.position;
    for (let j = 0; j < sampled.length; j++) {
      attr.setXYZ(j, sampled[j].x, sampled[j].y, sampled[j].z);
    }
    attr.needsUpdate = true;
  }
}

// 三色坐标轴 + 黄色原始加速度矢量
const arrowX = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0.1, 0), 1.4, 0xff5c72, 0.22, 0.12);
const arrowY = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0.1, 0), 1.75, 0x34d399, 0.22, 0.12);
const arrowZ = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0.1, 0), 1.35, 0x38bdf8, 0.22, 0.12);
const arrowAccel = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0.1, 0), 1.2, 0xf59e0b, 0.22, 0.12);
boardPivot.add(arrowX, arrowY, arrowZ, arrowAccel);

// ================== 四元数姿态解算（零万向锁、零 180° 跳变！） ==================
const WORLD_UP = new THREE.Vector3(0, 1, 0);
const qRawAcc = new THREE.Quaternion();
const qRawGyro = new THREE.Quaternion();
const qFused = new THREE.Quaternion();
const tmpEuler = new THREE.Euler(0, 0, 0, 'YXZ');
const tmpVec = new THREE.Vector3();
const tmpDq = new THREE.Quaternion();

let viewMode = 'raw_acc';
let demoMode = false;
let serialPaused = false;
let hasInitPose = false;

const latest = { ax: 0, ay: 0, az: 1, gx: 0, gy: 0, gz: 0, t: 25, dt: 10 };
let packetCount = 0;
let currentHz = 0;
let lastHzTs = performance.now();
let lastUiTs = 0;

const HIST_LEN = 140;
const histAx = new Array(HIST_LEN).fill(0);
const histAy = new Array(HIST_LEN).fill(0);
const histAz = new Array(HIST_LEN).fill(1);
const histGx = new Array(HIST_LEN).fill(0);
const histGy = new Array(HIST_LEN).fill(0);
const histGz = new Array(HIST_LEN).fill(0);

function accelToQuat(ax, ay, az, outQuat) {
  // 板子局部重力方向映射至 Three.js 局部坐标 (ax, az, -ay)
  tmpVec.set(ax, az, -ay);
  const len = tmpVec.length();
  if (len < 0.08) return false;
  tmpVec.divideScalar(len);
  if (tmpVec.y < -0.9995) {
    outQuat.setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI);
  } else {
    outQuat.setFromUnitVectors(tmpVec, WORLD_UP);
  }
  return true;
}

function integrateGyroQuat(qTarget, gx, gy, gz, dtSec) {
  // 局部角速度（板子 +X -> Three +X, +Y -> Three -Z, +Z -> Three +Y）
  const DEG = Math.PI / 180;
  tmpVec.set(gx * DEG, gz * DEG, -gy * DEG);
  const speed = tmpVec.length();
  if (speed > 1e-6) {
    tmpVec.divideScalar(speed);
    tmpDq.setFromAxisAngle(tmpVec, speed * dtSec);
    qTarget.multiply(tmpDq).normalize();
  }
}

function ingestSample(d) {
  latest.ax = d.ax;
  latest.ay = d.ay;
  latest.az = d.az;
  latest.gx = d.gx;
  latest.gy = d.gy;
  latest.gz = d.gz;
  latest.t = d.t;
  latest.dt = d.dt || 10;

  histAx.push(d.ax); if (histAx.length > HIST_LEN) histAx.shift();
  histAy.push(d.ay); if (histAy.length > HIST_LEN) histAy.shift();
  histAz.push(d.az); if (histAz.length > HIST_LEN) histAz.shift();
  histGx.push(d.gx); if (histGx.length > HIST_LEN) histGx.shift();
  histGy.push(d.gy); if (histGy.length > HIST_LEN) histGy.shift();
  histGz.push(d.gz); if (histGz.length > HIST_LEN) histGz.shift();

  const dtSec = Math.min(0.1, Math.max(0.001, latest.dt / 1000));
  const validAcc = accelToQuat(d.ax, d.ay, d.az, qRawAcc);

  if (!hasInitPose || d.rst === 1) {
    if (validAcc) {
      qRawGyro.copy(qRawAcc);
      qFused.copy(qRawAcc);
      hasInitPose = true;
    }
  } else {
    // 1. 纯陀螺仪四元数积分（无滤波）
    integrateGyroQuat(qRawGyro, d.gx, d.gy, d.gz, dtSec);
    // 2. 四元数互补融合（陀螺仪积分 + 2% 重力倾角修正）
    integrateGyroQuat(qFused, d.gx, d.gy, d.gz, dtSec);
    if (validAcc) {
      // 只修正倾斜方向，保留陀螺仪偏航角
      const curUpWorld = new THREE.Vector3(d.ax, d.az, -d.ay).normalize().applyQuaternion(qFused);
      const corrQ = new THREE.Quaternion().setFromUnitVectors(curUpWorld, WORLD_UP);
      const smallCorr = new THREE.Quaternion().slerpQuaternions(new THREE.Quaternion(), corrQ, 0.03);
      qFused.premultiply(smallCorr).normalize();
    }
  }

  packetCount++;
  const now = performance.now();
  if (now - lastHzTs >= 1000) {
    currentHz = packetCount;
    packetCount = 0;
    lastHzTs = now;
  }
}

// ================== 绘图与低频 DOM 刷新（完全不阻塞 60 FPS 渲染） ==================
function setStatus(kind, text) {
  elDot.className = 'dot ' + (kind === 'ok' ? 'ok' : kind === 'err' ? 'err' : kind === 'demo' ? 'demo' : '');
  elToast.className = 'status-toast ' + (kind === 'ok' ? 'ok' : kind === 'err' ? 'err' : '');
  elToast.textContent = text;
}

function updateBar(el, val, maxAbs) {
  const c = Math.max(-1, Math.min(1, val / maxAbs));
  const pct = Math.abs(c) * 50;
  el.style.left = (c >= 0 ? 50 : 50 - pct) + '%';
  el.style.width = pct + '%';
}

function drawChart(ctx, canvas, arrX, arrY, arrZ, maxVal) {
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = 'rgba(255,255,255,0.14)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, h / 2);
  ctx.lineTo(w, h / 2);
  ctx.stroke();

  const drawOne = (arr, color) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const x = (i / (arr.length - 1)) * w;
      const v = Math.max(-maxVal, Math.min(maxVal, arr[i]));
      const y = h / 2 - (v / maxVal) * (h * 0.44);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };
  drawOne(arrX, '#ff5c72');
  drawOne(arrY, '#34d399');
  drawOne(arrZ, '#38bdf8');
}

function refreshUI() {
  const activeQ = viewMode === 'raw_acc' ? qRawAcc : (viewMode === 'raw_gyro' ? qRawGyro : qFused);
  tmpEuler.setFromQuaternion(activeQ, 'YXZ');
  const R2D = 180 / Math.PI;
  elPitch.textContent = (tmpEuler.x * R2D).toFixed(1) + '°';
  elRoll.textContent = (-tmpEuler.z * R2D).toFixed(1) + '°';
  elYaw.textContent = (tmpEuler.y * R2D).toFixed(1) + '°';
  elTemp.textContent = latest.t.toFixed(1) + ' °C';
  elFps.textContent = currentHz + ' Hz';

  const aMag = Math.hypot(latest.ax, latest.ay, latest.az);
  elAmag.textContent = '|a| = ' + aMag.toFixed(2) + ' g';
  elAx.textContent = latest.ax.toFixed(3);
  elAy.textContent = latest.ay.toFixed(3);
  elAz.textContent = latest.az.toFixed(3);
  updateBar(barAx, latest.ax, 2.0);
  updateBar(barAy, latest.ay, 2.0);
  updateBar(barAz, latest.az, 2.0);

  elGx.textContent = latest.gx.toFixed(1);
  elGy.textContent = latest.gy.toFixed(1);
  elGz.textContent = latest.gz.toFixed(1);
  updateBar(barGx, latest.gx, 250);
  updateBar(barGy, latest.gy, 250);
  updateBar(barGz, latest.gz, 250);

  drawChart(accelCtx, accelCanvas, histAx, histAy, histAz, 2.0);
  drawChart(gyroCtx, gyroCanvas, histGx, histGy, histGz, 250);
}

// ================== WebSocket 接收（零 DOM 阻塞） ==================
function connectWS() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const ws = new WebSocket(`${proto}//${location.host}/ws`);

  ws.onmessage = (ev) => {
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }

    if (msg._status) {
      if (msg._status === 'connected') {
        if (!demoMode) setStatus('ok', `已连接 ${msg.port}，等待原始数据流...`);
      } else if (msg._status === 'paused') {
        if (!demoMode) setStatus('warn', msg.msg || '串口已释放');
      } else if (msg._status === 'error') {
        if (!demoMode) setStatus('err', `串口失败 (${msg.port}): ${msg.msg}`);
      } else {
        if (!demoMode) setStatus('warn', msg.msg || '等待主控板接入...');
      }
      return;
    }
    if (msg.err) {
      if (!demoMode) setStatus('err', `板载报错: ${msg.err}`);
      return;
    }
    if (typeof msg.ax === 'number') {
      if (demoMode) {
        demoMode = false;
        btnDemo.classList.remove('active');
        btnDemo.textContent = '模拟演示: 关';
      }
      if (msg.chip) elChip.textContent = msg.chip;
      setStatus('ok', `实时原始流 (${msg._port || 'COM'}) · 零滤波直出`);
      ingestSample(msg);
    }
  };

  ws.onclose = () => {
    if (!demoMode) setStatus('warn', '连接断开，正在重连...');
    setTimeout(connectWS, 1000);
  };
}
connectWS();

// ================== 交互按钮 ==================
modeButtons.forEach((btn) => {
  btn.addEventListener('click', () => {
    modeButtons.forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    viewMode = btn.dataset.mode;
    elModeTip.innerHTML = MODE_TIPS[viewMode];
    elFilterBadge.textContent = viewMode === 'fused' ? '互补滤波对比' : '无滤波 RAW';
  });
});

btnZero.addEventListener('click', () => {
  qRawGyro.copy(qRawAcc);
  qFused.copy(qRawAcc);
  controls.target.set(0.2, 0.5, 0);
  camera.position.set(1.2, 5.2, 6.4);
});

btnDemo.addEventListener('click', () => {
  demoMode = !demoMode;
  btnDemo.classList.toggle('active', demoMode);
  btnDemo.textContent = demoMode ? '模拟演示: 开' : '模拟演示: 关';
  if (demoMode) {
    elChip.textContent = '模拟 MPU-6500';
    setStatus('demo', '模拟演示中');
  }
});

btnSerial.addEventListener('click', async () => {
  serialPaused = !serialPaused;
  await fetch(serialPaused ? '/api/serial/stop' : '/api/serial/start').catch(() => {});
  btnSerial.textContent = serialPaused ? '重连串口' : '释放串口';
  btnSerial.classList.toggle('active', serialPaused);
});

// ================== 60 FPS 主渲染循环 ==================
let demoT = 0;
let lastAnimTs = performance.now();

function resize() {
  const w = elScene.clientWidth;
  const h = elScene.clientHeight;
  if (w > 0 && h > 0) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }
}
window.addEventListener('resize', resize);
resize();

function animate(ts) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (ts - lastAnimTs) / 1000);
  lastAnimTs = ts;

  if (demoMode) {
    demoT += dt;
    const p = Math.sin(demoT * 1.4) * 35 * Math.PI / 180;
    const r = Math.cos(demoT * 1.1) * 30 * Math.PI / 180;
    ingestSample({
      ax: -Math.sin(r) * Math.cos(p),
      ay: Math.sin(p),
      az: Math.cos(p) * Math.cos(r),
      gx: Math.cos(demoT * 1.4) * 49 + 2.4,
      gy: -Math.sin(demoT * 1.1) * 33 + 1.8,
      gz: Math.cos(demoT * 0.6) * 20 - 1.9,
      t: 26.5,
      dt: dt * 1000,
    });
  }

  // 直接应用四元数到 3D 板子
  const activeQ = viewMode === 'raw_acc' ? qRawAcc : (viewMode === 'raw_gyro' ? qRawGyro : qFused);
  boardPivot.quaternion.copy(activeQ);

  // 更新原始加速度矢量箭头
  const aVec = new THREE.Vector3(latest.ax, latest.az, -latest.ay);
  const aMag = aVec.length();
  if (aMag > 0.05) {
    arrowAccel.setDirection(aVec.clone().normalize());
    arrowAccel.setLength(Math.min(2.4, Math.max(0.35, aMag * 1.25)), 0.22, 0.12);
  }

  updateDynamicWires();
  controls.update();
  renderer.render(scene, camera);

  // DOM 数值与波形 20 Hz 节流刷新，彻底杜绝页面卡顿
  if (ts - lastUiTs >= 50) {
    lastUiTs = ts;
    refreshUI();
  }
}

animate(performance.now());

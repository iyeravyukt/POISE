// POISE arm viewer: loads the generated URDF and gives each joint a slider.
// The URDF is generated from model/poise_arm.toml; this file knows nothing
// about the arm's dimensions and reads joint names and limits from the URDF.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

const JOINTS = [
  { name: 'rail', label: 'Rail', unit: 'mm' },
  { name: 'turret', label: 'J0 turret', unit: 'deg' },
  { name: 'shoulder', label: 'J1 shoulder', unit: 'deg' },
  { name: 'elbow', label: 'J2 elbow', unit: 'deg' },
  { name: 'wrist', label: 'J3 wrist', unit: 'deg' },
];

// "Probe down" preset: tool pointing straight down, arm reaching out.
// Angles in degrees; pitch = shoulder + elbow + wrist = -90.
const PROBE_POSE = { rail: 0.5, turret: 0, shoulder: 20, elbow: -80, wrist: -30 };

const deg = (r) => (r * 180) / Math.PI;
const rad = (d) => (d * Math.PI) / 180;

function mount(root) {
  const canvasHost = root.querySelector('.pv-canvas');
  const sliderHost = root.querySelector('.pv-sliders');
  const status = root.querySelector('.pv-status');
  const out = Object.fromEntries(
    [...root.querySelectorAll('[data-out]')].map((el) => [el.dataset.out, el]),
  );

  const params = new URLSearchParams(window.location.search);
  const urdfUrl = params.get('urdf') || root.dataset.urdf || '../urdf/poise.urdf';

  // --- scene ---------------------------------------------------------------
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  canvasHost.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf4f3f0);

  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 50);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;

  scene.add(new THREE.HemisphereLight(0xffffff, 0xb9b4aa, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.8);
  sun.position.set(1.5, 3, 2);
  scene.add(sun);

  // Robot frame is z-up (ROS convention); three.js is y-up.
  const world = new THREE.Group();
  world.rotation.x = -Math.PI / 2;
  scene.add(world);

  // --- request render on demand -----------------------------------------------
  let needsRender = true;
  const requestRender = () => {
    needsRender = true;
  };
  controls.addEventListener('change', requestRender);

  function resize() {
    const w = canvasHost.clientWidth || 1;
    const h = canvasHost.clientHeight || 1;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    requestRender();
  }
  new ResizeObserver(resize).observe(canvasHost);

  let robot = null;
  const sliders = {};
  let demo = null;

  function setJoint(name, value) {
    if (!robot) return;
    robot.setJointValue(name, value);
    const s = sliders[name];
    if (s) {
      s.input.value = String(value);
      s.value.textContent =
        s.unit === 'mm' ? `${(value * 1000).toFixed(0)} mm` : `${deg(value).toFixed(1)}°`;
    }
    requestRender();
  }

  function updateReadout() {
    if (!robot || !robot.links.tool_tip) return;
    robot.updateMatrixWorld(true);
    const tip = new THREE.Vector3();
    robot.links.tool_tip.getWorldPosition(tip);
    world.worldToLocal(tip);
    out.x.textContent = `${(tip.x * 1000).toFixed(0)} mm`;
    out.y.textContent = `${(tip.y * 1000).toFixed(0)} mm`;
    out.z.textContent = `${(tip.z * 1000).toFixed(0)} mm`;
    const j = robot.joints;
    const pitch = j.shoulder.angle + j.elbow.angle + j.wrist.angle;
    out.pitch.textContent = `${deg(pitch).toFixed(1)}°`;
  }

  function buildSliders() {
    for (const spec of JOINTS) {
      const joint = robot.joints[spec.name];
      if (!joint) continue;
      const lo = Number(joint.limit.lower);
      const hi = Number(joint.limit.upper);
      const wrap = document.createElement('div');
      wrap.className = 'pv-slider';
      const id = `pv-${spec.name}`;
      wrap.innerHTML = `<label for="${id}"><span>${spec.label}</span><span></span></label>`;
      const input = document.createElement('input');
      Object.assign(input, { type: 'range', id, min: lo, max: hi, step: (hi - lo) / 1000 });
      wrap.appendChild(input);
      sliderHost.appendChild(wrap);
      sliders[spec.name] = { input, value: wrap.querySelector('label span:last-child'), ...spec };
      input.addEventListener('input', () => {
        stopDemo();
        setJoint(spec.name, Number(input.value));
      });
    }
  }

  function applyPose(pose) {
    for (const spec of JOINTS) {
      const v = pose[spec.name] ?? 0;
      setJoint(spec.name, spec.unit === 'mm' ? v : rad(v));
    }
  }

  function clampToLimits(name, value) {
    const lim = robot.joints[name].limit;
    return Math.min(Math.max(value, Number(lim.lower)), Number(lim.upper));
  }

  // Joint-space sweep through the limits, so the range of motion is visible.
  function startDemo(button) {
    const t0 = performance.now();
    const railMid = (Number(robot.joints.rail.limit.lower) + Number(robot.joints.rail.limit.upper)) / 2;
    const railAmp = (Number(robot.joints.rail.limit.upper) - Number(robot.joints.rail.limit.lower)) * 0.4;
    demo = {
      button,
      step(now) {
        const t = (now - t0) / 1000;
        setJoint('rail', clampToLimits('rail', railMid + railAmp * Math.sin(t * 0.4)));
        setJoint('turret', clampToLimits('turret', rad(50) * Math.sin(t * 0.55)));
        setJoint('shoulder', clampToLimits('shoulder', rad(25 + 30 * Math.sin(t * 0.7))));
        setJoint('elbow', clampToLimits('elbow', rad(-70 + 40 * Math.sin(t * 0.9 + 1))));
        const pitchTarget = rad(-90);
        const j = robot.joints;
        setJoint('wrist', clampToLimits('wrist', pitchTarget - j.shoulder.angle - j.elbow.angle));
      },
    };
    button.setAttribute('aria-pressed', 'true');
  }

  function stopDemo() {
    if (!demo) return;
    demo.button.setAttribute('aria-pressed', 'false');
    demo = null;
  }

  root.querySelector('[data-action="home"]').addEventListener('click', () => {
    stopDemo();
    applyPose({});
  });
  root.querySelector('[data-action="probe"]').addEventListener('click', () => {
    stopDemo();
    applyPose(PROBE_POSE);
  });
  root.querySelector('[data-action="demo"]').addEventListener('click', (e) => {
    if (demo) stopDemo();
    else if (robot) startDemo(e.currentTarget);
  });

  function addSurroundings(box) {
    // Translucent wall behind the rail (y < 0) with a 100 mm grid, for scale.
    const size = new THREE.Vector3();
    box.getSize(size);
    const span = Math.max(size.x, size.y, size.z) * 4;
    const center = new THREE.Vector3();
    box.getCenter(center);
    const wallY = box.min.y - 0.002;

    const wall = new THREE.Mesh(
      new THREE.PlaneGeometry(span, span),
      new THREE.MeshBasicMaterial({ color: 0xe7e4de, side: THREE.DoubleSide }),
    );
    wall.rotation.x = Math.PI / 2; // plane normal along robot y
    wall.position.set(center.x, wallY - 0.001, center.z);
    world.add(wall);

    const divisions = Math.round(span / 0.1);
    const grid = new THREE.GridHelper(divisions * 0.1, divisions, 0xcfcac1, 0xdcd8d0);
    // GridHelper already lies in its parent's xz plane, which is the wall plane here.
    grid.position.set(center.x, wallY, center.z);
    world.add(grid);

    const axes = new THREE.AxesHelper(0.1);
    world.add(axes);
  }

  function frameCamera() {
    const box = new THREE.Box3().setFromObject(robot);
    const center = box.getCenter(new THREE.Vector3());
    const radius = box.getSize(new THREE.Vector3()).length() / 2;
    controls.target.copy(center);
    // Robot +y (out of the wall) is three.js -z, so look from in front of the wall.
    const dir = new THREE.Vector3(0.95, 0.55, -1.2).normalize();
    camera.position.copy(center).addScaledVector(dir, radius * 2.6);
    camera.near = radius / 100;
    camera.far = radius * 50;
    camera.updateProjectionMatrix();
    controls.update();
  }

  // --- load ----------------------------------------------------------------
  const manager = new THREE.LoadingManager();
  const loader = new URDFLoader(manager);
  loader.load(
    urdfUrl,
    (r) => {
      robot = r;
      world.add(robot);
      buildSliders();
      applyPose(PROBE_POSE);
      robot.updateMatrixWorld(true);
      // Surroundings are sized from the zero pose so they don't depend on the preset.
      const saved = Object.fromEntries(JOINTS.map((j) => [j.name, robot.joints[j.name].angle]));
      for (const j of JOINTS) robot.setJointValue(j.name, 0);
      robot.updateMatrixWorld(true);
      const localBox = new THREE.Box3().setFromObject(robot);
      localBox.applyMatrix4(new THREE.Matrix4().copy(world.matrixWorld).invert());
      for (const j of JOINTS) robot.setJointValue(j.name, saved[j.name]);
      addSurroundings(localBox);
      frameCamera();
      root.dataset.ready = 'true';
      requestRender();
    },
    undefined,
    (err) => {
      status.textContent = `Could not load ${urdfUrl}: ${err?.message || err}`;
      root.dataset.ready = 'error';
    },
  );

  // --- loop ------------------------------------------------------------------
  function tick(now) {
    if (demo) demo.step(now);
    controls.update();
    if (needsRender) {
      needsRender = false;
      updateReadout();
      renderer.render(scene, camera);
    }
    requestAnimationFrame(tick);
  }
  resize();
  requestAnimationFrame(tick);

  // Small hook for tests and for the website page to drive the model.
  root.poise = { setJoint, applyPose, get robot() { return robot; }, requestRender };
}

document.querySelectorAll('.poise-viewer').forEach(mount);

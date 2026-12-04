import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const mount = document.querySelector('#scene');
const status = document.querySelector('#status');
const shellButton = document.querySelector('#shell');
const axesButton = document.querySelector('#axes');

try {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.25;
  mount.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, 0.05, 100);
  camera.up.set(0, 0, 1); // CAD Z is up.
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.enablePan = false;
  scene.add(new THREE.HemisphereLight(0xd9edff, 0x23313e, 2.3));
  for (const [color, intensity, position] of [
    [0xfff3df, 4, [-3, -4, 7]],
    [0x7dbfff, 2, [4, 3, 2]],
    [0xcce6ff, 2.2, [2, 5, 6]],
  ]) {
    const light = new THREE.DirectionalLight(color, intensity);
    light.position.set(...position);
    scene.add(light);
  }
  const axes = new THREE.AxesHelper(1.9);
  axes.material.depthTest = false;
  axes.renderOrder = 10;
  scene.add(axes);

  const [metadataResponse, binaryResponse] = await Promise.all([
    fetch('./cubesat-model.json'), fetch('./cubesat-model.bin'),
  ]);
  if (!metadataResponse.ok || !binaryResponse.ok) throw new Error('Không đọc được JSON/BIN của mô hình.');
  const metadata = await metadataResponse.json();
  const binary = await binaryResponse.arrayBuffer();
  if (binary.byteLength !== metadata.binaryBytes) throw new Error('File BIN thiếu dữ liệu.');

  const model = new THREE.Group();
  const shells = [];
  for (const part of metadata.parts) {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(
      new Float32Array(binary, part.positionOffset, part.vertexCount * 3), 3,
    ));
    geometry.setIndex(new THREE.BufferAttribute(
      new Uint32Array(binary, part.indexOffset, part.indexCount), 1,
    ));
    geometry.computeVertexNormals();
    const materials = part.groups.map((group, index) => {
      geometry.addGroup(group.start, group.count, index);
      return new THREE.MeshStandardMaterial({
        color: group.color,
        metalness: part.kind === 'wheel' ? 0.48 : part.kind === 'frame' ? 0.42 : 0.18,
        roughness: part.kind === 'wheel' ? 0.38 : 0.55,
        flatShading: true,
        side: THREE.DoubleSide,
      });
    });
    const mesh = new THREE.Mesh(geometry, materials);
    mesh.name = part.name;
    model.add(mesh);
    if (part.shell) shells.push(mesh);
  }
  scene.add(model);

  const radius = Math.hypot(...metadata.dimensionsMm) * metadata.cadToDisplayScale / 2 + 0.05;
  function resetView() {
    const vertical = THREE.MathUtils.degToRad(camera.fov);
    const horizontal = 2 * Math.atan(Math.tan(vertical / 2) * camera.aspect);
    const distance = radius / Math.sin(Math.min(vertical, horizontal) / 2) * 1.38;
    camera.position.set(-0.64, -0.78, 0.58).normalize().multiplyScalar(distance);
    controls.target.set(0, 0, 0);
    controls.minDistance = radius * 1.25;
    controls.maxDistance = radius * 7;
    controls.update();
  }
  function resize() {
    const width = Math.max(1, mount.clientWidth);
    const height = Math.max(1, mount.clientHeight);
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    resetView();
  }
  new ResizeObserver(resize).observe(mount);
  resize();
  document.querySelector('#reset').addEventListener('click', resetView);
  axesButton.addEventListener('click', () => {
    axes.visible = !axes.visible;
    axesButton.setAttribute('aria-pressed', String(axes.visible));
    axesButton.textContent = axes.visible ? 'Ẩn trục' : 'Hiện trục';
  });
  shellButton.disabled = shells.length === 0;
  shellButton.addEventListener('click', () => {
    const open = shellButton.getAttribute('aria-pressed') !== 'true';
    for (const mesh of shells) for (const material of mesh.material) {
      material.transparent = open;
      material.opacity = open ? 0.16 : 1;
      material.depthWrite = !open;
      material.needsUpdate = true;
    }
    shellButton.setAttribute('aria-pressed', String(open));
    shellButton.textContent = open ? 'Hiện vỏ đầy đủ' : 'Nhìn bên trong';
  });

  status.textContent = `${metadata.parts.length} chi tiết · ${metadata.triangles.toLocaleString('vi-VN')} tam giác`;
  function render() {
    requestAnimationFrame(render);
    if (document.hidden) return;
    controls.update();
    renderer.render(scene, camera);
  }
  render();
} catch (error) {
  status.textContent = `Không mở được mô hình: ${error.message}. Hãy chạy qua HTTP server theo README.`;
  console.error(error);
}

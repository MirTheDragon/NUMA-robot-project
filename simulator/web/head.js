// NUMA's head, shared by the simulator, the split screen and the stairs, so that they always look the same.
// Body frame of the robot code: +X right, +Y front, +Z up, in cm. The code does not say where the head
// sits or how big it is, so those numbers are guesses. Correct them here.
import * as THREE from 'three';
const Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);
export const HEAD_FORWARD = 9;   // the pan servo, in front of the body's centre
export const HEAD_NECK = 7;      // the tilt axis, above the pan servo

/** The screen panel on the pan and tilt servos. `face` is the 800 x 480 canvas; `top` the height of the body's top. */
export function buildHead(face, top) {
  const mat = new THREE.MeshStandardMaterial({ color: '#59666d', roughness: 0.6 });
  const pan = new THREE.Group(), tilt = new THREE.Group(); pan.position.set(0, HEAD_FORWARD, top); tilt.position.z = HEAD_NECK; pan.add(tilt);
  const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.8, 0.8, HEAD_NECK, 14), mat); neck.rotation.x = Math.PI / 2; neck.position.z = HEAD_NECK / 2;
  const panel = new THREE.Mesh(new THREE.BoxGeometry(17.6, 1.6, 11), mat); panel.position.y = 1;
  neck.castShadow = panel.castShadow = true; pan.add(neck); tilt.add(panel);
  const texture = new THREE.CanvasTexture(face); texture.generateMipmaps = false; texture.minFilter = THREE.LinearFilter; texture.colorSpace = THREE.SRGBColorSpace;
  const screen = new THREE.Mesh(new THREE.PlaneGeometry(16.6, 10), new THREE.MeshBasicMaterial({ map: texture }));
  // Seen from the front, the picture's right is the robot's left (-X), and it faces +Y.
  screen.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(-1, 0, 0), Z, Y)); screen.position.y = 1.85; tilt.add(screen);
  return { pan, tilt, texture };
}

/**
 * A small copy of the face screen for the 3D head. Copying the full picture to the graphics chip for every
 * frame took more time than all other drawing together, so this one is a third of the size, stays in normal
 * memory, and is only sent again when the face has changed.
 */
export function smallFace() {
  const canvas = Object.assign(document.createElement('canvas'), { width: 264, height: 158 }), fx = canvas.getContext('2d', { willReadFrequently: true });
  fx.scale(0.33, 0.33); fx.canvas.paint = cmds => paintFace(fx, cmds);
  return canvas;
}

/** Repeat the draw calls that face_renderer.cpp made, on the 2D context of the face canvas. */
export function paintFace(fx, cmds) {
  for (const [op, ...v] of cmds) {
    if (op === 'clear') { fx.fillStyle = `rgb(${v})`; fx.fillRect(0, 0, 800, 480); continue; }
    if (op === 'text') {
      const [x, y, size, text, a = 255] = v; fx.fillStyle = `rgba(255,255,255,${a / 255})`; fx.font = `${size}px "DejaVu Sans",Verdana,sans-serif`; fx.textBaseline = 'top';
      text.split('\n').forEach((t, i) => fx.fillText(t, x, y + i * size * 1.2)); continue;
    }
    if (op === 'poly') {
      const [r, g, b, a, ...p] = v; fx.fillStyle = `rgba(${r},${g},${b},${a / 255})`; fx.beginPath();
      for (let i = 0; i < p.length; i += 2) fx.lineTo(p[i], p[i + 1]); fx.fill(); continue;
    }
    const [r, g, b, a] = v.slice(-4), col = `rgba(${r},${g},${b},${a / 255})`;
    fx.beginPath();
    if (op === 'box') {
      const x = Math.min(v[0], v[2]), y = Math.min(v[1], v[3]), w = Math.abs(v[2] - v[0]) + 1, h = Math.abs(v[3] - v[1]) + 1;
      fx.fillStyle = col; fx.roundRect(x, y, w, h, Math.max(0, Math.min(v[4], w / 2, h / 2))); fx.fill();
    } else if (op === 'oval') { fx.fillStyle = col; fx.ellipse(v[0], v[1], v[2], v[3], 0, 0, 7); fx.fill(); }
    else if (op === 'line') { fx.strokeStyle = col; fx.lineWidth = v[4]; fx.moveTo(v[0], v[1]); fx.lineTo(v[2], v[3]); fx.stroke(); }
  }
}

// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js';

function sticker(object, host, dims, side) {
  const size =
    side === 'side'
      ? [dims[0] * 2, dims[2] * 2]
      : side === 'roof'
        ? [dims[0] * 2, dims[1] * 2]
        : [dims[1] * 2, dims[2] * 2];
  const canvas = document.createElement('canvas'),
    ctx = canvas.getContext('2d');
  canvas.width = 1024;
  canvas.height = Math.round((canvas.width * size[1]) / size[0]);
  const c = [canvas.width / 2, canvas.height / 2];
  const onWhite = side === 'roof';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.font = '900 215px Arial';
  ctx.fillStyle = onWhite ? '#162730' : '#fffde8';
  ctx.fillText('DiMOS', c[0], c[1] + 4);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  const mat = new THREE.MeshStandardMaterial({
    map: texture,
    alphaTest: 0.39,
    roughness: 0.7,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  for (const s of side === 'roof' ? [1] : [-1, 1]) {
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(...size), mat);
    mesh.castShadow = false;
    mesh.receiveShadow = true;
    if (side === 'side') {
      mesh.position.y = s * (dims[1] + 0.0008);
      mesh.rotation.set(Math.PI / 2, 0, s > 0 ? Math.PI : 0, 'ZXY');
    } else if (side === 'end') {
      mesh.position.x = s * (dims[0] + 0.0008);
      mesh.rotation.set(Math.PI / 2, 0, (s * Math.PI) / 2, 'ZXY');
    } else {
      mesh.position.z = dims[2] + 0.0008;
      mesh.rotation.z = -Math.PI / 2;
      mesh.scale.setScalar(0.79);
    }
    host.add(mesh);
  }
}
function robotPart(g) {
  const d = g.size;
  const [r, green, b, a = 1] = g.rgba;
  const name = g.name?.toLowerCase() || '';
  const tire = name.includes('tire');
  let shape;
  if (g.type === 'box') {
    shape = new RoundedBoxGeometry(
      2 * d[0],
      2 * d[1],
      2 * d[2],
      3,
      Math.min(0.026, Math.min(...d) * 0.65),
    );
  } else if (g.type === 'sphere') {
    shape = new THREE.SphereGeometry(d[0], 36, 24);
  } else if (g.type === 'cylinder') {
    shape = new THREE.CylinderGeometry(d[0], d[0], 2 * d[1], 48).rotateX(Math.PI / 2);
  } else throw Error('Unsupported geometry ' + g.type);
  const glass = /glass|screen|lens/.test(name);
  const mat = new THREE.MeshStandardMaterial({
    color: new THREE.Color().setRGB(r, green, b, THREE.SRGBColorSpace),
    roughness: tire ? 0.8 : glass ? 0.15 : 0.43,
    metalness: glass ? 0.4 : tire ? 0.06 : 0.12,
    transparent: a < 1,
    opacity: a,
  });
  const mesh = new THREE.Mesh(shape, mat);
  mesh.name = g.name;
  mesh.castShadow = mesh.receiveShadow = true;
  if (name.endsWith('hold')) {
    sticker(g, mesh, d, 'side');
    sticker(g, mesh, d, 'end');
  }
  if (name.endsWith('lid')) sticker(g, mesh, d, 'roof');
  if (tire) {
    // Surface tread marking, moves rigidly with the actual wheel pose.
    const texture = document.createElement('canvas'),
      ctx = texture.getContext('2d');
    texture.width = 1024;
    texture.height = 128;
    ctx.fillStyle = '#eeeeee';
    ctx.fillRect(0, 0, 1024, 128);
    ctx.strokeStyle = '#383434';
    ctx.lineWidth = 7;
    for (let i = 0; i < 32; i++) {
      ctx.beginPath();
      ctx.moveTo(i * 32 + 4, 0);
      ctx.lineTo(i * 32 + 16, 64);
      ctx.lineTo(i * 32 + 4, 128);
      ctx.stroke();
    }
    mat.map = new THREE.CanvasTexture(texture);
  }
  return mesh;
}
function collisionOverlay(window) {
  const points = [[], []],
    lines = [[], []];
  const color = [0x00f6c6, 0xffbb33];
  for (const [, vs] of window.colliders) {
    const i = vs.length === 3 ? 0 : 1;
    let tris = vs;
    if (i === 1) {
      const shape = new ConvexGeometry(vs.map((p) => new THREE.Vector3(...p)));
      const attr = shape.attributes.position;
      tris = Array.from({ length: attr.count }, (_, k) => [
        attr.getX(k),
        attr.getY(k),
        attr.getZ(k),
      ]);
      shape.dispose();
    }
    for (let n = 0; n < tris.length; n += 3) {
      const [a, b, c] = tris.slice(n, n + 3);
      points[i].push(...a, ...b, ...c);
      lines[i].push(...a, ...b, ...b, ...c, ...c, ...a);
    }
  }
  const group = new THREE.Group();
  for (let i = 0; i < 2; i++) {
    const make = (arr) =>
      new THREE.BufferGeometry().setAttribute(
        'position',
        new THREE.Float32BufferAttribute(arr, 3),
      );
    const fill = new THREE.Mesh(
      make(points[i]),
      new THREE.MeshBasicMaterial({
        color: color[i],
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.32,
        depthWrite: false,
        polygonOffset: true,
        polygonOffsetFactor: -3,
        polygonOffsetUnits: -3,
      }),
    );
    const edges = new THREE.LineSegments(
      make(lines[i]),
      new THREE.LineBasicMaterial({
        color: color[i],
        transparent: true,
        opacity: 0.82,
        depthWrite: false,
      }),
    );
    group.add(fill, edges);
  }
  group.position.z = 0.018;
  return group;
}

// watch.mjs appends this module to the pinned client's main.js in memory.
// Only the observer uses simulator poses. No commands go back to DiMOS.
async function observeSim2() {
  const panel = document.createElement('section');
  panel.style.cssText =
    'position:fixed;inset:auto 2% 3% 2%;z-index:99999;background:#071c21e6;color:#edfff8;padding:12px;display:flex;flex-wrap:wrap;gap:12px;align-items:center;font:14px monospace';
  panel.innerHTML =
    '<strong>DiMOS / SIM2</strong><output>Loading</output><button>Overhead</button><button>Collision</button><button>Play</button><input type="range" min="0" value="0" style="flex:1;accent-color:#69e8c3">';
  document.body.append(panel);
  const [label, angle, layers, play, slider] = panel.querySelectorAll('output,button,input');
  for (const button of [angle, layers, play]) {
    button.style.cssText =
      'background:#18383d;border:1px solid #63958c;color:#b8ffe6;font:inherit;cursor:pointer;padding:6px 12px;border-radius:4px';
  }
  slider.setAttribute('aria-label', 'Replay time');
  panel.querySelector('strong').style.color = '#69e8c3';
  const credit = document.createElement('small');
  credit.textContent =
    'Valdrada · NYC Open Data · © OpenStreetMap contributors · CARLA Simulator (carla.org), CC BY 4.0';
  credit.style.cssText =
    'position:fixed;bottom:0;left:2%;color:white;background:#071c21c9;padding:2px 6px;font-size:10px';
  panel.append(credit);
  const get = async (name) => {
    const response = await fetch('/sim2/' + name);
    if (!response.ok) throw Error('Cannot read ' + name);
    return response.json();
  };
  const live = Q.get('dimos') === 'live';
  const { geoms, frames } = await get('state');
  const patches = live ? null : await get('geometry');
  const group = new THREE.Group();
  group.rotation.x = -Math.PI / 2;
  engine.scene.add(group);
  const parts = geoms.map(robotPart);
  group.add(...parts);
  let frame = frames[0],
    overhead = false,
    draw = false,
    overlay = null,
    active = -1;
  let playing = false,
    seconds = 0,
    last = performance.now(),
    received = last;
  let patch;
  const removeOverlay = () => {
    if (!overlay) return;
    group.remove(overlay);
    for (const mesh of overlay.children) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    overlay = null;
  };
  const { camera } = engine;
  const followNear = camera.near;
  angle.onclick = () => {
    overhead = !overhead;
    // Cut the overhead view below the tree canopy and overhead signs.
    camera.near = overhead ? 11 : followNear;
    camera.updateProjectionMatrix();
    angle.textContent = overhead ? 'Follow' : 'Overhead';
  };
  layers.onclick = () => {
    draw = !draw;
    layers.textContent = draw ? 'Hide collision' : 'Collision';
  };
  if (live) {
    play.remove();
    slider.remove();
    const poll = async () => {
      try {
        const next = (await get('state')).frames[0];
        if (next.t !== frame.t) received = performance.now();
        frame = next;
        if (draw && patch?.swap !== frame.swaps) patch = await get('geometry');
      } finally {
        setTimeout(() => poll().catch(console.warn), 36);
      }
    };
    await poll();
  } else {
    slider.max = frames.length - 1;
    slider.oninput = () => {
      frame = frames[slider.valueAsNumber];
      seconds = frame.t;
    };
    play.onclick = () => {
      if (frame === frames.at(-1)) seconds = 0;
      playing = !playing;
      last = performance.now();
      play.textContent = playing ? 'Pause' : 'Play';
    };
  }
  while (!controller) await new Promise((resolve) => setTimeout(resolve, 50));
  controller.update = () => {
    const now = performance.now();
    if (playing) {
      seconds += (now - last) / 1000;
      const i = Math.min(Math.round(seconds * 25), frames.length - 1);
      slider.value = i;
      frame = frames[i];
      if (i === frames.length - 1) play.click();
    }
    last = now;
    const source = engine.holdDraw
      ? 'WARMING UP'
      : live
        ? now - received > 1200
          ? 'HOLD'
          : 'LIVE'
        : 'REPLAY';
    label.textContent =
      source +
      '   ' +
      frame.t.toFixed(2) +
      ' s   /   ' +
      frame.distance.toFixed(1) +
      ' m   /   ' +
      frame.swaps +
      ' swaps   /   ' +
      frame.colliders +
      ' pieces';
    for (const [i, part] of parts.entries()) {
      const [x, y, z, w, a, b, c] = frame.pose[i];
      part.position.set(x, y, z);
      part.quaternion.set(a, b, c, w);
    }
    if (!draw || active !== frame.swaps) removeOverlay();
    const region = live ? (patch?.swap === frame.swaps ? patch : null) : patches[frame.swaps];
    if (draw && !overlay && region) {
      overlay = collisionOverlay(region);
      group.add(overlay);
      active = frame.swaps;
    }
    const { x, y, z } = parts[0].position;
    const forward = new THREE.Vector3(1, 0, 0).applyQuaternion(parts[0].quaternion);
    const distance = overhead ? 2 : 3.4;
    camera.position.set(
      x - distance * forward.x,
      z + (overhead ? 14 : 1.36),
      -y + distance * forward.y,
    );
    camera.lookAt(x + forward.x, z, -y - forward.y);
    camera.updateMatrixWorld();
    return camera.position;
  };
}

if (Q.has('dimos')) observeSim2().catch(console.error);

// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Optional conversion of Valdrada's measured ground to the same CTL1 layout as its flat tiles.
// Use a trusted checkout of Valdrada with npm dependencies and the terrain banks installed.
// node prepare_terrain.mjs /path/to/valdrada /new/world 3_-6 4_-6
// The generated tiles are derived data (ODbL 1.0, © OpenStreetMap contributors).
import fs from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';

const [checkout, output, ...keys] = process.argv.slice(2);
if (!checkout || !output || !keys.length || keys.some(k => !/^-?\d+_-?\d+$/.test(k))) {
  throw new Error('Expected checkout, destination and one or more near tile IDs');
}
const dir = path.join(output, 'tiles');
fs.mkdirSync(dir, {recursive: true});
process.env.TERRAIN_P1 = '1';
delete process.env.VALDRADA_TILE_CACHE;
const upstream = name => import(pathToFileURL(path.resolve(checkout, name)).href);
const {PUBLIC} = await upstream('core/env/shim.mjs');
const {simTile} = await upstream('core/world/simTile.mjs');
const {areasReady} = await upstream('client/src/city/areas.js');
const {buildingsOf, furnitureOf} = await upstream('client/src/world/tiledata.js');
const {haLift} = await upstream('client/src/world/haAnchor.js');
const {haTileReady, haTileHit, haBuildingGround} = await upstream('client/src/world/heightAuthority.js');
const {writeTile} = await upstream('client/tools/pipeline/binio.mjs');
await areasReady;
const laid = new Map();
globalThis.__SIMTILE_KEEP = laid;
for (const key of keys) {
  const name = 't_' + key + '.bin';
  const file = path.join(dir, name);
  if (fs.existsSync(file)) throw new Error('Destination already exists: ' + file);
  const bytes = fs.readFileSync(path.join(PUBLIC, 'tiles', name));
  const [tx, tz] = key.split('_').map(Number);
  if (!await haTileReady(tx, tz)) throw new Error('Missing terrain for ' + key);
  // simTile performs the same ground preparation as the headless simulator,
  // including clipping, curb heights, road grade and area-specific paving.
  const data = await simTile(key, bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
  const tile = laid.get(key);
  const {header, S} = tile;
  const [ox, oz] = header.origin;
  if (!haTileHit(ox, oz) || !S.terrP1?.length) throw new Error('Missing P1 surfaces in ' + key);

  // The client adds carts, stands and tables to the compiled street. Ask
  // the upstream placement pass for its pedestrian collision footprints.
  // Its three.js meshes are transient. Nothing is rendered or exported.
  const {build} = await upstream('client/src/city/lk/life.js');
  const {COLLIDERS} = await upstream('client/src/city/colliders.js');
  const surfY = (x, z, kinds, tolerance) => {
    const s = data.surfaceInfo(x, z, tolerance);
    return s && kinds.includes(s.kind) ? s.y : null;
  };
  build({add() {}}, {
    ox, oz, key, tile, surfY, padYNear: data.surfaceY,
    sectionY: (kind, x, z, tolerance) => surfY(x, z, [kind], tolerance),
  });
  const {tpTileHit, tpBuildFurniture} = await upstream('client/src/city/tsqPlaza.js');
  if (tpTileHit(ox, oz)) {
    tpBuildFurniture({add() {}}, data.roads, data.surfaceY, ox, oz, key);
  }
  const boxes = [];
  for (const layer of tpTileHit(ox, oz) ? ['lk', 'kit31'] : ['lk']) {
    for (const p of COLLIDERS.byTile.get(layer) ?? []) {
      // Station entrances from other tiles can arrive on a delayed height
      // callback. Only consume plaza fixtures intersecting this tile.
      if (layer === 'kit31' && (p.maxX < ox || p.minX >= ox + 512 ||
          p.maxZ < oz || p.minZ >= oz + 512)) continue;
      if (p.pts.length !== 8) throw new Error('Expected a rectangular market footprint');
      boxes.push(...p.pts, p.y0, p.y1);
    }
  }
  // Both layers are global. A non-plaza tile can still populate kit31
  // with station entrances. Never leak these into the next tile.
  COLLIDERS.removeTile('lk');
  COLLIDERS.removeTile('kit31');
  S.market = Float32Array.from(boxes); // four global (east,south) corners, min and max up

  // The headless sampler lifts surfaces. Move obstacle records into the same
  // frame, preserving record indices even when a building override drops a row.
  const buildings = new DataView(S.bldg.buffer, S.bldg.byteOffset, S.bldg.byteLength);
  const keep = new Set();
  for (const b of buildingsOf(tile)) {
    const ring = Array.from({length: b.len}, (_, i) =>
      [ox + S.bldgXZ[(b.start + i)*2], oz + S.bldgXZ[(b.start + i)*2 + 1]]);
    const grade = haBuildingGround(ring, tile, ox, oz);
    const base = b.baseY + (grade?.lift ?? 0);
    const low = Math.min(grade?.low ?? base, base);
    keep.add(b.i);
    buildings.setFloat32(b.i*44 + 8, low, true);
    buildings.setFloat32(b.i*44 + 12, base + b.height - low, true);
  }
  for (let i=0; i<S.bldg.byteLength/44; i++) {
    if (!keep.has(i)) buildings.setFloat32(i*44 + 12, 0, true);
  }
  if (S.furn) {
    const records = new DataView(S.furn.buffer, S.furn.byteOffset, S.furn.byteLength);
    let i = 0;
    for (const f of furnitureOf(tile)) {
      records.setFloat32(i++*20 + 8, f.y + haLift(ox + f.x, oz + f.z, ox, oz), true);
    }
  }
  const sections = Object.entries(S).filter(([,a]) => ArrayBuffer.isView(a))
    .map(([name,array]) => ({name,array}));
  writeTile(file + '.partial', {...header, terrainModel: 'p1'}, sections);
  fs.renameSync(file + '.partial', file);
  console.log(key, 'P1 terrain tile ready');
  laid.clear();
}

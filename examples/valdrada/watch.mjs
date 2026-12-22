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

// Serve a running or completed Sim2 experiment in an unmodified Valdrada checkout.
import fs from 'node:fs/promises';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { setTimeout as delay } from 'node:timers/promises';

const [repo, trip, time = 'golden'] = process.argv.slice(2);
if (!repo || !trip) throw Error('Usage: node watch.mjs VALDRADA RUN_FOLDER [golden|day|dusk]');
const client = await fs.realpath(path.resolve(repo, 'client'));
const { createServer } = await import(
  pathToFileURL(path.join(client, 'node_modules/vite/dist/node/index.js'))
);
const observer = await fs.readFile(new URL('observer.js', import.meta.url), 'utf8');
const read = (name) => fs.readFile(path.join(trip, name + '.json'));
const exists = (name) =>
  fs.access(path.join(trip, name + '.json')).then(
    () => true,
    () => false,
  );
console.log('Waiting for telemetry in', trip);
while (!(await exists('latest')) && !(await exists('windows'))) await delay(250);
const live = !(await exists('windows'));
const recording = live ? 'latest' : 'travel';
const support = live ? 'support' : 'windows';
const { pose } = JSON.parse(await read(recording)).frames[0];
const query = new URLSearchParams({
  shot: 1,
  dp37: 0, // Keep the observer-defined near plane under trees in overhead view.
  hud: 0,
  lmwait: 150,
  near: 540,
  macro: 3800,
  terrain: 'p1',
  time,
  pr: 1,
  nopeds: 1,
  x: pose[0][0],
  y: pose[0][2] + 2,
  z: -pose[0][1],
  fov: 51,
  dimos: live ? 'live' : 'replay',
});
const server = await createServer({
  root: client,
  logLevel: 'error',
  server: { host: '127.0.0.1', port: 5179, cors: false },
  plugins: [
    {
      name: 'dimos-observer',
      enforce: 'pre',
      transform(src, id) {
        if (id === path.join(client, 'src/main.js'))
          return { code: src + '\n' + observer, map: null };
      },
      configureServer(s) {
        s.middlewares.use(async (req, res, next) => {
          const name =
            req.url === '/sim2/state' ? recording : req.url === '/sim2/geometry' ? support : null;
          if (!name) return next();
          try {
            const data = await read(name);
            res.writeHead(200, {
              'Content-Type': 'application/json',
              'Cache-Control': 'no-store',
            });
            res.end(data);
          } catch {
            res.writeHead(503).end();
          }
        });
      },
    },
  ],
});
await server.listen();
console.log(server.resolvedUrls.local[0] + '?' + query);

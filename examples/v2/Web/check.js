'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const { clientToPixel, rgb565BeToRgba, createWasiImports } = require('./app.js');

const packRgb565Be = (r5, g6, b5) => {
  const v = ((r5 & 0x1f) << 11) | ((g6 & 0x3f) << 5) | (b5 & 0x1f);
  return ((v & 0xff) << 8) | (v >> 8);
};
const COLOR_BG = packRgb565Be(3, 8, 7);
const COLOR_BOX = packRgb565Be(30, 48, 4);
const COLOR_TOUCH = packRgb565Be(31, 14, 14);
const BOX_SIZE = 36, BOX_SPEED = 3;

const pxAt = (ex, fbPtr, w, x, y) => new Uint16Array(ex.memory.buffer, fbPtr, w * ex.app_height())[y * w + x];

async function main() {
  const wasmPath = process.argv[2] || 'build/app.wasm';
  let ex;
  const mod = await WebAssembly.compile(fs.readFileSync(wasmPath));
  const inst = await WebAssembly.instantiate(mod, createWasiImports(() => ex.memory, () => process.hrtime.bigint()));
  ex = inst.exports;
  if (ex._initialize) ex._initialize();
  assert.equal(ex.app_init(), 0, 'app_init');

  const w = ex.app_width(), h = ex.app_height(), fbPtr = ex.app_fb();
  assert.ok(w >= 160 && h >= 200, 'this check needs a screen of at least 160x200');
  const boxY = Math.trunc((h - BOX_SIZE) / 2);

  // Coordinate conversion under non-integer scaling (1.5x) + offset + clamping.
  const rect = { left: 10, top: 20, width: w * 1.5, height: h * 1.5 };
  const mapped = clientToPixel(10 + 150, 20 + 90, rect, w, h);
  assert.deepEqual(mapped, { x: 100, y: 60 }, '1.5x coordinate conversion');
  assert.deepEqual(clientToPixel(0, 0, rect, w, h), { x: 0, y: 0 }, 'min clamp');
  assert.deepEqual(clientToPixel(10 + w * 2, 20 + h * 2, rect, w, h), { x: w - 1, y: h - 1 }, 'max clamp');

  // Background and moving square exact edges at frame 4.
  for (let f = 0; f < 5; f++) assert.equal(ex.app_frame(), 0, 'frame ' + f);
  const boxX = 4 * BOX_SPEED;
  assert.equal(pxAt(ex, fbPtr, w, 0, 0), COLOR_BG, 'background pixel');
  assert.equal(pxAt(ex, fbPtr, w, boxX - 1, boxY + 4), COLOR_BG, 'pixel left of moving box');
  assert.equal(pxAt(ex, fbPtr, w, boxX, boxY + 4), COLOR_BOX, 'moving box left edge');
  assert.equal(pxAt(ex, fbPtr, w, boxX + BOX_SIZE - 1, boxY + 4), COLOR_BOX, 'moving box right edge');
  assert.equal(pxAt(ex, fbPtr, w, boxX + BOX_SIZE, boxY + 4), COLOR_BG, 'pixel right of moving box');

  // Tap (down+up between frames) must draw touch circle on next frame, then clear.
  ex.app_pointer_down(mapped.x, mapped.y);
  ex.app_pointer_up();
  assert.equal(ex.app_frame(), 0, 'frame after tap');
  assert.equal(pxAt(ex, fbPtr, w, mapped.x, mapped.y), COLOR_TOUCH, 'touch circle center');
  assert.equal(pxAt(ex, fbPtr, w, mapped.x + 20, mapped.y), COLOR_BG, 'outside touch circle');
  assert.equal(ex.app_frame(), 0, 'frame after release');
  assert.equal(pxAt(ex, fbPtr, w, mapped.x, mapped.y), COLOR_BG, 'touch circle cleared');

  // A held contact stays without new events, and follows a move.
  ex.app_pointer_down(mapped.x, mapped.y);
  for (let f = 0; f < 3; f++) assert.equal(ex.app_frame(), 0, 'held frame ' + f);
  assert.equal(pxAt(ex, fbPtr, w, mapped.x, mapped.y), COLOR_TOUCH, 'held touch');
  ex.app_pointer_move(mapped.x + 40, mapped.y);
  assert.equal(ex.app_frame(), 0, 'frame after move');
  assert.equal(pxAt(ex, fbPtr, w, mapped.x + 40, mapped.y), COLOR_TOUCH, 'moved touch');
  assert.equal(pxAt(ex, fbPtr, w, mapped.x, mapped.y), COLOR_BG, 'touch left the old point');
  ex.app_pointer_up();
  assert.equal(ex.app_frame(), 0, 'frame after up');

  // RGB565 (BE) -> RGBA conversion against actual framebuffer bytes.
  const rgba = new Uint8Array(w * h * 4);
  rgb565BeToRgba(new Uint8Array(ex.memory.buffer, fbPtr, w * h * 2), rgba, w * h);
  assert.equal(rgba[0], (3 << 3) | (3 >> 2), 'RGBA R');
  assert.equal(rgba[1], (8 << 2) | (8 >> 4), 'RGBA G');
  assert.equal(rgba[2], (7 << 3) | (7 >> 2), 'RGBA B');
  assert.equal(rgba[3], 255, 'RGBA A');

  console.log('PASS: Web example verified (' + w + 'x' + h + ')');
}

main().catch((err) => { console.error('FAIL:', err); process.exit(1); });

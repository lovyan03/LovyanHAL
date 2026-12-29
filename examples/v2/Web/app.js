'use strict';

function clientToPixel(clientX, clientY, rect, width, height) {
  if (!rect || rect.width <= 0 || rect.height <= 0 || width <= 0 || height <= 0) return { x: 0, y: 0 };
  const rx = ((clientX - rect.left) * width) / rect.width;
  const ry = ((clientY - rect.top) * height) / rect.height;
  return {
    x: Math.max(0, Math.min(width - 1, Math.floor(rx))),
    y: Math.max(0, Math.min(height - 1, Math.floor(ry))),
  };
}

function rgb565BeToRgba(srcBytes, dstRgba, pixelCount) {
  for (let i = 0; i < pixelCount; i++) {
    const v = (srcBytes[i * 2] << 8) | srcBytes[i * 2 + 1];
    const r5 = (v >> 11) & 0x1f, g6 = (v >> 5) & 0x3f, b5 = v & 0x1f;
    const o = i * 4;
    dstRgba[o] = (r5 << 3) | (r5 >> 2);
    dstRgba[o + 1] = (g6 << 2) | (g6 >> 4);
    dstRgba[o + 2] = (b5 << 3) | (b5 >> 2);
    dstRgba[o + 3] = 255;
  }
}

function createWasiImports(getMemory, clockNs) {
  const wasi = {
    clock_time_get: (_id, _prec, outPtr) => {
      new DataView(getMemory().buffer).setBigUint64(outPtr, clockNs(), true);
      return 0;
    },
    fd_write: (_fd, iovs, count, nwrittenPtr) => {
      const view = new DataView(getMemory().buffer);
      let total = 0;
      for (let i = 0; i < count; i++) total += view.getUint32(iovs + i * 8 + 4, true);
      view.setUint32(nwrittenPtr, total, true);
      return 0;
    },
  };
  return {
    wasi_snapshot_preview1: new Proxy(wasi, { get: (t, k) => t[k] || (() => 0) }),
    env: new Proxy({}, { get: () => () => 0 }),
  };
}

async function start() {
  const canvas = document.getElementById('screen');
  const status = document.getElementById('status');
  const ctx = canvas.getContext('2d');
  let ex;
  const resp = await fetch('app.wasm');
  if (!resp.ok) throw new Error('Failed to load app.wasm: ' + resp.status);
  const clockNs = () => BigInt(Math.round(performance.now() * 1e6));
  const inst = await WebAssembly.instantiate(await resp.arrayBuffer(), createWasiImports(() => ex.memory, clockNs));
  ex = inst.instance.exports;
  if (ex._initialize) ex._initialize();
  const initRc = ex.app_init();
  if (initRc !== 0) throw new Error('app_init failed: ' + initRc);

  const w = ex.app_width(), h = ex.app_height(), fbPtr = ex.app_fb();
  canvas.width = w;
  canvas.height = h;
  const image = ctx.createImageData(w, h);

  let activeId = null;
  const mapEv = (ev) => clientToPixel(ev.clientX, ev.clientY, canvas.getBoundingClientRect(), w, h);
  canvas.addEventListener('pointerdown', (ev) => {
    if (activeId !== null) return;
    activeId = ev.pointerId;
    canvas.setPointerCapture(ev.pointerId);
    const p = mapEv(ev);
    ex.app_pointer_down(p.x, p.y);
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (ev.pointerId !== activeId) return;
    const p = mapEv(ev);
    ex.app_pointer_move(p.x, p.y);
  });
  const release = (ev) => {
    if (ev.pointerId !== activeId) return;
    activeId = null;
    ex.app_pointer_up();
  };
  canvas.addEventListener('pointerup', release);
  canvas.addEventListener('pointercancel', release);
  canvas.addEventListener('lostpointercapture', release);

  status.textContent = w + 'x' + h + ' RGB565 (BE) — click or touch the canvas';
  const tick = () => {
    const rc = ex.app_frame();
    if (rc !== 0) { status.textContent = 'app_frame failed: ' + rc; return; }
    // Recreate view every frame so ALLOW_MEMORY_GROWTH never uses a detached buffer.
    rgb565BeToRgba(new Uint8Array(ex.memory.buffer, fbPtr, w * h * 2), image.data, w * h);
    ctx.putImageData(image, 0, 0);
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { clientToPixel, rgb565BeToRgba, createWasiImports };
} else if (typeof window !== 'undefined') {
  window.addEventListener('DOMContentLoaded', () => {
    start().catch((err) => { const el = document.getElementById('status'); if (el) el.textContent = 'Error: ' + err.message; });
  });
}

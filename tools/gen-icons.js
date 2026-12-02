#!/usr/bin/env node
/* Generates the gyroX icon set into docs/:
 *   icon-192/512.png        - "any" icons (dark tile + sky-blue X)
 *   icon-maskable-192/512   - maskable variants (art inside the 80% safe zone)
 *   favicon-32.png          - browser tab icon
 *
 * The art is drawn procedurally (anti-aliased X on the brand's dark tile),
 * so no image editor is involved and the set is reproducible with
 *   node tools/gen-icons.js
 */
const zlib = require('zlib');
const fs = require('fs');
const path = require('path');

const OUT = path.join(__dirname, '..', 'docs');

/* ---------- minimal PNG encoder (RGBA, filter type 0) ---------- */
const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
    t[n] = c >>> 0;
  }
  return t;
})();

function crc32(buf) {
  let c = 0xffffffff;
  for (let i = 0; i < buf.length; i++) c = CRC_TABLE[(c ^ buf[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

function chunk(type, data) {
  const out = Buffer.alloc(12 + data.length);
  out.writeUInt32BE(data.length, 0);
  out.write(type, 4, 'ascii');
  data.copy(out, 8);
  out.writeUInt32BE(crc32(Buffer.concat([Buffer.from(type, 'ascii'), data])), 8 + data.length);
  return out;
}

function encodePNG(w, h, rgba) {
  const stride = w * 4;
  const raw = Buffer.alloc((stride + 1) * h);
  for (let y = 0; y < h; y++) {
    rgba.copy(raw, y * (stride + 1) + 1, y * stride, (y + 1) * stride);
  }
  const ihdr = Buffer.alloc(13);
  ihdr.writeUInt32BE(w, 0);
  ihdr.writeUInt32BE(h, 4);
  ihdr[8] = 8;   /* bit depth */
  ihdr[9] = 6;   /* color type: RGBA */
  return Buffer.concat([
    Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]),
    chunk('IHDR', ihdr),
    chunk('IDAT', zlib.deflateSync(raw, { level: 9 })),
    chunk('IEND', Buffer.alloc(0)),
  ]);
}

/* ---------- icon renderer ---------- */
const BG = [11, 16, 22];        /* #0b1016 - page background */
const ACCENT = [56, 189, 248];  /* #38bdf8 - the brand X */

function distToSeg(px, py, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const l2 = dx * dx + dy * dy;
  let t = l2 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

/* Dark tile + anti-aliased X built from two round-capped diagonal strokes.
 * marginPct keeps the art inside the maskable safe zone; strokePct is the
 * full stroke width as a fraction of the canvas. */
function renderX(size, marginPct, strokePct) {
  const img = Buffer.alloc(size * size * 4);
  const m = size * marginPct;
  const hw = (size * strokePct) / 2;
  const segs = [
    [m, m, size - m, size - m],
    [size - m, m, m, size - m],
  ];
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      let a = 0;
      for (const s of segs) {
        const d = distToSeg(x + 0.5, y + 0.5, s[0], s[1], s[2], s[3]);
        a = Math.max(a, Math.min(1, Math.max(0, hw + 0.5 - d)));
      }
      const i = (y * size + x) * 4;
      img[i]     = Math.round(BG[0] * (1 - a) + ACCENT[0] * a);
      img[i + 1] = Math.round(BG[1] * (1 - a) + ACCENT[1] * a);
      img[i + 2] = Math.round(BG[2] * (1 - a) + ACCENT[2] * a);
      img[i + 3] = 255;
    }
  }
  return img;
}

/* [file, size, marginPct, strokePct] - maskable keeps art inside the
 * launcher's 80%-diameter safe zone (margin 22% passes the corner check). */
const targets = [
  ['icon-512.png',          512, 0.14, 0.16],
  ['icon-192.png',          192, 0.14, 0.16],
  ['icon-maskable-512.png', 512, 0.22, 0.14],
  ['icon-maskable-192.png', 192, 0.22, 0.14],
  ['favicon-32.png',         32, 0.16, 0.20],
];

for (const [file, size, margin, stroke] of targets) {
  const png = encodePNG(size, size, renderX(size, margin, stroke));
  fs.writeFileSync(path.join(OUT, file), png);
  console.log('wrote', file, `(${size}x${size}, ${png.length} bytes)`);
}
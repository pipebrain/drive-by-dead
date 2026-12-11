// Zero-texture flat-shaded low-poly WebGL2 + WebXR renderer with:
// - Exposed Skeletal Auto-Truss, Volumetric Engines (cylinder banks, blowers, headers), & Double-Wishbone Linkages
// - Optional Scrap Sheet Skin & Heavy Bolted Armor (with auto-carved wheel arches & 1st-person Cab blast shutters)
// - Dynamic Sun Day / Pitch-Black Night Shader with real 3D Vehicle Floodlight Cones & Alternator Brownout

const VS_SRC = `#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;

uniform mat4 uViewProj;
out vec3 vWorldPos;
out vec3 vColor;

void main() {
  vWorldPos = aPos;
  vColor = aColor;
  gl_Position = uViewProj * vec4(aPos, 1.0);
}
`;

const FS_SRC = `#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vColor;

uniform vec3 uCamPos;
uniform float uNightMode;
uniform int uSpotCount;
uniform vec4 uSpotPos[8]; // xyz = world lens pos, w = intensity (scaled by alternator kW efficiency)
uniform vec4 uSpotDir[8]; // xyz = world beam dir, w = outer cone cos
uniform vec3 uCabGlowPos;

out vec4 outColor;

void main() {
  // Colors with component > 1.05 act as self-illuminated lamps, glowing gauges, ghost sockets, or red-hot welds!
  float maxC = max(vColor.r, max(vColor.g, vColor.b));
  if (maxC > 1.05) {
    outColor = vec4(min(vColor, vec3(1.0)), 1.0);
    return;
  }

  vec3 dx = dFdx(vWorldPos);
  vec3 dy = dFdy(vWorldPos);
  vec3 n = normalize(cross(dx, dy));
  if (!gl_FrontFacing) n = -n;

  vec3 sunDir = normalize(vec3(0.48, 0.80, 0.36));
  float ndl = max(dot(n, sunDir), 0.0);
  float hemi = 0.5 + 0.5 * n.y;
  float dayShade = 0.34 + 0.22 * hemi + 0.52 * ndl;

  if (ndl < 0.18 && uNightMode < 0.5) {
    vec2 cell = mod(gl_FragCoord.xy, 6.0) - vec2(3.0);
    if (length(cell) < 1.35) {
      dayShade *= 0.80;
    }
  }

  // Moonless Pitch-Night ambient + subtle cyan Biostasis cockpit instrument spill + 3D Floodlight spotlight cones!
  vec3 nightLight = vec3(0.024, 0.030, 0.048) * (0.55 + 0.45 * hemi);
  float cabDist = length(vWorldPos - uCabGlowPos);
  float cabSpill = clamp(1.0 - cabDist / 2.6, 0.0, 1.0);
  nightLight += vec3(0.05, 0.14, 0.18) * (cabSpill * cabSpill);

  for (int i = 0; i < 8; i++) {
    if (i >= uSpotCount) break;
    vec3 toFrag = vWorldPos - uSpotPos[i].xyz;
    float d = length(toFrag);
    if (d > 0.05 && d < 68.0) {
      vec3 L = toFrag / d;
      float cone = dot(L, normalize(uSpotDir[i].xyz));
      float outerCos = uSpotDir[i].w;
      if (cone > outerCos) {
        float spot = smoothstep(outerCos, min(0.985, outerCos + 0.17), cone);
        float atten = 1.0 / (1.0 + 0.032 * d + 0.0018 * d * d);
        float surf = max(dot(n, -L), 0.20); // keep flat road ahead readable at grazing headlight angles
        nightLight += vec3(1.06, 0.96, 0.78) * (uSpotPos[i].w * spot * atten * surf * 1.85);
      }
    }
  }

  vec3 dayLit = vColor * dayShade;
  vec3 nightLit = vColor * nightLight;
  vec3 lit = mix(dayLit, nightLit, uNightMode);

  float dist = length(vWorldPos - uCamPos);
  float fog = clamp((dist - 52.0) / 85.0, 0.0, 0.78);
  vec3 skyCol = mix(vec3(0.11, 0.13, 0.18), vec3(0.012, 0.015, 0.026), uNightMode);
  outColor = vec4(mix(lit, skyCol, fog), 1.0);
}
`;

export const SWATCH_PALETTE = [
  { name: 'RUST PUNK', rgb: [0.72, 0.32, 0.14] },
  { name: 'HAZARD GOLD', rgb: [0.88, 0.68, 0.12] },
  { name: 'OLIVE DRAB', rgb: [0.32, 0.41, 0.24] },
  { name: 'BIO-CYAN', rgb: [0.14, 0.56, 0.68] },
  { name: 'GUNMETAL', rgb: [0.35, 0.38, 0.44] },
  { name: 'CRIMSON RIG', rgb: [0.68, 0.16, 0.18] },
];

export function mat4Perspective(fovRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovRad * 0.5);
  const nf = 1.0 / (near - far);
  const m = new Float32Array(16);
  m[0] = f / aspect;
  m[5] = f;
  m[10] = (far + near) * nf;
  m[11] = -1;
  m[14] = 2 * far * near * nf;
  return m;
}

export function mat4LookAt(eye, target, up) {
  let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
  let zl = Math.hypot(zx, zy, zz) || 1;
  zx /= zl; zy /= zl; zz /= zl;

  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  let xl = Math.hypot(xx, xy, xz);
  if (xl < 1e-5) { xx = 1; xy = 0; xz = 0; xl = 1; }
  xx /= xl; xy /= xl; xz /= xl;

  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;

  const m = new Float32Array(16);
  m[0] = xx; m[1] = yx; m[2] = zx; m[3] = 0;
  m[4] = xy; m[5] = yy; m[6] = zy; m[7] = 0;
  m[8] = xz; m[9] = yz; m[10] = zz; m[11] = 0;
  m[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
  m[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
  m[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
  m[15] = 1;
  return m;
}

export function mat4Mul(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
    out[c * 4] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
    out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
    out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

export function quatRotate(q, v) {
  const [qx, qy, qz, qw] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

export function chassisToWorld(snap, localPt) {
  const rel = [
    localPt[0] - snap.com_local[0],
    localPt[1] - snap.com_local[1],
    localPt[2] - snap.com_local[2],
  ];
  const r = quatRotate(snap.rot, rel);
  return [snap.pos[0] + r[0], snap.pos[1] + r[1], snap.pos[2] + r[2]];
}

function stressToColor(ratio) {
  const r = Math.max(0, ratio);
  if (r < 0.35) {
    const t = r / 0.35;
    return [0.54 + 0.38 * t, 0.57 + 0.22 * t, 0.63 - 0.45 * t];
  }
  if (r < 0.72) {
    const t = (r - 0.35) / 0.37;
    return [0.92 + 0.06 * t, 0.79 - 0.38 * t, 0.18 - 0.10 * t];
  }
  const t = Math.min(1.0, (r - 0.72) / 0.28);
  // Red-hot critical stress glows self-illuminated (>1.05) even in pitch night!
  return [1.12, 0.38 - 0.24 * t, 0.08 + 0.08 * t];
}

class MeshBuilder {
  constructor(initialFloats = 16384) {
    this.data = new Float32Array(initialFloats);
    this.len = 0;
  }

  reset() {
    this.len = 0;
  }

  ensure(extraFloats) {
    if (this.len + extraFloats <= this.data.length) return;
    let next = this.data.length * 2;
    while (next < this.len + extraFloats) next *= 2;
    const grown = new Float32Array(next);
    grown.set(this.data.subarray(0, this.len));
    this.data = grown;
  }

  tri(a, b, c, col) {
    this.ensure(18);
    const d = this.data;
    let i = this.len;
    d[i++] = a[0]; d[i++] = a[1]; d[i++] = a[2]; d[i++] = col[0]; d[i++] = col[1]; d[i++] = col[2];
    d[i++] = b[0]; d[i++] = b[1]; d[i++] = b[2]; d[i++] = col[0]; d[i++] = col[1]; d[i++] = col[2];
    d[i++] = c[0]; d[i++] = c[1]; d[i++] = c[2]; d[i++] = col[0]; d[i++] = col[1]; d[i++] = col[2];
    this.len = i;
  }

  quad(a, b, c, d, col) {
    this.tri(a, b, c, col);
    this.tri(a, c, d, col);
  }

  orientedBox(center, ax, ay, az, col) {
    const p = (sx, sy, sz) => [
      center[0] + ax[0] * sx + ay[0] * sy + az[0] * sz,
      center[1] + ax[1] * sx + ay[1] * sy + az[1] * sz,
      center[2] + ax[2] * sx + ay[2] * sy + az[2] * sz,
    ];
    const p000 = p(-1, -1, -1), p100 = p(1, -1, -1), p110 = p(1, 1, -1), p010 = p(-1, 1, -1);
    const p001 = p(-1, -1, 1),  p101 = p(1, -1, 1),  p111 = p(1, 1, 1),  p011 = p(-1, 1, 1);
    this.quad(p001, p101, p111, p011, col);
    this.quad(p100, p000, p010, p110, col);
    this.quad(p011, p111, p110, p010, col);
    this.quad(p000, p100, p101, p001, col);
    this.quad(p101, p100, p110, p111, col);
    this.quad(p000, p001, p011, p010, col);
  }

  // Sculpted 0.50m Wedge / Slope / Block solid mesh!
  orientedShape(center, ax, ay, az, shape, col, sideSign = 1) {
    if (!shape || shape === 'block') {
      this.orientedBox(center, ax, ay, az, col);
      return;
    }
    const p = (sx, sy, sz) => [
      center[0] + ax[0] * sx + ay[0] * sy + az[0] * sz,
      center[1] + ax[1] * sx + ay[1] * sy + az[1] * sz,
      center[2] + ax[2] * sx + ay[2] * sy + az[2] * sz,
    ];
    if (shape === 'wedge_front') {
      // Slopes down toward -Z (front nose ramp)
      const bFL = p(-1, -1, -1), bFR = p(1, -1, -1), bBR = p(1, -1, 1), bBL = p(-1, -1, 1);
      const tBL = p(-1, 1, 1), tBR = p(1, 1, 1);
      this.quad(bFL, bFR, bBR, bBL, col); // bottom
      this.quad(bBL, bBR, tBR, tBL, col); // back vertical
      this.quad(bFL, tBL, tBR, bFR, col); // sloped hood face
      this.tri(bFL, bBL, tBL, col);       // left cheek
      this.tri(bFR, tBR, bBR, col);       // right cheek
    } else if (shape === 'wedge_back') {
      // Slopes down toward +Z (fastback tail)
      const bFL = p(-1, -1, -1), bFR = p(1, -1, -1), bBR = p(1, -1, 1), bBL = p(-1, -1, 1);
      const tFL = p(-1, 1, -1), tFR = p(1, 1, -1);
      this.quad(bFL, bFR, bBR, bBL, col);
      this.quad(bFR, bFL, tFL, tFR, col);
      this.quad(tFL, bBL, bBR, tFR, col);
      this.tri(bFL, bBL, tFL, col);
      this.tri(bFR, tFR, bBR, col);
    } else if (shape === 'slope_side') {
      // Angled chine / fender sloping down toward outer +/-X side!
      const outS = sideSign >= 0 ? 1 : -1;
      const inS = -outS;
      const bInF = p(inS, -1, -1), bInB = p(inS, -1, 1);
      const bOutF = p(outS, -1, -1), bOutB = p(outS, -1, 1);
      const tInF = p(inS, 1, -1), tInB = p(inS, 1, 1);
      this.quad(bInF, bOutF, bOutB, bInB, col);
      this.quad(bInF, bInB, tInB, tInF, col);
      this.quad(tInF, tInB, bOutB, bOutF, col);
      this.tri(bInF, tInF, bOutF, col);
      this.tri(bInB, bOutB, tInB, col);
    } else {
      this.orientedBox(center, ax, ay, az, col);
    }
  }

  wireBox(center, ax, ay, az, thickness, col) {
    const p = (sx, sy, sz) => [
      center[0] + ax[0] * sx + ay[0] * sy + az[0] * sz,
      center[1] + ax[1] * sx + ay[1] * sy + az[1] * sz,
      center[2] + ax[2] * sx + ay[2] * sy + az[2] * sz,
    ];
    const c = [
      p(-1, -1, -1), p(1, -1, -1), p(1, 1, -1), p(-1, 1, -1),
      p(-1, -1, 1),  p(1, -1, 1),  p(1, 1, 1),  p(-1, 1, 1),
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    for (const [i, j] of edges) {
      this.strut(c[i], c[j], thickness, col);
    }
  }

  strut(a, b, radius, col) {
    const dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
    const len = Math.hypot(dx, dy, dz);
    if (len < 1e-4) return;
    const uz = [dx / len, dy / len, dz / len];
    const ref = Math.abs(uz[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
    let ux = [
      ref[1] * uz[2] - ref[2] * uz[1],
      ref[2] * uz[0] - ref[0] * uz[2],
      ref[0] * uz[1] - ref[1] * uz[0],
    ];
    const uxl = Math.hypot(ux[0], ux[1], ux[2]) || 1;
    ux = [(ux[0] / uxl) * radius, (ux[1] / uxl) * radius, (ux[2] / uxl) * radius];
    const uy = [
      uz[1] * ux[2] - uz[2] * ux[1],
      uz[2] * ux[0] - uz[0] * ux[2],
      uz[0] * ux[1] - uz[1] * ux[0],
    ];
    const mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5];
    const hz = [dx * 0.5, dy * 0.5, dz * 0.5];
    this.orientedBox(mid, ux, uy, hz, col);
  }
}

const SURFACE_COLORS = [
  [0.23, 0.25, 0.29],
  [0.18, 0.19, 0.22],
  [0.09, 0.58, 0.72],
  [0.72, 0.34, 0.12],
  [0.44, 0.43, 0.40],
  [0.68, 0.18, 0.36],
  [0.34, 0.27, 0.19],
];

export class Renderer {
  constructor(canvas, sim) {
    this.canvas = canvas;
    const gl = canvas.getContext('webgl2', { antialias: true, xrCompatible: true });
    if (!gl) throw new Error('WebGL2 is required for DRIVE-BY DEAD.');
    this.gl = gl;

    this.prog = this.createProgram(VS_SRC, FS_SRC);
    this.uViewProj = gl.getUniformLocation(this.prog, 'uViewProj');
    this.uCamPos = gl.getUniformLocation(this.prog, 'uCamPos');
    this.uNightMode = gl.getUniformLocation(this.prog, 'uNightMode');
    this.uSpotCount = gl.getUniformLocation(this.prog, 'uSpotCount');
    this.uSpotPos = gl.getUniformLocation(this.prog, 'uSpotPos[0]');
    this.uSpotDir = gl.getUniformLocation(this.prog, 'uSpotDir[0]');
    this.uCabGlowPos = gl.getUniformLocation(this.prog, 'uCabGlowPos');

    this.nightMode = 0.0;
    this.spotPosBuf = new Float32Array(32);
    this.spotDirBuf = new Float32Array(32);
    this.spotCount = 0;
    this.cabGlowPos = [0, 1.3, 0];

    this.staticVao = gl.createVertexArray();
    this.staticVbo = gl.createBuffer();
    this.staticCount = 0;

    this.dynVao = gl.createVertexArray();
    this.dynVbo = gl.createBuffer();
    this.dynBuilder = new MeshBuilder(131072);

    this.setupVao(this.staticVao, this.staticVbo);
    this.setupVao(this.dynVao, this.dynVbo);
    this.buildStaticWorld(sim);
  }

  createProgram(vsSrc, fsSrc) {
    const gl = this.gl;
    const compile = (type, src) => {
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
        throw new Error(gl.getShaderInfoLog(sh));
      }
      return sh;
    };
    const prog = gl.createProgram();
    gl.attachShader(prog, compile(gl.VERTEX_SHADER, vsSrc));
    gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fsSrc));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      throw new Error(gl.getProgramInfoLog(prog));
    }
    return prog;
  }

  setupVao(vao, vbo) {
    const gl = this.gl;
    gl.bindVertexArray(vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
    gl.bindVertexArray(null);
  }

  buildStaticWorld(sim) {
    const mb = new MeshBuilder(524288);
    const nx = 112, nz = 144;
    const grid = sim.sample_terrain_grid(-56, 56, -120, 24, nx, nz);
    const stride = 7;
    const vtx = (ix, iz) => {
      const idx = (iz * (nx + 1) + ix) * stride;
      return {
        p: [grid[idx], grid[idx + 1], grid[idx + 2]],
        code: Math.round(grid[idx + 6]),
      };
    };

    for (let iz = 0; iz < nz; iz++) {
      for (let ix = 0; ix < nx; ix++) {
        const v00 = vtx(ix, iz);
        const v10 = vtx(ix + 1, iz);
        const v11 = vtx(ix + 1, iz + 1);
        const v01 = vtx(ix, iz + 1);
        const base = SURFACE_COLORS[v00.code] || SURFACE_COLORS[6];
        const checker = ((ix + iz) & 1) ? 1.04 : 0.96;
        mb.quad(v00.p, v01.p, v11.p, v10.p, [base[0] * checker, base[1] * checker, base[2] * checker]);
      }
    }

    const anchorPlate = [0.30, 0.32, 0.37];
    for (const sx of [-5.6, 5.6]) {
      for (const sz of [-5.2, 5.2]) {
        mb.orientedBox([sx, 0.018, sz], [0.32, 0, 0], [0, 0.018, 0], [0, 0, 0.32], anchorPlate);
      }
    }

    if (typeof sim.circuit_gates_json === 'function') {
      const gates = JSON.parse(sim.circuit_gates_json() || '[]');
      for (const g of gates) {
        const [gx, gy, gz] = g.center;
        const hw = (g.half_width || 5.5) + 1.15;
        const cy = Math.cos(g.yaw_rad || 0), sy = Math.sin(g.yaw_rad || 0);
        const rx = [cy, 0, -sy];
        const postL = [gx - rx[0] * hw, gy, gz - rx[2] * hw];
        const postR = [gx + rx[0] * hw, gy, gz + rx[2] * hw];
        const topL = [postL[0], gy + 4.7, postL[2]];
        const topR = [postR[0], gy + 4.7, postR[2]];

        const archCol = g.station_num === 0
          ? [0.14, 0.84, 0.48]
          : (g.station_num === 6 ? [0.95, 0.76, 0.14] : [0.14, 0.68, 0.88]);
        const pillarCol = [0.24, 0.27, 0.34];
        mb.strut(postL, topL, 0.16, pillarCol);
        mb.strut(postR, topR, 0.16, pillarCol);
        mb.strut(topL, topR, 0.20, archCol);

        // Self-illuminating beacon pips (>1.05) so checkpoint arches gleam faintly across the dark proving circuit!
        if (g.station_num >= 1 && g.station_num <= 5) {
          const n = g.station_num;
          for (let k = 0; k < n; k++) {
            const off = (k - (n - 1) * 0.5) * 0.85;
            const px = gx + rx[0] * off;
            const pz = gz + rx[2] * off;
            mb.orientedBox([px, gy + 5.12, pz], [0.22, 0, 0], [0, 0.22, 0], [0, 0, 0.22], [1.18, 0.92, 0.22]);
          }
        } else if (g.station_num === 6) {
          for (let s = -4; s <= 4; s += 2) {
            const px = gx + rx[0] * (s * 1.15);
            const pz = gz + rx[2] * (s * 1.15);
            mb.orientedBox([px, gy + 4.7, pz], [0.38, 0, 0], [0, 0.23, 0], [0, 0, 0.23], [0.14, 0.15, 0.18]);
          }
        }
      }
    }

    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.staticVbo);
    gl.bufferData(gl.ARRAY_BUFFER, mb.data.subarray(0, mb.len), gl.STATIC_DRAW);
    this.staticCount = mb.len / 6;
  }

  updateDynamicScene(snap, uiState) {
    const mb = this.dynBuilder;
    mb.reset();

    this.nightMode = uiState.nightMode ? 1.0 : 0.0;
    this.cabGlowPos = chassisToWorld(snap, snap.cab_center_local);
    this.collectVehicleSpotlights(snap, uiState);

    const inBuild = uiState.mode === 'build';
    const insideCab = uiState.insideCab;

    if (inBuild) {
      const lineCol = [0.28, 0.33, 0.42];
      for (let g = -3.5; g <= 3.501; g += 0.5) {
        mb.strut([g, 0.015, -4.0], [g, 0.015, 4.0], 0.008, lineCol);
        mb.strut([-4.0, 0.015, g], [4.0, 0.015, g], 0.008, lineCol);
      }
      if (snap.blueprint.symmetry_x) {
        mb.strut([0, 0.022, -4.2], [0, 0.022, 4.2], 0.016, [1.15, 0.88, 0.18]);
      }
    }

    this.emitWorldProps(mb, snap);
    this.emitSalvageField(mb, snap, uiState);

    const fullXform = (localPt) => chassisToWorld(snap, localPt);
    const fullRotVec = (localVec) => quatRotate(snap.rot, localVec);
    this.emitVehicle(mb, snap, fullXform, fullRotVec, 1.0, insideCab, inBuild, uiState);

    if (insideCab) {
      this.emitCockpitInterior(mb, snap, fullXform, fullRotVec, uiState);
    }

    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.dynVbo);
    gl.bufferData(gl.ARRAY_BUFFER, mb.data.subarray(0, mb.len), gl.DYNAMIC_DRAW);
    this.dynCount = mb.len / 6;
  }

  collectVehicleSpotlights(snap, uiState) {
    const bp = snap.blueprint;
    const nodeMap = new Map();
    const connMap = new Map();
    if (snap.deformed_nodes && snap.deformed_nodes.length > 0) {
      for (const [id, pos, conn] of snap.deformed_nodes) {
        nodeMap.set(id, pos);
        connMap.set(id, conn);
      }
    } else {
      for (const n of bp.nodes) {
        nodeMap.set(n.id, n.pos);
        connMap.set(n.id, true);
      }
    }

    const eff = snap.summary?.power_efficiency ?? 1.0;
    const hasMotor = (snap.summary?.motor_count ?? 1) > 0;
    const basePower = hasMotor ? Math.max(0.30, eff) : 0.35;
    let count = 0;

    // In Service Bay Build mode during Pitch Night, keep one soft overhead bay worklamp on so you can still sculpt!
    if (uiState.mode === 'build' && uiState.nightMode) {
      this.spotPosBuf[0] = 0.0;
      this.spotPosBuf[1] = 4.1;
      this.spotPosBuf[2] = 0.0;
      this.spotPosBuf[3] = 0.55;
      this.spotDirBuf[0] = 0.0;
      this.spotDirBuf[1] = -1.0;
      this.spotDirBuf[2] = 0.0;
      this.spotDirBuf[3] = 0.52;
      count = 1;
    }

    for (const m of bp.mounts) {
      if (m.kind !== 'floodlight' || count >= 8) continue;
      if (connMap.get(m.node_id) === false) continue;
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      const off = m.offset_override || [0, 0.14, 0];
      const lp = [np[0] + off[0], np[1] + off[1], np[2] + off[2] - 0.12];
      const wp = chassisToWorld(snap, lp);
      // Aim slightly outward if side-mounted and slightly downward (-0.16 Y, -0.98 Z) onto terrain ahead
      const splayX = Math.max(-0.22, Math.min(0.22, lp[0] * 0.12));
      const faceRear = lp[2] > 1.35 ? 1.0 : -1.0;
      const dirWorld = quatRotate(snap.rot, [splayX, -0.15, faceRear * 0.98]);

      const base = count * 4;
      this.spotPosBuf[base] = wp[0];
      this.spotPosBuf[base + 1] = wp[1];
      this.spotPosBuf[base + 2] = wp[2];
      this.spotPosBuf[base + 3] = 1.15 * basePower;

      this.spotDirBuf[base] = dirWorld[0];
      this.spotDirBuf[base + 1] = dirWorld[1];
      this.spotDirBuf[base + 2] = dirWorld[2];
      this.spotDirBuf[base + 3] = 0.74; // wide ~84 deg flood cone!
      count++;
    }
    this.spotCount = count;
  }

  emitWorldProps(mb, snap) {
    if (!snap.props || snap.props.length === 0) return;

    const rust = [0.58, 0.27, 0.14];
    const shearedRust = [0.70, 0.31, 0.15];
    const darkIron = [0.22, 0.24, 0.28];
    const hazard = [0.92, 0.72, 0.10];
    const stripeDark = [0.15, 0.16, 0.19];
    const whiteSteel = [0.85, 0.88, 0.92];
    const shearedTip = [1.10, 0.26, 0.16];

    for (const p of snap.props) {
      const [cx, cy, cz] = p.pos;
      const [hx, hy, hz] = p.half_extents;
      const rot = (v) => quatRotate(p.rot, v);
      const xform = (lx, ly, lz) => {
        const r = quatRotate(p.rot, [lx, ly, lz]);
        return [cx + r[0], cy + r[1], cz + r[2]];
      };

      const ax = rot([hx, 0, 0]);
      const ay = rot([0, hy, 0]);
      const az = rot([0, 0, hz]);

      if (p.kind === 'gantry_post') {
        mb.orientedBox(p.pos, ax, ay, az, p.broken ? shearedRust : rust);
        const flangeCol = p.broken ? shearedTip : darkIron;
        mb.orientedBox(xform(0, -hy + 0.045, 0), rot([hx * 1.24, 0, 0]), rot([0, 0.045, 0]), rot([0, 0, hz * 1.24]), flangeCol);
        mb.orientedBox(xform(0, hy - 0.045, 0), rot([hx * 1.20, 0, 0]), rot([0, 0.045, 0]), rot([0, 0, hz * 1.20]), darkIron);
      } else if (p.kind === 'hazard_beam') {
        mb.orientedBox(p.pos, ax, ay, az, hazard);
        for (let s = -4; s <= 4; s += 2) {
          mb.orientedBox(xform(s * 1.12, 0, 0), rot([0.42, 0, 0]), rot([0, hy * 1.04, 0]), rot([0, 0, hz * 1.04]), stripeDark);
        }
      } else if (p.kind === 'gantry_beam') {
        mb.orientedBox(p.pos, ax, ay, az, p.broken ? shearedRust : rust);
        const endCol = p.broken ? shearedTip : darkIron;
        if (hx > hz) {
          mb.orientedBox(xform(-hx + 0.10, 0, 0), rot([0.10, 0, 0]), rot([0, hy * 1.12, 0]), rot([0, 0, hz * 1.12]), endCol);
          mb.orientedBox(xform(hx - 0.10, 0, 0), rot([0.10, 0, 0]), rot([0, hy * 1.12, 0]), rot([0, 0, hz * 1.12]), endCol);
        } else {
          mb.orientedBox(xform(0, 0, -hz + 0.10), rot([hx * 1.12, 0, 0]), rot([0, hy * 1.12, 0]), rot([0, 0, 0.10]), endCol);
          mb.orientedBox(xform(0, 0, hz - 0.10), rot([hx * 1.12, 0, 0]), rot([0, hy * 1.12, 0]), rot([0, 0, 0.10]), endCol);
        }
      } else if (p.kind === 'chicane_cone') {
        const coneOrange = [0.98, 0.38, 0.07];
        mb.orientedBox(xform(0, -hy + 0.04, 0), rot([hx * 1.35, 0, 0]), rot([0, 0.04, 0]), rot([0, 0, hz * 1.35]), stripeDark);
        mb.orientedBox(p.pos, ax, ay, az, coneOrange);
        mb.orientedBox(xform(0, hy * 0.32, 0), rot([hx * 1.05, 0, 0]), rot([0, 0.09, 0]), rot([0, 0, hz * 1.05]), whiteSteel);
      } else if (p.kind === 'frangible_gate') {
        const gateOrange = [0.96, 0.44, 0.10];
        mb.orientedBox(p.pos, ax, ay, az, gateOrange);
        if (hx > hy * 2.0) {
          for (let s = -2; s <= 2; s += 2) {
            mb.orientedBox(xform(s * 0.85, 0, 0), rot([0.32, 0, 0]), rot([0, hy * 1.08, 0]), rot([0, 0, hz * 1.08]), whiteSteel);
          }
        }
      } else {
        const baseCol = p.kind === 'hazard_bollard' ? hazard : whiteSteel;
        mb.orientedBox(p.pos, ax, ay, az, baseCol);
        mb.orientedBox(xform(0, hy * 0.58, 0), rot([hx * 1.06, 0, 0]), rot([0, 0.08, 0]), rot([0, 0, hz * 1.06]), stripeDark);
      }
    }
  }

  emitVehicle(mb, snap, xformPt, rotVec, scale, hideExteriorCab, showHandles, uiState) {
    const bp = snap.blueprint;
    const grid = bp.grid_spec;
    const nodeMap = new Map();
    const connectedMap = new Map();
    if (snap.deformed_nodes && snap.deformed_nodes.length > 0) {
      for (const [id, pos, conn] of snap.deformed_nodes) {
        nodeMap.set(id, pos);
        connectedMap.set(id, conn);
      }
    } else {
      for (const n of bp.nodes) {
        nodeMap.set(n.id, n.pos);
        connectedMap.set(n.id, true);
      }
    }

    const strutTelemMap = new Map();
    if (snap.struts) {
      for (const st of snap.struts) strutTelemMap.set(st.strut_id, st);
    }

    // 1. Exposed 3D Steel Spaceframe Struts with Live Fiber-Stress Heat-Glow & Broken Weld Stubs!
    for (const s of bp.struts) {
      const pa = nodeMap.get(s.a), pb = nodeMap.get(s.b);
      if (!pa || !pb) continue;
      const st = strutTelemMap.get(s.id);
      if (st && st.broken) {
        const stubA = [pa[0] + (pb[0] - pa[0]) * 0.28, pa[1] + (pb[1] - pa[1]) * 0.28 - 0.04, pa[2] + (pb[2] - pa[2]) * 0.28];
        const stubB = [pb[0] + (pa[0] - pb[0]) * 0.28, pb[1] + (pa[1] - pb[1]) * 0.28 - 0.04, pb[2] + (pa[2] - pb[2]) * 0.28];
        mb.strut(xformPt(pa), xformPt(stubA), 0.050 * scale, [1.10, 0.18, 0.16]);
        mb.strut(xformPt(pb), xformPt(stubB), 0.050 * scale, [1.10, 0.18, 0.16]);
      } else {
        const col = st ? stressToColor(st.stress_ratio) : [0.54, 0.57, 0.63];
        mb.strut(xformPt(pa), xformPt(pb), 0.048 * scale, col);
      }
    }

    // 1b. Sculpted Grid Volume:
    // - BareSkeleton: subtle cyan wireframe cell cage ONLY in Build mode (100% pure exposed skeleton in Drive!)
    // - SheetSkin / HeavyArmor: painted low-poly punk-scrap body shell with auto-carved wheel arches!
    const swatchRgb = SWATCH_PALETTE[(grid?.paint_swatch || 0) % SWATCH_PALETTE.length].rgb;
    if (grid && grid.cells) {
      const clearanceKeys = new Set((grid.clearance_cells || []).map((c) => `${c[0]},${c[1]},${c[2]}`));
      const plating = grid.plating || 'bare_skeleton';

      if (plating === 'bare_skeleton') {
        if (showHandles && (uiState.tool === 'sculpt' || uiState.tool === 'strip' || uiState.tool === 'gear' || uiState.tool === 'wheel' || uiState.tool === 'engine')) {
          const wireCol = [0.22, 0.52, 0.66];
          for (const c of grid.cells) {
            const lp = [c.pos[0] * 0.5, 0.75 + c.pos[1] * 0.5, c.pos[2] * 0.5];
            mb.wireBox(
              xformPt(lp),
              rotVec([0.246 * scale, 0, 0]),
              rotVec([0, 0.246 * scale, 0]),
              rotVec([0, 0, 0.246 * scale]),
              0.006 * scale,
              wireCol
            );
          }
        }
      } else {
        const isHeavy = plating === 'heavy_armor';
        const baseShell = isHeavy
          ? [swatchRgb[0] * 0.78, swatchRgb[1] * 0.78, swatchRgb[2] * 0.80]
          : swatchRgb;
        const rivetCol = [0.18, 0.20, 0.24];
        const cabKey0 = `${grid.cab_cell[0]},${grid.cab_cell[1]},${grid.cab_cell[2]}`;
        const cabKey1 = `${grid.cab_cell[0]},${grid.cab_cell[1] + 1},${grid.cab_cell[2]}`;

        for (const c of grid.cells) {
          const key = `${c.pos[0]},${c.pos[1]},${c.pos[2]}`;
          if (key === cabKey0 || key === cabKey1) continue;
          const isCarved = clearanceKeys.has(key);
          const lp = [c.pos[0] * 0.5, 0.75 + c.pos[1] * 0.5, c.pos[2] * 0.5];
          if (isCarved) {
            // Auto-solved flared upper fender arch leaving open wheel-well clearance below!
            const archPos = [lp[0], lp[1] + 0.19, lp[2]];
            mb.orientedBox(
              xformPt(archPos),
              rotVec([0.26 * scale, 0, 0]),
              rotVec([0, 0.05 * scale, 0]),
              rotVec([0, 0, 0.25 * scale]),
              baseShell
            );
            continue;
          }
          const h = (isHeavy ? 0.252 : 0.242) * scale;
          mb.orientedShape(
            xformPt(lp),
            rotVec([h, 0, 0]),
            rotVec([0, h, 0]),
            rotVec([0, 0, h]),
            c.shape,
            baseShell,
            c.pos[0] >= 0 ? 1 : -1
          );
          if (isHeavy) {
            mb.wireBox(
              xformPt(lp),
              rotVec([h * 1.01, 0, 0]),
              rotVec([0, h * 1.01, 0]),
              rotVec([0, 0, h * 1.01]),
              0.011 * scale,
              rivetCol
            );
          }
        }
      }
    }

    // Hover Sculpt / Placement Preview Ghost in Build Mode!
    if (showHandles && uiState.hoverGhost) {
      const hg = uiState.hoverGhost;
      if (hg.kind === 'cell') {
        const lp = [hg.cell[0] * 0.5, 0.75 + hg.cell[1] * 0.5, hg.cell[2] * 0.5];
        const ghostCol = hg.carve ? [1.25, 0.28, 0.25] : [0.25, 1.20, 0.95];
        mb.wireBox(
          xformPt(lp),
          rotVec([0.252 * scale, 0, 0]),
          rotVec([0, 0.252 * scale, 0]),
          rotVec([0, 0, 0.252 * scale]),
          0.016 * scale,
          ghostCol
        );
      } else if (hg.kind === 'point') {
        const r = 0.09 * scale;
        mb.orientedBox(xformPt(hg.pos), rotVec([r, 0, 0]), rotVec([0, r, 0]), rotVec([0, 0, r]), [1.20, 0.95, 0.20]);
      }
    }

    if (showHandles && uiState.showRawNodes) {
      if (uiState.previewExtrude) {
        const { fromPos, toPos } = uiState.previewExtrude;
        mb.strut(xformPt(fromPos), xformPt(toPos), 0.045 * scale, [1.10, 0.85, 0.15]);
      }
      for (const n of bp.nodes) {
        const pos = nodeMap.get(n.id) || n.pos;
        const conn = connectedMap.get(n.id) !== false;
        const isSel = uiState.selectedNodeId === n.id || uiState.hoverNodeId === n.id;
        const col = !conn ? [0.85, 0.20, 0.20] : (isSel ? [0.15, 1.15, 1.20] : [0.95, 0.76, 0.12]);
        const r = (isSel ? 0.092 : 0.068) * scale;
        mb.orientedBox(xformPt(pos), rotVec([r, 0, 0]), rotVec([0, r, 0]), rotVec([0, 0, r]), col);
      }
    }

    // 2. Mounted Organs (Biostasis Cab, Volumetric L*W*H Engines, Armor Panels, Floodlights, RadarCams, Winches)
    const motorPosMap = new Map();
    const pwrEff = Math.max(0.35, snap.summary?.power_efficiency ?? 1.0);
    const hasRadarCam = bp.mounts.some((m) => m.kind === 'radar_cam');
    const visPct = snap.summary?.visibility_pct ?? 100.0;

    for (const m of bp.mounts) {
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      const off = m.offset_override || null;

      if (m.kind === 'cab') {
        const cabCenter = snap.cab_center_local;
        const isArmoredCab = (grid?.plating === 'heavy_armor') || visPct < 78.0;
        if (hideExteriorCab) {
          this.emitSealedCabFrame(
            mb,
            cabCenter,
            xformPt,
            rotVec,
            scale,
            uiState.steerVisual || 0,
            visPct,
            hasRadarCam,
            snap
          );
        } else {
          const wc = xformPt(cabCenter);
          const cabCol = isArmoredCab ? [0.24, 0.27, 0.32] : [0.16, 0.42, 0.78];
          mb.orientedBox(wc, rotVec([0.62 * scale, 0, 0]), rotVec([0, 0.56 * scale, 0]), rotVec([0, 0, 0.66 * scale]), cabCol);
          const visorH = isArmoredCab ? 0.075 : 0.20;
          const visor = xformPt([cabCenter[0], cabCenter[1] + 0.16, cabCenter[2] - 0.53]);
          mb.orientedBox(visor, rotVec([0.48 * scale, 0, 0]), rotVec([0, visorH * scale, 0]), rotVec([0, 0, 0.17 * scale]), [1.10, 0.88, 0.20]);
          const tank = xformPt([cabCenter[0], cabCenter[1] + 0.05, cabCenter[2] + 0.68]);
          mb.orientedBox(tank, rotVec([0.28 * scale, 0, 0]), rotVec([0, 0.42 * scale, 0]), rotVec([0, 0, 0.14 * scale]), [0.16, 1.12, 1.16]);
        }
      } else if (m.kind === 'motor') {
        const dims = m.dims_override || [0.65, 0.55, 0.75];
        const mOff = off || [0, 0.24, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        motorPosMap.set(m.id, lp);
        const hx = dims[0] * 0.5 * scale;
        const hy = dims[1] * 0.5 * scale;
        const hz = dims[2] * 0.5 * scale;
        const isSelected = uiState.selectedMotorMountId === m.id;
        const blockCol = isSelected ? [0.26, 0.92, 0.48] : [0.16, 0.68, 0.32];

        // Core engine block
        mb.orientedBox(xformPt(lp), rotVec([hx, 0, 0]), rotVec([0, hy * 0.82, 0]), rotVec([0, 0, hz]), blockCol);

        // Angled V-bank cylinder heads & copper exhaust headers scaling with volumetric L & W!
        const banks = Math.max(1, Math.min(4, Math.round(dims[2] / 0.44)));
        for (let b = 0; b < banks; b++) {
          const bz = lp[2] + ((b + 0.5) / banks - 0.5) * dims[2] * 0.78;
          for (const side of [-1, 1]) {
            const headPos = [lp[0] + side * dims[0] * 0.34, lp[1] + dims[1] * 0.32, bz];
            mb.orientedBox(
              xformPt(headPos),
              rotVec([0.11 * scale, 0, 0]),
              rotVec([0, 0.10 * scale, 0]),
              rotVec([0, 0, (dims[2] / banks) * 0.34 * scale]),
              [0.68, 0.72, 0.78]
            );
            mb.strut(
              xformPt([lp[0] + side * dims[0] * 0.36, lp[1] + dims[1] * 0.24, bz]),
              xformPt([lp[0] + side * (dims[0] * 0.54 + 0.10), lp[1] + dims[1] * 0.64, bz + 0.08]),
              0.036 * scale,
              [0.86, 0.48, 0.16]
            );
          }
        }

        // Big volumetric engines (H >= 0.75m or W*L >= 1.1) sprout a ribbed chrome supercharger blower + red scoop!
        if (dims[1] >= 0.72 || dims[0] * dims[2] >= 0.80) {
          const blowerPos = [lp[0], lp[1] + dims[1] * 0.54, lp[2] - dims[2] * 0.05];
          mb.orientedBox(
            xformPt(blowerPos),
            rotVec([hx * 0.52, 0, 0]),
            rotVec([0, 0.12 * scale, 0]),
            rotVec([0, 0, hz * 0.62]),
            [0.80, 0.83, 0.88]
          );
          const scoopPos = [blowerPos[0], blowerPos[1] + 0.14, blowerPos[2] - 0.08];
          mb.orientedBox(
            xformPt(scoopPos),
            rotVec([hx * 0.44, 0, 0]),
            rotVec([0, 0.07 * scale, 0]),
            rotVec([0, 0, 0.16 * scale]),
            [0.92, 0.18, 0.16]
          );
        }

        if (showHandles && isSelected) {
          mb.wireBox(
            xformPt(lp),
            rotVec([hx + 0.05, 0, 0]),
            rotVec([0, hy + 0.05, 0]),
            rotVec([0, 0, hz + 0.05]),
            0.015 * scale,
            [0.35, 1.25, 0.65]
          );
        }
      } else if (m.kind === 'weight') {
        const mOff = off || [0, 0.20, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        mb.orientedBox(xformPt(lp), rotVec([0.30 * scale, 0, 0]), rotVec([0, 0.20 * scale, 0]), rotVec([0, 0, 0.30 * scale]), [0.94, 0.42, 0.10]);
      } else if (m.kind === 'armor' && !grid) {
        // Legacy preset perimeter armor plates
        const mOff = off || [0, 0.10, 0];
        const dims = m.dims_override || [0.50, 0.40, 0.50];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        mb.orientedBox(
          xformPt(lp),
          rotVec([dims[0] * 0.5 * scale, 0, 0]),
          rotVec([0, dims[1] * 0.5 * scale, 0]),
          rotVec([0, 0, dims[2] * 0.5 * scale]),
          [0.36, 0.39, 0.45]
        );
      } else if (m.kind === 'floodlight') {
        const mOff = off || [0, 0.14, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        const faceZ = lp[2] > 1.35 ? 1 : -1;
        mb.strut(xformPt(np), xformPt(lp), 0.022 * scale, [0.28, 0.31, 0.37]);
        mb.orientedBox(
          xformPt(lp),
          rotVec([0.13 * scale, 0, 0]),
          rotVec([0, 0.10 * scale, 0]),
          rotVec([0, 0, 0.11 * scale]),
          [0.20, 0.22, 0.27]
        );
        // Glowing self-illuminated halogen lens (dims visibly during alternator brownout!)
        const glow = 0.70 + 0.75 * pwrEff;
        mb.orientedBox(
          xformPt([lp[0], lp[1], lp[2] + faceZ * 0.11]),
          rotVec([0.105 * scale, 0, 0]),
          rotVec([0, 0.075 * scale, 0]),
          rotVec([0, 0, 0.02 * scale]),
          [glow * 1.05, glow * 0.98, glow * 0.72]
        );
      } else if (m.kind === 'radar_cam') {
        const mOff = off || [0, 0.22, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        mb.strut(xformPt(np), xformPt(lp), 0.026 * scale, [0.30, 0.34, 0.40]);
        mb.orientedBox(
          xformPt(lp),
          rotVec([0.14 * scale, 0, 0]),
          rotVec([0, 0.11 * scale, 0]),
          rotVec([0, 0, 0.14 * scale]),
          [0.24, 0.28, 0.34]
        );
        // Thermal camera optic + spinning top radar bar!
        mb.orientedBox(
          xformPt([lp[0], lp[1] - 0.02, lp[2] - 0.15]),
          rotVec([0.055 * scale, 0, 0]),
          rotVec([0, 0.055 * scale, 0]),
          rotVec([0, 0, 0.03 * scale]),
          [0.20, 1.25 * pwrEff, 0.55]
        );
        const spinA = (snap.tick || 0) * 0.08 * pwrEff;
        const barDx = Math.cos(spinA) * 0.22 * scale;
        const barDz = Math.sin(spinA) * 0.22 * scale;
        mb.strut(
          xformPt([lp[0] - barDx, lp[1] + 0.15, lp[2] - barDz]),
          xformPt([lp[0] + barDx, lp[1] + 0.15, lp[2] + barDz]),
          0.026 * scale,
          [0.92, 0.76, 0.16]
        );
      } else if (m.kind === 'winch') {
        const mOff = off || [0, 0.08, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        const faceZ = lp[2] > 0.5 ? 1 : -1;
        mb.strut(xformPt(np), xformPt(lp), 0.032 * scale, [0.32, 0.35, 0.42]);
        // Fairlead cradle + copper cable spool + orange tow hook!
        mb.orientedBox(
          xformPt(lp),
          rotVec([0.23 * scale, 0, 0]),
          rotVec([0, 0.12 * scale, 0]),
          rotVec([0, 0, 0.14 * scale]),
          [0.22, 0.25, 0.30]
        );
        mb.orientedBox(
          xformPt([lp[0], lp[1] + 0.02, lp[2]]),
          rotVec([0.15 * scale, 0, 0]),
          rotVec([0, 0.10 * scale, 0]),
          rotVec([0, 0, 0.10 * scale]),
          [0.72, 0.48, 0.24]
        );
        const hookTip = [lp[0], lp[1] - 0.02, lp[2] + faceZ * 0.24];
        mb.strut(xformPt(lp), xformPt(hookTip), 0.025 * scale, [0.98, 0.44, 0.10]);
      } else if (m.kind === 'deckhand_berth') {
        const mOff = off || [0, 0.26, 0];
        const lp = [np[0] + mOff[0], np[1] + mOff[1], np[2] + mOff[2]];
        // Armored side running-board jump-seat & grab bar
        mb.strut(xformPt(np), xformPt(lp), 0.028 * scale, [0.30, 0.34, 0.40]);
        mb.orientedBox(
          xformPt([lp[0], lp[1] - 0.16, lp[2]]),
          rotVec([0.21 * scale, 0, 0]),
          rotVec([0, 0.04 * scale, 0]),
          rotVec([0, 0, 0.22 * scale]),
          [0.24, 0.27, 0.33]
        );
        mb.strut(
          xformPt([lp[0], lp[1] - 0.14, lp[2] + 0.18]),
          xformPt([lp[0], lp[1] + 0.26, lp[2] + 0.18]),
          0.022 * scale,
          [0.85, 0.62, 0.12]
        );
        // Render Deckhand crewman riding aboard when not dismounted in the yard!
        if (!snap.salvage || snap.salvage.crew?.status === 'aboard') {
          this.emitCrewFigure(mb, xformPt([lp[0], lp[1] + 0.06, lp[2]]), rotVec, scale * 0.92, 0, false);
        }
      }
    }

    // 3. Continuous Resizable 3D Wheels + Auto-Solved Double-Wishbone / Trailing-Arm / Live-Axle Linkages!
    const wheelTelemMap = new Map();
    for (const wt of snap.wheels) wheelTelemMap.set(wt.wheel_id, wt);
    const wheelHubLocalMap = new Map();
    const liveAxlePairs = [];

    for (const w of bp.wheels) {
      const np = nodeMap.get(w.node_id);
      if (!np) continue;
      const wt = wheelTelemMap.get(w.id);
      const radius = w.custom_radius_m ?? (w.size === 'small' ? 0.28 : (w.size === 'monster' ? 0.70 : 0.42));
      const width = w.custom_width_m ?? (w.size === 'small' ? 0.22 : (w.size === 'monster' ? 0.54 : 0.32));
      const rest = w.custom_radius_m != null
        ? Math.max(0.26, Math.min(0.78, 0.14 + 0.72 * radius))
        : (w.size === 'small' ? 0.34 : (w.size === 'monster' ? 0.62 : 0.46));
      const latOff = w.hub_lateral_offset_m || 0;
      const mountX = np[0] + latOff;

      const comp = wt ? wt.compression_m : rest * 0.25;
      const squish = wt ? (wt.tire_squish_m || 0) : 0;
      const camberRad = wt ? ((wt.camber_deg || 0) * Math.PI) / 180 : 0;
      const steer = wt ? wt.steer_angle_rad : 0;
      const spin = wt ? wt.spin_angle_rad : 0;
      const susp = w.suspension || 'coilover';
      const tireKind = w.tire || 'pneumatic';

      const trailZ = susp === 'trailing_arm' ? (0.85 - Math.sqrt(Math.max(0.05, 0.85 * 0.85 - comp * comp))) : 0;
      const hubLocal = [mountX, np[1] - (rest - comp) + squish * 0.5, np[2] + trailZ];
      wheelHubLocalMap.set(w.id, { hubLocal, radius, width, nodePos: np, mountX, susp });

      // Procedural Double-Wishbone Upper & Lower A-Arms when wheel hub is offset laterally from inner chassis truss!
      const signX = mountX >= 0 ? 1 : -1;
      const knuckleX = hubLocal[0] - signX * Math.min(width * 0.34, Math.abs(latOff) * 0.45);
      if (Math.abs(latOff) > 0.12 && susp !== 'live_axle') {
        const armCol = [0.38, 0.42, 0.49];
        const lowF = [np[0], np[1] - 0.10, np[2] - 0.18];
        const lowB = [np[0], np[1] - 0.10, np[2] + 0.18];
        const knLow = [knuckleX, hubLocal[1] - 0.08, hubLocal[2]];
        mb.strut(xformPt(lowF), xformPt(knLow), 0.022 * scale, armCol);
        mb.strut(xformPt(lowB), xformPt(knLow), 0.022 * scale, armCol);

        const upF = [np[0], np[1] + 0.08, np[2] - 0.14];
        const upB = [np[0], np[1] + 0.08, np[2] + 0.14];
        const knUp = [knuckleX, hubLocal[1] + 0.09, hubLocal[2]];
        mb.strut(xformPt(upF), xformPt(knUp), 0.019 * scale, armCol);
        mb.strut(xformPt(upB), xformPt(knUp), 0.019 * scale, armCol);
      }

      if (susp === 'trailing_arm') {
        const pivot = [np[0] + latOff * 0.35, np[1] - 0.08, np[2] - 0.64];
        mb.strut(xformPt(pivot), xformPt([knuckleX, hubLocal[1], hubLocal[2]]), 0.034 * scale, [0.95, 0.50, 0.14]);
        mb.strut(xformPt([np[0], np[1] + 0.14, np[2]]), xformPt([knuckleX, hubLocal[1], hubLocal[2]]), 0.024 * scale, [0.96, 0.82, 0.16]);
      } else {
        const springCol = susp === 'live_axle' ? [0.92, 0.28, 0.28] : [0.22, 0.74, 0.96];
        const topShock = [np[0] + latOff * 0.18, np[1] + 0.12, np[2]];
        const botShock = [knuckleX, hubLocal[1] - 0.02, hubLocal[2]];
        const springSegs = 5;
        let prevS = xformPt(topShock);
        for (let i = 1; i <= springSegs; i++) {
          const t = i / springSegs;
          const zig = (i < springSegs) ? ((i % 2 === 0 ? 1 : -1) * 0.055) : 0;
          const pt = xformPt([
            topShock[0] + (botShock[0] - topShock[0]) * t,
            topShock[1] + (botShock[1] - topShock[1]) * t,
            topShock[2] + (botShock[2] - topShock[2]) * t + zig,
          ]);
          mb.strut(prevS, pt, 0.024 * scale, springCol);
          prevS = pt;
        }
        if (susp === 'live_axle' && mountX < -0.1) {
          const partner = bp.wheels.find((ow) => {
            if (ow.id === w.id || ow.suspension !== 'live_axle') return false;
            const op = nodeMap.get(ow.node_id);
            if (!op) return false;
            const omx = op[0] + (ow.hub_lateral_offset_m || 0);
            return Math.abs(omx + mountX) < 0.16 && Math.abs(op[2] - np[2]) < 0.16;
          });
          if (partner) liveAxlePairs.push([w.id, partner.id]);
        }
      }

      const isSelectedWheel = showHandles && (uiState.selectedWheelMountId === w.id || uiState.pendingWheelId === w.id);
      this.emit3DTorusWheel(
        mb,
        hubLocal,
        radius,
        width,
        steer,
        spin,
        camberRad * 0.45,
        squish,
        tireKind,
        xformPt,
        scale,
        isSelectedWheel
      );

      // Interactive 3D Drag Handles on Selected Wheel (Orange Radius Handle + Cyan Width Handle)!
      if (isSelectedWheel && uiState.tool === 'wheel') {
        const radHandle = xformPt([hubLocal[0], hubLocal[1] + radius + 0.07, hubLocal[2]]);
        const widHandle = xformPt([hubLocal[0] + signX * (width * 0.5 + 0.08), hubLocal[1], hubLocal[2]]);
        const hr = 0.065 * scale;
        mb.orientedBox(radHandle, rotVec([hr, 0, 0]), rotVec([0, hr, 0]), rotVec([0, 0, hr]), [1.25, 0.58, 0.12]);
        mb.orientedBox(widHandle, rotVec([hr, 0, 0]), rotVec([0, hr, 0]), rotVec([0, 0, hr]), [0.18, 1.20, 1.25]);
      }
    }

    for (const [idL, idR] of liveAxlePairs) {
      const hL = wheelHubLocalMap.get(idL), hR = wheelHubLocalMap.get(idR);
      if (hL && hR) {
        mb.strut(xformPt(hL.hubLocal), xformPt(hR.hubLocal), 0.048 * scale, [0.36, 0.39, 0.45]);
        const arbL = [hL.mountX * 0.78, hL.nodePos[1] - 0.12, hL.nodePos[2] - 0.14];
        const arbR = [hR.mountX * 0.78, hR.nodePos[1] - 0.12, hR.nodePos[2] - 0.14];
        mb.strut(xformPt(arbL), xformPt(arbR), 0.024 * scale, [0.94, 0.22, 0.24]);
      }
    }

    // 4. Shared Track Belts
    const trackTelemMap = new Map();
    for (const tt of snap.tracks) trackTelemMap.set(tt.track_id, tt);
    for (const tr of bp.tracks) {
      const hubs = tr.wheel_ids.map((id) => wheelHubLocalMap.get(id)).filter(Boolean);
      if (hubs.length >= 2) {
        const tt = trackTelemMap.get(tr.id);
        this.emitTrackBelt(mb, hubs, tt ? tt.belt_offset_m : 0, xformPt, rotVec, scale);
      }
    }

    // 5. Auto-Routed Spinning Driveshafts & Steering Tie-Rods
    const phase = (snap.tick * 0.04) % 1.0;
    for (const c of bp.chains) {
      const mp = motorPosMap.get(c.motor_id);
      const wh = wheelHubLocalMap.get(c.wheel_id);
      if (!mp || !wh) continue;
      const diffCenter = [0, wh.hubLocal[1] + 0.06, wh.hubLocal[2]];
      const a = xformPt(mp), d = xformPt(diffCenter), b = xformPt(wh.hubLocal);
      mb.strut(a, d, 0.022 * scale, [0.16, 0.76, 0.38]);
      mb.strut(d, b, 0.020 * scale, [0.16, 0.76, 0.38]);
      const p = [d[0] + (b[0] - d[0]) * phase, d[1] + (b[1] - d[1]) * phase, d[2] + (b[2] - d[2]) * phase];
      const r = 0.036 * scale;
      mb.orientedBox(p, [r, 0, 0], [0, r, 0], [0, 0, r], [0.65, 1.08, 0.72]);
    }

    const helmStub = [snap.cab_center_local[0], snap.cab_center_local[1] - 0.42, snap.cab_center_local[2] - 0.35];
    for (const sr of bp.steer_rods) {
      if (bp.tracks.some((t) => t.wheel_ids.includes(sr.wheel_id))) continue;
      const wh = wheelHubLocalMap.get(sr.wheel_id);
      if (!wh) continue;
      const col = sr.inverted ? [0.20, 0.90, 0.95] : [0.96, 0.78, 0.16];
      mb.strut(xformPt(helmStub), xformPt(wh.hubLocal), 0.018 * scale, col);
    }

    if (showHandles || scale < 0.5) {
      const comWorld = xformPt(snap.com_local);
      const tipWorld = [comWorld[0], comWorld[1] - 0.85 * scale, comWorld[2]];
      const safe = snap.summary.static_tip_angle_deg >= 25;
      const bobCol = safe ? [0.98, 0.78, 0.12] : [1.15, 0.22, 0.22];
      mb.strut(comWorld, tipWorld, 0.018 * scale, bobCol);
      const br = 0.082 * scale;
      mb.orientedBox(tipWorld, [br, 0, 0], [0, br, 0], [0, 0, br], bobCol);
    }
  }

  emit3DTorusWheel(mb, hubLocal, radius, width, steerRad, spinRad, camberRad, squish, tireKind, xformPt, scale, highlight) {
    const N = 16;
    const hw = width * 0.5;
    const crownW = hw * 0.62;
    const shoulderR = Math.max(0.08, radius - 0.075 * width);

    const cs = Math.cos(-steerRad), sn = Math.sin(-steerRad);
    const cc = Math.cos(camberRad), sc = Math.sin(camberRad);

    const wheelPt = (lx, ly, lz) => {
      let ry = ly * Math.cos(spinRad) - lz * Math.sin(spinRad);
      const rz = ly * Math.sin(spinRad) + lz * Math.cos(spinRad);
      if (ry < -radius * 0.55 && squish > 0.002) {
        ry = Math.max(-radius + squish * 1.35, ry);
      }
      const cx = lx * cc - ry * sc;
      const cy = lx * sc + ry * cc;
      const sx = cx * cs + rz * sn;
      const sz = -cx * sn + rz * cs;
      return xformPt([hubLocal[0] + sx, hubLocal[1] + cy, hubLocal[2] + sz]);
    };

    const isSolid = tireKind === 'solid';
    const hubL = wheelPt(-hw * 0.92, 0, 0);
    const hubR = wheelPt(hw * 0.92, 0, 0);
    const treadA = highlight ? [0.20, 0.78, 0.88] : (isSolid ? [0.28, 0.25, 0.22] : [0.15, 0.16, 0.19]);
    const treadB = highlight ? [0.35, 0.92, 0.98] : (isSolid ? [0.45, 0.34, 0.22] : [0.23, 0.25, 0.29]);
    const shoulderCol = isSolid ? [0.52, 0.36, 0.20] : [0.20, 0.22, 0.26];
    const rimCol = isSolid ? [0.62, 0.52, 0.40] : [0.78, 0.80, 0.84];
    const spokeCol = isSolid ? [0.88, 0.40, 0.16] : [0.96, 0.74, 0.14];

    for (let i = 0; i < N; i++) {
      const a0 = (i / N) * Math.PI * 2;
      const a1 = ((i + 1) / N) * Math.PI * 2;
      const s0 = Math.sin(a0), c0 = Math.cos(a0);
      const s1 = Math.sin(a1), c1 = Math.cos(a1);

      const cL0 = wheelPt(-crownW, s0 * radius, c0 * radius);
      const cL1 = wheelPt(-crownW, s1 * radius, c1 * radius);
      const cR0 = wheelPt(crownW, s0 * radius, c0 * radius);
      const cR1 = wheelPt(crownW, s1 * radius, c1 * radius);

      const sL0 = wheelPt(-hw, s0 * shoulderR, c0 * shoulderR);
      const sL1 = wheelPt(-hw, s1 * shoulderR, c1 * shoulderR);
      const sR0 = wheelPt(hw, s0 * shoulderR, c0 * shoulderR);
      const sR1 = wheelPt(hw, s1 * shoulderR, c1 * shoulderR);

      const col = (i % 2 === 0) ? treadA : treadB;
      mb.quad(cL0, cR0, cR1, cL1, col);
      mb.quad(sL0, cL0, cL1, sL1, shoulderCol);
      mb.quad(cR0, sR0, sR1, cR1, shoulderCol);

      const sideCol = (i % 5 === 0) ? spokeCol : ((i % 2 === 0) ? rimCol : treadA);
      mb.tri(hubL, sL1, sL0, sideCol);
      mb.tri(hubR, sR0, sR1, sideCol);
    }
  }

  emitTrackBelt(mb, hubs, beltOffset, xformPt, rotVec, scale) {
    const hw = Math.max(...hubs.map((h) => h.width)) * 0.56;
    const beltCol = [0.20, 0.22, 0.25];
    const cleatCol = [0.85, 0.58, 0.14];

    for (let i = 0; i < hubs.length; i++) {
      const a = hubs[i];
      const b = hubs[(i + 1) % hubs.length];
      const isBottom = i < hubs.length - 1;
      const signY = isBottom ? -1 : 1;

      const paL = xformPt([a.hubLocal[0] - hw, a.hubLocal[1] + signY * a.radius, a.hubLocal[2]]);
      const paR = xformPt([a.hubLocal[0] + hw, a.hubLocal[1] + signY * a.radius, a.hubLocal[2]]);
      const pbL = xformPt([b.hubLocal[0] - hw, b.hubLocal[1] + signY * b.radius, b.hubLocal[2]]);
      const pbR = xformPt([b.hubLocal[0] + hw, b.hubLocal[1] + signY * b.radius, b.hubLocal[2]]);
      mb.quad(paL, paR, pbR, pbL, beltCol);

      const spanDz = b.hubLocal[2] - a.hubLocal[2];
      const spanDy = (b.hubLocal[1] + signY * b.radius) - (a.hubLocal[1] + signY * a.radius);
      const spanLen = Math.hypot(spanDz, spanDy) || 1;
      const cleatStep = 0.32;
      const count = Math.max(2, Math.floor(spanLen / cleatStep));
      const shift = ((beltOffset * (isBottom ? 1 : -1)) % cleatStep + cleatStep) % cleatStep;
      for (let k = 0; k < count; k++) {
        const u = (k * cleatStep + shift) / spanLen;
        if (u > 1.0) continue;
        const cx = a.hubLocal[0] * (1 - u) + b.hubLocal[0] * u;
        const cy = (a.hubLocal[1] + signY * (a.radius + 0.025)) * (1 - u)
                 + (b.hubLocal[1] + signY * (b.radius + 0.025)) * u;
        const cz = a.hubLocal[2] * (1 - u) + b.hubLocal[2] * u;
        mb.orientedBox(
          xformPt([cx, cy, cz]),
          rotVec([hw * scale, 0, 0]),
          rotVec([0, 0.025 * scale, 0]),
          rotVec([0, 0, 0.045 * scale]),
          cleatCol
        );
      }
    }

    const first = hubs[0];
    const last = hubs[hubs.length - 1];
    for (const [endHub, dirSign] of [[first, -1], [last, 1]]) {
      const segs = 6;
      for (let s = 0; s < segs; s++) {
        const a0 = -Math.PI * 0.5 + (s / segs) * Math.PI;
        const a1 = -Math.PI * 0.5 + ((s + 1) / segs) * Math.PI;
        const r = endHub.radius + 0.02;
        const p0L = xformPt([endHub.hubLocal[0] - hw, endHub.hubLocal[1] + Math.sin(a0) * r, endHub.hubLocal[2] + dirSign * Math.cos(a0) * r]);
        const p0R = xformPt([endHub.hubLocal[0] + hw, endHub.hubLocal[1] + Math.sin(a0) * r, endHub.hubLocal[2] + dirSign * Math.cos(a0) * r]);
        const p1L = xformPt([endHub.hubLocal[0] - hw, endHub.hubLocal[1] + Math.sin(a1) * r, endHub.hubLocal[2] + dirSign * Math.cos(a1) * r]);
        const p1R = xformPt([endHub.hubLocal[0] + hw, endHub.hubLocal[1] + Math.sin(a1) * r, endHub.hubLocal[2] + dirSign * Math.cos(a1) * r]);
        mb.quad(p0L, p0R, p1R, p1L, (s % 2 === 0) ? beltCol : cleatCol);
      }
    }
  }

  emitSealedCabFrame(mb, cabC, xformPt, rotVec, scale, steerNorm, visPct, hasRadarCam, snap) {
    const cageCol = [0.16, 0.19, 0.25];
    const trimCol = [0.85, 0.62, 0.12];
    const hx = 0.62, hy = 0.56, hz = 0.66;
    const corner = (sx, sy, sz) => xformPt([cabC[0] + sx * hx, cabC[1] + sy * hy, cabC[2] + sz * hz]);

    mb.orientedBox(xformPt([cabC[0], cabC[1] - hy, cabC[2]]), rotVec([hx, 0, 0]), rotVec([0, 0.04, 0]), rotVec([0, 0, hz]), [0.12, 0.14, 0.18]);
    mb.orientedBox(xformPt([cabC[0], cabC[1] + hy, cabC[2] + 0.08]), rotVec([hx, 0, 0]), rotVec([0, 0.035, 0]), rotVec([0, 0, hz * 0.88]), cageCol);
    mb.orientedBox(xformPt([cabC[0], cabC[1] - 0.26, cabC[2] - hz + 0.10]), rotVec([hx, 0, 0]), rotVec([0, 0.24, 0]), rotVec([0, 0, 0.11]), [0.18, 0.21, 0.28]);

    mb.strut(corner(-1, -1, -1), corner(-0.92, 1, -0.82), 0.042 * scale, cageCol);
    mb.strut(corner(1, -1, -1), corner(0.92, 1, -0.82), 0.042 * scale, cageCol);
    mb.strut(corner(-1, -1, 1), corner(-0.95, 1, 0.95), 0.045 * scale, cageCol);
    mb.strut(corner(1, -1, 1), corner(0.95, 1, 0.95), 0.045 * scale, cageCol);
    mb.strut(corner(-0.92, 1, -0.82), corner(0.92, 1, -0.82), 0.038 * scale, trimCol);

    // Physical 1st-Person Armor Blast Shutters when HeavyArmor / SheetSkin occludes cockpit sightlines!
    const plating = snap?.blueprint?.grid_spec?.plating;
    if (plating === 'heavy_armor' || visPct < 75.0) {
      const armorPlate = [0.22, 0.25, 0.30];
      // Upper & lower armored brow plates leaving a narrow armored tank vision slit!
      mb.orientedBox(xformPt([cabC[0], cabC[1] + 0.40, cabC[2] - hz + 0.04]), rotVec([hx * 0.96, 0, 0]), rotVec([0, 0.13, 0]), rotVec([0, 0, 0.025]), armorPlate);
      mb.orientedBox(xformPt([cabC[0], cabC[1] + 0.02, cabC[2] - hz + 0.04]), rotVec([hx * 0.96, 0, 0]), rotVec([0, 0.075, 0]), rotVec([0, 0, 0.025]), armorPlate);
      // Side window armor plates
      mb.orientedBox(xformPt([cabC[0] - hx + 0.02, cabC[1] + 0.18, cabC[2] - 0.10]), rotVec([0.025, 0, 0]), rotVec([0, 0.28, 0]), rotVec([0, 0, 0.42]), armorPlate);
      mb.orientedBox(xformPt([cabC[0] + hx - 0.02, cabC[1] + 0.18, cabC[2] - 0.10]), rotVec([0.025, 0, 0]), rotVec([0, 0.28, 0]), rotVec([0, 0, 0.42]), armorPlate);
    }

    // Mounted Radar/Thermal Camera Pod feeds a live self-illuminated green tactical HUD screen above the yoke!
    if (hasRadarCam) {
      const pwr = Math.max(0.4, snap?.summary?.power_efficiency ?? 1.0);
      const monC = [cabC[0], cabC[1] + 0.06, cabC[2] - 0.50];
      mb.orientedBox(xformPt(monC), rotVec([0.15, 0, 0]), rotVec([0, 0.09, 0]), rotVec([0, 0, 0.02]), [0.10, 0.15, 0.14]);
      const rollRad = ((snap?.roll_deg || 0) * Math.PI) / 180;
      const hDx = Math.cos(-rollRad) * 0.11, hDy = Math.sin(-rollRad) * 0.05;
      mb.strut(
        xformPt([monC[0] - hDx, monC[1] - hDy, monC[2] + 0.025]),
        xformPt([monC[0] + hDx, monC[1] + hDy, monC[2] + 0.025]),
        0.008,
        [0.18, 1.25 * pwr, 0.55]
      );
      mb.strut(
        xformPt([monC[0], monC[1] - 0.06, monC[2] + 0.025]),
        xformPt([monC[0], monC[1] + 0.06, monC[2] + 0.025]),
        0.005,
        [0.15, 0.95 * pwr, 0.42]
      );
    }

    const yokeHub = [cabC[0], cabC[1] - 0.06, cabC[2] - 0.44];
    const ang = -steerNorm * 0.85;
    const ca = Math.cos(ang), sa = Math.sin(ang);
    const gripL = xformPt([yokeHub[0] - 0.16 * ca, yokeHub[1] - 0.16 * sa, yokeHub[2]]);
    const gripR = xformPt([yokeHub[0] + 0.16 * ca, yokeHub[1] + 0.16 * sa, yokeHub[2]]);
    mb.strut(xformPt([yokeHub[0], yokeHub[1] - 0.14, yokeHub[2] - 0.14]), xformPt(yokeHub), 0.022, cageCol);
    mb.strut(gripL, gripR, 0.018, trimCol);
    mb.strut(gripL, xformPt([yokeHub[0] - 0.16 * ca + 0.06 * sa, yokeHub[1] - 0.16 * sa - 0.06 * ca, yokeHub[2]]), 0.022, [0.92, 0.28, 0.14]);
    mb.strut(gripR, xformPt([yokeHub[0] + 0.16 * ca + 0.06 * sa, yokeHub[1] + 0.16 * sa - 0.06 * ca, yokeHub[2]]), 0.022, [0.92, 0.28, 0.14]);
  }

  emitCrewFigure(mb, worldBase, rotVec, scale, stridePhase, knockedDown) {
    const suitCol = knockedDown ? [0.72, 0.26, 0.16] : [0.94, 0.72, 0.12];
    const darkGear = [0.18, 0.20, 0.25];
    const visorGlow = knockedDown ? [1.20, 0.22, 0.20] : [0.18, 1.18, 1.24];
    const up = knockedDown ? [1, 0.25, 0] : [0, 1, 0];
    const p = (dx, dy, dz) => [
      worldBase[0] + (knockedDown ? dy : dx) * scale,
      worldBase[1] + (knockedDown ? Math.abs(dx) * 0.3 : dy) * scale,
      worldBase[2] + dz * scale,
    ];
    const swing = Math.sin(stridePhase) * 0.14;
    // Legs
    mb.strut(p(-0.09, -0.22, swing), p(-0.08, 0.04, 0), 0.045 * scale, darkGear);
    mb.strut(p(0.09, -0.22, -swing), p(0.08, 0.04, 0), 0.045 * scale, darkGear);
    // Hazard-suit torso & oxygen pack
    mb.orientedBox(p(0, 0.18, 0), [0.13 * scale * up[1] + 0.04, 0.04, 0], [0, 0.16 * scale, 0], [0, 0, 0.09 * scale], suitCol);
    mb.orientedBox(p(0, 0.20, 0.10), [0.08 * scale, 0, 0], [0, 0.11 * scale, 0], [0, 0, 0.05 * scale], darkGear);
    // Helmet + self-illuminated Biostasis visor
    mb.orientedBox(p(0, 0.40, 0), [0.095 * scale, 0, 0], [0, 0.095 * scale, 0], [0, 0, 0.095 * scale], suitCol);
    mb.orientedBox(p(0, 0.41, -0.09), [0.075 * scale, 0, 0], [0, 0.045 * scale, 0], [0, 0, 0.02 * scale], visorGlow);
  }

  emitSalvageField(mb, snap, uiState) {
    const salv = snap.salvage;
    if (!salv || snap.circuit?.active) return;

    // 1. Service Bay Extraction Zone Corner Chevrons (in Drive mode so you see where to deliver Salvage!)
    if (uiState.mode === 'drive') {
      const bayGlow = [0.18, 1.14, 0.54];
      for (const sx of [-5.2, 5.2]) {
        for (const sz of [-5.2, 5.2]) {
          const ix = sx > 0 ? -1.1 : 1.1;
          const iz = sz > 0 ? -1.1 : 1.1;
          mb.strut([sx, 0.04, sz], [sx + ix, 0.04, sz], 0.045, bayGlow);
          mb.strut([sx, 0.04, sz], [sx, 0.04, sz + iz], 0.045, bayGlow);
        }
      }
    }

    // 2. Loose Junk Scrap Clusters ("Bits" / Pennies)
    for (const jc of salv.junk_clusters || []) {
      if (jc.collected) continue;
      const [jx, jy, jz] = jc.pos;
      const bob = Math.sin((snap.tick || 0) * 0.06 + jc.id) * 0.04;
      mb.orientedBox([jx, jy + bob, jz], [0.22, 0, 0.06], [0, 0.14, 0], [-0.06, 0, 0.20], [0.85, 0.56, 0.18]);
      mb.orientedBox([jx + 0.16, jy - 0.04, jz - 0.12], [0.14, 0, 0], [0, 0.09, 0], [0, 0, 0.16], [0.52, 0.56, 0.64]);
      mb.strut([jx - 0.24, jy - 0.05, jz + 0.15], [jx + 0.22, jy + 0.16, jz - 0.14], 0.035, [1.10, 0.84, 0.22]);
    }

    // 3. Physical Fragile Salvage Pods ("Bytes" / Pre-Collapse Tech Modules)
    const aimedId = salv.winch?.aim_target_id;
    const inRange = salv.winch?.aim_in_range;
    for (const p of salv.pods || []) {
      if (p.state !== 'in_field') continue;
      const [px, py, pz] = p.pos;
      const [hx, hy, hz] = p.half_extents;
      const cy = Math.cos(p.yaw_rad || 0), sy = Math.sin(p.yaw_rad || 0);
      const ax = [cy * hx, 0, -sy * hx];
      const ay = [0, hy, 0];
      const az = [sy * hz, 0, cy * hz];

      const integ = p.integrity_pct ?? 100;
      const integCol = integ > 68
        ? [0.16, 1.15, 0.62]
        : (integ > 34 ? [1.18, 0.78, 0.16] : [1.28, 0.20, 0.18]);
      const casingCol = p.mass_kg > 650
        ? [0.24, 0.20, 0.34]
        : (p.mass_kg > 350 ? [0.20, 0.29, 0.36] : [0.25, 0.33, 0.28]);

      mb.orientedBox(p.pos, ax, ay, az, casingCol);
      // Armored rib cage & glowing pre-collapse Byte core beacon on top!
      mb.wireBox(p.pos, [ax[0] * 1.03, 0, ax[2] * 1.03], [0, hy * 1.03, 0], [az[0] * 1.03, 0, az[2] * 1.03], 0.026, [0.46, 0.50, 0.58]);
      mb.orientedBox([px, py + hy + 0.10, pz], [0.16, 0, 0], [0, 0.10, 0], [0, 0, 0.16], integCol);

      // 3D Floating Magnetic Target Lock Brackets around aimed Salvage Pod!
      if (uiState.mode === 'drive' && aimedId === p.id) {
        const ringCol = inRange ? [0.20, 1.28, 0.72] : [1.20, 0.86, 0.18];
        const rr = Math.max(hx, hz) + 0.35;
        const segs = 8;
        for (let i = 0; i < segs; i += 2) {
          const a0 = (i / segs) * Math.PI * 2 + (snap.tick || 0) * 0.03;
          const a1 = ((i + 1) / segs) * Math.PI * 2 + (snap.tick || 0) * 0.03;
          mb.strut(
            [px + Math.cos(a0) * rr, py - hy + 0.06, pz + Math.sin(a0) * rr],
            [px + Math.cos(a1) * rr, py - hy + 0.06, pz + Math.sin(a1) * rr],
            0.032,
            ringCol
          );
        }
      }
    }

    // 4. Patrolling Scrap-Rammer Sentry Drones + Dynamic Stealth Detection Perimeter Ring!
    for (const d of salv.drones || []) {
      const [dx, dy, dz] = d.pos;
      const cy = Math.cos(d.yaw_rad || 0), sy = Math.sin(d.yaw_rad || 0);
      const rx = [cy, 0, -sy];
      const fz = [sy, 0, cy];

      if (d.status === 'wrecked') {
        mb.orientedBox([dx, dy - 0.12, dz], [rx[0] * 0.55, 0, rx[2] * 0.55], [0, 0.22, 0], [fz[0] * 0.65, 0, fz[2] * 0.65], [0.22, 0.20, 0.20]);
        continue;
      }

      const isAlert = d.status === 'alert_pursuit';
      const isStun = d.status === 'stunned';
      const hullCol = isAlert ? [0.58, 0.16, 0.16] : [0.34, 0.30, 0.26];
      const eyeGlow = isAlert
        ? [1.35, 0.16, 0.16]
        : (isStun ? [0.25, 0.85, 1.25] : [1.15, 0.72, 0.14]);

      // Wedge rammer chassis + front spiked plow + glowing optic sensor
      mb.orientedShape(
        [dx, dy, dz],
        [rx[0] * 0.62, 0, rx[2] * 0.62],
        [0, 0.32, 0],
        [fz[0] * 0.78, 0, fz[2] * 0.78],
        'wedge_front',
        hullCol,
        1
      );
      mb.orientedBox(
        [dx - fz[0] * 0.45, dy + 0.26, dz - fz[2] * 0.45],
        [rx[0] * 0.26, 0, rx[2] * 0.26],
        [0, 0.10, 0],
        [fz[0] * 0.14, 0, fz[2] * 0.14],
        eyeGlow
      );

      // Subtle dashed ground Stealth Detection Ring (visually shrinks to 8.5m in Lights-Off Pitch Night!)
      const detR = d.detect_radius_m || salv.stealth_radius_m || 18.5;
      const ringSegs = 16;
      const perimCol = isAlert ? [1.20, 0.18, 0.18] : [0.55, 0.38, 0.14];
      for (let i = 0; i < ringSegs; i += 2) {
        const a0 = (i / ringSegs) * Math.PI * 2;
        const a1 = ((i + 0.7) / ringSegs) * Math.PI * 2;
        mb.strut(
          [dx + Math.cos(a0) * detR, dy - 0.34, dz + Math.sin(a0) * detR],
          [dx + Math.cos(a1) * detR, dy - 0.34, dz + Math.sin(a1) * detR],
          0.025,
          perimCol
        );
      }
    }

    // 5. Dismounted Deckhand Crewman Runner
    const crew = salv.crew;
    if (crew && crew.status !== 'no_berth' && crew.status !== 'aboard') {
      const stride = crew.status === 'sprinting_out' || crew.status === 'returning'
        ? (snap.tick || 0) * 0.32
        : 0;
      this.emitCrewFigure(
        mb,
        [crew.pos[0], crew.pos[1] - 0.18, crew.pos[2]],
        (v) => v,
        1.0,
        stride,
        crew.status === 'knocked_down'
      );
      if (crew.status === 'rigging_salvage') {
        // Welding / mag-rigging spark pulse!
        const sp = 0.06 + ((snap.tick || 0) % 4) * 0.02;
        mb.orientedBox(
          [crew.pos[0], crew.pos[1] + 0.25, crew.pos[2]],
          [sp, 0, 0],
          [0, sp, 0],
          [0, 0, sp],
          [0.35, 1.30, 1.25]
        );
      }
    }

    // 6. Active Physical Winch Cable / Magnetic Harpoon Beam!
    const w = salv.winch;
    if (w && w.target_world) {
      const a = w.winch_world;
      const b = w.target_world;
      if (w.phase && typeof w.phase === 'object' && w.phase.latching) {
        const prog = Math.max(0.08, Math.min(1.0, w.phase.latching.progress || 0));
        const tip = [
          a[0] + (b[0] - a[0]) * prog,
          a[1] + (b[1] - a[1]) * prog,
          a[2] + (b[2] - a[2]) * prog,
        ];
        mb.strut(a, tip, 0.026, [0.22, 1.25, 1.20]);
        mb.orientedBox(tip, [0.07, 0, 0], [0, 0.07, 0], [0, 0, 0.07], [1.25, 0.95, 0.20]);
      } else if (w.phase && typeof w.phase === 'object' && w.phase.tethered) {
        const loadRatio = (w.tension_kn || 0) / Math.max(1, w.break_load_kn || 16);
        const cableCol = loadRatio > 0.82
          ? [1.30, 0.22, 0.16]
          : (loadRatio > 0.45 ? [1.15, 0.84, 0.18] : [0.72, 0.78, 0.86]);
        mb.strut(a, b, 0.028 + Math.min(0.015, loadRatio * 0.015), cableCol);
      }
    }
  }

  emitCockpitInterior(mb, snap, xformPt, rotVec, uiState) {
    const cabC = snap.cab_center_local;
    const slotOffsets = [
      [-0.50, 0.02, -0.08],
      [-0.36, -0.06, -0.48],
      [0.0, -0.18, -0.40],
      [0.36, -0.06, -0.48],
      [0.0, 0.42, -0.36],
    ];
    const slots = snap.blueprint.cockpit?.slots || ['biostasis_pod', 'radar_hex', 'workbench', 'panic_box', 'empty'];

    for (let i = 0; i < 5; i++) {
      const off = slotOffsets[i];
      const anchorLocal = [cabC[0] + off[0], cabC[1] + off[1], cabC[2] + off[2]];
      const mod = slots[i];
      mb.orientedBox(xformPt(anchorLocal), rotVec([0.09, 0, 0]), rotVec([0, 0.015, 0]), rotVec([0, 0, 0.07]), [0.26, 0.30, 0.38]);

      if (mod === 'biostasis_pod') {
        const danger = snap.rolled_over || snap.impact_g > 2.5 || snap.broken_struts > 0;
        const fluidCol = (snap.rolled_over || snap.broken_struts > 0)
          ? [1.15, 0.20, 0.22]
          : (danger ? [1.15, 0.58, 0.12] : [0.14, 1.08, 1.14]);
        mb.orientedBox(xformPt([anchorLocal[0], anchorLocal[1] + 0.11, anchorLocal[2]]), rotVec([0.065, 0, 0]), rotVec([0, 0.11, 0]), rotVec([0, 0, 0.065]), fluidCol);
        for (let b = 0; b < 3; b++) {
          const bt = ((snap.tick * 0.012 + b * 0.33) % 1.0) * 0.18 - 0.07;
          const bp = xformPt([anchorLocal[0] + (b - 1) * 0.02, anchorLocal[1] + 0.11 + bt, anchorLocal[2]]);
          mb.orientedBox(bp, rotVec([0.016, 0, 0]), rotVec([0, 0.016, 0]), rotVec([0, 0, 0.016]), [1.10, 1.15, 1.15]);
        }
      } else if (mod === 'radar_hex') {
        const crtCenter = [anchorLocal[0], anchorLocal[1] + 0.08, anchorLocal[2]];
        mb.orientedBox(xformPt(crtCenter), rotVec([0.11, 0, 0]), rotVec([0, 0.085, 0]), rotVec([0, 0, 0.03]), [0.09, 0.14, 0.12]);
        const r = snap.summary.radar;
        const vals = [r.punch, r.climb, r.nimble, r.planted, r.clearance, r.heft];
        for (let a = 0; a < 6; a++) {
          const a0 = (a / 6) * Math.PI * 2 - Math.PI * 0.5;
          const a1 = ((a + 1) / 6) * Math.PI * 2 - Math.PI * 0.5;
          const s0 = 0.068 * vals[a], s1 = 0.068 * vals[(a + 1) % 6];
          const pC = xformPt([crtCenter[0], crtCenter[1], crtCenter[2] + 0.033]);
          const p0 = xformPt([crtCenter[0] + Math.cos(a0) * s0, crtCenter[1] - Math.sin(a0) * s0, crtCenter[2] + 0.033]);
          const p1 = xformPt([crtCenter[0] + Math.cos(a1) * s1, crtCenter[1] - Math.sin(a1) * s1, crtCenter[2] + 0.033]);
          mb.tri(pC, p0, p1, [1.12, 0.88, 0.18]);
        }
      } else if (mod === 'panic_box') {
        mb.orientedBox(xformPt([anchorLocal[0], anchorLocal[1] + 0.055, anchorLocal[2]]), rotVec([0.08, 0, 0]), rotVec([0, 0.055, 0]), rotVec([0, 0, 0.06]), [0.24, 0.14, 0.14]);
        mb.strut(xformPt([anchorLocal[0], anchorLocal[1] + 0.06, anchorLocal[2] + 0.04]), xformPt([anchorLocal[0], anchorLocal[1] + 0.12, anchorLocal[2] + 0.09]), 0.015, [1.10, 0.22, 0.18]);
      } else if (mod === 'workbench') {
        const trayPos = [anchorLocal[0], anchorLocal[1] + 0.03, anchorLocal[2]];
        mb.orientedBox(xformPt(trayPos), rotVec([0.16, 0, 0]), rotVec([0, 0.012, 0]), rotVec([0, 0, 0.14]), [0.12, 0.25, 0.32]);
        const miniScale = 0.055;
        const miniXform = (pt) => xformPt([
          trayPos[0] + pt[0] * miniScale,
          trayPos[1] + 0.045 + pt[1] * miniScale,
          trayPos[2] + pt[2] * miniScale,
        ]);
        const miniRot = (v) => rotVec([v[0], v[1], v[2]]);
        this.emitVehicle(mb, snap, miniXform, miniRot, miniScale, false, false, uiState);
      }
    }
  }

  renderView(viewProj, camPos, viewport) {
    const gl = this.gl;
    if (viewport) gl.viewport(viewport.x, viewport.y, viewport.width, viewport.height);
    gl.useProgram(this.prog);
    gl.uniformMatrix4fv(this.uViewProj, false, viewProj);
    gl.uniform3fv(this.uCamPos, camPos);
    gl.uniform1f(this.uNightMode, this.nightMode);
    gl.uniform1i(this.uSpotCount, this.spotCount);
    if (this.spotCount > 0) {
      gl.uniform4fv(this.uSpotPos, this.spotPosBuf);
      gl.uniform4fv(this.uSpotDir, this.spotDirBuf);
    }
    gl.uniform3fv(this.uCabGlowPos, this.cabGlowPos);

    gl.bindVertexArray(this.staticVao);
    gl.drawArrays(gl.TRIANGLES, 0, this.staticCount);

    gl.bindVertexArray(this.dynVao);
    gl.drawArrays(gl.TRIANGLES, 0, this.dynCount);
    gl.bindVertexArray(null);
  }
}

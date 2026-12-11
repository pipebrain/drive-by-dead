// Zero-texture flat-shaded low-poly WebGL2 + WebXR renderer with 3D cambered tires,
// suspension linkages (Coilover / Trailing-Arm / Solid Live-Axle + ARB), and live 3D Beam Stress Heat-Glow.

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
out vec4 outColor;

void main() {
  vec3 dx = dFdx(vWorldPos);
  vec3 dy = dFdy(vWorldPos);
  vec3 n = normalize(cross(dx, dy));
  if (!gl_FrontFacing) n = -n;

  vec3 sunDir = normalize(vec3(0.48, 0.80, 0.36));
  float ndl = max(dot(n, sunDir), 0.0);
  float hemi = 0.5 + 0.5 * n.y;
  float shade = 0.34 + 0.22 * hemi + 0.52 * ndl;

  if (ndl < 0.18) {
    vec2 cell = mod(gl_FragCoord.xy, 6.0) - vec2(3.0);
    if (length(cell) < 1.35) {
      shade *= 0.80;
    }
  }

  vec3 lit = vColor * shade;
  float dist = length(vWorldPos - uCamPos);
  float fog = clamp((dist - 52.0) / 85.0, 0.0, 0.72);
  vec3 skyCol = vec3(0.11, 0.13, 0.18);
  outColor = vec4(mix(lit, skyCol, fog), 1.0);
}
`;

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
    return [0.54 + 0.38 * t, 0.57 + 0.22 * t, 0.63 - 0.45 * t]; // steel -> warm gold
  }
  if (r < 0.72) {
    const t = (r - 0.35) / 0.37;
    return [0.92 + 0.06 * t, 0.79 - 0.38 * t, 0.18 - 0.10 * t]; // gold -> furnace orange
  }
  const t = Math.min(1.0, (r - 0.72) / 0.28);
  return [0.98, 0.41 - 0.28 * t, 0.08 + 0.10 * t]; // orange -> red-hot weld!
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

    this.staticVao = gl.createVertexArray();
    this.staticVbo = gl.createBuffer();
    this.staticCount = 0;

    this.dynVao = gl.createVertexArray();
    this.dynVbo = gl.createBuffer();
    this.dynBuilder = new MeshBuilder(98304);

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

    // Subtle bolted floor anchor plates stay embedded in the concrete pad so when you rip out
    // a 4.2m steel post, you can see its sheared anchor pad left behind on the bay floor!
    const anchorPlate = [0.30, 0.32, 0.37];
    for (const sx of [-5.6, 5.6]) {
      for (const sz of [-5.2, 5.2]) {
        mb.orientedBox([sx, 0.018, sz], [0.32, 0, 0], [0, 0.018, 0], [0, 0, 0.32], anchorPlate);
      }
    }

    // 3D Standardized Proving-Ground Circuit Checkpoint Arches (wide shoulder pillars + numbered pip beacons, zero textures!)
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

        // Procedural station-number beacon pips (1..5 glowing gold cubes on top of the gantry!)
        if (g.station_num >= 1 && g.station_num <= 5) {
          const n = g.station_num;
          for (let k = 0; k < n; k++) {
            const off = (k - (n - 1) * 0.5) * 0.85;
            const px = gx + rx[0] * off;
            const pz = gz + rx[2] * off;
            mb.orientedBox([px, gy + 5.12, pz], [0.22, 0, 0], [0, 0.22, 0], [0, 0, 0.22], [0.98, 0.82, 0.15]);
          }
        } else if (g.station_num === 6) {
          // Checkered finish header blocks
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

    const inBuild = uiState.mode === 'build';
    const insideCab = uiState.insideCab;

    if (inBuild) {
      const lineCol = [0.28, 0.33, 0.42];
      for (let g = -3.0; g <= 3.001; g += 0.5) {
        mb.strut([g, 0.015, -3.5], [g, 0.015, 3.5], 0.009, lineCol);
        mb.strut([-3.5, 0.015, g], [3.5, 0.015, g], 0.009, lineCol);
      }
      if (snap.blueprint.symmetry_x) {
        mb.strut([0, 0.022, -3.8], [0, 0.022, 3.8], 0.016, [0.95, 0.78, 0.15]);
      }
    }

    // Destructible Rapier3D 4-Post Service Bay Gantry & Smashable Proving-Yard Bollards
    this.emitWorldProps(mb, snap);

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

  emitWorldProps(mb, snap) {
    if (!snap.props || snap.props.length === 0) return;

    const rust = [0.58, 0.27, 0.14];
    const shearedRust = [0.70, 0.31, 0.15];
    const darkIron = [0.22, 0.24, 0.28];
    const hazard = [0.92, 0.72, 0.10];
    const stripeDark = [0.15, 0.16, 0.19];
    const whiteSteel = [0.85, 0.88, 0.92];
    const shearedTip = [0.92, 0.24, 0.16];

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
        // Base & cap steel flange collars (glow red-orange at sheared bolt face when ripped free!)
        const flangeCol = p.broken ? shearedTip : darkIron;
        mb.orientedBox(
          xform(0, -hy + 0.045, 0),
          rot([hx * 1.24, 0, 0]),
          rot([0, 0.045, 0]),
          rot([0, 0, hz * 1.24]),
          flangeCol
        );
        mb.orientedBox(
          xform(0, hy - 0.045, 0),
          rot([hx * 1.20, 0, 0]),
          rot([0, 0.045, 0]),
          rot([0, 0, hz * 1.20]),
          darkIron
        );
      } else if (p.kind === 'hazard_beam') {
        mb.orientedBox(p.pos, ax, ay, az, hazard);
        // Procedural flat-shaded black hazard bands along the 11.6m front lintel (zero textures!)
        for (let s = -4; s <= 4; s += 2) {
          mb.orientedBox(
            xform(s * 1.12, 0, 0),
            rot([0.42, 0, 0]),
            rot([0, hy * 1.04, 0]),
            rot([0, 0, hz * 1.04]),
            stripeDark
          );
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
        // High-visibility safety-orange ISO Moose-Test cone + white reflective collar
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
        // Bollards (white steel or hazard gold with dark reflector band near top)
        const baseCol = p.kind === 'hazard_bollard' ? hazard : whiteSteel;
        mb.orientedBox(p.pos, ax, ay, az, baseCol);
        mb.orientedBox(
          xform(0, hy * 0.58, 0),
          rot([hx * 1.06, 0, 0]),
          rot([0, 0.08, 0]),
          rot([0, 0, hz * 1.06]),
          stripeDark
        );
      }
    }
  }

  emitVehicle(mb, snap, xformPt, rotVec, scale, hideExteriorCab, showHandles, uiState) {
    const bp = snap.blueprint;
    // Use LIVE 3D deformed node coordinates (rest + plastic bend + elastic bounce!)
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

    // 1. Frame Struts with Live Fiber-Stress Heat-Glow & Broken Weld Stubs!
    for (const s of bp.struts) {
      const pa = nodeMap.get(s.a), pb = nodeMap.get(s.b);
      if (!pa || !pb) continue;
      const st = strutTelemMap.get(s.id);
      if (st && st.broken) {
        // Render snapped weld: two short jagged stubs with glowing red fractured tips!
        const stubA = [pa[0] + (pb[0] - pa[0]) * 0.28, pa[1] + (pb[1] - pa[1]) * 0.28 - 0.04, pa[2] + (pb[2] - pa[2]) * 0.28];
        const stubB = [pb[0] + (pa[0] - pb[0]) * 0.28, pb[1] + (pa[1] - pb[1]) * 0.28 - 0.04, pb[2] + (pa[2] - pb[2]) * 0.28];
        mb.strut(xformPt(pa), xformPt(stubA), 0.050 * scale, [0.88, 0.18, 0.16]);
        mb.strut(xformPt(pb), xformPt(stubB), 0.050 * scale, [0.88, 0.18, 0.16]);
      } else {
        const col = st ? stressToColor(st.stress_ratio) : [0.54, 0.57, 0.63];
        mb.strut(xformPt(pa), xformPt(pb), 0.052 * scale, col);
      }
    }

    if (showHandles && uiState.previewExtrude) {
      const { fromPos, toPos } = uiState.previewExtrude;
      mb.strut(xformPt(fromPos), xformPt(toPos), 0.045 * scale, [0.98, 0.80, 0.15]);
    }

    if (showHandles) {
      for (const n of bp.nodes) {
        const pos = nodeMap.get(n.id) || n.pos;
        const conn = connectedMap.get(n.id) !== false;
        const isSel = uiState.selectedNodeId === n.id || uiState.hoverNodeId === n.id;
        const col = !conn ? [0.85, 0.20, 0.20] : (isSel ? [0.15, 0.92, 0.98] : [0.95, 0.76, 0.12]);
        const r = (isSel ? 0.095 : 0.072) * scale;
        mb.orientedBox(xformPt(pos), rotVec([r, 0, 0]), rotVec([0, r, 0]), rotVec([0, 0, r]), col);
      }
    }

    // 2. Mounted Organs (Cab, Motors, 200kg Slabs) riding on deformed frame nodes!
    const motorPosMap = new Map();
    for (const m of bp.mounts) {
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      if (m.kind === 'cab') {
        const cabCenter = snap.cab_center_local;
        if (hideExteriorCab) {
          this.emitSealedCabFrame(mb, cabCenter, xformPt, rotVec, scale, uiState.steerVisual || 0);
        } else {
          const wc = xformPt(cabCenter);
          mb.orientedBox(wc, rotVec([0.62 * scale, 0, 0]), rotVec([0, 0.56 * scale, 0]), rotVec([0, 0, 0.66 * scale]), [0.16, 0.42, 0.78]);
          const visor = xformPt([cabCenter[0], cabCenter[1] + 0.16, cabCenter[2] - 0.52]);
          mb.orientedBox(visor, rotVec([0.48 * scale, 0, 0]), rotVec([0, 0.20 * scale, 0]), rotVec([0, 0, 0.17 * scale]), [0.98, 0.82, 0.18]);
          const tank = xformPt([cabCenter[0], cabCenter[1] + 0.05, cabCenter[2] + 0.68]);
          mb.orientedBox(tank, rotVec([0.28 * scale, 0, 0]), rotVec([0, 0.42 * scale, 0]), rotVec([0, 0, 0.14 * scale]), [0.12, 0.82, 0.86]);
        }
      } else if (m.kind === 'motor') {
        const lp = [np[0], np[1] + 0.24, np[2]];
        motorPosMap.set(m.id, lp);
        const isPending = uiState.pendingMotorId === m.id;
        const col = isPending ? [0.35, 1.0, 0.65] : [0.16, 0.72, 0.34];
        mb.orientedBox(xformPt(lp), rotVec([0.32 * scale, 0, 0]), rotVec([0, 0.27 * scale, 0]), rotVec([0, 0, 0.37 * scale]), col);
        mb.strut(xformPt([lp[0] - 0.18, lp[1] + 0.15, lp[2]]), xformPt([lp[0] - 0.28, lp[1] + 0.52, lp[2] + 0.10]), 0.045 * scale, [0.85, 0.48, 0.16]);
        mb.strut(xformPt([lp[0] + 0.18, lp[1] + 0.15, lp[2]]), xformPt([lp[0] + 0.28, lp[1] + 0.52, lp[2] + 0.10]), 0.045 * scale, [0.85, 0.48, 0.16]);
      } else if (m.kind === 'weight') {
        const lp = [np[0], np[1] + 0.20, np[2]];
        mb.orientedBox(xformPt(lp), rotVec([0.30 * scale, 0, 0]), rotVec([0, 0.20 * scale, 0]), rotVec([0, 0, 0.30 * scale]), [0.94, 0.42, 0.10]);
      }
    }

    // 3. 3D Rounded-Shoulder Torus/Cylinder Wheels + 3 Distinct Suspension Linkages!
    const wheelTelemMap = new Map();
    for (const wt of snap.wheels) wheelTelemMap.set(wt.wheel_id, wt);
    const wheelHubLocalMap = new Map();
    const liveAxlePairs = [];

    for (const w of bp.wheels) {
      const np = nodeMap.get(w.node_id);
      if (!np) continue;
      const wt = wheelTelemMap.get(w.id);
      const radius = w.size === 'small' ? 0.28 : (w.size === 'monster' ? 0.70 : 0.42);
      const width = w.size === 'small' ? 0.22 : (w.size === 'monster' ? 0.54 : 0.32);
      const rest = w.size === 'small' ? 0.34 : (w.size === 'monster' ? 0.62 : 0.46);
      const comp = wt ? wt.compression_m : rest * 0.25;
      const squish = wt ? (wt.tire_squish_m || 0) : 0;
      const camberRad = wt ? ((wt.camber_deg || 0) * Math.PI) / 180 : 0;
      const steer = wt ? wt.steer_angle_rad : 0;
      const spin = wt ? wt.spin_angle_rad : 0;
      const susp = w.suspension || 'coilover';
      const tireKind = w.tire || 'pneumatic';

      const trailZ = susp === 'trailing_arm' ? (0.85 - Math.sqrt(Math.max(0.05, 0.85 * 0.85 - comp * comp))) : 0;
      const hubLocal = [np[0], np[1] - (rest - comp) + squish * 0.5, np[2] + trailZ];
      wheelHubLocalMap.set(w.id, { hubLocal, radius, width, nodePos: np, susp });

      // Render suspension linkage geometry according to `Coilover`, `TrailingArm`, or `LiveAxle`!
      if (susp === 'trailing_arm') {
        const pivot = [np[0], np[1] - 0.08, np[2] - 0.62];
        mb.strut(xformPt(pivot), xformPt(hubLocal), 0.036 * scale, [0.95, 0.50, 0.14]);
        mb.strut(xformPt(np), xformPt(hubLocal), 0.024 * scale, [0.96, 0.82, 0.16]);
      } else {
        const springCol = susp === 'live_axle' ? [0.92, 0.28, 0.28] : [0.22, 0.74, 0.96];
        const springSegs = 5;
        let prevS = xformPt(np);
        for (let i = 1; i <= springSegs; i++) {
          const t = i / springSegs;
          const zig = (i < springSegs) ? ((i % 2 === 0 ? 1 : -1) * 0.075) : 0;
          const pt = xformPt([np[0] + zig, np[1] + (hubLocal[1] - np[1]) * t, np[2]]);
          mb.strut(prevS, pt, 0.026 * scale, springCol);
          prevS = pt;
        }
        if (susp === 'live_axle' && np[0] < -0.1) {
          // Pair with right-side LiveAxle wheel for solid axle housing + red anti-roll bar!
          const partner = bp.wheels.find((ow) => {
            if (ow.id === w.id || ow.suspension !== 'live_axle') return false;
            const op = nodeMap.get(ow.node_id);
            return op && Math.abs(op[0] + np[0]) < 0.15 && Math.abs(op[2] - np[2]) < 0.15;
          });
          if (partner) liveAxlePairs.push([w.id, partner.id]);
        }
      }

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
        uiState.pendingWheelId === w.id
      );
    }

    // Solid Live-Axle Beams & Red Anti-Roll Torsion Bars spanning left-to-right!
    for (const [idL, idR] of liveAxlePairs) {
      const hL = wheelHubLocalMap.get(idL), hR = wheelHubLocalMap.get(idR);
      if (hL && hR) {
        mb.strut(xformPt(hL.hubLocal), xformPt(hR.hubLocal), 0.048 * scale, [0.36, 0.39, 0.45]);
        const arbL = [hL.nodePos[0] * 0.85, hL.nodePos[1] - 0.12, hL.nodePos[2] - 0.14];
        const arbR = [hR.nodePos[0] * 0.85, hR.nodePos[1] - 0.12, hR.nodePos[2] - 0.14];
        mb.strut(xformPt(arbL), xformPt(arbR), 0.024 * scale, [0.94, 0.22, 0.24]);
      }
    }

    // 4. Shared Track Belts (`n >= 2`)
    const trackTelemMap = new Map();
    for (const tt of snap.tracks) trackTelemMap.set(tt.track_id, tt);
    for (const tr of bp.tracks) {
      const hubs = tr.wheel_ids.map((id) => wheelHubLocalMap.get(id)).filter(Boolean);
      if (hubs.length >= 2) {
        const tt = trackTelemMap.get(tr.id);
        this.emitTrackBelt(mb, hubs, tt ? tt.belt_offset_m : 0, xformPt, rotVec, scale);
      }
    }

    // 5. Visible Drive Chains & Steer Rods
    const phase = (snap.tick * 0.04) % 1.0;
    for (const c of bp.chains) {
      const mp = motorPosMap.get(c.motor_id);
      const wh = wheelHubLocalMap.get(c.wheel_id);
      if (!mp || !wh) continue;
      const a = xformPt(mp), b = xformPt(wh.hubLocal);
      mb.strut(a, b, 0.024 * scale, [0.14, 0.84, 0.40]);
      for (let k = 0; k < 3; k++) {
        const t = (phase + k / 3) % 1.0;
        const p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
        const r = 0.042 * scale;
        mb.orientedBox(p, [r, 0, 0], [0, r, 0], [0, 0, r], [0.65, 1.0, 0.72]);
      }
    }

    const helmStub = [snap.cab_center_local[0], snap.cab_center_local[1] - 0.42, snap.cab_center_local[2] - 0.35];
    for (const sr of bp.steer_rods) {
      if (bp.tracks.some((t) => t.wheel_ids.includes(sr.wheel_id))) continue;
      const wh = wheelHubLocalMap.get(sr.wheel_id);
      if (!wh) continue;
      const col = sr.inverted ? [0.20, 0.90, 0.95] : [0.96, 0.78, 0.16];
      mb.strut(xformPt(helmStub), xformPt(wh.hubLocal), 0.022 * scale, col);
    }

    if (showHandles || scale < 0.5) {
      const comWorld = xformPt(snap.com_local);
      const tipWorld = [comWorld[0], comWorld[1] - 0.85 * scale, comWorld[2]];
      const safe = snap.summary.static_tip_angle_deg >= 25;
      const bobCol = safe ? [0.98, 0.78, 0.12] : [0.96, 0.22, 0.22];
      mb.strut(comWorld, tipWorld, 0.018 * scale, bobCol);
      const br = 0.085 * scale;
      mb.orientedBox(tipWorld, [br, 0, 0], [0, br, 0], [0, 0, br], bobCol);
    }
  }

  // 3D Volumetric Rounded-Shoulder Cylinder-Torus Tire with Camber, Radial Squish & Pneumatic/Solid styling!
  emit3DTorusWheel(mb, hubLocal, radius, width, steerRad, spinRad, camberRad, squish, tireKind, xformPt, scale, highlight) {
    const N = 16;
    const hw = width * 0.5;
    const crownW = hw * 0.62;
    const shoulderR = Math.max(0.08, radius - 0.075 * width);

    const cs = Math.cos(-steerRad), sn = Math.sin(-steerRad);
    const cc = Math.cos(camberRad), sc = Math.sin(camberRad);

    const wheelPt = (lx, ly, lz) => {
      // Spin in (ly, lz), apply bottom contact-patch radial squish, camber about Z, steer about Y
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

      // Center crown tread band + Left & Right 3D beveled torus shoulders!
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

  emitSealedCabFrame(mb, cabC, xformPt, rotVec, scale, steerNorm) {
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
          ? [0.95, 0.20, 0.22]
          : (danger ? [0.96, 0.58, 0.12] : [0.12, 0.85, 0.90]);
        mb.orientedBox(xformPt([anchorLocal[0], anchorLocal[1] + 0.11, anchorLocal[2]]), rotVec([0.065, 0, 0]), rotVec([0, 0.11, 0]), rotVec([0, 0, 0.065]), fluidCol);
        for (let b = 0; b < 3; b++) {
          const bt = ((snap.tick * 0.012 + b * 0.33) % 1.0) * 0.18 - 0.07;
          const bp = xformPt([anchorLocal[0] + (b - 1) * 0.02, anchorLocal[1] + 0.11 + bt, anchorLocal[2]]);
          mb.orientedBox(bp, rotVec([0.016, 0, 0]), rotVec([0, 0.016, 0]), rotVec([0, 0, 0.016]), [0.92, 1.0, 1.0]);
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
          mb.tri(pC, p0, p1, [0.96, 0.78, 0.15]);
        }
      } else if (mod === 'panic_box') {
        mb.orientedBox(xformPt([anchorLocal[0], anchorLocal[1] + 0.055, anchorLocal[2]]), rotVec([0.08, 0, 0]), rotVec([0, 0.055, 0]), rotVec([0, 0, 0.06]), [0.24, 0.14, 0.14]);
        mb.strut(xformPt([anchorLocal[0], anchorLocal[1] + 0.06, anchorLocal[2] + 0.04]), xformPt([anchorLocal[0], anchorLocal[1] + 0.12, anchorLocal[2] + 0.09]), 0.015, [0.95, 0.22, 0.18]);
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

    gl.bindVertexArray(this.staticVao);
    gl.drawArrays(gl.TRIANGLES, 0, this.staticCount);

    gl.bindVertexArray(this.dynVao);
    gl.drawArrays(gl.TRIANGLES, 0, this.dynCount);
    gl.bindVertexArray(null);
  }
}

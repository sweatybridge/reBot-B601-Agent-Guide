/* Real-time fused Top-Down (BEV) and interactive 3D workbench view.
 *
 * Projects live frames from Cam 1 and Cam 2 (fixed rigs and/or live handheld
 * base-tag poses) onto the calibrated robot worktop plane, feather-blends them
 * by viewing elevation and frame-edge margin, and renders both:
 *
 *   1. Top-down (orthographic BEV): distortion-free metric overhead map.
 *   2. Interactive 3D orbit view: perspective-correct textured table mesh plus
 *      the live B601 arm links (from /pose FK), camera frustums, base ArUco
 *      tags, reach band, and queued 3D markers with height stalks.
 *
 * Zero external dependencies: pure HTML5 Canvas 2D + cached per-pose LUTs.
 */
(function () {
  "use strict";

  const G = (typeof window !== "undefined" && window.ReachGeometry)
    || (typeof require === "function" ? require("./geometry.js") : null);
  const A = (typeof window !== "undefined" && window.ReachArm)
    || (typeof require === "function" ? require("./arm-model.js") : null);
  if (!G || !A) throw new Error("reach geometry/arm modules are not loaded");

  // Default workbench extents in robot base frame (metres).
  const BOUNDS = { xMin: -0.15, xMax: 0.65, yMin: -0.50, yMax: 0.50 };
  const TEX_W = 240;     // along Y (+y left -> -y right)
  const TEX_H = 192;     // along X (+x top  -> -x bottom)
  const SAMPLE_MAX_DIM = 640;

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function sub3(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function add3(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function scale3(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
  function dot3(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function cross3(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }
  function norm3(a) {
    const n = Math.hypot(a[0], a[1], a[2]);
    return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
  }

  /* ------------------------------------------------- virtual 3D/BEV camera */

  function makeOrbitCamera(orbit, width, height) {
    const cp = Math.cos(orbit.pitch);
    const sp = Math.sin(orbit.pitch);
    const cy = Math.cos(orbit.yaw);
    const sy = Math.sin(orbit.yaw);
    const eye = [
      orbit.target[0] + orbit.distance * cp * cy,
      orbit.target[1] + orbit.distance * cp * sy,
      orbit.target[2] + orbit.distance * sp,
    ];
    const forward = norm3(sub3(orbit.target, eye));
    let right = cross3(forward, [0, 0, 1]);
    if (Math.hypot(right[0], right[1], right[2]) < 1e-6) {
      right = [0, -1, 0];
    } else {
      right = norm3(right);
    }
    const up = cross3(right, forward);
    const fovRad = (orbit.fovDeg || 44) * Math.PI / 180;
    const focal = (0.5 * Math.min(width, height)) / Math.tan(0.5 * fovRad);
    return {
      eye: eye,
      right: right,
      up: up,
      forward: forward,
      focal: focal,
      cx: width * 0.5,
      cy: height * 0.5,
      width: width,
      height: height,
    };
  }

  function projectOrbit(cam, pt) {
    const d = sub3(pt, cam.eye);
    const z = dot3(d, cam.forward);
    if (z <= 0.03) return null;
    const x = dot3(d, cam.right);
    const y = dot3(d, cam.up);
    const s = cam.focal / z;
    return {
      x: cam.cx + x * s,
      y: cam.cy - y * s,
      depth: z,
    };
  }

  function unprojectOrbitToPlane(cam, sx, sy, zPlane) {
    const dx = (sx - cam.cx) / cam.focal;
    const dy = (cam.cy - sy) / cam.focal;
    const dir = norm3(add3(
      add3(scale3(cam.right, dx), scale3(cam.up, dy)),
      cam.forward
    ));
    if (Math.abs(dir[2]) < 1e-6) return null;
    const t = (zPlane - cam.eye[2]) / dir[2];
    if (t <= 0.03 || t > 10.0) return null;
    return [
      cam.eye[0] + dir[0] * t,
      cam.eye[1] + dir[1] * t,
      zPlane,
    ];
  }

  function makeTopDownView(bounds, pan, zoom, width, height) {
    const pad = 26;
    const spanX = bounds.xMax - bounds.xMin;
    const spanY = bounds.yMax - bounds.yMin;
    const baseScale = Math.min(
      Math.max(40, width - pad * 2) / spanY,
      Math.max(40, height - pad * 2) / spanX
    );
    const scale = baseScale * (zoom || 1);
    const centerX = 0.5 * (bounds.xMin + bounds.xMax) + ((pan && pan.x) || 0);
    const centerY = 0.5 * (bounds.yMin + bounds.yMax) + ((pan && pan.y) || 0);
    return {
      scale: scale,
      cx: width * 0.5,
      cy: height * 0.5,
      centerX: centerX,
      centerY: centerY,
    };
  }

  function projectTopDown(view, pt) {
    // +X up, +Y left (standing behind robot base looking across worktop).
    return {
      x: view.cx - (pt[1] - view.centerY) * view.scale,
      y: view.cy - (pt[0] - view.centerX) * view.scale,
      depth: 1.0 - pt[2],
    };
  }

  function unprojectTopDown(view, sx, sy, zPlane) {
    const x = view.centerX - (sy - view.cy) / view.scale;
    const y = view.centerY - (sx - view.cx) / view.scale;
    return [x, y, zPlane];
  }

  /* --------------------------------------------------- table texture LUTs */

  function poseSignature(T) {
    if (!Array.isArray(T) || T.length < 3) return "";
    const parts = [];
    for (let r = 0; r < 3; r += 1) {
      for (let c = 0; c < 4; c += 1) {
        parts.push(Math.round(Number(T[r][c]) * 10000));
      }
    }
    return parts.join(",");
  }

  function resolveAppliedTurn(turn, calSize, videoW, videoH) {
    if (Number.isFinite(Number(turn))) {
      return ((Math.round(Number(turn)) % 4) + 4) % 4;
    }
    if (calSize && videoW && videoH && typeof G.shapeTurn === "function") {
      const s = G.shapeTurn(calSize, [videoW, videoH]);
      if (s >= 0) return s;
    }
    return 0;
  }

  function cameraFrustumCorners(calibration, T, depth, turn, videoW, videoH) {
    const d = Number(depth) || 0.09;
    const origin = [Number(T[0][3]), Number(T[1][3]), Number(T[2][3])];
    let x0 = -0.065, x1 = 0.065, y0 = -0.042, y1 = 0.042;
    let calSize = null;
    if (calibration && Array.isArray(calibration.K) && Array.isArray(calibration.image_size)) {
      const K = calibration.K;
      const fx = Number(K[0] && K[0][0]);
      const fy = Number(K[1] && K[1][1]);
      const cx = Number(K[0] && K[0][2]);
      const cy = Number(K[1] && K[1][2]);
      const W = Number(calibration.image_size[0]);
      const H = Number(calibration.image_size[1]);
      calSize = [W, H];
      if (fx > 1 && fy > 1 && W > 0 && H > 0) {
        // Exact optical frustum in the calibrated camera frame: preserves real
        // portrait vs landscape sensor orientation (e.g. 1080x1920 calibrated
        // phone mounted horizontally has its long 1920 axis along y_cam).
        const scale = Math.min(1.0, 0.11 / Math.max(
          Math.abs((W - cx) / fx * d),
          Math.abs((0 - cx) / fx * d),
          Math.abs((H - cy) / fy * d),
          Math.abs((0 - cy) / fy * d),
          1e-6
        ));
        x0 = ((0 - cx) / fx) * d * scale;
        x1 = ((W - cx) / fx) * d * scale;
        y0 = ((0 - cy) / fy) * d * scale;
        y1 = ((H - cy) / fy) * d * scale;
      }
    }
    // Clockwise in calibrated sensor pixels: TL(0), TR(1), BR(2), BL(3).
    const localCorners = [
      [x0, y0, d], [x1, y0, d], [x1, y1, d], [x0, y1, d],
    ];
    const worldCorners = localCorners.map((p) => [
      T[0][0] * p[0] + T[0][1] * p[1] + T[0][2] * p[2] + origin[0],
      T[1][0] * p[0] + T[1][1] * p[1] + T[1][2] * p[2] + origin[1],
      T[2][0] * p[0] + T[2][1] * p[1] + T[2][2] * p[2] + origin[2],
    ]);
    const applied = resolveAppliedTurn(turn, calSize, videoW, videoH);
    // Top edge of the displayed video frame maps to corner `applied` -> `(applied + 1) % 4`.
    return {
      origin: origin,
      corners: worldCorners,
      topEdge: [applied % 4, (applied + 1) % 4],
    };
  }

  function projectBaseToVideoPixel(calibration, T, videoW, videoH, turn, pt) {
    const calSize = calibration.image_size;
    const applied = resolveAppliedTurn(turn, calSize, videoW, videoH);
    const camera = (applied % 2)
      ? G.makeCamera(calibration, calSize[0], calSize[1])
      : G.makeCamera(calibration, videoW, videoH);
    const pose = G.matrixPose(T);
    const px = G.project(camera, pose, pt);
    if (!px) return null;
    if (!applied) return px;
    if (applied % 2) {
      const at = G.mapPixel(px.u, px.v, calSize, (4 - applied) % 4);
      return {
        u: at[0] * (videoW / calSize[1]),
        v: at[1] * (videoH / calSize[0]),
      };
    }
    const at = G.mapPixel(px.u, px.v, [videoW, videoH], (4 - applied) % 4);
    return { u: at[0], v: at[1] };
  }

  function buildTableLut(calibration, T, videoW, videoH, sampleW, sampleH, turn, planeZ, bounds) {
    const count = TEX_W * TEX_H;
    const indices = new Int32Array(count);
    const weights = new Float32Array(count);
    indices.fill(-1);

    const calSize = calibration.image_size;
    const applied = resolveAppliedTurn(turn, calSize, videoW, videoH);
    const camera = (applied % 2)
      ? G.makeCamera(calibration, calSize[0], calSize[1])
      : G.makeCamera(calibration, videoW, videoH);
    const pose = G.matrixPose(T);
    const camX = Number(T[0][3]);
    const camY = Number(T[1][3]);
    const camZ = Number(T[2][3]);
    const scaleU = sampleW / videoW;
    const scaleV = sampleH / videoH;
    const marginPx = Math.max(8, 0.08 * Math.min(videoW, videoH));
    const spanX = bounds.xMax - bounds.xMin;
    const spanY = bounds.yMax - bounds.yMin;

    for (let row = 0; row < TEX_H; row += 1) {
      const wx = bounds.xMax - ((row + 0.5) / TEX_H) * spanX;
      const rowOff = row * TEX_W;
      for (let col = 0; col < TEX_W; col += 1) {
        const wy = bounds.yMax - ((col + 0.5) / TEX_W) * spanY;
        const px = G.project(camera, pose, [wx, wy, planeZ]);
        if (!px) continue;
        let u = px.u;
        let v = px.v;
        if (applied) {
          if (applied % 2) {
            const at = G.mapPixel(u, v, calSize, (4 - applied) % 4);
            u = at[0] * (videoW / calSize[1]);
            v = at[1] * (videoH / calSize[0]);
          } else {
            const at = G.mapPixel(u, v, [videoW, videoH], (4 - applied) % 4);
            u = at[0];
            v = at[1];
          }
        }
        if (u < 0 || u >= videoW - 1 || v < 0 || v >= videoH - 1) continue;
        const su = Math.round(u * scaleU);
        const sv = Math.round(v * scaleV);
        if (su < 0 || su >= sampleW || sv < 0 || sv >= sampleH) continue;

        // Smooth edge fade + viewing elevation weight so seams disappear and
        // more top-down views dominate oblique grazing views.
        const edge = Math.min(u, videoW - 1 - u, v, videoH - 1 - v) / marginPx;
        const edgeW = edge >= 1 ? 1 : (edge <= 0 ? 0 : edge * edge * (3 - 2 * edge));
        const dx = camX - wx;
        const dy = camY - wy;
        const dz = camZ - planeZ;
        const dist = Math.hypot(dx, dy, dz);
        const elev = dist > 1e-4 ? clamp(dz / dist, 0.08, 1.0) : 0.08;
        const idx = rowOff + col;
        indices[idx] = (sv * sampleW + su) * 4;
        weights[idx] = edgeW * elev * elev + 1e-4;
      }
    }
    return { indices: indices, weights: weights };
  }

  /* -------------------------------------------- 3D heightfield helpers */

  function decodeBase64Bytes(b64) {
    if (typeof b64 !== "string" || !b64.length) return new Uint8Array(0);
    if (typeof atob === "function") {
      const bin = atob(b64);
      const out = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i += 1) out[i] = bin.charCodeAt(i);
      return out;
    }
    if (typeof Buffer !== "undefined") {
      const buf = Buffer.from(b64, "base64");
      return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
    }
    return new Uint8Array(0);
  }

  function decodeHeightfield(doc) {
    if (!doc || !doc.ok || !doc.bounds) return null;
    const nx = Number(doc.nx) || 0;
    const ny = Number(doc.ny) || 0;
    if (nx < 2 || ny < 2) return null;
    const heights = decodeBase64Bytes(doc.height_mm_b64);
    const rgb = decodeBase64Bytes(doc.rgb_b64);
    if (heights.length < nx * ny) return null;
    const b = doc.bounds;
    const xMin = Number(b.x_min);
    const xMax = Number(b.x_max);
    const yMin = Number(b.y_min);
    const yMax = Number(b.y_max);
    if (![xMin, xMax, yMin, yMax].every(Number.isFinite) || xMax <= xMin || yMax <= yMin) {
      return null;
    }
    const rawMeshes = Array.isArray(doc.meshes) ? doc.meshes : [];
    const meshes = [];
    for (let i = 0; i < rawMeshes.length; i += 1) {
      const m = rawMeshes[i];
      if (!m || !Array.isArray(m.origin) || m.origin.length < 3 || !m.voxels_b64) continue;
      const bytes = decodeBase64Bytes(m.voxels_b64);
      if (bytes.length >= 7) {
        meshes.push({
          id: m.id,
          origin: m.origin,
          step: Number(m.step) || 0.0025,
          dims: m.dims || null,
          count: Math.floor(bytes.length / 7),
          bytes: bytes,
        });
      }
    }
    return {
      nx: nx,
      ny: ny,
      planeZ: Number(doc.plane_z) || 0,
      zMaxMm: Number(doc.z_max_mm) || 240,
      bounds: { xMin: xMin, xMax: xMax, yMin: yMin, yMax: yMax },
      dx: (xMax - xMin) / (nx - 1),
      dy: (yMax - yMin) / (ny - 1),
      heights: heights,
      rgb: rgb.length >= nx * ny * 3 ? rgb : null,
      objects: Array.isArray(doc.objects) ? doc.objects : [],
      meshes: meshes,
      updatedAt: Date.now(),
    };
  }

  function sampleHeightAt(hf, x, y) {
    if (!hf || !hf.heights) return 0;
    const b = hf.bounds;
    if (x < b.xMin - hf.dx || x > b.xMax + hf.dx || y < b.yMin - hf.dy || y > b.yMax + hf.dy) {
      return 0;
    }
    const fx = (x - b.xMin) / (b.xMax - b.xMin) * (hf.nx - 1);
    const fy = (y - b.yMin) / (b.yMax - b.yMin) * (hf.ny - 1);
    const cx = Math.round(fx);
    const cy = Math.round(fy);
    let maxMm = 0;
    for (let dx = -1; dx <= 1; dx += 1) {
      const ix = cx + dx;
      if (ix < 0 || ix >= hf.nx) continue;
      for (let dy = -1; dy <= 1; dy += 1) {
        const iy = cy + dy;
        if (iy < 0 || iy >= hf.ny) continue;
        const v = hf.heights[ix * hf.ny + iy];
        if (v > maxMm) maxMm = v;
      }
    }
    return maxMm >= 10 ? maxMm * 0.001 : 0;
  }

  /* -------------------------------------------- textured triangle helper */

  function drawTexturedTriangle(ctx, img, x0, y0, x1, y1, x2, y2, u0, v0, u1, v1, u2, v2) {
    const det = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
    if (Math.abs(det) < 1e-6) return;
    // Slight 0.35 px outward bleed eliminates hairline antialias cracks between grid triangles.
    const cx = (x0 + x1 + x2) / 3;
    const cy = (y0 + y1 + y2) / 3;
    function bleed(x, y) {
      const dx = x - cx;
      const dy = y - cy;
      const d = Math.hypot(dx, dy);
      return d > 1e-3 ? [x + dx / d * 0.35, y + dy / d * 0.35] : [x, y];
    }
    const p0 = bleed(x0, y0);
    const p1 = bleed(x1, y1);
    const p2 = bleed(x2, y2);

    ctx.save();
    ctx.beginPath();
    ctx.moveTo(p0[0], p0[1]);
    ctx.lineTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.closePath();
    ctx.clip();

    const a = ((x1 - x0) * (v2 - v0) - (x2 - x0) * (v1 - v0)) / det;
    const b = ((y1 - y0) * (v2 - v0) - (y2 - y0) * (v1 - v0)) / det;
    const c = ((x2 - x0) * (u1 - u0) - (x1 - x0) * (u2 - u0)) / det;
    const d = ((y2 - y0) * (u1 - u0) - (y1 - y0) * (u2 - u0)) / det;
    const e = x0 - a * u0 - c * v0;
    const f = y0 - b * u0 - d * v0;
    ctx.transform(a, b, c, d, e, f);
    ctx.drawImage(img, 0, 0);
    ctx.restore();
  }

  /* --------------------------------------------------------------- widget */

  function create(options) {
    const canvas = options.canvas;
    const ctx = canvas.getContext("2d");
    const getCameras = options.getCameras || (() => []);
    const getConfig = options.getConfig || (() => null);
    const getMarkers = options.getMarkers || (() => []);
    const getHeight = options.getHeight || (() => 0.04);
    const getToolAxis = options.getToolAxis || (() => "current");
    const getArmJoints = options.getArmJoints || (() => null);
    const token = typeof options.token === "function" ? options.token : (() => "");
    const onCadStatus = typeof options.onCadStatus === "function" ? options.onCadStatus : function () {};
    const onPick = typeof options.onPick === "function" ? options.onPick : null;
    const onHover = typeof options.onHover === "function" ? options.onHover : null;

    let active = false;
    let viewMode = options.initialMode === "3d" ? "3d" : "topdown"; // "topdown" | "3d"
    let sourceFilter = "fused"; // "fused" | "cam1" | "cam2"
    let armStyle = options.initialArmStyle === "urdf" ? "urdf" : "cad"; // "cad" | "urdf"
    let showHeightfield = options.initialShowHeightfield !== false;
    let heightfield = null;
    let rafId = 0;
    let lastDrawAt = 0;
    let hoverPoint = null;
    let bandCacheKey = "";
    let bandCache = null;

    const STANDBY_Q = [0, 2.02, 0.52, 1.5, 0, 0, 2.0];
    const cadRenderer = (typeof window !== "undefined" && window.CadRenderer)
      ? window.CadRenderer.create({
        token: token,
        onProgress: (st) => onCadStatus(st),
      })
      : null;
    if (!cadRenderer && armStyle === "cad") armStyle = "urdf";

    const orbit = {
      target: [0.22, 0.0, 0.03],
      distance: 1.05,
      yaw: -2.40,
      pitch: 0.72,
      fovDeg: 44,
    };
    const topPan = { x: 0, y: 0 };
    let topZoom = 1.0;

    // Offscreen fused table texture + per-camera scratch samplers & LUT caches.
    const tableCanvas = document.createElement("canvas");
    tableCanvas.width = TEX_W;
    tableCanvas.height = TEX_H;
    const tableCtx = tableCanvas.getContext("2d");
    const tableImg = tableCtx.createImageData(TEX_W, TEX_H);

    const camScratch = {};
    function getScratch(key) {
      if (!camScratch[key]) {
        const c = document.createElement("canvas");
        camScratch[key] = {
          canvas: c,
          ctx: c.getContext("2d", { willReadFrequently: true }),
          lutKey: "",
          lut: null,
        };
      }
      return camScratch[key];
    }

    function resetCamera() {
      orbit.target = [0.22, 0.0, 0.03];
      orbit.distance = 1.05;
      orbit.yaw = -2.40;
      orbit.pitch = 0.72;
      topPan.x = 0;
      topPan.y = 0;
      topZoom = 1.0;
    }

    function sizeCanvas() {
      const rect = canvas.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.round(rect.width * dpr));
      const h = Math.max(1, Math.round(rect.height * dpr));
      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      return { width: rect.width, height: rect.height };
    }

    function fuseTableTexture(cams, planeZ) {
      const activeSources = [];
      for (const cam of cams) {
        if (!cam || !cam.video || !cam.video.videoWidth || !cam.video.videoHeight) continue;
        if (!cam.calibration || !Array.isArray(cam.T)) continue;
        if (sourceFilter !== "fused" && cam.key !== sourceFilter) continue;

        const vw = cam.video.videoWidth;
        const vh = cam.video.videoHeight;
        const scale = Math.min(1, SAMPLE_MAX_DIM / Math.max(vw, vh));
        const sw = Math.max(16, Math.round(vw * scale));
        const sh = Math.max(16, Math.round(vh * scale));
        const sc = getScratch(cam.key);
        if (sc.canvas.width !== sw || sc.canvas.height !== sh) {
          sc.canvas.width = sw;
          sc.canvas.height = sh;
        }
        try {
          sc.ctx.drawImage(cam.video, 0, 0, sw, sh);
          const pixels = sc.ctx.getImageData(0, 0, sw, sh).data;
          const lutKey = [
            poseSignature(cam.T), vw, vh, sw, sh,
            Number.isFinite(Number(cam.turn)) ? cam.turn : "u",
            planeZ.toFixed(4),
            cam.calibration.fingerprint || "",
          ].join("|");
          if (sc.lutKey !== lutKey || !sc.lut) {
            sc.lut = buildTableLut(
              cam.calibration, cam.T, vw, vh, sw, sh, cam.turn, planeZ, BOUNDS
            );
            sc.lutKey = lutKey;
          }
          activeSources.push({ key: cam.key, pixels: pixels, lut: sc.lut });
        } catch (_err) {
          // Video frame not ready yet.
        }
      }

      const dst = tableImg.data;
      if (!activeSources.length) {
        // Clean dark slate table backdrop when no calibrated camera is streaming yet.
        for (let i = 0; i < dst.length; i += 4) {
          dst[i] = 20; dst[i + 1] = 25; dst[i + 2] = 32; dst[i + 3] = 255;
        }
        tableCtx.putImageData(tableImg, 0, 0);
        return 0;
      }

      const count = TEX_W * TEX_H;
      if (activeSources.length === 1) {
        const src = activeSources[0].pixels;
        const idx = activeSources[0].lut.indices;
        for (let i = 0; i < count; i += 1) {
          const s = idx[i];
          const d = i * 4;
          if (s >= 0) {
            dst[d] = src[s];
            dst[d + 1] = src[s + 1];
            dst[d + 2] = src[s + 2];
            dst[d + 3] = 255;
          } else {
            dst[d] = 17; dst[d + 1] = 21; dst[d + 2] = 27; dst[d + 3] = 255;
          }
        }
      } else {
        const s0 = activeSources[0].pixels;
        const i0 = activeSources[0].lut.indices;
        const w0 = activeSources[0].lut.weights;
        const s1 = activeSources[1].pixels;
        const i1 = activeSources[1].lut.indices;
        const w1 = activeSources[1].lut.weights;
        for (let i = 0; i < count; i += 1) {
          const p0 = i0[i];
          const p1 = i1[i];
          const d = i * 4;
          if (p0 >= 0 && p1 >= 0) {
            const a = w0[i];
            const b = w1[i];
            const inv = 1.0 / (a + b);
            dst[d] = (s0[p0] * a + s1[p1] * b) * inv;
            dst[d + 1] = (s0[p0 + 1] * a + s1[p1 + 1] * b) * inv;
            dst[d + 2] = (s0[p0 + 2] * a + s1[p1 + 2] * b) * inv;
            dst[d + 3] = 255;
          } else if (p0 >= 0) {
            dst[d] = s0[p0]; dst[d + 1] = s0[p0 + 1]; dst[d + 2] = s0[p0 + 2]; dst[d + 3] = 255;
          } else if (p1 >= 0) {
            dst[d] = s1[p1]; dst[d + 1] = s1[p1 + 1]; dst[d + 2] = s1[p1 + 2]; dst[d + 3] = 255;
          } else {
            dst[d] = 17; dst[d + 1] = 21; dst[d + 2] = 27; dst[d + 3] = 255;
          }
        }
      }
      tableCtx.putImageData(tableImg, 0, 0);
      return activeSources.length;
    }

    function getBand(config, height) {
      if (!config) return null;
      const planeZ = Number(config.plane_z) || 0;
      const tipM = Number(config.tip_m) || 0.035;
      const axis = String(getToolAxis() || config.tool_axis || "current");
      const h = Math.round(Number(height) * 1000) / 1000;
      const key = [planeZ.toFixed(4), h.toFixed(4), tipM.toFixed(4), axis].join("|");
      if (bandCacheKey !== key) {
        try {
          bandCache = A.computeReachBand(planeZ, h, tipM, axis);
        } catch (_err) {
          bandCache = null;
        }
        bandCacheKey = key;
      }
      return bandCache;
    }

    function currentProjector(size) {
      if (viewMode === "3d") {
        const cam = makeOrbitCamera(orbit, size.width, size.height);
        return {
          mode: "3d",
          cam: cam,
          project: (pt) => projectOrbit(cam, pt),
          unproject: (sx, sy, z) => unprojectOrbitToPlane(cam, sx, sy, z),
        };
      }
      const view = makeTopDownView(BOUNDS, topPan, topZoom, size.width, size.height);
      return {
        mode: "topdown",
        view: view,
        project: (pt) => projectTopDown(view, pt),
        unproject: (sx, sy, z) => unprojectTopDown(view, sx, sy, z),
      };
    }

    function drawTablePlane(proj, planeZ) {
      if (proj.mode === "topdown") {
        const tl = proj.project([BOUNDS.xMax, BOUNDS.yMax, planeZ]);
        const br = proj.project([BOUNDS.xMin, BOUNDS.yMin, planeZ]);
        ctx.imageSmoothingEnabled = true;
        ctx.drawImage(tableCanvas, tl.x, tl.y, br.x - tl.x, br.y - tl.y);
        return;
      }
      // 3D mode: 10x8 subdivided perspective-correct textured mesh.
      const nx = 8;
      const ny = 10;
      const spanX = BOUNDS.xMax - BOUNDS.xMin;
      const spanY = BOUNDS.yMax - BOUNDS.yMin;
      const grid = [];
      for (let ix = 0; ix <= nx; ix += 1) {
        const row = [];
        const fx = ix / nx;
        const wx = BOUNDS.xMax - fx * spanX;
        const vTex = fx * TEX_H;
        for (let iy = 0; iy <= ny; iy += 1) {
          const fy = iy / ny;
          const wy = BOUNDS.yMax - fy * spanY;
          const uTex = fy * TEX_W;
          const sp = proj.project([wx, wy, planeZ]);
          row.push(sp ? { x: sp.x, y: sp.y, u: uTex, v: vTex } : null);
        }
        grid.push(row);
      }
      for (let ix = 0; ix < nx; ix += 1) {
        for (let iy = 0; iy < ny; iy += 1) {
          const a = grid[ix][iy];
          const b = grid[ix][iy + 1];
          const c = grid[ix + 1][iy + 1];
          const d = grid[ix + 1][iy];
          if (!a || !b || !c || !d) continue;
          drawTexturedTriangle(ctx, tableCanvas,
            a.x, a.y, b.x, b.y, c.x, c.y,
            a.u, a.v, b.u, b.v, c.u, c.v);
          drawTexturedTriangle(ctx, tableCanvas,
            a.x, a.y, c.x, c.y, d.x, d.y,
            a.u, a.v, c.u, c.v, d.u, d.v);
        }
      }
    }

    function drawLine3D(proj, p0, p1, strokeStyle, lineWidth, dash) {
      const a = proj.project(p0);
      const b = proj.project(p1);
      if (!a || !b) return;
      ctx.save();
      ctx.strokeStyle = strokeStyle;
      ctx.lineWidth = lineWidth || 1;
      if (dash) ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
      ctx.restore();
    }

    function drawGridAndAxes(proj, planeZ) {
      // 10 cm metric grid on the worktop plane.
      for (let x = -0.1; x <= 0.651; x = Math.round((x + 0.1) * 100) / 100) {
        const major = Math.abs(x) < 1e-6;
        drawLine3D(proj, [x, BOUNDS.yMin, planeZ], [x, BOUNDS.yMax, planeZ],
          major ? "rgba(255,255,255,0.28)" : "rgba(255,255,255,0.11)",
          major ? 1.4 : 1);
      }
      for (let y = -0.5; y <= 0.501; y = Math.round((y + 0.1) * 100) / 100) {
        const major = Math.abs(y) < 1e-6;
        drawLine3D(proj, [BOUNDS.xMin, y, planeZ], [BOUNDS.xMax, y, planeZ],
          major ? "rgba(255,255,255,0.28)" : "rgba(255,255,255,0.11)",
          major ? 1.4 : 1);
      }
      // Subtle table border.
      const c0 = [BOUNDS.xMin, BOUNDS.yMin, planeZ];
      const c1 = [BOUNDS.xMax, BOUNDS.yMin, planeZ];
      const c2 = [BOUNDS.xMax, BOUNDS.yMax, planeZ];
      const c3 = [BOUNDS.xMin, BOUNDS.yMax, planeZ];
      drawLine3D(proj, c0, c1, "rgba(148,163,184,0.35)", 1.2);
      drawLine3D(proj, c1, c2, "rgba(148,163,184,0.35)", 1.2);
      drawLine3D(proj, c2, c3, "rgba(148,163,184,0.35)", 1.2);
      drawLine3D(proj, c3, c0, "rgba(148,163,184,0.35)", 1.2);

      // Metric ticks along +X axis.
      ctx.font = "500 10.5px ui-monospace, SFMono-Regular, Consolas, monospace";
      ctx.fillStyle = "rgba(203, 213, 225, 0.72)";
      for (let r = 0.2; r <= 0.61; r = Math.round((r + 0.2) * 10) / 10) {
        const sp = proj.project([r, 0, planeZ]);
        if (sp) ctx.fillText(Math.round(r * 100) + " cm", sp.x + 4, sp.y - 3);
      }

      // Base frame axes (+X red, +Y green, +Z blue) at origin.
      const axisLen = 0.10;
      drawLine3D(proj, [0, 0, planeZ], [axisLen, 0, planeZ], "#ff6b6b", 2.2);
      drawLine3D(proj, [0, 0, planeZ], [0, axisLen, planeZ], "#45c98a", 2.2);
      if (proj.mode === "3d") {
        drawLine3D(proj, [0, 0, planeZ], [0, 0, planeZ + axisLen], "#4ea1ff", 2.2);
      }
      const px = proj.project([axisLen + 0.02, 0, planeZ]);
      const py = proj.project([0, axisLen + 0.02, planeZ]);
      if (px) { ctx.fillStyle = "#ff8787"; ctx.fillText("+X", px.x - 6, px.y + 3); }
      if (py) { ctx.fillStyle = "#69db7c"; ctx.fillText("+Y", py.x - 8, py.y + 3); }

      // Robot base footprint disc (radius 48 mm).
      const basePts = [];
      for (let i = 0; i <= 24; i += 1) {
        const a = (i / 24) * Math.PI * 2;
        const sp = proj.project([0.048 * Math.cos(a), 0.048 * Math.sin(a), planeZ + 0.002]);
        if (sp) basePts.push(sp);
      }
      if (basePts.length > 2) {
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(basePts[0].x, basePts[0].y);
        for (let i = 1; i < basePts.length; i += 1) ctx.lineTo(basePts[i].x, basePts[i].y);
        ctx.closePath();
        ctx.fillStyle = "rgba(30, 41, 59, 0.72)";
        ctx.strokeStyle = "rgba(148, 163, 184, 0.75)";
        ctx.lineWidth = 1.5;
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
    }

    function drawBaseTags(proj, config) {
      if (!config || !window.ArucoPose || !window.ArucoPose.baseFromMarker) return;
      const markers = Array.isArray(config.markers) && config.markers.length
        ? config.markers : (config.marker ? [config.marker] : []);
      for (const m of markers) {
        if (!m || !Array.isArray(m.at)) continue;
        const half = Number(m.size_m || 0.04) * 0.5;
        const frame = window.ArucoPose.baseFromMarker(m);
        const R = frame.rotation;
        const t = frame.translation;
        const local = [
          [-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0],
        ];
        const quad = [];
        for (const p of local) {
          const w = [
            R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t[0],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t[1],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t[2],
          ];
          const sp = proj.project(w);
          if (sp) quad.push(sp);
        }
        if (quad.length === 4) {
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(quad[0].x, quad[0].y);
          for (let i = 1; i < 4; i += 1) ctx.lineTo(quad[i].x, quad[i].y);
          ctx.closePath();
          ctx.fillStyle = "rgba(248, 250, 252, 0.90)";
          ctx.strokeStyle = "#0f172a";
          ctx.lineWidth = 2;
          ctx.fill();
          ctx.stroke();
          ctx.restore();
          const c = proj.project(t);
          if (c) {
            ctx.font = "700 9.5px ui-monospace, SFMono-Regular, Consolas, monospace";
            ctx.fillStyle = "#0f172a";
            ctx.fillText("T" + (m.id ?? 0), c.x - 6, c.y + 3);
          }
        }
      }
    }

    function fillQuad3D(proj, pts, fillStyle, strokeStyle) {
      const s0 = proj.project(pts[0]);
      const s1 = proj.project(pts[1]);
      const s2 = proj.project(pts[2]);
      const s3 = proj.project(pts[3]);
      if (!s0 || !s1 || !s2 || !s3) return;
      ctx.beginPath();
      ctx.moveTo(s0.x, s0.y);
      ctx.lineTo(s1.x, s1.y);
      ctx.lineTo(s2.x, s2.y);
      ctx.lineTo(s3.x, s3.y);
      ctx.closePath();
      ctx.fillStyle = fillStyle;
      ctx.fill();
      if (strokeStyle) {
        ctx.strokeStyle = strokeStyle;
        ctx.lineWidth = 0.6;
        ctx.stroke();
      }
    }

    function drawHeightfield(proj, planeZ) {
      if (!showHeightfield || !heightfield) return;
      // In 3D Orbit mode, high-res 2.5 mm object meshes are rendered together
      // with the CAD arm inside WebGL (true hardware Z-buffer occlusion).
      if (proj.mode === "3d" && cadRenderer && cadRenderer.hasWebGL && cadRenderer.hasObjectMesh) {
        return;
      }
      const hf = heightfield;
      const b = hf.bounds;
      const z0 = Number.isFinite(hf.planeZ) ? hf.planeZ : planeZ;
      const hx = hf.dx * 0.52;
      const hy = hf.dy * 0.52;

      if (proj.mode === "3d") {
        const eye = proj.cam.eye;
        const cells = [];
        for (let ix = 0; ix < hf.nx; ix += 1) {
          const wx = b.xMin + ix * hf.dx;
          const rowOff = ix * hf.ny;
          for (let iy = 0; iy < hf.ny; iy += 1) {
            const hMm = hf.heights[rowOff + iy];
            if (hMm < 10) continue;
            const wy = b.yMin + iy * hf.dy;
            const z1 = z0 + hMm * 0.001;
            const dx = wx - eye[0];
            const dy = wy - eye[1];
            const dz = 0.5 * (z0 + z1) - eye[2];
            const idx3 = (rowOff + iy) * 3;
            const r = hf.rgb ? hf.rgb[idx3] : 120;
            const g = hf.rgb ? hf.rgb[idx3 + 1] : 185;
            const bl = hf.rgb ? hf.rgb[idx3 + 2] : 225;
            cells.push({
              wx: wx, wy: wy, z1: z1,
              dist2: dx * dx + dy * dy + dz * dz,
              r: r, g: g, b: bl,
            });
          }
        }
        cells.sort((a, c) => c.dist2 - a.dist2);

        ctx.save();
        for (let i = 0; i < cells.length; i += 1) {
          const c = cells[i];
          const xLo = c.wx - hx;
          const xHi = c.wx + hx;
          const yLo = c.wy - hy;
          const yHi = c.wy + hy;
          const shade = (f) => "rgb("
            + Math.min(255, Math.round(c.r * f)) + ","
            + Math.min(255, Math.round(c.g * f)) + ","
            + Math.min(255, Math.round(c.b * f)) + ")";

          // Only draw side faces visible from eye position (painter's order).
          if (eye[0] >= c.wx) {
            fillQuad3D(proj, [
              [xHi, yLo, z0], [xHi, yHi, z0], [xHi, yHi, c.z1], [xHi, yLo, c.z1],
            ], shade(0.76));
          } else {
            fillQuad3D(proj, [
              [xLo, yLo, z0], [xLo, yHi, z0], [xLo, yHi, c.z1], [xLo, yLo, c.z1],
            ], shade(0.62));
          }
          if (eye[1] >= c.wy) {
            fillQuad3D(proj, [
              [xLo, yHi, z0], [xHi, yHi, z0], [xHi, yHi, c.z1], [xLo, yHi, c.z1],
            ], shade(0.70));
          } else {
            fillQuad3D(proj, [
              [xLo, yLo, z0], [xHi, yLo, z0], [xHi, yLo, c.z1], [xLo, yLo, c.z1],
            ], shade(0.56));
          }
          // Top face.
          fillQuad3D(proj, [
            [xLo, yLo, c.z1], [xHi, yLo, c.z1], [xHi, yHi, c.z1], [xLo, yHi, c.z1],
          ], shade(1.06), "rgba(255,255,255,0.12)");
        }
        ctx.restore();
      } else {
        // Top-down BEV: subtle height-tinted footprint overlay.
        ctx.save();
        for (let ix = 0; ix < hf.nx; ix += 1) {
          const wx = b.xMin + ix * hf.dx;
          const rowOff = ix * hf.ny;
          for (let iy = 0; iy < hf.ny; iy += 1) {
            const hMm = hf.heights[rowOff + iy];
            if (hMm < 10) continue;
            const wy = b.yMin + iy * hf.dy;
            const alpha = clamp(0.18 + (hMm / 200) * 0.34, 0.18, 0.52);
            const tl = proj.project([wx + hx, wy + hy, z0]);
            const br = proj.project([wx - hx, wy - hy, z0]);
            if (!tl || !br) continue;
            ctx.fillStyle = "rgba(56, 189, 248, " + alpha.toFixed(2) + ")";
            ctx.fillRect(
              Math.min(tl.x, br.x), Math.min(tl.y, br.y),
              Math.abs(br.x - tl.x) + 0.5, Math.abs(br.y - tl.y) + 0.5
            );
          }
        }
        ctx.restore();
      }
    }

    function drawHeightfieldLabels(proj) {
      if (!showHeightfield || !heightfield || !heightfield.objects.length) return;
      ctx.save();
      ctx.font = "600 10.5px ui-monospace, SFMono-Regular, Consolas, monospace";
      for (const obj of heightfield.objects) {
        if (!obj || !Array.isArray(obj.base_xy_m)) continue;
        const cx = Number(obj.base_xy_m[0]);
        const cy = Number(obj.base_xy_m[1]);
        const topZ = Number(obj.top_z_m) || 0;
        const hMm = Number(obj.height_mm) || 0;
        if (hMm < 10) continue;
        const topPt = [cx, cy, topZ];
        const labelPt = proj.mode === "3d" ? [cx, cy, topZ + 0.022] : [cx, cy, topZ];
        if (proj.mode === "3d") {
          drawLine3D(proj, topPt, labelPt, "rgba(250, 204, 21, 0.78)", 1.2);
        }
        const sp = proj.project(labelPt);
        if (!sp) continue;
        const text = (hMm / 10).toFixed(1) + " cm";
        const tw = ctx.measureText(text).width;
        const pw = tw + 20;
        const ph = 18;
        const px = sp.x - pw * 0.5;
        const py = sp.y - ph - 2;
        ctx.fillStyle = "rgba(11, 14, 19, 0.84)";
        ctx.strokeStyle = "rgba(250, 204, 21, 0.75)";
        ctx.lineWidth = 1.1;
        ctx.beginPath();
        ctx.roundRect ? ctx.roundRect(px, py, pw, ph, 5) : ctx.rect(px, py, pw, ph);
        ctx.fill();
        ctx.stroke();
        const col = Array.isArray(obj.rgb) && obj.rgb.length === 3
          ? ("rgb(" + obj.rgb[0] + "," + obj.rgb[1] + "," + obj.rgb[2] + ")")
          : "#facc15";
        ctx.fillStyle = col;
        ctx.beginPath();
        ctx.arc(px + 8, py + ph * 0.5, 3.2, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#fef08a";
        ctx.fillText(text, px + 15, py + 12.5);
      }
      ctx.restore();
    }

    function drawReachBand(proj, config, height) {
      const band = getBand(config, height);
      if (!band) return;
      const samples = 96;
      function sampleArc(radius, z) {
        const pts = [];
        for (let i = 0; i <= samples; i += 1) {
          const a = -band.sector + (2 * band.sector * i) / samples;
          const sp = proj.project([radius * Math.cos(a), radius * Math.sin(a), z]);
          if (sp) pts.push(sp);
        }
        return pts;
      }
      function strokePoly(pts, color, dash) {
        if (pts.length < 2) return;
        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.6;
        if (dash) ctx.setLineDash(dash);
        ctx.beginPath();
        ctx.moveTo(pts[0].x, pts[0].y);
        for (let i = 1; i < pts.length; i += 1) ctx.lineTo(pts[i].x, pts[i].y);
        ctx.stroke();
        ctx.restore();
      }
      const z = band.tipHeight;
      const nom = band.nominal;
      const mainColor = nom ? "rgba(69, 201, 138, 0.85)" : "rgba(240, 180, 41, 0.85)";
      const outerR = nom ? nom.outer : band.outer;
      const innerR = nom ? nom.inner : band.inner;
      strokePoly(sampleArc(outerR, z), mainColor, [6, 4]);
      strokePoly(sampleArc(innerR, z), mainColor, [6, 4]);
      if (nom && band.outer > nom.outer + 0.005) {
        strokePoly(sampleArc(band.outer, z), "rgba(240, 180, 41, 0.72)", [4, 4]);
      }
      if (nom && band.inner < nom.inner - 0.005) {
        strokePoly(sampleArc(band.inner, z), "rgba(240, 180, 41, 0.72)", [4, 4]);
      }
    }

    function drawCameraFrustums(proj, cams, planeZ) {
      const colors = { cam1: "#38bdf8", cam2: "#c084fc" };
      for (const cam of cams) {
        if (!cam || !Array.isArray(cam.T)) continue;
        const T = cam.T;
        const color = colors[cam.key] || "#38bdf8";
        const vw = cam.video ? cam.video.videoWidth : 0;
        const vh = cam.video ? cam.video.videoHeight : 0;
        const frustum = cameraFrustumCorners(cam.calibration, T, 0.09, cam.turn, vw, vh);
        const origin = frustum.origin;
        const worldCorners = frustum.corners;
        for (let i = 0; i < 4; i += 1) {
          drawLine3D(proj, origin, worldCorners[i], color, 1.4);
          const isTop = (i === frustum.topEdge[0] && ((i + 1) % 4) === frustum.topEdge[1]);
          drawLine3D(proj, worldCorners[i], worldCorners[(i + 1) % 4],
            isTop ? "#f8fafc" : color, isTop ? 2.4 : 1.4);
        }
        if (proj.mode === "3d") {
          drawLine3D(proj, origin, [origin[0], origin[1], planeZ],
            "rgba(148,163,184,0.35)", 1, [3, 3]);
        }
        const sp = proj.project(origin);
        if (sp) {
          ctx.save();
          ctx.fillStyle = color;
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, 4.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.font = "600 11px system-ui, -apple-system, sans-serif";
          ctx.fillText(cam.key === "cam2" ? "Cam 2" : "Cam 1", sp.x + 7, sp.y + 4);
          ctx.restore();
        }
      }
    }

    function drawRobotArmUrdf(proj, q, planeZ, isLive) {
      if (!Array.isArray(q) || q.length < 6) return;
      const q6 = q.slice(0, 6).map(Number);
      if (!q6.every(Number.isFinite)) return;
      const fk = A.forward(q6, true);
      if (!fk || !Array.isArray(fk.frames)) return;
      const pts = [[0, 0, planeZ]].concat(
        fk.frames.map((f) => f.position),
        [fk.position]
      );
      // Shadow on worktop in 3D mode for immediate depth perception.
      if (proj.mode === "3d") {
        for (let i = 0; i < pts.length - 1; i += 1) {
          drawLine3D(proj,
            [pts[i][0], pts[i][1], planeZ + 0.001],
            [pts[i + 1][0], pts[i + 1][1], planeZ + 0.001],
            "rgba(0, 0, 0, 0.42)", 3);
        }
      }
      // URDF kinematic links + dashed styling if offline standby pose.
      const dash = isLive ? null : [5, 4];
      for (let i = 0; i < pts.length - 1; i += 1) {
        const w = i < 3 ? 5 : (i < 5 ? 3.8 : 2.8);
        drawLine3D(proj, pts[i], pts[i + 1], "#0b1220", w + 2.2, dash);
        drawLine3D(proj, pts[i], pts[i + 1],
          i === pts.length - 2 ? "#7dd3fc" : (isLive ? "#e2e8f0" : "#94a3b8"), w, dash);
      }
      // Local joint rotation axes (URDF revolute axis needles) + pivot nodes.
      for (let i = 0; i < fk.frames.length; i += 1) {
        const f = fk.frames[i];
        if (proj.mode === "3d" && Array.isArray(f.axis)) {
          const a0 = sub3(f.position, scale3(f.axis, 0.028));
          const a1 = add3(f.position, scale3(f.axis, 0.028));
          drawLine3D(proj, a0, a1, "rgba(250, 204, 21, 0.85)", 1.6);
        }
      }
      for (let i = 1; i < pts.length; i += 1) {
        const sp = proj.project(pts[i]);
        if (!sp) continue;
        ctx.save();
        ctx.beginPath();
        ctx.arc(sp.x, sp.y, i === pts.length - 1 ? 4.5 : 3.8, 0, Math.PI * 2);
        ctx.fillStyle = i === pts.length - 1 ? "#38bdf8" : "#f8fafc";
        ctx.strokeStyle = "#0f172a";
        ctx.lineWidth = 1.4;
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
      // End-effector URDF triad + parallel gripper jaw indicators.
      if (fk.rotation) {
        const tip = fk.position;
        const R = fk.rotation;
        const ex = [R[0][0], R[1][0], R[2][0]];
        const ey = [R[0][1], R[1][1], R[2][1]];
        const ez = [R[0][2], R[1][2], R[2][2]];
        drawLine3D(proj, tip, add3(tip, scale3(ex, 0.036)), "#ff6b6b", 1.8);
        drawLine3D(proj, tip, add3(tip, scale3(ey, 0.036)), "#45c98a", 1.8);
        drawLine3D(proj, tip, add3(tip, scale3(ez, 0.036)), "#4ea1ff", 1.8);
        const halfGap = (window.CadRenderer && cadRenderer && cadRenderer.manifest)
          ? window.CadRenderer.gripperSlideFromQ(q, cadRenderer.manifest.gripper)
          : 0.022;
        const baseBack = sub3(tip, scale3(ex, 0.042));
        const l0 = add3(baseBack, scale3(ey, halfGap));
        const l1 = add3(tip, scale3(ey, halfGap));
        const r0 = sub3(baseBack, scale3(ey, halfGap));
        const r1 = sub3(tip, scale3(ey, halfGap));
        drawLine3D(proj, l0, r0, "#a3e635", 2.2);
        drawLine3D(proj, l0, l1, "#a3e635", 2.4);
        drawLine3D(proj, r0, r1, "#a3e635", 2.4);
      }
      // Vertical drop-line from tool tip to worktop.
      if (proj.mode === "3d") {
        const tip = fk.position;
        drawLine3D(proj, tip, [tip[0], tip[1], planeZ], "rgba(56, 189, 248, 0.55)", 1.2, [3, 3]);
      }
    }

    function drawRobotArm(proj, rawQ, planeZ, size) {
      const isLive = Array.isArray(rawQ) && rawQ.length >= 6;
      const q = isLive ? rawQ : STANDBY_Q;
      const wantCad = armStyle === "cad" && Boolean(cadRenderer && window.CadRenderer);
      if (wantCad && cadRenderer.getStatus().state === "idle") {
        cadRenderer.load();
      }
      const drawWebglArm = Boolean(wantCad && cadRenderer.ready);
      const drawWebglObjects = Boolean(
        proj.mode === "3d" && showHeightfield && cadRenderer && window.CadRenderer
        && cadRenderer.hasWebGL && cadRenderer.hasObjectMesh
      );

      if (drawWebglArm || drawWebglObjects) {
        const q6 = q.slice(0, 6).map(Number);
        const fk = (drawWebglArm && q6.every(Number.isFinite)) ? A.forward(q6, true) : null;
        if (drawWebglArm && proj.mode === "3d" && fk && Array.isArray(fk.frames)) {
          const pts = [[0, 0, planeZ]].concat(
            fk.frames.map((f) => f.position),
            [fk.position]
          );
          for (let i = 0; i < pts.length - 1; i += 1) {
            drawLine3D(proj,
              [pts[i][0], pts[i][1], planeZ + 0.001],
              [pts[i + 1][0], pts[i + 1][1], planeZ + 0.001],
              "rgba(0, 0, 0, 0.35)", 5);
          }
        }
        const viewProj = proj.mode === "3d"
          ? window.CadRenderer.makeOrbitViewProj(proj.cam, 0.03, 8.0)
          : window.CadRenderer.makeTopDownViewProj(proj.view, size.width, size.height);
        const eyePos = proj.mode === "3d" ? proj.cam.eye : [0.22, 0.0, 2.0];
        const glCanvas = cadRenderer.render(
          viewProj, eyePos, q, canvas.width, canvas.height, isLive ? 1.0 : 0.72,
          { drawArm: drawWebglArm, drawObjects: drawWebglObjects }
        );
        if (glCanvas) {
          ctx.drawImage(glCanvas, 0, 0, size.width, size.height);
        }
        if (drawWebglArm) {
          if (proj.mode === "3d" && fk) {
            const tip = fk.position;
            drawLine3D(proj, tip, [tip[0], tip[1], planeZ], "rgba(56, 189, 248, 0.55)", 1.2, [3, 3]);
          }
          return;
        }
      }
      drawRobotArmUrdf(proj, q, planeZ, isLive);
    }

    function drawMarkers(proj, targets, planeZ) {
      if (!Array.isArray(targets) || !targets.length) return;
      // Draw sequential dashed trajectory connecting vias and markers.
      let prev = null;
      targets.forEach((t) => {
        if (!t || !Array.isArray(t.tip) || t.tip.length < 3) return;
        const vias = Array.isArray(t.via) ? t.via : [];
        for (const v of vias) {
          if (prev) drawLine3D(proj, prev, v, "rgba(78, 161, 255, 0.72)", 1.6, [5, 4]);
          prev = v;
        }
        if (prev) drawLine3D(proj, prev, t.tip, "rgba(248, 250, 252, 0.55)", 1.5, [4, 4]);
        prev = t.tip;
      });

      // Draw each marker pin + vertical stalk down to table plane.
      targets.forEach((t, idx) => {
        if (!t || !Array.isArray(t.tip) || t.tip.length < 3) return;
        const act = t.action || ((idx + 1) % 2 === 1 ? "grasp" : "release");
        const color = (act === "grasp" || act === "press") ? "#f0b429"
          : (act === "release" ? "#45c98a" : "#4ea1ff");
        if (proj.mode === "3d") {
          drawLine3D(proj, t.tip, [t.tip[0], t.tip[1], planeZ], color, 1.5, [2, 2]);
          const foot = proj.project([t.tip[0], t.tip[1], planeZ]);
          if (foot) {
            ctx.beginPath();
            ctx.arc(foot.x, foot.y, 3, 0, Math.PI * 2);
            ctx.fillStyle = color;
            ctx.fill();
          }
        }
        const sp = proj.project(t.tip);
        if (sp) {
          ctx.save();
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, 11, 0, Math.PI * 2);
          ctx.fillStyle = "rgba(11, 13, 16, 0.78)";
          ctx.strokeStyle = color;
          ctx.lineWidth = 2;
          ctx.fill();
          ctx.stroke();
          ctx.fillStyle = color;
          ctx.font = "700 11px system-ui, -apple-system, sans-serif";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(String(idx + 1), sp.x, sp.y + 0.5);
          ctx.restore();
        }
        (Array.isArray(t.via) ? t.via : []).forEach((v, vi) => {
          const vp = proj.project(v);
          if (!vp) return;
          ctx.save();
          ctx.beginPath();
          ctx.arc(vp.x, vp.y, 8, 0, Math.PI * 2);
          ctx.fillStyle = "rgba(11, 13, 16, 0.78)";
          ctx.strokeStyle = "#4ea1ff";
          ctx.setLineDash([3, 2]);
          ctx.lineWidth = 1.6;
          ctx.fill();
          ctx.stroke();
          ctx.fillStyle = "#4ea1ff";
          ctx.font = "700 9.5px system-ui, -apple-system, sans-serif";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText((idx + 1) + String.fromCharCode(97 + vi), vp.x, vp.y + 0.5);
          ctx.restore();
        });
      });
    }

    function drawHoverReticle(proj, planeZ) {
      if (!hoverPoint) return;
      const sp = proj.project(hoverPoint);
      if (!sp) return;
      const objH = showHeightfield ? sampleHeightAt(heightfield, hoverPoint[0], hoverPoint[1]) : 0;
      if (proj.mode === "3d") {
        drawLine3D(proj, hoverPoint, [hoverPoint[0], hoverPoint[1], planeZ],
          "rgba(56, 189, 248, 0.65)", 1, [2, 2]);
        if (objH >= 0.01) {
          drawLine3D(proj,
            [hoverPoint[0], hoverPoint[1], planeZ],
            [hoverPoint[0], hoverPoint[1], planeZ + objH],
            "rgba(250, 204, 21, 0.9)", 2.2);
        }
      }
      ctx.save();
      ctx.strokeStyle = "rgba(56, 189, 248, 0.9)";
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, 6, 0, Math.PI * 2);
      ctx.moveTo(sp.x - 10, sp.y); ctx.lineTo(sp.x + 10, sp.y);
      ctx.moveTo(sp.x, sp.y - 10); ctx.lineTo(sp.x, sp.y + 10);
      ctx.stroke();
      const label = "x=" + (hoverPoint[0] * 100).toFixed(1)
        + " y=" + (hoverPoint[1] * 100).toFixed(1)
        + " z=" + (hoverPoint[2] * 100).toFixed(1) + " cm"
        + (objH >= 0.01 ? (" · obj H=" + (objH * 100).toFixed(1) + " cm") : "");
      ctx.font = "600 11px ui-monospace, SFMono-Regular, Consolas, monospace";
      const tw = ctx.measureText(label).width;
      const bx = clamp(sp.x + 12, 8, canvas.getBoundingClientRect().width - tw - 18);
      const by = clamp(sp.y - 24, 8, canvas.getBoundingClientRect().height - 26);
      ctx.fillStyle = "rgba(11, 13, 16, 0.85)";
      ctx.fillRect(bx, by, tw + 12, 20);
      ctx.fillStyle = "#bae6fd";
      ctx.fillText(label, bx + 6, by + 13.5);
      ctx.restore();
    }

    function render(now) {
      rafId = 0;
      if (!active) return;
      // Cap at ~20 fps so dual video readback + 3D render stays light on CPU.
      if (now && lastDrawAt && (now - lastDrawAt) < 48) {
        rafId = requestAnimationFrame(render);
        return;
      }
      lastDrawAt = now || performance.now();

      const size = sizeCanvas();
      ctx.fillStyle = "#0b0e13";
      ctx.fillRect(0, 0, size.width, size.height);

      const config = getConfig();
      const planeZ = Number((config && config.plane_z) || 0);
      const height = Number(getHeight() || 0);
      const cams = getCameras() || [];
      const fusedCount = fuseTableTexture(cams, planeZ);
      const proj = currentProjector(size);

      drawTablePlane(proj, planeZ);
      drawGridAndAxes(proj, planeZ);
      drawBaseTags(proj, config);
      drawHeightfield(proj, planeZ);
      drawReachBand(proj, config, height);
      drawCameraFrustums(proj, cams, planeZ);
      drawRobotArm(proj, getArmJoints(), planeZ, size);
      drawHeightfieldLabels(proj);
      drawMarkers(proj, getMarkers(), planeZ);
      drawHoverReticle(proj, planeZ);

      // Subtle footer legend inside the fused canvas.
      const modeText = viewMode === "3d"
        ? "3D orbit · drag rotate · scroll zoom · click to target"
        : "Top-down BEV · scroll zoom · drag pan · click to target";
      const srcText = fusedCount === 0
        ? "no calibrated camera feed yet"
        : (sourceFilter === "fused"
          ? ("fused " + fusedCount + " cam" + (fusedCount === 1 ? "" : "s"))
          : (sourceFilter + " only"));
      const armTag = armStyle === "cad"
        ? (cadRenderer && cadRenderer.ready ? "CAD" : "CAD loading…")
        : "URDF";
      const resTag = (heightfield && heightfield.meshes && heightfield.meshes.length)
        ? (" (" + (heightfield.meshes[0].step * 1000).toFixed(1) + "mm GL)")
        : "";
      const objTag = showHeightfield
        ? (heightfield ? (" · 3D: " + heightfield.objects.length + " obj" + resTag) : " · 3D: scanning")
        : "";
      ctx.font = "500 11px system-ui, -apple-system, sans-serif";
      ctx.fillStyle = "rgba(148, 163, 184, 0.85)";
      ctx.fillText(srcText + " · " + armTag + objTag + " · " + modeText, 10, size.height - 10);

      rafId = requestAnimationFrame(render);
    }

    /* -------------------------------------------------- pointer controls */

    let drag = null;
    canvas.addEventListener("pointerdown", (e) => {
      if (!active) return;
      canvas.setPointerCapture(e.pointerId);
      drag = {
        id: e.pointerId,
        startX: e.clientX,
        startY: e.clientY,
        lastX: e.clientX,
        lastY: e.clientY,
        moved: false,
        pan: e.button === 2 || e.shiftKey,
      };
    });

    canvas.addEventListener("pointermove", (e) => {
      if (!active) return;
      const rect = canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      if (drag && drag.id === e.pointerId) {
        const dx = e.clientX - drag.lastX;
        const dy = e.clientY - drag.lastY;
        drag.lastX = e.clientX;
        drag.lastY = e.clientY;
        if (Math.hypot(e.clientX - drag.startX, e.clientY - drag.startY) >= 6) {
          drag.moved = true;
        }
        if (drag.moved) {
          if (viewMode === "3d") {
            if (drag.pan) {
              const panScale = orbit.distance * 0.0014;
              const cam = makeOrbitCamera(orbit, rect.width, rect.height);
              orbit.target = add3(orbit.target, scale3(cam.right, -dx * panScale));
              orbit.target = add3(orbit.target, scale3(cam.up, dy * panScale));
            } else {
              orbit.yaw -= dx * 0.008;
              orbit.pitch = clamp(orbit.pitch + dy * 0.008, 0.12, 1.50);
            }
          } else {
            const view = makeTopDownView(BOUNDS, topPan, topZoom, rect.width, rect.height);
            topPan.y += dx / view.scale;
            topPan.x += dy / view.scale;
          }
        }
        return;
      }
      // Hover coordinate readout.
      const config = getConfig();
      const planeZ = Number((config && config.plane_z) || 0);
      const z = planeZ + Number(getHeight() || 0);
      const proj = currentProjector({ width: rect.width, height: rect.height });
      const pt = proj.unproject(sx, sy, z);
      if (pt && pt[0] >= BOUNDS.xMin && pt[0] <= BOUNDS.xMax
          && pt[1] >= BOUNDS.yMin && pt[1] <= BOUNDS.yMax) {
        hoverPoint = pt;
        if (onHover) onHover(pt);
      } else {
        hoverPoint = null;
      }
    });

    canvas.addEventListener("pointerup", (e) => {
      if (!drag || drag.id !== e.pointerId) return;
      const wasClick = !drag.moved && e.button === 0;
      drag = null;
      if (wasClick && onPick) {
        const rect = canvas.getBoundingClientRect();
        const sx = e.clientX - rect.left;
        const sy = e.clientY - rect.top;
        const config = getConfig();
        const planeZ = Number((config && config.plane_z) || 0);
        const z = planeZ + Number(getHeight() || 0);
        const proj = currentProjector({ width: rect.width, height: rect.height });
        const pt = proj.unproject(sx, sy, z);
        if (pt && pt[0] >= BOUNDS.xMin && pt[0] <= BOUNDS.xMax
            && pt[1] >= BOUNDS.yMin && pt[1] <= BOUNDS.yMax) {
          let objH = showHeightfield ? sampleHeightAt(heightfield, pt[0], pt[1]) : 0;
          if (!objH && showHeightfield && heightfield) {
            const pt0 = proj.unproject(sx, sy, planeZ);
            if (pt0) objH = sampleHeightAt(heightfield, pt0[0], pt0[1]);
          }
          onPick({ tip: pt, x: pt[0], y: pt[1], z: pt[2], objectHeightM: objH });
        }
      }
    });

    canvas.addEventListener("pointerleave", () => { hoverPoint = null; });
    canvas.addEventListener("contextmenu", (e) => { if (active) e.preventDefault(); });
    canvas.addEventListener("dblclick", () => { if (active) resetCamera(); });
    canvas.addEventListener("wheel", (e) => {
      if (!active) return;
      e.preventDefault();
      const factor = e.deltaY > 0 ? 1.1 : 0.91;
      if (viewMode === "3d") {
        orbit.distance = clamp(orbit.distance * factor, 0.35, 2.6);
      } else {
        topZoom = clamp(topZoom / factor, 0.6, 3.5);
      }
    }, { passive: false });

    return {
      start: function () {
        if (active) return;
        active = true;
        if (!rafId) rafId = requestAnimationFrame(render);
      },
      stop: function () {
        active = false;
        if (rafId) {
          cancelAnimationFrame(rafId);
          rafId = 0;
        }
      },
      setMode: function (mode) {
        viewMode = mode === "3d" ? "3d" : "topdown";
      },
      setSource: function (src) {
        sourceFilter = (src === "cam1" || src === "cam2") ? src : "fused";
      },
      setArmStyle: function (style) {
        armStyle = style === "urdf" ? "urdf" : "cad";
        if (armStyle === "cad" && cadRenderer && cadRenderer.getStatus().state === "idle") {
          cadRenderer.load();
        }
      },
      setHeightfield: function (doc) {
        heightfield = doc ? decodeHeightfield(doc) : null;
        if (cadRenderer && typeof cadRenderer.setObjectMeshes === "function") {
          cadRenderer.setObjectMeshes(heightfield ? heightfield.meshes : []);
        }
      },
      setShowHeightfield: function (on) {
        showHeightfield = !!on;
      },
      sampleHeightAt: function (x, y) {
        return sampleHeightAt(heightfield, x, y);
      },
      resetCamera: resetCamera,
      get mode() { return viewMode; },
      get source() { return sourceFilter; },
      get armStyle() { return armStyle; },
      get showHeightfield() { return showHeightfield; },
      get heightfield() { return heightfield; },
      get cadStatus() { return cadRenderer ? cadRenderer.getStatus() : { state: "unavailable" }; },
      get active() { return active; },
    };
  }

  const exported = {
    create: create,
    BOUNDS: BOUNDS,
    TEX_W: TEX_W,
    TEX_H: TEX_H,
    makeOrbitCamera: makeOrbitCamera,
    projectOrbit: projectOrbit,
    unprojectOrbitToPlane: unprojectOrbitToPlane,
    makeTopDownView: makeTopDownView,
    projectTopDown: projectTopDown,
    unprojectTopDown: unprojectTopDown,
    buildTableLut: buildTableLut,
    cameraFrustumCorners: cameraFrustumCorners,
    projectBaseToVideoPixel: projectBaseToVideoPixel,
    decodeHeightfield: decodeHeightfield,
    sampleHeightAt: sampleHeightAt,
  };
  if (typeof window !== "undefined") window.FusedView = exported;
  if (typeof module !== "undefined" && module.exports) module.exports = exported;
})();

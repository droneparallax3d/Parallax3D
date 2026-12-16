// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { LineSegments2 } from "three/examples/jsm/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/examples/jsm/lines/LineSegmentsGeometry.js";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";

/** One solved camera in the viewer frame (map coordinates minus [ref x, ref y, ground]); z is up. */
export type VCam = { name: string; K: number[][]; R: number[][]; C_local: number[]; w: number; h: number; inlier?: boolean };
export type VPoints = { xyz: Float32Array; rgb: Uint8Array; idx?: Uint32Array | null };
export type VGcp = { label: string; position_local?: number[] };

export type ViewerShow = { cameras: boolean; photos: boolean; tie: boolean; gcps: boolean; rays: boolean; cloud: boolean; mesh: boolean; live: boolean };

type Props = {
  cams: VCam[];
  tie: VPoints | null;
  gcps: VGcp[] | null;
  dense: VPoints | null;
  live: VPoints | null;
  meshUrl: string | null;
  meshShift: number[] | null;
  show: ViewerShow;
  thumbUrl: (name: string) => string;
  selected: string | null;
  /** Rays: tie-point rows (sparse.npz rows) the selected camera sees; drawn from the camera to each point. */
  rayRows: number[] | null;
  onCameraClick?: (name: string | null) => void;
  onMeshState?: (state: "loading" | "on" | "error", detail?: string) => void;
  /** Pixels to raise the axis icon and the Fit view button (a card sits in the bottom-right corner). */
  lift?: number;
};

// Raw sRGB values: the point shaders write colours as they are (same as the photo colours of the points).
const BLUE = { r: 0x2f / 255, g: 0x7c / 255, b: 0xf6 / 255 };
const RED = { r: 0xef / 255, g: 0x44 / 255, b: 0x44 / 255 };
const FRUSTUM = "#3ddc84";
const GCP = { r: 0xff / 255, g: 0x9f / 255, b: 0x1c / 255 };
const MAX_TEXTURES = 400;
const TEX_PARALLEL = 6;

// Points whose size follows distance, never below a few pixels.
const pointsVS = `
  attribute vec3 color;
  uniform float uSize; uniform float uScale; uniform float uMin; uniform float uMax;
  varying vec3 vColor;
  void main() {
    vColor = color;
    vec4 mv = modelViewMatrix * vec4(position, 1.0);
    gl_PointSize = clamp(uSize * uScale / max(-mv.z, 1e-3), uMin, uMax);
    gl_Position = projectionMatrix * mv;
  }`;
const roundFS = `
  varying vec3 vColor; uniform float uRing;
  void main() {
    vec2 p = gl_PointCoord - 0.5; float r = length(p);
    if (r > 0.5) discard;
    vec3 c = (uRing > 0.5 && r > 0.36) ? vec3(0.04, 0.06, 0.09) : vColor;
    gl_FragColor = vec4(c, 1.0);
  }`;
const squareFS = `
  varying vec3 vColor;
  void main() { gl_FragColor = vec4(vColor, 1.0); }`;
const diamondFS = `
  varying vec3 vColor;
  void main() {
    vec2 p = abs(gl_PointCoord - 0.5);
    if (p.x + p.y > 0.5) discard;
    vec3 c = (p.x + p.y > 0.38) ? vec3(1.0) : vColor;
    gl_FragColor = vec4(c, 1.0);
  }`;

function pointsMaterial(fs: string, min: number, max: number, ring = false) {
  return new THREE.ShaderMaterial({
    uniforms: { uSize: { value: 1 }, uScale: { value: 1 }, uMin: { value: min }, uMax: { value: max }, uRing: { value: ring ? 1 : 0 } },
    vertexShader: pointsVS,
    fragmentShader: fs,
    depthTest: true,
  });
}

function colorsFrom(rgb: Uint8Array) {
  const c = new Float32Array(rgb.length);
  for (let i = 0; i < rgb.length; i++) c[i] = rgb[i] / 255;
  return c;
}

/** Image corner (u, v) of a camera, `depth` in front of it: C + depth * R^T * inv(K) * [u, v, 1]. */
function corner(cam: VCam, u: number, v: number, depth: number): [number, number, number] {
  const K = cam.K, R = cam.R;
  const x = (u - K[0][2]) / K[0][0];
  const y = (v - K[1][2]) / K[1][1];
  const d = [x, y, 1];
  const w = [0, 1, 2].map((j) => R[0][j] * d[0] + R[1][j] * d[1] + R[2][j] * d[2]);
  return [cam.C_local[0] + depth * w[0], cam.C_local[1] + depth * w[1], cam.C_local[2] + depth * w[2]];
}

function disposeTree(o: THREE.Object3D) {
  o.traverse((n) => {
    const m = n as THREE.Mesh;
    m.geometry?.dispose?.();
    const mats = m.material;
    for (const mat of Array.isArray(mats) ? mats : mats ? [mats] : []) {
      for (const v of Object.values(mat)) if (v instanceof THREE.Texture) v.dispose();
      mat.dispose();
    }
  });
}

function clear(g: THREE.Group) {
  for (const ch of [...g.children]) {
    disposeTree(ch);
    g.remove(ch);
  }
}

type Api = {
  render: () => void;
  groups: Record<"cams" | "frustums" | "photos" | "tie" | "gcps" | "rays" | "cloud" | "mesh" | "live" | "sel", THREE.Group>;
  setScaleFrom: (radius: number) => void;
  fit: () => void;
  state: { radius: number; centre: THREE.Vector3; depth: number; camPos: Float32Array; camNames: string[]; tieBuf: Map<number, number> };
  camera: THREE.PerspectiveCamera;
  renderer: THREE.WebGLRenderer;
  materials: THREE.ShaderMaterial[];
  lineMats: LineMaterial[];
  labels: HTMLDivElement;
};

/** The Process 3D view: real cameras (with frustum and photo), tie points, GCPs, rays, dense cloud and mesh. */
export default function ViewerScene(props: Props) {
  const { cams, tie, gcps, dense, live, meshUrl, meshShift, show, thumbUrl, selected, rayRows, onCameraClick, onMeshState } = props;
  const lift = props.lift ?? 0;
  const liftRef = useRef(lift);
  liftRef.current = lift;
  const host = useRef<HTMLDivElement | null>(null);
  const tipRef = useRef<HTMLDivElement | null>(null);
  const labelsRef = useRef<HTMLDivElement | null>(null);
  const apiRef = useRef<Api | null>(null);
  const [failed, setFailed] = useState(false);
  const clickCb = useRef(onCameraClick);
  clickCb.current = onCameraClick;
  const meshCb = useRef(onMeshState);
  meshCb.current = onMeshState;
  const thumbRef = useRef(thumbUrl);
  thumbRef.current = thumbUrl;
  const gcpRef = useRef<VGcp[]>([]);

  // ---- scene, renderer, controls, picking, gizmo (once)
  useEffect(() => {
    const el = host.current;
    if (!el) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch {
      setFailed(true);
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.autoClear = false;
    el.appendChild(renderer.domElement);
    renderer.domElement.style.cssText = "position:absolute;inset:0;width:100%;height:100%;display:block";
    const scene = new THREE.Scene();
    scene.add(new THREE.AmbientLight(0xffffff, 1.1));
    const sun = new THREE.DirectionalLight(0xffffff, 0.5);
    sun.position.set(0.4, -0.6, 1);
    scene.add(sun);
    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1e6);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = false;
    controls.screenSpacePanning = true;
    controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };

    const names = ["cams", "frustums", "photos", "tie", "gcps", "rays", "cloud", "mesh", "live", "sel"] as const;
    const groups = Object.fromEntries(names.map((n) => {
      const g = new THREE.Group();
      g.name = n;
      scene.add(g);
      return [n, g];
    })) as Api["groups"];

    // axis gizmo, drawn in the bottom-right corner with the main camera's rotation
    const gScene = new THREE.Scene();
    const gCam = new THREE.OrthographicCamera(-1.6, 1.6, 1.6, -1.6, 0.1, 10);
    gCam.up.set(0, 0, 1);
    const axis = (dir: THREE.Vector3, color: number, text: string) => {
      gScene.add(new THREE.ArrowHelper(dir, new THREE.Vector3(), 1, color, 0.28, 0.16));
      const c = document.createElement("canvas");
      c.width = c.height = 64;
      const g2 = c.getContext("2d");
      if (g2) {
        g2.fillStyle = "#" + new THREE.Color(color).getHexString();
        g2.font = "bold 44px Inter, sans-serif";
        g2.textAlign = "center";
        g2.textBaseline = "middle";
        g2.fillText(text, 32, 34);
      }
      const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false }));
      s.position.copy(dir.clone().multiplyScalar(1.35));
      s.scale.set(0.5, 0.5, 0.5);
      gScene.add(s);
    };
    axis(new THREE.Vector3(1, 0, 0), 0xef4444, "X");
    axis(new THREE.Vector3(0, 1, 0), 0x22c55e, "Y");
    axis(new THREE.Vector3(0, 0, 1), 0x3b82f6, "Z");

    const materials: THREE.ShaderMaterial[] = [];
    const lineMats: LineMaterial[] = [];
    const state: Api["state"] = { radius: 1, centre: new THREE.Vector3(), depth: 1, camPos: new Float32Array(0), camNames: [], tieBuf: new Map() };

    let w = 1, h = 1;
    const render = () => {
      renderer.setViewport(0, 0, w, h);
      renderer.setScissorTest(false);
      renderer.clear();
      renderer.render(scene, camera);
      // gizmo
      const s = Math.min(110, Math.max(70, Math.round(Math.min(w, h) * 0.14)));
      gCam.position.copy(new THREE.Vector3().subVectors(camera.position, controls.target).normalize().multiplyScalar(4));
      gCam.lookAt(0, 0, 0);
      renderer.setScissorTest(true);
      renderer.setScissor(w - s - 14, 14 + liftRef.current, s, s);
      renderer.setViewport(w - s - 14, 14 + liftRef.current, s, s);
      renderer.clearDepth();
      renderer.render(gScene, gCam);
      renderer.setScissorTest(false);
      // GCP labels follow their markers
      const lab = labelsRef.current;
      if (lab) {
        const kids = lab.children;
        const v = new THREE.Vector3();
        gcpRef.current.forEach((g, i) => {
          const d = kids[i] as HTMLElement | undefined;
          if (!d) return;
          if (!g.position_local || !groups.gcps.visible) {
            d.style.display = "none";
            return;
          }
          v.set(g.position_local[0], g.position_local[1], g.position_local[2]).project(camera);
          if (v.z > 1 || v.z < -1) {
            d.style.display = "none";
            return;
          }
          d.style.display = "block";
          d.style.transform = `translate(${((v.x + 1) / 2) * w + 10}px, ${((1 - v.y) / 2) * h - 9}px)`;
        });
      }
    };
    controls.addEventListener("change", render);

    const resize = () => {
      w = Math.max(1, el.clientWidth);
      h = Math.max(1, el.clientHeight);
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      for (const m of materials) m.uniforms.uScale.value = Math.max(w, h) / (2 * Math.tan((camera.fov * Math.PI) / 360));
      for (const m of lineMats) m.resolution.set(w, h);
      render();
    };
    const ro = new ResizeObserver(resize);
    ro.observe(el);

    const setScaleFrom = (radius: number) => {
      // world size of a point: about 1/600 of the scene, shown at 2 px minimum
      for (const m of materials) {
        m.uniforms.uScale.value = Math.max(w, h) / (2 * Math.tan((camera.fov * Math.PI) / 360));
      }
      state.radius = radius;
    };

    // Fit: the whole block in view, looking along its short side, tilted about 35 degrees.
    const fit = () => {
      const box = new THREE.Box3();
      for (const g of [groups.cams, groups.tie]) if (g.children.length) box.expandByObject(g);
      if (box.isEmpty()) return;
      const centre = box.getCenter(new THREE.Vector3());
      const size = box.getSize(new THREE.Vector3());
      const radius = Math.max(size.length() / 2, 1);
      const alongX = size.x >= size.y;
      const tilt = (35 * Math.PI) / 180;
      const fov = (camera.fov * Math.PI) / 180;
      const fovH = 2 * Math.atan(Math.tan(fov / 2) * camera.aspect);
      const dist = (radius / Math.sin(Math.min(fov, fovH) / 2)) * 0.95;
      const dir = alongX ? new THREE.Vector3(0, -Math.cos(tilt), Math.sin(tilt)) : new THREE.Vector3(-Math.cos(tilt), 0, Math.sin(tilt));
      controls.target.copy(centre);
      camera.position.copy(centre.clone().add(dir.multiplyScalar(dist)));
      camera.near = Math.max(dist / 2000, 0.01);
      camera.far = dist * 50;
      camera.updateProjectionMatrix();
      state.centre = centre;
      setScaleFrom(radius);
      controls.update();
      render();
    };

    // ---- picking: nearest camera (or point for double-click) on screen
    const project = (x: number, y: number, z: number, out: THREE.Vector3) => out.set(x, y, z).project(camera);
    const pickCamera = (cx: number, cy: number, maxPx = 12): number => {
      if (!groups.cams.visible) return -1;
      const rect = renderer.domElement.getBoundingClientRect();
      const p = state.camPos;
      const v = new THREE.Vector3();
      let best = -1, bestD = maxPx;
      for (let i = 0; i < p.length / 3; i++) {
        project(p[i * 3], p[i * 3 + 1], p[i * 3 + 2], v);
        if (v.z < -1 || v.z > 1) continue;
        const d = Math.hypot(rect.left + ((v.x + 1) / 2) * rect.width - cx, rect.top + ((1 - v.y) / 2) * rect.height - cy);
        if (d < bestD) {
          bestD = d;
          best = i;
        }
      }
      return best;
    };
    const pickPoint = (cx: number, cy: number): THREE.Vector3 | null => {
      const rect = renderer.domElement.getBoundingClientRect();
      const v = new THREE.Vector3();
      let best: THREE.Vector3 | null = null, bestD = 10, bestZ = 2;
      for (const g of [groups.cloud, groups.live, groups.tie]) {
        if (!g.visible) continue;
        g.traverse((o) => {
          const pts = o as THREE.Points;
          if (!pts.isPoints) return;
          const a = pts.geometry.getAttribute("position");
          const step = Math.max(1, Math.floor(a.count / 300000));
          for (let i = 0; i < a.count; i += step) {
            v.fromBufferAttribute(a, i).project(camera);
            if (v.z < -1 || v.z > 1) continue;
            const d = Math.hypot(rect.left + ((v.x + 1) / 2) * rect.width - cx, rect.top + ((1 - v.y) / 2) * rect.height - cy);
            if (d < bestD || (d < 10 && Math.abs(d - bestD) < 1 && v.z < bestZ)) {
              bestD = d;
              bestZ = v.z;
              best = new THREE.Vector3().fromBufferAttribute(a, i);
            }
          }
        });
      }
      return best;
    };
    let down: [number, number] | null = null;
    const onDown = (e: PointerEvent) => {
      down = [e.clientX, e.clientY];
    };
    const onUp = (e: PointerEvent) => {
      const d = down;
      down = null;
      if (!d || e.button !== 0 || Math.hypot(e.clientX - d[0], e.clientY - d[1]) > 5) return;
      const i = pickCamera(e.clientX, e.clientY);
      clickCb.current?.(i >= 0 ? state.camNames[i] : null);
    };
    const onDbl = (e: MouseEvent) => {
      const i = pickCamera(e.clientX, e.clientY);
      const p = i >= 0 ? new THREE.Vector3(state.camPos[i * 3], state.camPos[i * 3 + 1], state.camPos[i * 3 + 2]) : pickPoint(e.clientX, e.clientY);
      if (!p) return;
      const shift = p.clone().sub(controls.target);
      controls.target.add(shift);
      camera.position.add(shift);
      controls.update();
      render();
    };
    let hoverRaf = 0;
    const onMove = (e: PointerEvent) => {
      if (hoverRaf || e.buttons) return;
      hoverRaf = requestAnimationFrame(() => {
        hoverRaf = 0;
        const tip = tipRef.current;
        if (!tip) return;
        const i = pickCamera(e.clientX, e.clientY, 10);
        if (i < 0) {
          tip.style.display = "none";
          renderer.domElement.style.cursor = "";
          return;
        }
        const rect = el.getBoundingClientRect();
        tip.textContent = state.camNames[i];
        tip.style.display = "block";
        tip.style.transform = `translate(${e.clientX - rect.left + 14}px, ${e.clientY - rect.top - 30}px)`;
        renderer.domElement.style.cursor = "pointer";
      });
    };
    const onLeave = () => {
      if (tipRef.current) tipRef.current.style.display = "none";
    };
    renderer.domElement.addEventListener("pointerdown", onDown);
    renderer.domElement.addEventListener("pointerup", onUp);
    renderer.domElement.addEventListener("dblclick", onDbl);
    renderer.domElement.addEventListener("pointermove", onMove);
    renderer.domElement.addEventListener("pointerleave", onLeave);

    apiRef.current = { render, groups, setScaleFrom, fit, state, camera, renderer, materials, lineMats, labels: labelsRef.current as HTMLDivElement };
    resize();
    return () => {
      ro.disconnect();
      cancelAnimationFrame(hoverRaf);
      renderer.domElement.removeEventListener("pointerdown", onDown);
      renderer.domElement.removeEventListener("pointerup", onUp);
      renderer.domElement.removeEventListener("dblclick", onDbl);
      renderer.domElement.removeEventListener("pointermove", onMove);
      renderer.domElement.removeEventListener("pointerleave", onLeave);
      controls.dispose();
      for (const g of Object.values(groups)) clear(g);
      disposeTree(gScene);
      renderer.dispose();
      renderer.domElement.remove();
      apiRef.current = null;
    };
  }, []);

  // ---- cameras: dots, frustums, photos on the image plane (lazy)
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    const { groups, state } = a;
    clear(groups.cams);
    clear(groups.frustums);
    clear(groups.photos);
    let alive = true;
    if (!cams.length) {
      state.camPos = new Float32Array(0);
      state.camNames = [];
      a.render();
      return;
    }
    // frustum depth: about 2.5 % of the camera block
    const box = new THREE.Box3();
    for (const c of cams) box.expandByPoint(new THREE.Vector3(c.C_local[0], c.C_local[1], c.C_local[2]));
    const diag = Math.max(box.getSize(new THREE.Vector3()).length(), 1);
    const depth = diag * 0.025;
    state.depth = depth;

    const pos = new Float32Array(cams.length * 3);
    const col = new Float32Array(cams.length * 3);
    cams.forEach((c, i) => {
      pos.set(c.C_local, i * 3);
      const k = c.inlier === false ? RED : BLUE;
      col.set([k.r, k.g, k.b], i * 3);
    });
    state.camPos = pos;
    state.camNames = cams.map((c) => c.name);
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    g.setAttribute("color", new THREE.BufferAttribute(col, 3));
    const m = pointsMaterial(roundFS, 7, 11, true);
    m.uniforms.uSize.value = diag * 0.012;
    a.materials.push(m);
    const dots = new THREE.Points(g, m);
    dots.renderOrder = 3;
    groups.cams.add(dots);

    const seg: number[] = [];
    const planes: Array<{ cam: VCam; mesh: THREE.Mesh; dist: number }> = [];
    for (const c of cams) {
      const tl = corner(c, 0, 0, depth), tr = corner(c, c.w, 0, depth), br = corner(c, c.w, c.h, depth), bl = corner(c, 0, c.h, depth);
      const C = c.C_local as [number, number, number];
      for (const q of [tl, tr, br, bl]) seg.push(...C, ...q);
      seg.push(...tl, ...tr, ...tr, ...br, ...br, ...bl, ...bl, ...tl);
      const pg = new THREE.BufferGeometry();
      pg.setAttribute("position", new THREE.BufferAttribute(new Float32Array([...tl, ...tr, ...br, ...bl]), 3));
      pg.setAttribute("uv", new THREE.BufferAttribute(new Float32Array([0, 1, 1, 1, 1, 0, 0, 0]), 2));
      pg.setIndex([0, 3, 1, 1, 3, 2]);
      const pm = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide, transparent: true, opacity: 0.96, depthWrite: true });
      const mesh = new THREE.Mesh(pg, pm);
      mesh.visible = false;          // shown once its real photo has loaded
      groups.photos.add(mesh);
      planes.push({ cam: c, mesh, dist: 0 });
    }
    const lg = new THREE.BufferGeometry();
    lg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(seg), 3));
    groups.frustums.add(new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: FRUSTUM, transparent: true, opacity: 0.85 })));

    a.fit();

    // photos: nearest to the view first, a few at a time, at most MAX_TEXTURES
    const camPos = a.camera.position;
    for (const p of planes) p.dist = camPos.distanceTo(new THREE.Vector3(...(p.cam.C_local as [number, number, number])));
    const queue = [...planes].sort((x, y) => x.dist - y.dist).slice(0, MAX_TEXTURES);
    const loader = new THREE.TextureLoader();
    let active = 0;
    const next = () => {
      while (alive && active < TEX_PARALLEL && queue.length) {
        const p = queue.shift()!;
        active++;
        loader.load(
          thumbRef.current(p.cam.name),
          (tex) => {
            active--;
            if (!alive) {
              tex.dispose();
              return;
            }
            tex.colorSpace = THREE.SRGBColorSpace;
            tex.minFilter = THREE.LinearFilter;
            tex.generateMipmaps = false;
            const mat = p.mesh.material as THREE.MeshBasicMaterial;
            mat.map = tex;
            mat.needsUpdate = true;
            p.mesh.visible = true;
            apiRef.current?.render();
            next();
          },
          undefined,
          () => {
            active--;
            next();
          },
        );
      }
    };
    next();
    return () => {
      alive = false;
    };
  }, [cams]);

  // ---- selected camera: thick bright outline and a bigger dot
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.sel);
    a.lineMats.length = 0;
    const c = selected ? cams.find((x) => x.name === selected) : null;
    if (c) {
      const d = a.state.depth;
      const tl = corner(c, 0, 0, d), tr = corner(c, c.w, 0, d), br = corner(c, c.w, c.h, d), bl = corner(c, 0, c.h, d);
      const C = c.C_local as [number, number, number];
      const seg = [...C, ...tl, ...C, ...tr, ...C, ...br, ...C, ...bl, ...tl, ...tr, ...tr, ...br, ...br, ...bl, ...bl, ...tl];
      const geo = new LineSegmentsGeometry();
      geo.setPositions(seg);
      const mat = new LineMaterial({ color: 0xb7ffd6, linewidth: 3.2 });
      const el = host.current;
      mat.resolution.set(el?.clientWidth || 1, el?.clientHeight || 1);
      a.lineMats.push(mat);
      a.groups.sel.add(new LineSegments2(geo, mat));
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(C), 3));
      g.setAttribute("color", new THREE.BufferAttribute(new Float32Array([1, 1, 1]), 3));
      const m = pointsMaterial(roundFS, 13, 16, true);
      a.groups.sel.add(new THREE.Points(g, m));
    }
    a.render();
  }, [selected, cams]);

  // ---- tie points (real colours)
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.tie);
    a.state.tieBuf = new Map();
    if (tie && tie.xyz.length) {
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(tie.xyz, 3));
      g.setAttribute("color", new THREE.BufferAttribute(colorsFrom(tie.rgb), 3));
      const m = pointsMaterial(squareFS, 2, 6);
      a.materials.push(m);
      const pts = new THREE.Points(g, m);
      a.groups.tie.add(pts);
      if (tie.idx) tie.idx.forEach((row, i) => a.state.tieBuf.set(row, i));
      const box = new THREE.Box3().setFromBufferAttribute(g.getAttribute("position") as THREE.BufferAttribute);
      m.uniforms.uSize.value = Math.max(box.getSize(new THREE.Vector3()).length(), 1) / 900;
      if (!a.groups.cams.children.length) a.fit();
      a.setScaleFrom(a.state.radius);
    }
    a.render();
  }, [tie]);

  // ---- GCP markers (orange diamonds) + labels
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.gcps);
    const list = (gcps ?? []).filter((g) => g.position_local);
    gcpRef.current = gcps ?? [];
    if (list.length) {
      const pos = new Float32Array(list.length * 3);
      const col = new Float32Array(list.length * 3);
      list.forEach((g, i) => {
        pos.set(g.position_local as number[], i * 3);
        col.set([GCP.r, GCP.g, GCP.b], i * 3);
      });
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      geo.setAttribute("color", new THREE.BufferAttribute(col, 3));
      const m = pointsMaterial(diamondFS, 16, 16);
      const p = new THREE.Points(geo, m);
      p.renderOrder = 4;
      a.groups.gcps.add(p);
    }
    a.render();
  }, [gcps]);

  // ---- rays: selected camera -> each tie point it sees
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.rays);
    const c = selected ? cams.find((x) => x.name === selected) : null;
    if (c && rayRows && rayRows.length && tie) {
      const seg = new Float32Array(rayRows.length * 6);
      let k = 0;
      for (const row of rayRows) {
        const i = a.state.tieBuf.get(row);
        if (i === undefined) continue;
        seg.set(c.C_local, k);
        seg.set([tie.xyz[i * 3], tie.xyz[i * 3 + 1], tie.xyz[i * 3 + 2]], k + 3);
        k += 6;
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(seg.subarray(0, k), 3));
      a.groups.rays.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: FRUSTUM, transparent: true, opacity: 0.35 })));
    }
    a.render();
  }, [selected, rayRows, cams, tie]);

  // ---- dense cloud (final, decimated) and live dense points
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.cloud);
    if (dense && dense.xyz.length) {
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(dense.xyz, 3));
      g.setAttribute("color", new THREE.BufferAttribute(colorsFrom(dense.rgb), 3));
      const m = pointsMaterial(squareFS, 1.5, 5);
      m.uniforms.uSize.value = Math.max(a.state.radius, 1) / 1400;
      a.materials.push(m);
      a.setScaleFrom(a.state.radius);
      a.groups.cloud.add(new THREE.Points(g, m));
    }
    a.render();
  }, [dense]);
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.live);
    if (live && live.xyz.length) {
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(live.xyz, 3));
      g.setAttribute("color", new THREE.BufferAttribute(colorsFrom(live.rgb), 3));
      const m = pointsMaterial(squareFS, 2, 5);
      m.uniforms.uSize.value = Math.max(a.state.radius, 1) / 1000;
      a.materials.push(m);
      a.setScaleFrom(a.state.radius);
      a.groups.live.add(new THREE.Points(g, m));
    }
    a.render();
  }, [live]);

  // ---- mesh (browser copy of the textured model), moved into the viewer frame
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clear(a.groups.mesh);
    a.render();
    if (!meshUrl) return;
    let alive = true;
    meshCb.current?.("loading");
    new GLTFLoader().load(
      meshUrl,
      (gltf) => {
        if (!alive || !apiRef.current) return;
        gltf.scene.traverse((o) => {
          const mats = (o as THREE.Mesh).material;
          for (const m of Array.isArray(mats) ? mats : mats ? [mats] : []) {
            const std = m as THREE.MeshStandardMaterial;
            if (std.isMeshStandardMaterial) {
              std.metalness = 0;
              std.roughness = 1;
              std.needsUpdate = true;
            }
          }
        });
        if (meshShift) gltf.scene.position.set(meshShift[0], meshShift[1], meshShift[2]);
        a.groups.mesh.add(gltf.scene);
        a.render();
        meshCb.current?.("on");
      },
      undefined,
      (err) => {
        if (alive) meshCb.current?.("error", err instanceof Error ? err.message : "Could not load the mesh");
      },
    );
    return () => {
      alive = false;
    };
  }, [meshUrl, meshShift]);

  // ---- layer visibility
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    const g = a.groups;
    g.cams.visible = show.cameras;
    g.frustums.visible = show.cameras;
    g.photos.visible = show.cameras && show.photos;
    g.sel.visible = show.cameras;
    g.tie.visible = show.tie;
    g.gcps.visible = show.gcps;
    g.rays.visible = show.rays;
    g.cloud.visible = show.cloud;
    g.mesh.visible = show.mesh;
    g.live.visible = show.live;
    a.render();
  }, [show.cameras, show.photos, show.tie, show.gcps, show.rays, show.cloud, show.mesh, show.live]);

  useEffect(() => { apiRef.current?.render(); }, [lift]);

  if (failed) return <div className="p3-pr-3dfail">3D view is not available on this computer.</div>;
  return (
    <div className="p3-vs">
      <div ref={host} className="p3-vs-gl" />
      <div ref={labelsRef} className="p3-vs-labels">
        {(gcps ?? []).map((g) => <div key={g.label}>{g.label}</div>)}
      </div>
      <div ref={tipRef} className="p3-vs-tip" />
      <button type="button" className="p3-vs-fit" style={lift ? { bottom: 136 + lift } : undefined} onClick={() => apiRef.current?.fit()} title="Fit the whole block in view">Fit view</button>
    </div>
  );
}

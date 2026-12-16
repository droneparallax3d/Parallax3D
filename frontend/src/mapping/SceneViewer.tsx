// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { forwardRef, useEffect, useImperativeHandle, useRef } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { PLYLoader } from "three/examples/jsm/loaders/PLYLoader.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

export type SceneCamera = {
  id: string;
  x: number;
  y: number;
  z: number;
  dir?: number[];
  /** OpenSfM angle-axis rotation (world -> camera). Carries the camera's full
   * orientation including roll, which `dir` alone cannot express. */
  rotation?: number[];
  /** Key into cameraModels for this shot's calibrated intrinsics. */
  camera?: string;
  /** Real absolute path to the source image (only set when the backend
   * verified the file exists) -- used to texture the RayCloud camera glyph
   * with the actual photo thumbnail via getCameraThumbUrl. */
  image_path?: string;
  /** Real raw EXIF GPS position converted into the same local topocentric
   * frame as x/y/z (present only when resolvable) -- RayCloud's blue dot;
   * x/y/z (bundle-adjusted) is the green dot. */
  gps_x?: number;
  gps_y?: number;
  gps_z?: number;
};

/** Calibrated intrinsics exactly as the reconstruction solved them.
 * focal/principal point are OpenSfM-normalised: pixels = value * max(w, h). */
export type SceneCameraModel = {
  projection_type?: string | null;
  width?: number | null;
  height?: number | null;
  focal_x?: number | null;
  focal_y?: number | null;
  c_x?: number | null;
  c_y?: number | null;
  aspect?: number | null;
};

/** What a click on a camera in the RayCloud reports back. */
export type SceneCameraPick = {
  id: string;
  position: [number, number, number];
  direction: [number, number, number] | null;
  model: string | null;
};

export type ScenePoint = {
  x: number;
  y: number;
  z: number;
  r?: number;
  g?: number;
  b?: number;
};

/** Real, measured facts about the currently loaded dense cloud/mesh file
 * (from the actual parsed geometry) -- for a Properties-style panel. */
export type SceneGeometryInfo = {
  pointCount: number;
  hasColor: boolean;
  box: { min: [number, number, number]; max: [number, number, number] };
};

type EnhanceUniforms = {
  uEnhance: { value: number };
  uLo: { value: number };
  uHi: { value: number };
};

const ENHANCE_GAMMA = 0.85;
const ENHANCE_SATURATION = 1.3;

function srgbFromLinear(v: number): number {
  return v <= 0.0031308 ? v * 12.92 : 1.055 * Math.pow(v, 1 / 2.4) - 0.055;
}

/** 0.5th / 99.5th percentile of display luminance from a 256-bin histogram.
 * A nearly flat histogram is left unstretched so a uniform scene is never
 * blown out. */
function stretchFromHistogram(hist: Float64Array): [number, number] {
  let total = 0;
  for (let i = 0; i < 256; i += 1) total += hist[i];
  if (total <= 0) return [0, 1];
  const loTarget = total * 0.005;
  const hiTarget = total * 0.995;
  let acc = 0;
  let lo = 0;
  let hi = 255;
  let loFound = false;
  for (let i = 0; i < 256; i += 1) {
    acc += hist[i];
    if (!loFound && acc >= loTarget) { lo = i; loFound = true; }
    if (acc >= hiTarget) { hi = i; break; }
  }
  if (hi - lo < 51) return [0, 1];
  return [lo / 255, hi / 255];
}

/** Stretch range for a colour attribute holding LINEAR values (PLYLoader
 * converts the file's sRGB bytes to linear), measured in display space. */
function stretchFromColorAttribute(attr: THREE.BufferAttribute | THREE.InterleavedBufferAttribute): [number, number] {
  const hist = new Float64Array(256);
  const count = attr.count;
  const step = Math.max(1, Math.floor(count / 200000));
  for (let i = 0; i < count; i += step) {
    const r = srgbFromLinear(Math.min(1, Math.max(0, attr.getX(i))));
    const g = srgbFromLinear(Math.min(1, Math.max(0, attr.getY(i))));
    const b = srgbFromLinear(Math.min(1, Math.max(0, attr.getZ(i))));
    const l = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    hist[Math.min(255, Math.max(0, Math.round(l * 255)))] += 1;
  }
  return stretchFromHistogram(hist);
}

/** Stretch range for a textured model, sampled from its colour maps (sRGB). */
function stretchFromTextures(root: THREE.Object3D): [number, number] {
  const hist = new Float64Array(256);
  const seen = new Set<unknown>();
  try {
    const canvas = document.createElement("canvas");
    canvas.width = 128;
    canvas.height = 128;
    const ctx = canvas.getContext("2d", { willReadFrequently: true });
    if (!ctx) return [0, 1];
    root.traverse((child) => {
      const mats = (child as THREE.Mesh).material;
      const list = Array.isArray(mats) ? mats : mats ? [mats] : [];
      for (const mat of list) {
        const image = (mat as THREE.MeshStandardMaterial).map?.image as CanvasImageSource | undefined;
        if (!image || seen.has(image)) continue;
        seen.add(image);
        ctx.clearRect(0, 0, 128, 128);
        ctx.drawImage(image, 0, 0, 128, 128);
        const data = ctx.getImageData(0, 0, 128, 128).data;
        for (let i = 0; i < data.length; i += 4) {
          if (data[i + 3] < 128) continue;
          const l = 0.2126 * data[i] + 0.7152 * data[i + 1] + 0.0722 * data[i + 2];
          hist[Math.min(255, Math.round(l))] += 1;
        }
      }
    });
  } catch {
    return [0, 1];
  }
  return stretchFromHistogram(hist);
}

/** Hooks the enhancement into a material's fragment shader right after the
 * output colour-space conversion, i.e. on the colour actually displayed. */
function attachColorEnhance(material: THREE.Material, uniforms: EnhanceUniforms) {
  material.onBeforeCompile = (shader) => {
    shader.uniforms.uEnhance = uniforms.uEnhance;
    shader.uniforms.uLo = uniforms.uLo;
    shader.uniforms.uHi = uniforms.uHi;
    shader.fragmentShader =
      "uniform float uEnhance;\nuniform float uLo;\nuniform float uHi;\n" +
      shader.fragmentShader.replace(
        "#include <colorspace_fragment>",
        [
          "#include <colorspace_fragment>",
          "if (uEnhance > 0.5) {",
          "  vec3 ec = clamp((gl_FragColor.rgb - vec3(uLo)) / max(uHi - uLo, 1e-3), 0.0, 1.0);",
          `  ec = pow(ec, vec3(${ENHANCE_GAMMA.toFixed(2)}));`,
          "  float el = dot(ec, vec3(0.2126, 0.7152, 0.0722));",
          `  gl_FragColor.rgb = clamp(mix(vec3(el), ec, ${ENHANCE_SATURATION.toFixed(2)}), 0.0, 1.0);`,
          "}",
        ].join("\n"),
      );
  };
  material.customProgramCacheKey = () => "parallax3d-color-enhance";
  material.needsUpdate = true;
}

function makeEnhanceUniforms(on: boolean, range: [number, number]): EnhanceUniforms {
  return {
    uEnhance: { value: on ? 1 : 0 },
    uLo: { value: range[0] },
    uHi: { value: range[1] },
  };
}

/** A labelled point pinned to a real position in the scene's own coordinates
 * (the same frame as the cloud / cameras). Drawn as an HTML overlay that is
 * re-projected every frame, so it stays on its spot while orbiting. */
export type SceneMarker = {
  id: string;
  label: string;
  position: [number, number, number];
  active?: boolean;
  /** "pin": a solid arrow whose tip sits on the point (a GCP pinned to the
   * ground by its image marks). "survey": a hollow arrow at a GCP's surveyed
   * coordinate. "primary"/"secondary": the older dot and ring. */
  kind?: "primary" | "secondary" | "pin" | "survey";
  /** No text label (the point is named by a neighbouring marker). */
  quiet?: boolean;
  /** Draw a dashed line from this marker down/across to this point. */
  stem?: [number, number, number];
  title?: string;
};

type Props = {
  markers?: SceneMarker[];
  onMarkerClick?: (id: string) => void;
  cameras: SceneCamera[];
  path: number[][];
  points: ScenePoint[];
  mode?: "3d" | "map";
  orthoUrl?: string | null;
  orthoInfo?: {
    world_width: number;
    world_height: number;
    preview_width?: number;
    preview_height?: number;
  } | null;
  cloudUrl?: string | null;
  /** How to draw a PLY URL: dense clouds are point samples, while bare mesh
   * fallbacks are indexed triangle surfaces. */
  cloudRenderMode?: "points" | "mesh";
  /** Measured point size (metres) that closes this cloud's gaps. Overrides the
   * viewer's own spacing estimate, which assumes an even spread and therefore
   * under-sizes points on a real, clumped cloud. */
  cloudPointSizeMeters?: number | null;
  /** A textured surface (.glb) to draw instead of points. Unlike a point
   * cloud this has no gaps, because it is a surface rather than samples. */
  modelUrl?: string | null;
  /** Display-only colour enhancement for the dense cloud and textured model:
   * a contrast stretch measured from the content's own colours, a slight
   * gamma lift and more saturation. The data on disk is never changed. */
  enhanceColors?: boolean;
  pointSize?: number;
  showPoints?: boolean;
  showFlightPath?: boolean;
  showCameras?: boolean;
  emptyMessage?: string;
  /** When true, reveal cameras/points gradually as data grows (industry-standard). */
  live?: boolean;
  statusLabel?: string | null;
  cameraViewStyle?: boolean;
  /** Called with real, measured info once the dense cloud/mesh geometry
   * finishes loading (or with null when there is none / it fails to load). */
  onGeometryInfo?: (info: SceneGeometryInfo | null) => void;
  /** Opt-in CloudCompare-style viewport chrome: holding left+right together
   * pans, a live axis gizmo + real-distance scale bar sit bottom-right, and a
   * point-size +/- control sits top-left. Off by default so existing
   * viewers (RayCloud) are unaffected. */
  sceneChrome?: boolean;
  onPointSizeChange?: (value: number) => void;
  /** RayCloud only: resolves a camera's real image thumbnail URL (or null
   * when unavailable) so its footprint glyph can be textured with the
   * actual photo instead of a plain translucent fill. */
  getCameraThumbUrl?: (camera: SceneCamera) => string | null;
  /** Calibrated intrinsics per camera-model key, so each camera's frustum is
   * built from its real focal length / sensor size instead of one arbitrary
   * cone reused for every shot. */
  cameraModels?: Record<string, SceneCameraModel>;
  /** RayCloud: fires when the user clicks a camera in the 3D view. */
  onCameraSelect?: (pick: SceneCameraPick | null) => void;
  /** RayCloud: id of the camera to highlight (from onCameraSelect). */
  selectedCameraId?: string | null;
  /** RayCloud: draw the source photo on each camera's image plane. */
  showThumbnails?: boolean;
  /** RayCloud: draw each camera's raw-GPS dot and correction line. Off by
   * default -- on a survey with poor onboard GPS these lines are longer than
   * the site itself. */
  showGpsOffsets?: boolean;
  /** Fires while the mouse moves over the dense cloud or model with the
   * project-frame coordinate (x, y, z, before the local render-origin shift)
   * of the surface point under the cursor, or null when there is none. Read
   * from the loaded geometry itself; nothing is interpolated. */
  onHoverPoint?: (point: [number, number, number] | null) => void;
};

/** Imperative controls the surrounding UI can drive (toolbar buttons), so the
 * viewer's own camera stays the single source of truth for navigation. */
export type SceneViewerHandle = {
  fit: () => void;
  zoomBy: (factor: number) => void;
  setPresetView: (which: "top" | "bottom" | "front" | "back" | "left" | "right") => void;
  setNavMode: (mode: "orbit" | "pan") => void;
};

function SceneViewerImpl({
  cameras,
  path,
  points,
  mode = "3d",
  orthoUrl,
  orthoInfo,
  cloudUrl,
  cloudRenderMode = "points",
  cloudPointSizeMeters,
  modelUrl,
  enhanceColors = false,
  pointSize = 1,
  showPoints = true,
  showFlightPath = true,
  showCameras = true,
  emptyMessage = "No reconstruction data yet. Run processing first.",
  live = false,
  statusLabel = null,
  cameraViewStyle = false,
  onGeometryInfo,
  sceneChrome = false,
  getCameraThumbUrl,
  onPointSizeChange,
  markers,
  onMarkerClick,
  cameraModels,
  onCameraSelect,
  selectedCameraId = null,
  showThumbnails = true,
  showGpsOffsets = false,
  onHoverPoint,
}: Props, ref: React.Ref<SceneViewerHandle>) {
  const mountRef = useRef<HTMLDivElement>(null);
  const axisCanvasRef = useRef<HTMLCanvasElement>(null);
  const scaleBarLineRef = useRef<HTMLSpanElement>(null);
  const scaleBarLabelRef = useRef<HTMLElement>(null);
  // RayCloud camera-thumbnail textures, cached by URL so repeated content
  // rebuilds (progressive live reveal, etc.) don't re-fetch the same real
  // photo thumbnail over and over. Disposed on unmount below.
  const thumbTextureCacheRef = useRef<Map<string, THREE.Texture>>(new Map());
  const thumbTextureLoaderRef = useRef<THREE.TextureLoader | null>(null);
  if (!thumbTextureLoaderRef.current) thumbTextureLoaderRef.current = new THREE.TextureLoader();
  /** Camera height that makes a top-down map fill the viewport.
   *
   * The previous rule -- distance = largest horizontal extent x 1.32 -- read
   * neither the camera's field of view nor the panel's aspect ratio, so on a
   * wide panel a survey that is wider than it is tall came up occupying about
   * a third of the width: the user had to scroll-zoom before the orthomosaic
   * was readable at all. Solving the view frustum instead puts the data
   * edge-to-edge. The distance each screen axis needs is worked out
   * separately and the larger one wins, so whichever side runs out of room
   * first is the one that just fits and the other gets the slack.
   *
   * `padPx` is honoured in SCREEN pixels rather than world units, so the gap
   * around the image stays the same whether the survey is 200 m or 2 km. */
  const mapFitDistance = (
    sizeX: number,
    sizeZ: number,
    fovDeg: number,
    viewW: number,
    viewH: number,
    padPx = 4,
  ) => {
    const tanHalfFov = Math.tan(((fovDeg || 55) * Math.PI) / 180 / 2) || 0.5;
    const w = Math.max(viewW || 0, 1);
    const h = Math.max(viewH || 0, 1);
    const aspect = w / h;
    const padV = h / Math.max(h - padPx * 2, 1);
    const padH = w / Math.max(w - padPx * 2, 1);
    const forZ = (Math.max(sizeZ, 1e-3) / 2 / tanHalfFov) * padV;
    const forX = (Math.max(sizeX, 1e-3) / 2 / (tanHalfFov * aspect)) * padH;
    return Math.max(forZ, forX, 1e-3);
  };

  // Opens a finished survey the way a map is read: north up, east to the
  // right. `nadir` looks straight down and fits the footprint to the viewport
  // (a small margin, no wasted space); otherwise an oblique view from the
  // south, so the survey still runs across the screen.
  const frameSurvey = (
    camera: THREE.PerspectiveCamera,
    controls: OrbitControls,
    canvas: HTMLCanvasElement,
    box: THREE.Box3,
    nadir: boolean,
  ) => {
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    const upAxis = verticalAxisOf(size);
    const up = unitAxis(upAxis);
    const north = northAxisFor(upAxis);
    const eastAxis = (["x", "y", "z"] as const).find((a) => a !== upAxis && a !== north.axis) || "x";
    const northVec = unitAxis(north.axis, north.sign);
    setOrbitUp(camera, controls, up);
    controls.target.copy(center);
    if (nadir) {
      const fit = mapFitDistance(
        size[eastAxis],
        size[north.axis],
        camera.fov,
        canvas.clientWidth,
        canvas.clientHeight,
        12,
      );
      // Measured from the tallest content, not the box centre, so roofs and
      // tree tops at the edge still fit inside the frame.
      const dist = fit + size[upAxis] / 2;
      // Straight down would be a degenerate look-at; ~1 degree toward south
      // keeps it well defined and makes north the top of the screen.
      camera.position.copy(center).addScaledVector(up, dist).addScaledVector(northVec, -dist * 0.02);
    } else {
      const radius = Math.max(size.x, size.y, size.z, 10) * 0.8;
      camera.position.copy(center).addScaledVector(up, radius * 1.05).addScaledVector(northVec, -radius * 0.85);
    }
    controls.update();
    return up;
  };

  const stateRef = useRef<{
    scene: THREE.Scene;
    camera: THREE.PerspectiveCamera;
    renderer: THREE.WebGLRenderer;
    controls: OrbitControls;
    content: THREE.Group;
    framed: boolean;
    disposed: boolean;
    orthoMesh: THREE.Mesh | null;
    cloud: THREE.Points | null;
    points: THREE.Points | null;
    cloudBaseSize: number | null;
    pointsBaseSize: number | null;
    lastFrameBox: THREE.Box3 | null;
    /** World-space bounds of everything currently in the scene -- the basis
     * for dynamic near/far, dolly limits and framing. Kept up to date as the
     * dense cloud streams in, so clipping never uses stale extents. */
    sceneBox: THREE.Box3 | null;
    /** Local render origin: every position is stored relative to this so
     * float32 attributes keep millimetre precision even when the project's
     * own coordinates are hundreds of metres from their origin. */
    origin: THREE.Vector3;
    /** The reconstruction's real vertical axis, read off the loaded content's
     * own bounding box. OrbitControls orbits around camera.up, so every code
     * path that moves the camera has to use THIS as up -- otherwise dragging
     * spins the survey around a horizontal axis and tips it on its side. */
    sceneUp: THREE.Vector3;
    cameraPicks: Array<{ object: THREE.Object3D; pick: SceneCameraPick }>;
    /** Colour-enhancement uniforms of the dense cloud / textured model. */
    enhance: Partial<Record<"cloud" | "model", EnhanceUniforms>>;
  } | null>(null);
  const enhanceRef = useRef(enhanceColors);
  enhanceRef.current = enhanceColors;
  const markersRef = useRef<SceneMarker[]>(markers || []);
  markersRef.current = markers || [];
  const markerLayerRef = useRef<HTMLDivElement>(null);
  const onHoverPointRef = useRef(onHoverPoint);
  onHoverPointRef.current = onHoverPoint;
  const pickGridRef = useRef<PickGrid | null>(null);
  const stemLayerRef = useRef<SVGSVGElement>(null);

  // Mount WebGL once
  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;

    const width = mount.clientWidth || 800;
    const height = mount.clientHeight || 520;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(cameraViewStyle ? 0x020202 : mode === "map" ? 0xf3f4f6 : 0x062f42);

    // Near/far start as placeholders only -- updateClipping() below recomputes
    // them every frame from the scene's real extent and the camera's actual
    // distance. A fixed 0.1 / 100000 pair (what this used to be) is a
    // far/near ratio of 1e6: at this project's scale that spends almost the
    // whole depth buffer on empty space in front of the model, and nothing
    // ever moves the near plane when the user dollies in close.
    const camera = new THREE.PerspectiveCamera(55, width / height, 0.1, 10000);
    camera.position.set(0, 40, 80);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height);
    renderer.domElement.style.touchAction = "none";
    mount.innerHTML = "";
    mount.appendChild(renderer.domElement);
    const preventContextMenu = (event: MouseEvent) => event.preventDefault();
    renderer.domElement.addEventListener("contextmenu", preventContextMenu);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.enablePan = true;
    controls.screenSpacePanning = true;
    controls.panSpeed = mode === "map" ? 1.1 : 0.9;
    controls.enableZoom = true;
    controls.zoomSpeed = 1.0;
    // Dolly toward whatever the pointer is over, not blindly toward the orbit
    // target: zooming into a corner of a survey used to walk the camera past
    // the centre of the scene, which reads as "the data got cut away".
    controls.zoomToCursor = true;
    controls.enableRotate = mode !== "map";
    controls.mouseButtons = {
      LEFT: mode === "map" ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE,
      MIDDLE: THREE.MOUSE.DOLLY,
      RIGHT: THREE.MOUSE.PAN,
    };
    controls.touches = {
      ONE: mode === "map" ? THREE.TOUCH.PAN : THREE.TOUCH.ROTATE,
      TWO: THREE.TOUCH.DOLLY_PAN,
    };
    if (mode === "map") {
      // Top-down map: drag to pan, wheel to zoom; keep view nearly nadir.
      controls.maxPolarAngle = 0.35;
      controls.minPolarAngle = 0.0;
      controls.minDistance = 5;
      controls.maxDistance = 50000;
    } else {
      // Keep the orbit off the exact poles. At polar 0 or PI the camera looks
      // straight down its own up vector, the view matrix degenerates and the
      // model flips over and sticks edge-on instead of continuing to turn.
      controls.minPolarAngle = 0.02;
      controls.maxPolarAngle = Math.PI - 0.02;
    }

    // three r155+ uses physically based light units: a Lambert/Standard surface
    // is albedo/PI * intensity, so the old 0.85 + 0.65 values left photo-coloured
    // meshes at roughly a third of their real brightness (the "dark mesh").
    // Scaling by PI restores a total of about 1.0 x the real colour.
    scene.add(new THREE.AmbientLight(0xffffff, 0.75 * Math.PI));
    const sun = new THREE.DirectionalLight(0xffffff, 0.25 * Math.PI);
    sun.position.set(50, 80, 30);
    scene.add(sun);

    const content = new THREE.Group();
    scene.add(content);

    let panning = false;
    let lastPanX = 0;
    let lastPanY = 0;

    // Real pan math (camera right/up columns scaled by target distance and
    // FOV) so holding both mouse buttons moves the model under the cursor,
    // matching OrbitControls' own panning but triggered by a button chord
    // OrbitControls itself has no concept of.
    const panBy = (dx: number, dy: number) => {
      const dist = camera.position.distanceTo(controls.target);
      const fovRad = (camera.fov * Math.PI) / 180;
      const viewH = mount.clientHeight || height;
      const factor = (2 * Math.tan(fovRad / 2) * dist) / viewH;
      const xCol = new THREE.Vector3().setFromMatrixColumn(camera.matrix, 0);
      const yCol = new THREE.Vector3().setFromMatrixColumn(camera.matrix, 1);
      const offset = new THREE.Vector3().addScaledVector(xCol, -dx * factor).addScaledVector(yCol, dy * factor);
      camera.position.add(offset);
      controls.target.add(offset);
    };

    const onChromeDown = (event: PointerEvent) => {
      if (event.buttons === 3) {
        panning = true;
        controls.enabled = false;
        lastPanX = event.clientX;
        lastPanY = event.clientY;
      }
    };
    const onChromeMove = (event: PointerEvent) => {
      if (!panning) return;
      const dx = event.clientX - lastPanX;
      const dy = event.clientY - lastPanY;
      lastPanX = event.clientX;
      lastPanY = event.clientY;
      panBy(dx, dy);
    };
    const onChromeUp = (event: PointerEvent) => {
      if (panning && event.buttons < 3) {
        panning = false;
        controls.enabled = true;
      }
    };
    if (sceneChrome) {
      renderer.domElement.addEventListener("pointerdown", onChromeDown);
      window.addEventListener("pointermove", onChromeMove);
      window.addEventListener("pointerup", onChromeUp);
    }

    // Live axis gizmo (rotates with the camera) and a real-world-distance
    // scale bar -- both computed from the actual camera/target geometry.
    const drawAxisGizmo = () => {
      const canvas = axisCanvasRef.current;
      const ctx = canvas?.getContext("2d");
      if (!canvas || !ctx) return;
      const size = canvas.width;
      const cx = size / 2;
      const cy = size / 2;
      const r = size / 2 - 12;
      ctx.clearRect(0, 0, size, size);
      const invQuat = camera.quaternion.clone().invert();
      const axes: Array<[THREE.Vector3, string, string]> = [
        [new THREE.Vector3(1, 0, 0), "#ff4d4d", "X"],
        [new THREE.Vector3(0, 1, 0), "#2ecc71", "Y"],
        [new THREE.Vector3(0, 0, 1), "#3b82f6", "Z"],
      ];
      axes.forEach(([axis, color, label]) => {
        const v = axis.clone().applyQuaternion(invQuat);
        const x = cx + v.x * r;
        const y = cy - v.y * r;
        ctx.strokeStyle = color;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(x, y);
        ctx.stroke();
        ctx.fillStyle = color;
        ctx.globalAlpha = v.z >= 0 ? 1 : 0.5;
        ctx.beginPath();
        ctx.arc(x, y, 8, 0, Math.PI * 2);
        ctx.fill();
        ctx.globalAlpha = 1;
        ctx.font = "11px Roboto, system-ui, sans-serif";
        ctx.fillStyle = "#ffffff";
        ctx.fillText(label, x - 4, y + 4);
      });
    };

    const updateScaleBar = () => {
      const line = scaleBarLineRef.current;
      const label = scaleBarLabelRef.current;
      if (!line || !label) return;
      const dist = camera.position.distanceTo(controls.target);
      const fovRad = (camera.fov * Math.PI) / 180;
      const viewH = mount.clientHeight || height;
      const metersPerPixel = (2 * Math.tan(fovRad / 2) * dist) / viewH;
      const barPixels = 150;
      const meters = metersPerPixel * barPixels;
      line.style.width = `${barPixels}px`;
      label.textContent = meters >= 10 ? String(Math.round(meters)) : meters.toFixed(1);
    };

    stateRef.current = {
      scene,
      camera,
      renderer,
      controls,
      content,
      framed: false,
      disposed: false,
      orthoMesh: null,
      cloud: null,
      points: null,
      cloudBaseSize: null,
      pointsBaseSize: null,
      lastFrameBox: null,
      sceneBox: null,
      origin: new THREE.Vector3(),
      sceneUp: new THREE.Vector3(0, 1, 0),
      cameraPicks: [],
      enhance: {},
    };

    // Near/far recomputed from the scene's real bounding sphere and the
    // camera's current distance to it. The ratio is deliberately bounded
    // (far/near kept under ~1e4) so the depth buffer keeps real precision at
    // every zoom level instead of collapsing into z-fighting, and the near
    // plane is always small enough to let the camera get right inside the
    // cloud without clipping what is in front of it.
    const clipSphere = new THREE.Sphere();
    const updateClipping = () => {
      const st = stateRef.current;
      const box = st?.sceneBox;
      if (!box || box.isEmpty()) return;
      box.getBoundingSphere(clipSphere);
      const radius = Math.max(clipSphere.radius, 1e-3);
      const distance = camera.position.distanceTo(clipSphere.center);
      // Everything that can possibly be visible lies within distance+radius.
      const far = Math.max(distance + radius * 1.25, radius * 0.5);
      // Close enough to never clip geometry the camera is nearly touching,
      // but never so small that precision dies: clamped to a 1e4 ratio.
      const nearCandidate = Math.max(distance - radius * 1.25, radius * 1e-4);
      const near = Math.min(Math.max(nearCandidate * 0.5, far / 1e4), far * 0.1);
      if (Math.abs(camera.near - near) > near * 0.05 || Math.abs(camera.far - far) > far * 0.05) {
        camera.near = near;
        camera.far = far;
        camera.updateProjectionMatrix();
      }
    };

    let raf = 0;
    const tick = () => {
      raf = requestAnimationFrame(tick);
      controls.update();
      updateClipping();
      if (sceneChrome) {
        drawAxisGizmo();
        updateScaleBar();
      }
      renderer.render(scene, camera);
      placeMarkers();
    };

    // Markers are projected with the same camera that just drew the frame.
    const markerVec = new THREE.Vector3();
    const stemVec = new THREE.Vector3();
    const placeMarkers = () => {
      const layer = markerLayerRef.current;
      const st = stateRef.current;
      if (!layer || !st) return;
      const list = markersRef.current;
      const w = mount.clientWidth;
      const h = mount.clientHeight;
      const nodes = layer.children;
      for (let i = 0; i < nodes.length; i += 1) {
        const node = nodes[i] as HTMLElement;
        const marker = list[Number(node.dataset.index)];
        if (!marker) continue;
        markerVec
          .set(marker.position[0] - st.origin.x, marker.position[1] - st.origin.y, marker.position[2] - st.origin.z)
          .project(camera);
        const visible = markerVec.z < 1 && markerVec.z > -1 && Math.abs(markerVec.x) <= 1.05 && Math.abs(markerVec.y) <= 1.05;
        node.style.display = visible ? "" : "none";
        if (visible) {
          const x = (markerVec.x * 0.5 + 0.5) * w;
          const y = (-markerVec.y * 0.5 + 0.5) * h;
          node.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
        }
      }
      // Dashed lines from a GCP's surveyed position to where it is pinned.
      const stems = stemLayerRef.current;
      if (stems) {
        for (let i = 0; i < stems.children.length; i += 1) {
          const line = stems.children[i] as SVGLineElement;
          const marker = list[Number(line.dataset.index)];
          if (!marker || !marker.stem) continue;
          markerVec
            .set(marker.position[0] - st.origin.x, marker.position[1] - st.origin.y, marker.position[2] - st.origin.z)
            .project(camera);
          stemVec
            .set(marker.stem[0] - st.origin.x, marker.stem[1] - st.origin.y, marker.stem[2] - st.origin.z)
            .project(camera);
          const ok = markerVec.z < 1 && markerVec.z > -1 && stemVec.z < 1 && stemVec.z > -1;
          line.style.display = ok ? "" : "none";
          if (ok) {
            line.setAttribute("x1", ((markerVec.x * 0.5 + 0.5) * w).toFixed(1));
            line.setAttribute("y1", ((-markerVec.y * 0.5 + 0.5) * h).toFixed(1));
            line.setAttribute("x2", ((stemVec.x * 0.5 + 0.5) * w).toFixed(1));
            line.setAttribute("y2", ((-stemVec.y * 0.5 + 0.5) * h).toFixed(1));
          }
        }
      }
    };
    tick();

    const onResize = () => {
      if (!mount) return;
      const w = mount.clientWidth;
      const h = mount.clientHeight;
      camera.aspect = w / Math.max(h, 1);
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    window.addEventListener("resize", onResize);
    // The viewer can also change size without the window doing so (the log
    // console is resizable, and screens lay the canvas out to fill the space
    // left), so follow the element itself too.
    const resizeObserver = typeof ResizeObserver !== "undefined" ? new ResizeObserver(() => onResize()) : null;
    resizeObserver?.observe(mount);

    return () => {
      if (stateRef.current) stateRef.current.disposed = true;
      cancelAnimationFrame(raf);
      window.removeEventListener("resize", onResize);
      resizeObserver?.disconnect();
      if (sceneChrome) {
        renderer.domElement.removeEventListener("pointerdown", onChromeDown);
        window.removeEventListener("pointermove", onChromeMove);
        window.removeEventListener("pointerup", onChromeUp);
      }
      controls.dispose();
      renderer.domElement.removeEventListener("contextmenu", preventContextMenu);
      renderer.dispose();
      mount.innerHTML = "";
      stateRef.current = null;
      thumbTextureCacheRef.current.forEach((tex) => tex.dispose());
      thumbTextureCacheRef.current.clear();
    };
    // mode/style/chrome change remounts (background / orbit limits / listeners)
  }, [mode, cameraViewStyle, sceneChrome]);

  // Rebuild content when scene data changes — progressive reveal when live
  useEffect(() => {
    const st = stateRef.current;
    if (!st || st.disposed) return;

    const { content, camera, controls } = st;
    // Note: pointSize is deliberately NOT part of this signature. It only
    // scales an existing material's size in place (see the dedicated
    // pointSize effect below) -- including it here used to force a full
    // rebuild (and a fresh network re-fetch of the whole dense cloud/mesh
    // file) on every +/- click, which made the model flash empty while it
    // reloaded.
    const sig = `${cameras.length}|${points.length}|${path.length}|${orthoUrl || ""}|${orthoInfo?.world_width || ""}|${orthoInfo?.world_height || ""}|${cloudUrl || ""}|${cloudRenderMode}|${showPoints ? 1 : 0}|${showFlightPath ? 1 : 0}|${showCameras ? 1 : 0}|${live ? 1 : 0}|${mode}|${cameraViewStyle ? 1 : 0}|${selectedCameraId || ""}|${showThumbnails ? 1 : 0}|${showGpsOffsets ? 1 : 0}`;
    if ((st as { contentSig?: string }).contentSig === sig && content.children.length) {
      return;
    }
    (st as { contentSig?: string }).contentSig = sig;

    while (content.children.length) {
      const child = content.children[0];
      content.remove(child);
      disposeObject(child);
    }
    st.orthoMesh = null;
    st.cloud = null;
    st.enhance = {};
    st.points = null;
    st.cloudBaseSize = null;
    st.pointsBaseSize = null;
    st.cameraPicks = [];

    // Local render origin, from the real data this build is about to draw.
    // Every vertex and glyph below is stored relative to it, so a project
    // whose coordinates sit hundreds of metres (or, for a UTM-framed cloud,
    // hundreds of kilometres) from their own origin still gets full float32
    // precision in the geometry buffers.
    const originBox = new THREE.Box3();
    cameras.forEach((c) => originBox.expandByPoint(new THREE.Vector3(c.x, c.y, c.z)));
    points.forEach((pt) => originBox.expandByPoint(new THREE.Vector3(pt.x, pt.y, pt.z)));
    const origin = originBox.isEmpty() ? new THREE.Vector3() : originBox.getCenter(new THREE.Vector3());
    st.origin = origin;

    /** Keep the scene's world bounds current so clipping/framing always use
     * the full extent of what is actually drawn (including the dense cloud
     * that arrives later). */
    const growSceneBox = (box: THREE.Box3) => {
      if (box.isEmpty()) return;
      if (!st.sceneBox) st.sceneBox = box.clone();
      else st.sceneBox.union(box);
      // The orbit axis follows the data as it streams in: one place decides
      // which way is up, and every camera move reads it from here.
      st.sceneUp.copy(unitAxis(verticalAxisOf(st.sceneBox.getSize(new THREE.Vector3()))));
      const sphere = st.sceneBox.getBoundingSphere(new THREE.Sphere());
      const radius = Math.max(sphere.radius, 1e-3);
      // Dolly limits scaled to the real project: close enough to inspect a
      // single point, far enough to see the whole survey, but never unbounded
      // (which let the camera fly through and past the entire scene).
      controls.minDistance = Math.max(radius * 2e-4, 1e-3);
      controls.maxDistance = radius * 40;
    };
    st.sceneBox = null;

    const camCount = live ? Math.max(0, cameras.length) : cameras.length;
    const ptCount = live ? Math.max(0, points.length) : points.length;
    const preferDenseCloud = mode === "3d" && Boolean(cloudUrl) && !live;

    // Animate reveal: show growing subset when live
    let visibleCams = live ? Math.min(8, camCount) : camCount;
    let visiblePts = live ? Math.min(200, ptCount) : ptCount;
    let rafReveal = 0;
    let cancelled = false;

    const build = (nCams: number, nPts: number) => {
      while (content.children.length) {
        const child = content.children[0];
        content.remove(child);
        disposeObject(child);
      }

      const showCams = !showCameras ? [] : cameras.slice(0, nCams);
      const showPts = !showPoints || preferDenseCloud ? [] : points.slice(0, nPts);
      const showPath =
        showFlightPath && path.length >= 2
          ? path.slice(0, Math.max(2, Math.ceil((path.length * Math.max(nCams, 1)) / Math.max(cameras.length, 1))))
          : [];

      if (showPts.length) {
        const geo = new THREE.BufferGeometry();
        const pos = new Float32Array(showPts.length * 3);
        const col = new Float32Array(showPts.length * 3);
        for (let i = 0; i < showPts.length; i++) {
          const p = showPts[i];
          pos[i * 3] = p.x - origin.x;
          pos[i * 3 + 1] = p.y - origin.y;
          pos[i * 3 + 2] = p.z - origin.z;
          col[i * 3] = (p.r ?? 180) / 255;
          col[i * 3 + 1] = (p.g ?? 180) / 255;
          col[i * 3 + 2] = (p.b ?? 180) / 255;
        }
        geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
        geo.setAttribute("color", new THREE.BufferAttribute(col, 3));
        // Compute the bounds explicitly rather than leaving them to the lazy
        // default: a stale or missing bounding sphere is exactly what makes
        // frustum culling drop a cloud that is still on screen.
        geo.computeBoundingBox();
        geo.computeBoundingSphere();
        st.pointsBaseSize = mode === "map" ? 0.6 : 0.9;
        const pointsObj = new THREE.Points(
          geo,
          new THREE.PointsMaterial({
            size: st.pointsBaseSize * pointSize,
            vertexColors: true,
            sizeAttenuation: true,
          }),
        );
        content.add(pointsObj);
        st.points = pointsObj;
      }

      if (showPath.length >= 2) {
        const pts = showPath.map((p) => new THREE.Vector3(p[0] - origin.x, p[1] - origin.y, p[2] - origin.z));
        const curve = new THREE.CatmullRomCurve3(pts, false, "catmullrom", 0.1);
        const tube = new THREE.TubeGeometry(curve, Math.min(400, pts.length * 4), 0.25, 6, false);
        content.add(new THREE.Mesh(tube, new THREE.MeshBasicMaterial({ color: 0x0071e3 })));
      }

      const cameraScale = cameraGlyphScale(showCams);
      showCams.forEach((c) => {
        const glyph = cameraViewStyle
          ? createRayCloudCameraGlyph(
              c,
              cameraScale,
              getCameraThumbUrl?.(c) ?? null,
              thumbTextureLoaderRef.current!,
              thumbTextureCacheRef.current,
              origin,
              (c.camera && cameraModels?.[c.camera]) || null,
              selectedCameraId === c.id,
              showThumbnails,
              showGpsOffsets,
            )
          : createDefaultCameraGlyph(c, origin);
        content.add(glyph);
        st.cameraPicks.push({
          object: glyph,
          pick: {
            id: c.id,
            position: [c.x, c.y, c.z],
            direction: c.dir && c.dir.length >= 3 ? [c.dir[0], c.dir[1], c.dir[2]] : null,
            model: c.camera ?? null,
          },
        });
      });

      if (content.children.length) {
        growSceneBox(new THREE.Box3().setFromObject(content));
      }

      if (!st.framed && content.children.length) {
        const box = new THREE.Box3().setFromObject(content);
        if (!box.isEmpty()) {
          const size = box.getSize(new THREE.Vector3());
          const center = box.getCenter(new THREE.Vector3());
          const radius = Math.max(size.x, size.y, size.z, 10) * 0.75;
          st.lastFrameBox = box.clone();
          controls.target.copy(center);
          if (mode === "map") {
            camera.position.set(center.x, center.y + radius * 1.6, center.z + radius * 0.15);
          } else {
            // Which axis is actually vertical is a property of the data, not an
            // assumption: a photogrammetry reconstruction is a thin slab, so the
            // axis with the smallest extent is the vertical one. Framing as if
            // Y were always up (what this did before) looks at a Z-up survey
            // edge-on, which is why the camera array read as a flat wall.
            const dims = [
              { axis: "x" as const, value: size.x },
              { axis: "y" as const, value: size.y },
              { axis: "z" as const, value: size.z },
            ].sort((a, b) => a.value - b.value);
            const vertical = dims[0].axis;
            const up = new THREE.Vector3(
              vertical === "x" ? 1 : 0,
              vertical === "y" ? 1 : 0,
              vertical === "z" ? 1 : 0,
            );
            // Oblique aerial view: raised above the survey, pulled back along
            // one horizontal axis -- the angle a RayCloud is normally read at.
            const horizontal = (["x", "y", "z"] as const).filter((axis) => axis !== vertical)[0];
            const back = new THREE.Vector3(
              horizontal === "x" ? 1 : 0,
              horizontal === "y" ? 1 : 0,
              horizontal === "z" ? 1 : 0,
            );
            setOrbitUp(camera, controls, up);
            camera.position
              .copy(center)
              .addScaledVector(back, -radius * 1.15)
              .addScaledVector(up, radius * 0.95);
          }
          controls.update();
          st.framed = true;
        }
      }
    };

    build(visibleCams, visiblePts);

    if (!preferDenseCloud) {
      onGeometryInfo?.(null);
    }

    if (mode === "3d" && modelUrl) {
      const gltfLoader = new GLTFLoader();
      gltfLoader.load(
        modelUrl,
        (gltf) => {
          if (cancelled || st.disposed) return;
          const model = gltf.scene;
          model.position.set(-st.origin.x, -st.origin.y, -st.origin.z);
          const modelEnhance = makeEnhanceUniforms(enhanceRef.current, stretchFromTextures(model));
          const enhancedMaterials = new Set<THREE.Material>();
          model.traverse((child) => {
            const mats = (child as THREE.Mesh).material;
            const list = Array.isArray(mats) ? mats : mats ? [mats] : [];
            for (const mat of list) {
              if (enhancedMaterials.has(mat)) continue;
              enhancedMaterials.add(mat);
              // The photo texture already carries the scene's real light. A
              // glTF material that leaves metallicFactor out is fully metallic
              // by the spec, and a metal with no environment to reflect renders
              // almost black -- which is what made the textured model look dark.
              const std = mat as THREE.MeshStandardMaterial;
              if (std.isMeshStandardMaterial) {
                std.metalness = 0;
                std.roughness = 1;
                std.needsUpdate = true;
              }
              attachColorEnhance(mat, modelEnhance);
            }
          });
          st.enhance.model = modelEnhance;
          content.add(model);
          const box = new THREE.Box3().setFromObject(model);
          growSceneBox(box.clone());
          if (!box.isEmpty()) {
            let faces = 0;
            model.traverse((child) => {
              const geometry = (child as THREE.Mesh).geometry;
              if (!geometry) return;
              const index = geometry.getIndex();
              const position = geometry.getAttribute("position");
              faces += index ? index.count / 3 : (position ? position.count / 3 : 0);
            });
            if (onGeometryInfo) {
              const o = st.origin;
              onGeometryInfo({
                pointCount: Math.round(faces),
                hasColor: true,
                box: {
                  min: [box.min.x + o.x, box.min.y + o.y, box.min.z + o.z],
                  max: [box.max.x + o.x, box.max.y + o.y, box.max.z + o.z],
                },
              });
            }
            st.lastFrameBox = box.clone();
            st.sceneUp.copy(frameSurvey(camera, controls, st.renderer.domElement, box, false));
            st.framed = true;
          }
        },
        undefined,
        () => {
          /* the caller already shows an empty-state message */
        },
      );
    }

    if (preferDenseCloud && cloudUrl) {
      const loader = new PLYLoader();
      loader.load(
        cloudUrl,
        (geo) => {
          if (cancelled || st.disposed) {
            geo.dispose();
            return;
          }
          // Move the cloud into the same local origin as everything else
          // BEFORE computing bounds, so the geometry, its bounding volumes and
          // the camera glyphs all live in one consistent frame.
          geo.translate(-st.origin.x, -st.origin.y, -st.origin.z);
          geo.computeBoundingBox();
          geo.computeBoundingSphere();
          const hasColor = Boolean(geo.getAttribute("color"));

          // PLYLoader expands uchar RGB into float32, which costs 12 bytes a
          // point for values that only ever hold 256 levels. On a full-density
          // cloud that is ~129 MB of GPU memory bought for nothing -- and this
          // machine's Intel iGPU takes that out of system RAM. Repacking to
          // normalised bytes halves the cloud's footprint with no visible
          // difference, since the source data was 8-bit to begin with.
          const colorAttr = geo.getAttribute("color");
          if (colorAttr && colorAttr.array instanceof Float32Array) {
            const src = colorAttr.array as Float32Array;
            const bytes = new Uint8Array(src.length);
            for (let i = 0; i < src.length; i += 1) {
              const v = src[i] * 255;
              bytes[i] = v < 0 ? 0 : v > 255 ? 255 : v;
            }
            geo.setAttribute(
              "color",
              new THREE.BufferAttribute(bytes, colorAttr.itemSize, true),
            );
          }
          if (onGeometryInfo) {
            const b = geo.boundingBox;
            const o = st.origin;
            onGeometryInfo({
              pointCount: geo.getAttribute("position")?.count || 0,
              hasColor,
              // Reported in the project's own coordinates, undoing the local
              // render-origin shift applied above.
              box: b
                ? {
                    min: [b.min.x + o.x, b.min.y + o.y, b.min.z + o.z],
                    max: [b.max.x + o.x, b.max.y + o.y, b.max.z + o.z],
                  }
                : { min: [0, 0, 0], max: [0, 0, 0] },
            });
          }
          const radius = Math.max(geo.boundingSphere?.radius || 1, 1);
          const index = geo.getIndex();
          const position = geo.getAttribute("position");
          const faceCount = index ? index.count / 3 : (position ? position.count / 3 : 0);
          if (cloudRenderMode === "mesh") {
            if (!geo.getAttribute("normal")) geo.computeVertexNormals();
            const material = new THREE.MeshStandardMaterial({
              color: hasColor ? 0xffffff : 0xd4d4d8,
              vertexColors: hasColor,
              roughness: 0.82,
              metalness: 0,
              side: THREE.DoubleSide,
            });
            const meshEnhance = hasColor && geo.getAttribute("color")
              ? makeEnhanceUniforms(enhanceRef.current, stretchFromColorAttribute(geo.getAttribute("color")!))
              : null;
            if (meshEnhance) {
              attachColorEnhance(material, meshEnhance);
              st.enhance.model = meshEnhance;
            }
            const surface = new THREE.Mesh(geo, material);
            content.add(surface);

            // Keep the actual surface readable, but reveal triangles when the
            // mesh is small enough that an edge overlay will not swamp the GPU.
            if (faceCount > 0 && faceCount <= 1_500_000) {
              const wire = new THREE.LineSegments(
                new THREE.WireframeGeometry(geo),
                new THREE.LineBasicMaterial({
                  color: 0x93c5fd,
                  transparent: true,
                  opacity: 0.24,
                  depthWrite: false,
                }),
              );
              surface.add(wire);
            }

            if (onGeometryInfo) {
              const b = geo.boundingBox;
              const o = st.origin;
              onGeometryInfo({
                pointCount: Math.round(faceCount),
                hasColor,
                box: b
                  ? {
                      min: [b.min.x + o.x, b.min.y + o.y, b.min.z + o.z],
                      max: [b.max.x + o.x, b.max.y + o.y, b.max.z + o.z],
                    }
                  : { min: [0, 0, 0], max: [0, 0, 0] },
              });
            }
            if (geo.boundingBox) growSceneBox(geo.boundingBox.clone());
            const box = geo.boundingBox;
            if (box && !box.isEmpty()) {
              st.lastFrameBox = box.clone();
              st.sceneUp.copy(frameSurvey(camera, controls, st.renderer.domElement, box, false));
              st.framed = true;
            }
            return;
          }
          // Point size has to come from how far apart the points ACTUALLY are,
          // not from how big the scene is. The fraction of a surface a point
          // cloud covers on screen is (points per m^2) x (point size in m)^2,
          // and that product does not change with zoom. The old radius/900 rule
          // sized this project's points at 0.23 m on a cloud whose own
          // planimetric spacing is 0.26 m -- about 77% coverage, i.e. holes at
          // every zoom level. They were invisible while zoomed out only because
          // a sub-pixel point is clamped up to a whole pixel there and the
          // surface ends up drawn several times over; dolly in, the clamp stops
          // helping, and the real gaps show. Measuring the spacing from the
          // geometry that actually loaded keeps this right for any dataset and
          // any preview budget, with no fixed numbers.
          const cloudPointCount = geo.getAttribute("position")?.count || 0;
          let cloudBaseSize = radius / 900;
          // A size measured from this cloud's actual gap structure beats any
          // formula guessed from its point count -- see
          // measure_coverage_point_size() in mapping/products/scene.py.
          const measuredSize = cloudPointSizeMeters && cloudPointSizeMeters > 0
            ? cloudPointSizeMeters
            : null;
          const cloudBox = geo.boundingBox;
          if (cloudBox && !cloudBox.isEmpty() && cloudPointCount > 1) {
            const extent = cloudBox.getSize(new THREE.Vector3());
            // The two largest axes span the surface the cloud is spread over.
            // Taking them by size rather than by name avoids assuming which
            // axis is up.
            const axes = [extent.x, extent.y, extent.z].sort((a, b) => b - a);
            const footprint = axes[0] * axes[1];
            if (footprint > 0) {
              const spacing = Math.sqrt(footprint / cloudPointCount);
              // 1.6x spacing lands coverage near 2.5x: gaps closed, without
              // inflating the points into blobs that hide real detail.
              cloudBaseSize = spacing * 1.6;
            }
          }
          if (measuredSize) cloudBaseSize = measuredSize;
          // Sanity rails only, relative to the scene's own size -- a degenerate
          // bounding box can never produce a point bigger than the survey.
          st.cloudBaseSize = Math.min(Math.max(cloudBaseSize, radius * 1e-4), radius * 0.02);
          const material = new THREE.PointsMaterial({
            size: st.cloudBaseSize * pointSize,
            vertexColors: hasColor,
            color: hasColor ? 0xffffff : 0xd4d4d8,
            sizeAttenuation: true,
          });
          const cloudColor = geo.getAttribute("color");
          if (hasColor && cloudColor) {
            const cloudEnhance = makeEnhanceUniforms(enhanceRef.current, stretchFromColorAttribute(cloudColor));
            attachColorEnhance(material, cloudEnhance);
            st.enhance.cloud = cloudEnhance;
          }
          const cloud = new THREE.Points(geo, material);
          content.add(cloud);
          st.cloud = cloud;
          // The dense cloud is usually the largest thing in the scene; fold it
          // into the bounds that drive clipping and dolly limits, otherwise
          // both would still be sized to the cameras alone.
          if (geo.boundingBox) growSceneBox(geo.boundingBox.clone());

          const box = geo.boundingBox;
          if (box && !box.isEmpty()) {
            st.lastFrameBox = box.clone();
            // Straight down, north up, fitted to the viewport -- the way a
            // point-cloud tool opens an aerial survey. A grazing angle shows
            // the background between samples; face-on the surface reads solid.
            st.sceneUp.copy(frameSurvey(camera, controls, st.renderer.domElement, box, true));
            st.framed = true;
          }
        },
        undefined,
        () => {
          if (cancelled) return;
          onGeometryInfo?.(null);
          build(cameras.length, Math.min(points.length, 25000));
        },
      );
    }

    if (live && (camCount > visibleCams || ptCount > visiblePts)) {
      const step = () => {
        if (cancelled || st.disposed) return;
        let changed = false;
        if (visibleCams < camCount) {
          visibleCams = Math.min(camCount, visibleCams + Math.max(1, Math.ceil(camCount / 40)));
          changed = true;
        }
        if (visiblePts < ptCount) {
          visiblePts = Math.min(ptCount, visiblePts + Math.max(20, Math.ceil(ptCount / 60)));
          changed = true;
        }
        if (changed) build(visibleCams, visiblePts);
        if (visibleCams < camCount || visiblePts < ptCount) {
          rafReveal = requestAnimationFrame(step);
        }
      };
      rafReveal = requestAnimationFrame(step);
    }

    // Orthophoto plane (map mode)
    if (mode === "map" && orthoUrl) {
      const loader = new THREE.TextureLoader();
      loader.load(
        orthoUrl,
        (tex) => {
          if (cancelled || st.disposed) {
            tex.dispose();
            return;
          }
          tex.colorSpace = THREE.SRGBColorSpace;
          const aspect = (tex.image?.width || 1) / (tex.image?.height || 1);
          let w = Math.max(20, Math.abs(orthoInfo?.world_width || 0));
          let h = Math.max(20, Math.abs(orthoInfo?.world_height || 0));
          if (!orthoInfo?.world_width || !orthoInfo?.world_height) {
            w = Math.max(20, h * aspect);
            h = Math.max(20, w / aspect);
          }
          if (w / h > aspect) h = w / aspect;
          else w = h * aspect;
          const plane = new THREE.Mesh(
            new THREE.PlaneGeometry(w, h),
            new THREE.MeshBasicMaterial({
              map: tex,
              side: THREE.DoubleSide,
              transparent: true,
              alphaTest: 0.01,
            }),
          );
          plane.rotation.x = -Math.PI / 2;
          plane.position.set(0, -0.5, 0);
          content.add(plane);
          st.orthoMesh = plane;
          const box = new THREE.Box3().setFromObject(plane);
          growSceneBox(box.clone());
          if (!box.isEmpty()) {
            const size = box.getSize(new THREE.Vector3());
            const center = box.getCenter(new THREE.Vector3());
            const canvas = st.renderer.domElement;
            const dist = mapFitDistance(
              size.x,
              size.z,
              camera.fov,
              canvas.clientWidth,
              canvas.clientHeight,
            );
            st.lastFrameBox = box.clone();
            controls.target.copy(center);
            // Looking exactly down the up axis is a degenerate look-at, so the
            // camera is nudged about a degree off nadir. At that angle the
            // framing changes by well under a pixel.
            camera.position.set(center.x, center.y + dist, center.z + dist * 0.02);
            controls.update();
            st.framed = true;
          }
        },
        undefined,
        () => {
          /* ignore */
        },
      );
    }

    return () => {
      cancelled = true;
      cancelAnimationFrame(rafReveal);
    };
  }, [cameras, path, points, mode, orthoUrl, orthoInfo, cloudUrl, cloudRenderMode, cloudPointSizeMeters, modelUrl, pointSize, showFlightPath, showCameras, live, cameraViewStyle, onGeometryInfo, cameraModels, selectedCameraId, showThumbnails, showGpsOffsets]);

  // Hover read-out: the project coordinate of the cloud point (or model
  // surface) under the mouse. Only while the mouse moves without a button held,
  // so orbiting and panning are untouched. The dense cloud uses a grid index of
  // its own points (built once, on first hover) -- testing every one of
  // millions of points on each mouse move would stall the viewer.
  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;
    const raycaster = new THREE.Raycaster();
    const ndc = new THREE.Vector2();
    const inv = new THREE.Matrix4();
    const localRay = new THREE.Ray();
    let pending: { x: number; y: number } | null = null;
    let frame = 0;
    let lastPick = 0;
    let shown = false;

    const emit = (value: [number, number, number] | null) => {
      const cb = onHoverPointRef.current;
      if (!cb) return;
      if (!value && !shown) return;
      shown = Boolean(value);
      cb(value);
    };

    const run = () => {
      frame = 0;
      const st = stateRef.current;
      const at = pending;
      pending = null;
      if (!at || !st || st.disposed || !onHoverPointRef.current) return;
      const rect = mount.getBoundingClientRect();
      if (!rect.width || !rect.height) return;
      ndc.x = ((at.x - rect.left) / rect.width) * 2 - 1;
      ndc.y = -((at.y - rect.top) / rect.height) * 2 + 1;
      st.camera.updateMatrixWorld();
      raycaster.setFromCamera(ndc, st.camera);
      // Pick tolerance: two screen pixels, as an angle.
      const pixelAngle = (2 * Math.tan(((st.camera.fov * Math.PI) / 180) / 2)) / rect.height;
      const o = st.origin;
      const cloud = st.cloud;
      if (cloud && cloud.visible) {
        let grid = pickGridRef.current;
        if (!grid || grid.geo !== cloud.geometry) {
          grid = buildPickGrid(cloud.geometry);
          pickGridRef.current = grid;
        }
        if (!grid) {
          emit(null);
          return;
        }
        cloud.updateMatrixWorld();
        inv.copy(cloud.matrixWorld).invert();
        localRay.copy(raycaster.ray).applyMatrix4(inv);
        localRay.direction.normalize();
        const material = cloud.material as THREE.PointsMaterial;
        const halfSize = material && material.sizeAttenuation ? (material.size || 0) / 2 : 0;
        const hit = pickGridPoint(grid, localRay, pixelAngle * 2, halfSize);
        if (hit < 0) {
          emit(null);
          return;
        }
        const pos = grid.pos;
        const world = new THREE.Vector3(pos[hit * 3], pos[hit * 3 + 1], pos[hit * 3 + 2]).applyMatrix4(cloud.matrixWorld);
        emit([world.x + o.x, world.y + o.y, world.z + o.z]);
        return;
      }
      // Model / mesh layer: a real ray-triangle test against the surfaces.
      const surfaces: THREE.Object3D[] = [];
      st.content.traverse((child) => {
        const mesh = child as THREE.Mesh;
        if (mesh.isMesh && mesh.visible) surfaces.push(mesh);
      });
      if (!surfaces.length) {
        emit(null);
        return;
      }
      const hits = raycaster.intersectObjects(surfaces, false);
      if (!hits.length) {
        emit(null);
        return;
      }
      const p = hits[0].point;
      emit([p.x + o.x, p.y + o.y, p.z + o.z]);
    };

    const onMove = (event: PointerEvent) => {
      if (!onHoverPointRef.current) return;
      if (event.buttons !== 0) {
        // Orbiting / panning: hide the read-out instead of chasing the drag.
        pending = null;
        emit(null);
        return;
      }
      pending = { x: event.clientX, y: event.clientY };
      if (frame) return;
      // Surfaces cost a full triangle test, so pace those a little more.
      const st = stateRef.current;
      const gap = st?.cloud ? 30 : 120;
      const wait = Math.max(0, gap - (performance.now() - lastPick));
      frame = window.setTimeout(() => {
        lastPick = performance.now();
        run();
      }, wait);
    };
    const onLeave = () => {
      pending = null;
      emit(null);
    };
    mount.addEventListener("pointermove", onMove);
    mount.addEventListener("pointerleave", onLeave);
    return () => {
      if (frame) window.clearTimeout(frame);
      mount.removeEventListener("pointermove", onMove);
      mount.removeEventListener("pointerleave", onLeave);
      pickGridRef.current = null;
    };
  }, []);

  // Click a camera in the RayCloud to select it. Raycasts against the real
  // camera glyphs built above (frustum + image plane), so the hit is the actual
  // camera object, not a screen-space guess.
  useEffect(() => {
    const st = stateRef.current;
    const mount = mountRef.current;
    if (!st || st.disposed || !mount || !onCameraSelect) return;
    const raycaster = new THREE.Raycaster();
    raycaster.params.Line = { threshold: 0.6 };
    const pointer = new THREE.Vector2();
    let downX = 0;
    let downY = 0;

    const onDown = (event: PointerEvent) => {
      downX = event.clientX;
      downY = event.clientY;
    };
    const onUp = (event: PointerEvent) => {
      // Ignore the end of an orbit/pan drag -- only a real click selects.
      if (Math.abs(event.clientX - downX) + Math.abs(event.clientY - downY) > 5) return;
      const state = stateRef.current;
      if (!state || state.disposed || !state.cameraPicks.length) return;
      const rect = mount.getBoundingClientRect();
      if (!rect.width || !rect.height) return;
      pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
      pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(pointer, state.camera);
      const objects = state.cameraPicks.map((entry) => entry.object);
      const hits = raycaster.intersectObjects(objects, true);
      if (!hits.length) {
        onCameraSelect(null);
        return;
      }
      let node: THREE.Object3D | null = hits[0].object;
      while (node && !objects.includes(node)) node = node.parent;
      const entry = state.cameraPicks.find((candidate) => candidate.object === node);
      onCameraSelect(entry ? entry.pick : null);
    };

    mount.addEventListener("pointerdown", onDown);
    mount.addEventListener("pointerup", onUp);
    return () => {
      mount.removeEventListener("pointerdown", onDown);
      mount.removeEventListener("pointerup", onUp);
    };
  }, [onCameraSelect]);

  // The colour toggle only flips a uniform; the render loop picks it up on the
  // next frame with no reload and no shader recompile.
  useEffect(() => {
    const st = stateRef.current;
    if (!st || st.disposed) return;
    for (const uniforms of Object.values(st.enhance)) {
      if (uniforms) uniforms.uEnhance.value = enhanceColors ? 1 : 0;
    }
  }, [enhanceColors]);

  // Point-size changes just rescale the already-loaded material in place --
  // no rebuild, no re-fetching the dense cloud/mesh file over the network.
  useEffect(() => {
    const st = stateRef.current;
    if (!st || st.disposed) return;
    if (st.cloud && st.cloudBaseSize != null) {
      (st.cloud.material as THREE.PointsMaterial).size = st.cloudBaseSize * pointSize;
    }
    if (st.points && st.pointsBaseSize != null) {
      (st.points.material as THREE.PointsMaterial).size = st.pointsBaseSize * pointSize;
    }
  }, [pointSize]);

  const resetView = () => {
    const st = stateRef.current;
    if (!st) return;
    const box = st.sceneBox || st.lastFrameBox || new THREE.Box3().setFromObject(st.content);
    if (box.isEmpty()) return;
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    st.controls.target.copy(center);
    if (mode === "map") {
      const canvas = st.renderer.domElement;
      const dist = mapFitDistance(
        size.x,
        size.z,
        st.camera.fov,
        canvas.clientWidth,
        canvas.clientHeight,
      );
      st.camera.position.set(center.x, center.y + dist, center.z + dist * 0.02);
    } else {
      // Fit used to snap to a fixed Y-up position no matter which way the
      // reconstruction is oriented, so pressing it undid the orientation
      // instead of restoring it. Frame around the data's own vertical axis.
      // Same view the content opened with: a dense cloud straight down, a
      // surface model obliquely -- both north up.
      st.sceneUp.copy(frameSurvey(st.camera, st.controls, st.renderer.domElement, box, Boolean(st.cloud)));
    }
    st.controls.update();
  };

  // Preset view-angle buttons (CloudCompare-style left toolbar). Reframes the
  // real camera against the actually-loaded content's bounding box -- no
  // fixed/fake positions, no dataset-specific assumptions. The "vertical"
  // axis is whichever axis has the smallest extent (the same heuristic
  // already used to auto-frame a freshly loaded dense cloud above), so this
  // works whether the reconstruction's up axis is X, Y or Z.
  const presetView = (which: "top" | "bottom" | "front" | "back" | "left" | "right") => {
    const st = stateRef.current;
    if (!st) return;
    const box = st.sceneBox || st.lastFrameBox || new THREE.Box3().setFromObject(st.content);
    if (box.isEmpty()) return;
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    const dims = [
      { axis: "x" as const, value: size.x },
      { axis: "y" as const, value: size.y },
      { axis: "z" as const, value: size.z },
    ].sort((a, b) => a.value - b.value);
    const vertical = dims[0].axis;
    const horizontals = (["x", "y", "z"] as const).filter((axis) => axis !== vertical);
    const frontAxis = horizontals[0];
    const sideAxis = horizontals[1];
    const radius = Math.max(size.x, size.y, size.z, 10) * 1.6;
    const axisVec = (axis: "x" | "y" | "z", sign: number) =>
      new THREE.Vector3(axis === "x" ? sign : 0, axis === "y" ? sign : 0, axis === "z" ? sign : 0);

    // The orbit axis stays the scene's vertical on EVERY preset. Giving "top"
    // and "bottom" a horizontal up (what this did) meant that the moment the
    // user dragged after pressing one, OrbitControls span the survey around a
    // horizontal axis and tipped it on its side.
    const up = axisVec(vertical, 1);
    let dir: THREE.Vector3;
    // Looking exactly along the up axis is a degenerate look-at, so the two
    // pole views are nudged about a degree off it: visually the same picture,
    // but the view stays well-defined and can still be rotated out of.
    let nudge = 0;
    switch (which) {
      case "top":
        dir = axisVec(vertical, 1);
        nudge = -0.02;
        break;
      case "bottom":
        dir = axisVec(vertical, -1);
        nudge = -0.02;
        break;
      case "front":
        dir = axisVec(frontAxis, 1);
        break;
      case "back":
        dir = axisVec(frontAxis, -1);
        break;
      case "left":
        dir = axisVec(sideAxis, -1);
        break;
      case "right":
      default:
        dir = axisVec(sideAxis, 1);
        break;
    }
    st.sceneUp.copy(up);
    setOrbitUp(st.camera, st.controls, up);
    st.camera.position
      .copy(center)
      .addScaledVector(dir, radius)
      .addScaledVector(
        nudge ? unitAxis(northAxisFor(vertical).axis, northAxisFor(vertical).sign) : axisVec(frontAxis, 1),
        radius * nudge,
      );
    st.controls.target.copy(center);
    st.controls.update();
  };

  useImperativeHandle(
    ref,
    () => ({
      fit: () => resetView(),
      zoomBy: (factor: number) => {
        const st = stateRef.current;
        if (!st || st.disposed) return;
        // Dolly along the real view vector, respecting the same dolly limits
        // the wheel obeys.
        const offset = st.camera.position.clone().sub(st.controls.target);
        const distance = offset.length();
        const next = Math.min(
          Math.max(distance * factor, st.controls.minDistance || 1e-3),
          st.controls.maxDistance || Infinity,
        );
        st.camera.position.copy(st.controls.target).add(offset.setLength(next));
        st.controls.update();
      },
      setPresetView: (which) => presetView(which),
      setNavMode: (navMode) => {
        const st = stateRef.current;
        if (!st || st.disposed) return;
        st.controls.mouseButtons = {
          LEFT: navMode === "pan" ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE,
          MIDDLE: THREE.MOUSE.DOLLY,
          RIGHT: THREE.MOUSE.PAN,
        };
      },
    }),
    [],
  );

  const empty =
    mode === "map"
      ? !orthoUrl
      : !cloudUrl && !modelUrl && !cameras.length && !points.length && !path.length;

  return (
    <div className={`scene-wrap ${live ? "live" : ""} ${cameraViewStyle ? "raycloud" : ""}`}>
      <div className="scene-canvas" ref={mountRef} />
      {markers && markers.length ? (
        <div className="scene-markers" ref={markerLayerRef}>
          <svg className="scene-marker-stems" ref={stemLayerRef} aria-hidden="true">
            {markers.map((marker, index) => (marker.stem ? (
              <line key={`stem-${marker.id}`} data-index={index} className={marker.active ? "active" : ""} style={{ display: "none" }} />
            ) : null))}
          </svg>
          {markers.map((marker, index) => (
            <button
              key={marker.id}
              type="button"
              data-index={index}
              className={`scene-marker ${marker.kind || "primary"} ${marker.active ? "active" : ""}`}
              style={{ display: "none" }}
              title={marker.title || marker.label}
              onClick={() => onMarkerClick?.(marker.id)}
            >
              {marker.kind === "pin" || marker.kind === "survey" ? (
                <svg className="scene-marker-arrow" viewBox="0 0 28 48" aria-hidden="true">
                  <ellipse className="base" cx="14" cy="44" rx="10" ry="3.2" />
                  <path className="body" d="M10 2 H18 V24 H26 L14 44 L2 24 H10 Z" />
                  <path className="shine" d="M11.5 4 V24" />
                </svg>
              ) : (
                <span className="scene-marker-dot" />
              )}
              {marker.kind === "secondary" || marker.quiet ? null : <strong>{marker.label}</strong>}
            </button>
          ))}
        </div>
      ) : null}
      {empty ? <div className="scene-empty">{emptyMessage}</div> : null}
      {statusLabel ? (
        <div className={`scene-hud ${live ? "live" : ""}`}>
          <span className="scene-hud-dot" aria-hidden />
          <span>{statusLabel}</span>
        </div>
      ) : null}
      {cloudUrl && !live && mode === "3d" && !sceneChrome ? (
        <div className="scene-hint top">{cloudRenderMode === "mesh" ? "Triangle mesh" : "Dense colored cloud"}</div>
      ) : null}
      {!empty ? (
        <button type="button" className="scene-reset" onClick={resetView}>
          Fit
        </button>
      ) : null}
      {!sceneChrome ? (
        <div className="scene-hint">
          {mode === "map" ? "Drag to pan · Scroll to zoom" : "Left-drag orbit · Right-drag pan · Scroll zoom"}
        </div>
      ) : null}
      {sceneChrome ? (
        <div className="scene-pointsize-ctrl">
          <span>Point Size</span>
          <button
            type="button"
            aria-label="Decrease point size"
            onClick={() => onPointSizeChange?.(Math.max(0.2, Math.round((pointSize - 0.2) * 10) / 10))}
          >
            −
          </button>
          <button
            type="button"
            aria-label="Increase point size"
            onClick={() => onPointSizeChange?.(Math.min(4, Math.round((pointSize + 0.2) * 10) / 10))}
          >
            +
          </button>
        </div>
      ) : null}
      {sceneChrome ? (
        <div className="scene-viewcube-toolbar">
          <button type="button" aria-label="Top view" title="Top view" onClick={() => presetView("top")}>
            <ViewCubeIcon face="top" />
          </button>
          <button type="button" aria-label="Bottom view" title="Bottom view" onClick={() => presetView("bottom")}>
            <ViewCubeIcon face="bottom" />
          </button>
          <button type="button" aria-label="Front view" title="Front view" onClick={() => presetView("front")}>
            <ViewCubeIcon face="front" />
          </button>
          <button type="button" aria-label="Back view" title="Back view" onClick={() => presetView("back")}>
            <ViewCubeIcon face="back" />
          </button>
          <button type="button" aria-label="Left view" title="Left view" onClick={() => presetView("left")}>
            <ViewCubeIcon face="left" />
          </button>
          <button type="button" aria-label="Right view" title="Right view" onClick={() => presetView("right")}>
            <ViewCubeIcon face="right" />
          </button>
        </div>
      ) : null}
      {sceneChrome ? (
        <div className="scene-chrome-corner">
          <div className="scene-scalebar">
            <span className="scene-scalebar-line" ref={scaleBarLineRef} />
            <em ref={scaleBarLabelRef}>0</em>
          </div>
          <canvas className="scene-axis-gizmo" ref={axisCanvasRef} width={88} height={88} />
        </div>
      ) : null}
    </div>
  );
}

/** Icon-only (no text) glyph for a preset view-angle button: a rounded
 * square frame with a direction chevron (top/bottom/left/right) or a
 * dot/ring (front = facing it head-on, back = the far/hidden side). */
function viewGlyph(face: "top" | "bottom" | "front" | "back" | "left" | "right") {
  if (face === "top") return <path d="M12 7l4.5 5h-9L12 7z" fill="currentColor" />;
  if (face === "bottom") return <path d="M12 17l-4.5-5h9L12 17z" fill="currentColor" />;
  if (face === "left") return <path d="M7 12l5-4.5v9L7 12z" fill="currentColor" />;
  if (face === "right") return <path d="M17 12l-5 4.5v-9L17 12z" fill="currentColor" />;
  if (face === "front") return <circle cx="12" cy="12" r="3" fill="currentColor" />;
  return <circle cx="12" cy="12" r="3" fill="none" stroke="currentColor" strokeWidth="1.4" />;
}

function ViewCubeIcon({ face }: { face: "top" | "bottom" | "front" | "back" | "left" | "right" }) {
  return (
    <svg viewBox="0 0 24 24" xmlns="http://www.w3.org/2000/svg">
      <rect x="3.5" y="3.5" width="17" height="17" rx="3" fill="none" stroke="currentColor" strokeOpacity="0.55" strokeWidth="1.4" />
      {viewGlyph(face)}
    </svg>
  );
}

const SceneViewer = forwardRef<SceneViewerHandle, Props>(SceneViewerImpl);
SceneViewer.displayName = "SceneViewer";
export default SceneViewer;

/** The reconstruction's vertical axis, read off the data itself: a
 * photogrammetry scene is a thin slab, so the axis with the smallest extent is
 * the one pointing up. Nothing here assumes Y-up or Z-up, and nothing is
 * dataset-specific. */
/** Set the axis the viewer orbits around.
 *
 * OrbitControls caches the quaternion that maps camera.up onto +Y exactly
 * ONCE, in its constructor (three r170, OrbitControls.js:132 -- "so camera.up
 * is the orbit axis"), and update() never recomputes it. Assigning camera.up
 * afterwards therefore moves the camera but leaves the controls still orbiting
 * around whatever up was in force at construction time, which is three.js'
 * default (0,1,0). On a Z-up reconstruction that means every drag spins the
 * survey around a horizontal axis and drives it edge-on until it sticks --
 * which is why the preset-view buttons repositioned the camera correctly and
 * the model still would not turn. Changing the up axis has to refresh the
 * controls' cached quaternion as well. */
function setOrbitUp(
  camera: THREE.PerspectiveCamera,
  controls: OrbitControls,
  up: THREE.Vector3,
) {
  camera.up.copy(up);
  const internals = controls as unknown as {
    _quat?: THREE.Quaternion;
    _quatInverse?: THREE.Quaternion;
  };
  if (internals._quat && internals._quatInverse) {
    internals._quat.setFromUnitVectors(camera.up, new THREE.Vector3(0, 1, 0));
    internals._quatInverse.copy(internals._quat).invert();
  }
}

/** Map-north for a scene whose vertical axis is `up`. Georeferenced clouds
 * are east/north/up (Z up, +Y north); a Y-up scene follows three.js' own
 * convention of -Z pointing north. */
function northAxisFor(up: "x" | "y" | "z"): { axis: "x" | "y" | "z"; sign: number } {
  if (up === "y") return { axis: "z", sign: -1 };
  return { axis: up === "x" ? "z" : "y", sign: 1 };
}

function verticalAxisOf(size: THREE.Vector3): "x" | "y" | "z" {
  const dims = [
    { axis: "x" as const, value: size.x },
    { axis: "y" as const, value: size.y },
    { axis: "z" as const, value: size.z },
  ].sort((a, b) => a.value - b.value);
  return dims[0].axis;
}

function unitAxis(axis: "x" | "y" | "z", sign = 1) {
  return new THREE.Vector3(
    axis === "x" ? sign : 0,
    axis === "y" ? sign : 0,
    axis === "z" ? sign : 0,
  );
}

function cameraGlyphScale(cameras: SceneCamera[]) {
  // Size the camera glyphs from how far apart the cameras ACTUALLY are, not
  // from the survey's overall span. The old span/58 rule produced image planes
  // several times wider than the gap between neighbouring shots, so every
  // photo overlapped its neighbours into one unreadable slab. Using the median
  // nearest-neighbour distance makes the planes tile the flight lines the way
  // a photogrammetry viewer is supposed to look.
  if (cameras.length < 2) return 2.5;

  // Cap the sample: this is O(n^2) and a couple of hundred cameras already
  // give a stable median for a survey flown at constant spacing.
  const sample = cameras.length > 200
    ? cameras.filter((_, index) => index % Math.ceil(cameras.length / 200) === 0)
    : cameras;

  const neighbourDistances: number[] = [];
  for (let i = 0; i < sample.length; i++) {
    const a = sample[i];
    let best = Infinity;
    for (let j = 0; j < sample.length; j++) {
      if (i === j) continue;
      const b = sample[j];
      const dx = a.x - b.x;
      const dy = a.y - b.y;
      const dz = a.z - b.z;
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 < best) best = d2;
    }
    if (Number.isFinite(best) && best > 0) neighbourDistances.push(Math.sqrt(best));
  }

  if (!neighbourDistances.length) return 2.5;
  neighbourDistances.sort((a, b) => a - b);
  const median = neighbourDistances[Math.floor(neighbourDistances.length / 2)];
  // Just over half the spacing: neighbouring photos sit side by side with a
  // visible gap instead of covering each other.
  return Math.max(0.05, median * 0.28);
}

/** Uniform XY grid over a point cloud's own positions, so the point under
 * the mouse is found by visiting only the cells along the view ray. */
type PickGrid = {
  geo: THREE.BufferGeometry;
  pos: ArrayLike<number>;
  count: number;
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
  cell: number;
  nx: number;
  ny: number;
  start: Uint32Array;
  order: Uint32Array;
  stamp: Uint32Array;
  stampId: number;
};

function buildPickGrid(geo: THREE.BufferGeometry): PickGrid | null {
  const attr = geo.getAttribute("position") as THREE.BufferAttribute | undefined;
  if (!attr || attr.itemSize !== 3 || !(attr.array instanceof Float32Array)) return null;
  const pos = attr.array;
  const count = attr.count;
  if (!count) return null;
  geo.computeBoundingBox();
  const b = geo.boundingBox;
  if (!b || b.isEmpty()) return null;
  const w = Math.max(b.max.x - b.min.x, 1e-6);
  const h = Math.max(b.max.y - b.min.y, 1e-6);
  // About 48 points per cell on average, with at most 4096 cells a side.
  let cell = Math.sqrt((w * h * 48) / count);
  cell = Math.max(cell, Math.max(w, h) / 4096, 1e-6);
  const nx = Math.floor(w / cell) + 1;
  const ny = Math.floor(h / cell) + 1;
  const cells = nx * ny;
  const start = new Uint32Array(cells + 1);
  const minX = b.min.x;
  const minY = b.min.y;
  for (let i = 0; i < count; i += 1) {
    const cx = Math.min(nx - 1, ((pos[i * 3] - minX) / cell) | 0);
    const cy = Math.min(ny - 1, ((pos[i * 3 + 1] - minY) / cell) | 0);
    start[cy * nx + cx + 1] += 1;
  }
  for (let c = 0; c < cells; c += 1) start[c + 1] += start[c];
  const cursor = start.slice(0, cells);
  const order = new Uint32Array(count);
  for (let i = 0; i < count; i += 1) {
    const cx = Math.min(nx - 1, ((pos[i * 3] - minX) / cell) | 0);
    const cy = Math.min(ny - 1, ((pos[i * 3 + 1] - minY) / cell) | 0);
    order[cursor[cy * nx + cx]++] = i;
  }
  return {
    geo, pos, count, minX, minY, minZ: b.min.z, maxX: b.max.x, maxY: b.max.y, maxZ: b.max.z,
    cell, nx, ny, start, order, stamp: new Uint32Array(cells), stampId: 0,
  };
}

/** Index of the nearest point (along the ray) that lies within the pick cone
 * (angle `tolerance` plus the drawn point radius), or -1. */
function pickGridPoint(g: PickGrid, ray: THREE.Ray, tolerance: number, pointRadius: number): number {
  const ox = ray.origin.x, oy = ray.origin.y, oz = ray.origin.z;
  const dx = ray.direction.x, dy = ray.direction.y, dz = ray.direction.z;
  const margin = g.cell + pointRadius;
  // Clip the ray to the cloud's bounds (slab test).
  let t0 = 0;
  let t1 = Infinity;
  const slabs: Array<[number, number, number, number]> = [
    [ox, dx, g.minX - margin, g.maxX + margin],
    [oy, dy, g.minY - margin, g.maxY + margin],
    [oz, dz, g.minZ - margin, g.maxZ + margin],
  ];
  for (const [o, d, lo, hi] of slabs) {
    if (Math.abs(d) < 1e-12) {
      if (o < lo || o > hi) return -1;
      continue;
    }
    let a = (lo - o) / d;
    let c = (hi - o) / d;
    if (a > c) [a, c] = [c, a];
    if (a > t0) t0 = a;
    if (c < t1) t1 = c;
    if (t0 > t1) return -1;
  }
  if (!Number.isFinite(t1)) return -1;
  g.stampId += 1;
  if (g.stampId >= 0xffffffff) {
    g.stamp.fill(0);
    g.stampId = 1;
  }
  const id = g.stampId;
  const pos = g.pos;
  // Step so consecutive samples move at most half a cell sideways.
  const lateral = Math.hypot(dx, dy);
  const step = lateral > 1e-9 ? (g.cell * 0.5) / lateral : t1 - t0 + 1;
  let best = -1;
  let bestT = Infinity;
  for (let t = t0; t <= t1 + step; t += step) {
    if (t > bestT + step) break;
    const px = ox + dx * t;
    const py = oy + dy * t;
    const reach = tolerance * Math.max(Math.min(t + step, t1), 0) + pointRadius + g.cell;
    const cx0 = Math.max(0, Math.floor((px - reach - g.minX) / g.cell));
    const cx1 = Math.min(g.nx - 1, Math.floor((px + reach - g.minX) / g.cell));
    const cy0 = Math.max(0, Math.floor((py - reach - g.minY) / g.cell));
    const cy1 = Math.min(g.ny - 1, Math.floor((py + reach - g.minY) / g.cell));
    for (let cy = cy0; cy <= cy1; cy += 1) {
      for (let cx = cx0; cx <= cx1; cx += 1) {
        const c = cy * g.nx + cx;
        if (g.stamp[c] === id) continue;
        g.stamp[c] = id;
        for (let k = g.start[c], end = g.start[c + 1]; k < end; k += 1) {
          const i = g.order[k];
          const vx = pos[i * 3] - ox;
          const vy = pos[i * 3 + 1] - oy;
          const vz = pos[i * 3 + 2] - oz;
          const along = vx * dx + vy * dy + vz * dz;
          if (along <= 0 || along >= bestT) continue;
          const r = tolerance * along + pointRadius;
          const off2 = vx * vx + vy * vy + vz * vz - along * along;
          if (off2 <= r * r) {
            best = i;
            bestT = along;
          }
        }
      }
    }
  }
  return best;
}

function createDefaultCameraGlyph(c: SceneCamera, origin: THREE.Vector3) {
  const camGroup = new THREE.Group();
  camGroup.position.set(c.x - origin.x, c.y - origin.y, c.z - origin.z);
  camGroup.add(
    new THREE.Mesh(
      new THREE.SphereGeometry(0.55, 10, 10),
      new THREE.MeshBasicMaterial({ color: 0x0071e3 }),
    ),
  );
  const dir = c.dir || [0, -1, 0];
  const tip = new THREE.Vector3(dir[0], dir[1], dir[2]).normalize();
  if (tip.lengthSq() > 0.01) {
    camGroup.add(new THREE.ArrowHelper(tip, new THREE.Vector3(0, 0, 0), 3.5, 0xffcc00, 0.8, 0.5));
  }
  return camGroup;
}

/** Rotation matrix from an OpenSfM angle-axis vector (world -> camera). */
function matrixFromAngleAxis(rotation: number[]) {
  const [rx, ry, rz] = rotation;
  const theta = Math.sqrt(rx * rx + ry * ry + rz * rz);
  const m = new THREE.Matrix3();
  if (theta < 1e-12) return m.identity();
  const kx = rx / theta;
  const ky = ry / theta;
  const kz = rz / theta;
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const v = 1 - c;
  m.set(
    kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s,
    ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s,
    kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c,
  );
  return m;
}

/** The camera's own axes expressed in world space.
 *
 * OpenSfM's convention: X_cam = R * X_world, camera looks down camera +Z, image
 * +x is right and image +y points DOWN. The world-space axes are therefore the
 * ROWS of R (equivalently the columns of R transposed). Using the real rotation
 * -- not just the optical axis with a guessed up vector -- is what gives each
 * image plane its true roll. */
function cameraBasis(c: SceneCamera) {
  if (c.rotation && c.rotation.length >= 3) {
    const e = matrixFromAngleAxis(c.rotation).elements; // column-major
    // Matrix3.elements is column-major: element[col * 3 + row].
    const right = new THREE.Vector3(e[0], e[3], e[6]).normalize();     // R row 0
    const down = new THREE.Vector3(e[1], e[4], e[7]).normalize();      // R row 1
    const forward = new THREE.Vector3(e[2], e[5], e[8]).normalize();   // R row 2
    if (right.lengthSq() > 0.5 && forward.lengthSq() > 0.5) {
      return { right, up: down.clone().negate(), forward };
    }
  }
  // No rotation available: fall back to the optical axis with a stable up
  // reference. Roll is unknown in this case and is not invented beyond this.
  const dir = new THREE.Vector3(...(c.dir || [0, 0, 1]));
  const forward = dir.lengthSq() > 0.01 ? dir.normalize() : new THREE.Vector3(0, 0, 1);
  const reference = Math.abs(forward.dot(new THREE.Vector3(0, 0, 1))) > 0.92
    ? new THREE.Vector3(0, 1, 0)
    : new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3().crossVectors(forward, reference).normalize();
  const up = new THREE.Vector3().crossVectors(right, forward).normalize();
  return { right, up, forward };
}

/**
 * One camera drawn the way a photogrammetry RayCloud draws it: the solved
 * camera centre, its real frustum, the source photo sitting on that frustum's
 * image plane, and a ray along the optical axis toward the reconstruction.
 *
 * The frustum's shape comes from the calibrated intrinsics this reconstruction
 * actually solved (focal length, principal point, sensor pixel dimensions), so
 * a wide lens draws a wide frustum and the image plane carries the photo's true
 * aspect ratio. Only the frustum's LENGTH is a display choice (scaled to the
 * scene so the glyphs stay readable); everything about its shape is measured.
 */
function createRayCloudCameraGlyph(
  c: SceneCamera,
  scale: number,
  thumbUrl: string | null,
  textureLoader: THREE.TextureLoader,
  textureCache: Map<string, THREE.Texture>,
  origin: THREE.Vector3,
  model: SceneCameraModel | null,
  selected: boolean,
  showThumbnail: boolean,
  showGpsOffset: boolean,
) {
  const group = new THREE.Group();
  group.position.set(c.x - origin.x, c.y - origin.y, c.z - origin.z);

  const { right, up, forward } = cameraBasis(c);

  // Real image geometry. OpenSfM normalises focal and principal point by the
  // larger image dimension, so pixels = value * max(width, height).
  const imageWidth = model?.width && model.width > 0 ? model.width : null;
  const imageHeight = model?.height && model.height > 0 ? model.height : null;
  const normalizer = imageWidth && imageHeight ? Math.max(imageWidth, imageHeight) : null;
  const focalX = model?.focal_x && model.focal_x > 0 ? model.focal_x : null;
  const focalY = model?.focal_y && model.focal_y > 0 ? model.focal_y : focalX;

  // `scale` is the target half-width of the image plane in world metres,
  // derived from the real spacing between cameras. The frustum's SHAPE (its
  // field of view and aspect) still comes entirely from the calibration; only
  // how far down the optical axis we draw it is a display choice, chosen so
  // neighbouring photos sit side by side instead of overlapping.
  const targetHalfWidth = scale;
  let depth = targetHalfWidth * 1.5;
  let halfWidth = targetHalfWidth;
  let halfHeight = targetHalfWidth * 0.66;
  let principalRight = 0;
  let principalUp = 0;

  if (imageWidth && imageHeight && normalizer && focalX && focalY) {
    const fxPixels = focalX * normalizer;
    const fyPixels = (focalY || focalX) * normalizer;
    // Depth at which this camera's real horizontal field of view spans the
    // target width -- so a wide lens still draws a wide, shallow frustum.
    depth = (targetHalfWidth * fxPixels) / (imageWidth / 2);
    halfWidth = targetHalfWidth;
    // True image aspect, straight from the calibrated focal lengths.
    halfHeight = (depth * (imageHeight / 2)) / fyPixels;
    // Principal-point offset shifts the image plane off the optical axis,
    // exactly as the calibration says it does.
    principalRight = (depth * (model?.c_x ?? 0) * normalizer) / fxPixels;
    principalUp = -(depth * (model?.c_y ?? 0) * normalizer) / fyPixels;
  }

  const center = forward
    .clone()
    .multiplyScalar(depth)
    .add(right.clone().multiplyScalar(principalRight))
    .add(up.clone().multiplyScalar(principalUp));

  // Corners ordered so the texture maps upright: image +y is down, so the top
  // of the photo is the +up side.
  const topLeft = center.clone().add(right.clone().multiplyScalar(-halfWidth)).add(up.clone().multiplyScalar(halfHeight));
  const topRight = center.clone().add(right.clone().multiplyScalar(halfWidth)).add(up.clone().multiplyScalar(halfHeight));
  const bottomRight = center.clone().add(right.clone().multiplyScalar(halfWidth)).add(up.clone().multiplyScalar(-halfHeight));
  const bottomLeft = center.clone().add(right.clone().multiplyScalar(-halfWidth)).add(up.clone().multiplyScalar(-halfHeight));
  const corners = [bottomLeft, bottomRight, topRight, topLeft];

  const frustumColor = selected ? 0x60a5fa : 0x18b957;
  const linePoints = [
    new THREE.Vector3(0, 0, 0), corners[0],
    new THREE.Vector3(0, 0, 0), corners[1],
    new THREE.Vector3(0, 0, 0), corners[2],
    new THREE.Vector3(0, 0, 0), corners[3],
    corners[0], corners[1],
    corners[1], corners[2],
    corners[2], corners[3],
    corners[3], corners[0],
  ];
  const lineGeo = new THREE.BufferGeometry().setFromPoints(linePoints);
  lineGeo.computeBoundingSphere();
  group.add(new THREE.LineSegments(lineGeo, new THREE.LineBasicMaterial({
    color: frustumColor,
    transparent: true,
    opacity: selected ? 1 : 0.92,
  })));

  // Optical-axis ray: the direction this image actually observed the scene
  // from, drawn a few frustum-lengths deep toward the reconstruction.
  const rayGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0),
    forward.clone().multiplyScalar(scale * 5),
  ]);
  rayGeo.computeBoundingSphere();
  group.add(new THREE.Line(rayGeo, new THREE.LineBasicMaterial({
    color: frustumColor,
    transparent: true,
    opacity: selected ? 0.75 : 0.28,
  })));

  const planeGeo = new THREE.BufferGeometry().setFromPoints(corners);
  planeGeo.setIndex([0, 1, 2, 0, 2, 3]);
  planeGeo.computeVertexNormals();
  planeGeo.computeBoundingSphere();
  // UVs matched to the corner order above so the photo reads upright.
  planeGeo.setAttribute(
    "uv",
    new THREE.BufferAttribute(new Float32Array([0, 0, 1, 0, 1, 1, 0, 1]), 2),
  );

  const planeMat = new THREE.MeshBasicMaterial({
    color: thumbUrl && showThumbnail ? 0xffffff : frustumColor,
    transparent: true,
    opacity: thumbUrl && showThumbnail ? 1 : 0.12,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  group.add(new THREE.Mesh(planeGeo, planeMat));

  if (thumbUrl && showThumbnail) {
    const cachedTex = textureCache.get(thumbUrl);
    if (cachedTex) {
      planeMat.map = cachedTex;
      planeMat.needsUpdate = true;
    } else {
      textureLoader.load(
        thumbUrl,
        (tex) => {
          tex.colorSpace = THREE.SRGBColorSpace;
          textureCache.set(thumbUrl, tex);
          planeMat.map = tex;
          planeMat.needsUpdate = true;
        },
        undefined,
        () => {
          // Real thumbnail failed to load -- fall back to the plain
          // translucent footprint fill instead of a broken/blank plane.
          planeMat.color.set(frustumColor);
          planeMat.opacity = 0.12;
          planeMat.needsUpdate = true;
        },
      );
    }
  }

  // Green dot: the bundle-adjusted (optimized) camera center the
  // reconstruction actually solved for.
  group.add(new THREE.Mesh(
    new THREE.SphereGeometry((selected ? 0.34 : 0.2) * scale, 14, 14),
    new THREE.MeshBasicMaterial({ color: selected ? 0x60a5fa : 0x22c55e }),
  ));

  // Blue dot + correction line: the drone's real raw EXIF/onboard GPS
  // position (converted into this same local frame), and the real offset
  // bundle adjustment applied to reach the green (optimized) position
  // above. Both are omitted -- not faked -- when the backend couldn't
  // resolve a raw GPS fix for this image.
  // The raw-GPS dot and its correction line are diagnostics, not scenery: in a
  // survey whose onboard GPS is off by more than the site is wide (this one
  // averages 117 m) they swamp the entire view, so they are opt-in and always
  // drawn for whichever camera is selected.
  if ((showGpsOffset || selected) && c.gps_x != null && c.gps_y != null && c.gps_z != null) {
    const gpsLocal = new THREE.Vector3(c.gps_x - c.x, c.gps_y - c.y, c.gps_z - c.z);
    const gpsDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.18 * scale, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0x3b82f6 }),
    );
    gpsDot.position.copy(gpsLocal);
    group.add(gpsDot);

    const errorLineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), gpsLocal]);
    group.add(new THREE.Line(errorLineGeo, new THREE.LineBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.9 })));
  }

  return group;
}

function disposeObject(obj: THREE.Object3D) {
  obj.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (mesh.geometry) mesh.geometry.dispose();
    const mat = mesh.material;
    if (Array.isArray(mat)) mat.forEach((m) => m.dispose());
    else if (mat) mat.dispose();
  });
}

// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { PLYLoader } from "three/examples/jsm/loaders/PLYLoader.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";

export type V3 = { x: number; y: number; z: number };
export type RayCam = V3 & { dir?: number[] };
export type LayerState = "off" | "loading" | "on" | "error";

type Props = {
  cameras: RayCam[];
  points: V3[];
  showCameras: boolean;
  showPoints: boolean;
  /** Each camera's viewing ray (optical axis) down to the tie-point ground level. */
  showRays?: boolean;
  /** Browser-sized copy of the dense cloud (PLY, same local frame as the cameras). */
  cloudUrl?: string | null;
  /** Browser-sized copy of the textured mesh (GLB, same local frame as the cameras). */
  meshUrl?: string | null;
  onLayerState?: (layer: "cloud" | "mesh", state: LayerState, detail?: string) => void;
  /** Click on a camera dot: index into `cameras`, or null for a click on empty space. */
  onCameraClick?: (index: number | null) => void;
  /** Frame the view on these positions instead of the drawn ones (kept while cameras are being added). */
  fitTo?: V3[] | null;
  /** Real dense points written so far (3D-view frame, z up), sampled; drawn with their own colours. */
  livePoints?: { xyz: Float32Array; rgb: Uint8Array } | null;
};

const MAX_POINTS = 250_000;
// The reconstruction frame is x east, y north, z up; three.js is y up. Same mapping for every layer.
const Z_UP_TO_Y_UP = -Math.PI / 2;

type Api = {
  camObj: THREE.Points;
  ptObj: THREE.Points;
  rayObj: THREE.LineSegments;
  cloud: THREE.Group;
  mesh: THREE.Group;
  live: THREE.Group;
  fit: (c: RayCam[], p: V3[], frameOn?: V3[] | null) => void;
  draw: () => void;
};

/** Camera positions (blue), sparse tie points (green), camera rays, dense cloud and textured mesh in one light 3D view.
 * OpenSfM frame: x east, y north, z up. */
export default function RayCloudView({ cameras, points, showCameras, showPoints, showRays = false, cloudUrl = null, meshUrl = null, onLayerState, onCameraClick, fitTo = null, livePoints = null }: Props) {
  const hostRef = useRef<HTMLDivElement | null>(null);
  const apiRef = useRef<Api | null>(null);
  const [failed, setFailed] = useState(false);
  const stateCb = useRef(onLayerState);
  stateCb.current = onLayerState;
  const clickCb = useRef(onCameraClick);
  clickCb.current = onCameraClick;

  useEffect(() => {
    const host = hostRef.current;
    if (!host) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch {
      setFailed(true);
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    host.appendChild(renderer.domElement);
    renderer.domElement.style.cssText = "position:absolute;inset:0;width:100%;height:100%;display:block";
    const scene = new THREE.Scene();
    scene.add(new THREE.AmbientLight(0xffffff, 1.0));
    const sun = new THREE.DirectionalLight(0xffffff, 0.6);
    sun.position.set(1, 2, 1);
    scene.add(sun);
    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1e7);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = false;

    const mk = (color: number, size: number) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(0), 3));
      const mat = new THREE.PointsMaterial({ color, size, sizeAttenuation: false });
      const obj = new THREE.Points(geo, mat);
      obj.frustumCulled = false;
      scene.add(obj);
      return obj;
    };
    const ptObj = mk(0x22c55e, 2);
    const camObj = mk(0x0a64e8, 9);
    camObj.renderOrder = 3;
    // soft round sprites for the camera dots
    const c = document.createElement("canvas");
    c.width = c.height = 64;
    const g = c.getContext("2d");
    if (g) {
      g.beginPath();
      g.arc(32, 32, 28, 0, Math.PI * 2);
      g.fillStyle = "#fff";
      g.fill();
      g.lineWidth = 6;
      g.strokeStyle = "#fff";
      g.stroke();
      const tex = new THREE.CanvasTexture(c);
      const m = camObj.material as THREE.PointsMaterial;
      m.map = tex;
      m.alphaTest = 0.5;
      m.transparent = true;
    }

    const rayGeo = new THREE.BufferGeometry();
    rayGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(0), 3));
    const rayObj = new THREE.LineSegments(rayGeo, new THREE.LineBasicMaterial({ color: 0x7c3aed, transparent: true, opacity: 0.55 }));
    rayObj.frustumCulled = false;
    rayObj.visible = false;
    scene.add(rayObj);

    // Dense cloud and mesh keep their own (z-up) coordinates; the group turns them y-up like the rest.
    const cloud = new THREE.Group();
    cloud.rotation.x = Z_UP_TO_Y_UP;
    scene.add(cloud);
    const mesh = new THREE.Group();
    mesh.rotation.x = Z_UP_TO_Y_UP;
    scene.add(mesh);
    const live = new THREE.Group();
    live.rotation.x = Z_UP_TO_Y_UP;
    scene.add(live);

    const draw = () => renderer.render(scene, camera);
    controls.addEventListener("change", draw);

    const size = () => {
      const w = Math.max(1, host.clientWidth);
      const h = Math.max(1, host.clientHeight);
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      draw();
    };
    const ro = new ResizeObserver(size);
    ro.observe(host);

    const toGl = (list: V3[], cap: number) => {
      const step = list.length > cap ? Math.ceil(list.length / cap) : 1;
      const out = new Float32Array(Math.ceil(list.length / step) * 3);
      let k = 0;
      for (let i = 0; i < list.length; i += step) {
        out[k++] = list[i].x;
        out[k++] = list[i].z;
        out[k++] = -list[i].y;
      }
      return out.subarray(0, k);
    };

    /** Optical axis of each camera, from its centre to the median tie-point height
     * (or a fixed share of the scene size when the axis does not point down). */
    const buildRays = (cams: RayCam[], pts: V3[], radius: number) => {
      const zs = pts.length ? pts.map((p) => p.z).sort((a, b) => a - b) : [];
      const ground = zs.length ? zs[Math.floor(zs.length / 2)] : null;
      const out: number[] = [];
      for (const cm of cams) {
        const d = cm.dir;
        if (!d || d.length < 3) continue;
        const n = Math.hypot(d[0], d[1], d[2]) || 1;
        const ux = d[0] / n, uy = d[1] / n, uz = d[2] / n;
        let t = radius * 0.25;
        if (ground != null && uz < -1e-3) {
          const hit = (ground - cm.z) / uz;
          if (hit > 0 && hit < radius * 4) t = hit;
        }
        const ex = cm.x + ux * t, ey = cm.y + uy * t, ez = cm.z + uz * t;
        out.push(cm.x, cm.z, -cm.y, ex, ez, -ey);
      }
      rayObj.geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(out), 3));
    };

    // Camera picking: a click (not a drag) selects the nearest camera dot within a few pixels on screen.
    let camStep = 1;
    let downAt: [number, number] | null = null;
    const onDown = (e: PointerEvent) => {
      downAt = [e.clientX, e.clientY];
    };
    const onUp = (e: PointerEvent) => {
      const d = downAt;
      downAt = null;
      if (!d || !clickCb.current || Math.hypot(e.clientX - d[0], e.clientY - d[1]) > 5) return;
      if (!camObj.visible) return;
      const rect = renderer.domElement.getBoundingClientRect();
      const arr = camObj.geometry.getAttribute("position");
      const v = new THREE.Vector3();
      let best = -1;
      let bestD = 12;
      for (let i = 0; i < arr.count; i++) {
        v.fromBufferAttribute(arr, i).project(camera);
        if (v.z < -1 || v.z > 1) continue;
        const sx = rect.left + ((v.x + 1) / 2) * rect.width;
        const sy = rect.top + ((1 - v.y) / 2) * rect.height;
        const dd = Math.hypot(sx - e.clientX, sy - e.clientY);
        if (dd < bestD) {
          bestD = dd;
          best = i;
        }
      }
      clickCb.current(best >= 0 ? best * camStep : null);
    };
    renderer.domElement.addEventListener("pointerdown", onDown);
    renderer.domElement.addEventListener("pointerup", onUp);

    let framedOn: V3[] | null = null;
    const fit = (cams: RayCam[], pts: V3[], frameOn: V3[] | null = null) => {
      camStep = cams.length > 50000 ? Math.ceil(cams.length / 50000) : 1;
      const camArr = toGl(cams, 50000);
      const ptArr = toGl(pts, MAX_POINTS);
      camObj.geometry.setAttribute("position", new THREE.BufferAttribute(camArr, 3));
      ptObj.geometry.setAttribute("position", new THREE.BufferAttribute(ptArr, 3));
      const box = new THREE.Box3();
      const v = new THREE.Vector3();
      const boxArrs = frameOn && frameOn.length ? [toGl(frameOn, 50000)] : [camArr, ptArr];
      for (const arr of boxArrs) for (let i = 0; i < arr.length; i += 3) box.expandByPoint(v.set(arr[i], arr[i + 1], arr[i + 2]));
      if (box.isEmpty()) {
        draw();
        return;
      }
      const centre = box.getCenter(new THREE.Vector3());
      const radius = Math.max(box.getSize(new THREE.Vector3()).length() / 2, 1);
      buildRays(cams, pts, radius);
      // same framing as last time: only the drawn cameras changed, keep the user's view
      if (frameOn && frameOn === framedOn) {
        draw();
        return;
      }
      framedOn = frameOn;
      controls.target.copy(centre);
      camera.position.set(centre.x + radius * 0.9, centre.y + radius * 1.1, centre.z + radius * 1.4);
      camera.near = radius / 1000;
      camera.far = radius * 100;
      camera.updateProjectionMatrix();
      controls.update();
      draw();
    };

    apiRef.current = { camObj, ptObj, rayObj, cloud, mesh, live, fit, draw };
    size();
    return () => {
      ro.disconnect();
      renderer.domElement.removeEventListener("pointerdown", onDown);
      renderer.domElement.removeEventListener("pointerup", onUp);
      controls.dispose();
      clearGroup(cloud);
      clearGroup(mesh);
      clearGroup(live);
      renderer.dispose();
      renderer.domElement.remove();
      apiRef.current = null;
    };
  }, []);

  useEffect(() => {
    apiRef.current?.fit(cameras, points, fitTo);
  }, [cameras, points, fitTo]);

  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    a.camObj.visible = showCameras;
    a.ptObj.visible = showPoints;
    a.rayObj.visible = showRays;
    a.draw();
  }, [showCameras, showPoints, showRays, cameras, points]);

  // Dense cloud: loaded when the layer is switched on, dropped when it is switched off.
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    if (!cloudUrl) {
      clearGroup(a.cloud);
      a.draw();
      stateCb.current?.("cloud", "off");
      return;
    }
    let live = true;
    stateCb.current?.("cloud", "loading");
    new PLYLoader().load(
      cloudUrl,
      (geo) => {
        if (!live || !apiRef.current) {
          geo.dispose();
          return;
        }
        const hasColor = !!geo.getAttribute("color");
        const mat = new THREE.PointsMaterial({ size: 2, sizeAttenuation: false, vertexColors: hasColor, color: hasColor ? 0xffffff : 0x9aa3b2 });
        const pts = new THREE.Points(geo, mat);
        pts.frustumCulled = false;
        clearGroup(a.cloud);
        a.cloud.add(pts);
        a.draw();
        stateCb.current?.("cloud", "on", `${geo.getAttribute("position").count.toLocaleString()} points`);
      },
      undefined,
      (err) => {
        if (live) stateCb.current?.("cloud", "error", err instanceof Error ? err.message : "Could not load the point cloud");
      },
    );
    return () => {
      live = false;
    };
  }, [cloudUrl]);

  // Live dense points: replaced whenever more arrive.
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    clearGroup(a.live);
    if (livePoints && livePoints.xyz.length) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(livePoints.xyz, 3));
      geo.setAttribute("color", new THREE.BufferAttribute(livePoints.rgb, 3, true));
      const pts = new THREE.Points(geo, new THREE.PointsMaterial({ size: 2, sizeAttenuation: false, vertexColors: true }));
      pts.frustumCulled = false;
      a.live.add(pts);
    }
    a.draw();
  }, [livePoints]);

  // Textured mesh: same as the cloud.
  useEffect(() => {
    const a = apiRef.current;
    if (!a) return;
    if (!meshUrl) {
      clearGroup(a.mesh);
      a.draw();
      stateCb.current?.("mesh", "off");
      return;
    }
    let live = true;
    stateCb.current?.("mesh", "loading");
    new GLTFLoader().load(
      meshUrl,
      (gltf) => {
        if (!live || !apiRef.current) return;
        gltf.scene.traverse((o) => {
          const mats = (o as THREE.Mesh).material;
          for (const m of Array.isArray(mats) ? mats : mats ? [mats] : []) {
            const std = m as THREE.MeshStandardMaterial;
            if (std.isMeshStandardMaterial) {
              // the photo texture already carries the light; a default-metallic glTF material renders black
              std.metalness = 0;
              std.roughness = 1;
              std.needsUpdate = true;
            }
          }
        });
        clearGroup(a.mesh);
        a.mesh.add(gltf.scene);
        a.draw();
        stateCb.current?.("mesh", "on");
      },
      undefined,
      (err) => {
        if (live) stateCb.current?.("mesh", "error", err instanceof Error ? err.message : "Could not load the mesh");
      },
    );
    return () => {
      live = false;
    };
  }, [meshUrl]);

  if (failed) return <div className="p3-pr-3dfail">3D view is not available on this computer.</div>;
  return <div ref={hostRef} className="p3-pr-3d" />;
}

function disposeObject(o: THREE.Object3D) {
  const m = o as THREE.Mesh;
  m.geometry?.dispose?.();
  const mats = m.material;
  for (const mat of Array.isArray(mats) ? mats : mats ? [mats] : []) {
    for (const v of Object.values(mat)) if (v instanceof THREE.Texture) v.dispose();
    mat.dispose();
  }
}

function clearGroup(g: THREE.Group) {
  for (const child of [...g.children]) {
    child.traverse((o) => disposeObject(o));
    g.remove(child);
  }
}

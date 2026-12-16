// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useEffect, useMemo, useState } from "react";
import {
  browseClicksCsvNative,
  browseImageFilesNative,
  browseImagesFolderNative,
  browseUbxFilesNative,
  geotagApply,
  geotagPreview,
  scanImages,
  type GeotagMatch,
  type GeotagPreview,
  type ImageScanItem,
  type UnmatchedImage,
} from "../geotag/api";
import {
  browseDirectoryNative,
  browseObsFileNative,
  gnssDiscover,
  gnssDronePpk,
  gnssStaticRun,
  gnssUbxToRinex,
} from "./api";
import dsmImage from "../../images/DSM.png";
import dtmImage from "../../images/DTM.png";
import orthoImage from "../../images/Orthomosaic.png";
import pointCloudImage from "../../images/Dense Point Cloud.png";
import meshImage from "../../images/3D Mesh.png";
import contoursImage from "../../images/Contours.png";

export type WizardResult = {
  project_path: string;
  dataset_name: string;
  images_path: string;
};

type Mode = "home" | "static" | "drone";
type DroneStep = "ubx" | "base" | "ppk" | "images" | "clicks" | "review";

type Props = {
  onCancel: () => void;
  onDone: (result: WizardResult) => void;
  onProjectReady?: (result: WizardResult) => void;
  onStartProcessing?: () => void;
  showToast: (msg: string) => void;
  onLog?: (line: string) => void;
};

type StaticResult = {
  lat: number;
  lon: number;
  alt: number;
  rover_obs?: string | null;
  message?: string;
};

type TaggedResult = WizardResult & {
  written: number;
};

type FlightInput = {
  id: string;
  name: string;
  ubxPaths: string[];
  clicksPath: string;
  baseObsPaths: string[];
  posPaths: string[];
};

type WizardSession = {
  mode: Mode;
  droneStep: DroneStep;
  staticRoverDir: string;
  staticCorsDir: string;
  staticRoverFiles: string[];
  staticCorsFiles: string[];
  staticResult: StaticResult | null;
  ubxPath: string;
  roverObs: string;
  roverNav: string;
  baseObs: string;
  sharedObsPaths: string[];
  cameraOffsetX: string;
  cameraOffsetY: string;
  cameraOffsetZ: string;
  posPath: string;
  epochCount: number;
  flights: FlightInput[];
  imagesFolder: string;
  scanItems: ImageScanItem[];
  removedPaths: string[];
  clicksPath: string;
  preview: GeotagPreview | null;
  projectParent: string;
  datasetName: string;
  taggedResult: TaggedResult | null;
  updatedAt: number;
};

const WIZARD_SESSION_KEY = "parallax3d.gnssWizardSession";

function loadWizardSession(): Partial<WizardSession> {
  try {
    const raw = window.localStorage.getItem(WIZARD_SESSION_KEY);
    return raw ? (JSON.parse(raw) as Partial<WizardSession>) : {};
  } catch {
    return {};
  }
}

function makeFlight(index: number): FlightInput {
  return {
    id: `${Date.now()}-${index}-${Math.random().toString(16).slice(2)}`,
    name: `Flight ${index}`,
    ubxPaths: [],
    clicksPath: "",
    baseObsPaths: [],
    posPaths: [],
  };
}

function commonParent(paths: string[]): string {
  const folders = paths
    .filter(Boolean)
    .map((p) => p.replace(/[\\/][^\\/]*$/, ""))
    .filter(Boolean);
  if (!folders.length) return "";
  const split = folders.map((p) => p.split(/[\\/]+/));
  const out: string[] = [];
  for (let i = 0; i < split[0].length; i += 1) {
    const part = split[0][i];
    if (split.every((pieces) => (pieces[i] || "").toLowerCase() === part.toLowerCase())) out.push(part);
    else break;
  }
  return out.join("\\") || folders[0];
}

function applyCameraOffset(
  match: GeotagMatch,
  offsetX: number,
  offsetY: number,
  offsetZ: number,
): GeotagMatch {
  if (!offsetX && !offsetY && !offsetZ) return match;
  const yawRad = ((match.yaw || 0) * Math.PI) / 180;
  const north = offsetX * Math.cos(yawRad) - offsetY * Math.sin(yawRad);
  const east = offsetX * Math.sin(yawRad) + offsetY * Math.cos(yawRad);
  const latMeters = 111_320;
  const lonMeters = Math.max(1, 111_320 * Math.cos((match.lat * Math.PI) / 180));
  return {
    ...match,
    lat: match.lat + north / latMeters,
    lon: match.lon + east / lonMeters,
    alt: (match.alt || 0) + offsetZ,
  };
}

export default function WorkflowWizard({ onCancel, onDone, onProjectReady, onStartProcessing, showToast, onLog }: Props) {
  const saved = useMemo(() => loadWizardSession(), []);
  const [mode, setMode] = useState<Mode>(saved.mode || "drone");
  const [busy, setBusy] = useState(false);
  const [processingLabel, setProcessingLabel] = useState("");
  const [error, setError] = useState<string | null>(null);

  // Shared / static
  const [staticRoverDir, setStaticRoverDir] = useState(saved.staticRoverDir || "");
  const [staticCorsDir, setStaticCorsDir] = useState(saved.staticCorsDir || "");
  const [staticRoverFiles, setStaticRoverFiles] = useState<string[]>(saved.staticRoverFiles || []);
  const [staticCorsFiles, setStaticCorsFiles] = useState<string[]>(saved.staticCorsFiles || []);
  const [staticResult, setStaticResult] = useState<StaticResult | null>(saved.staticResult || null);

  // Drone
  const [droneStep, setDroneStep] = useState<DroneStep>(saved.droneStep || "ubx");
  const [ubxPath, setUbxPath] = useState(saved.ubxPath || "");
  const [roverObs, setRoverObs] = useState(saved.roverObs || "");
  const [roverNav, setRoverNav] = useState(saved.roverNav || "");
  const [baseObs, setBaseObs] = useState(saved.baseObs || "");
  const [sharedObsPaths, setSharedObsPaths] = useState<string[]>(saved.sharedObsPaths?.length ? saved.sharedObsPaths : saved.baseObs ? [saved.baseObs] : []);
  const [cameraOffsetX, setCameraOffsetX] = useState(saved.cameraOffsetX || "0");
  const [cameraOffsetY, setCameraOffsetY] = useState(saved.cameraOffsetY || "0");
  const [cameraOffsetZ, setCameraOffsetZ] = useState(saved.cameraOffsetZ || "0");
  const [posPath, setPosPath] = useState(saved.posPath || "");
  const [epochCount, setEpochCount] = useState(saved.epochCount || 0);
  const [flights, setFlights] = useState<FlightInput[]>(() => saved.flights?.length ? saved.flights : [makeFlight(1)]);

  const [imagesFolder, setImagesFolder] = useState(saved.imagesFolder || "");
  const [scanItems, setScanItems] = useState<ImageScanItem[]>(saved.scanItems || []);
  const [removedPaths, setRemovedPaths] = useState<Set<string>>(new Set(saved.removedPaths || []));
  const [clicksPath, setClicksPath] = useState(saved.clicksPath || "");
  const [preview, setPreview] = useState<GeotagPreview | null>(saved.preview || null);
  const [projectParent, setProjectParent] = useState(saved.projectParent || "");
  const [datasetName, setDatasetName] = useState(saved.datasetName || "project_tagged");
  const [taggedResult, setTaggedResult] = useState<TaggedResult | null>(saved.taggedResult || null);
  const [mappingReady, setMappingReady] = useState(false);
  const [processingProducts, setProcessingProducts] = useState({
    dsm: true,
    dtm: false,
    ortho: true,
    pointCloud: true,
    mesh: false,
    contours: false,
  });

  const activeImages = useMemo(
    () => scanItems.filter((im) => !removedPaths.has(im.path)),
    [scanItems, removedPaths],
  );

  useEffect(() => {
    if (droneStep === "base") setDroneStep("ppk");
    if (droneStep === "clicks" || droneStep === "review") setDroneStep("ppk");
  }, [droneStep]);

  useEffect(() => {
    const session: WizardSession = {
      mode,
      droneStep,
      staticRoverDir,
      staticCorsDir,
      staticRoverFiles,
      staticCorsFiles,
      staticResult,
      ubxPath,
      roverObs,
      roverNav,
      baseObs,
      sharedObsPaths,
      cameraOffsetX,
      cameraOffsetY,
      cameraOffsetZ,
      posPath,
      epochCount,
      flights,
      imagesFolder,
      scanItems,
      removedPaths: [...removedPaths],
      clicksPath,
      preview,
      projectParent,
      datasetName,
      taggedResult,
      updatedAt: Date.now(),
    };
    window.localStorage.setItem(WIZARD_SESSION_KEY, JSON.stringify(session));
    window.dispatchEvent(new CustomEvent("parallax3d:wizard-session"));
  }, [
    mode,
    droneStep,
    staticRoverDir,
    staticCorsDir,
    staticRoverFiles,
    staticCorsFiles,
    staticResult,
    ubxPath,
    roverObs,
    roverNav,
    baseObs,
    sharedObsPaths,
    cameraOffsetX,
    cameraOffsetY,
    cameraOffsetZ,
    posPath,
    epochCount,
    flights,
    imagesFolder,
    scanItems,
    removedPaths,
    clicksPath,
    preview,
    projectParent,
    datasetName,
    taggedResult,
  ]);

  const activeMatches = useMemo(() => {
    if (!preview) return [] as GeotagMatch[];
    return preview.matched.filter((m) => !removedPaths.has(m.path));
  }, [preview, removedPaths]);

  const activeUnmatched = useMemo(() => {
    if (!preview) return [] as UnmatchedImage[];
    return preview.unmatched_images.filter((m) => !removedPaths.has(m.path));
  }, [preview, removedPaths]);

  const ubxPaths = useMemo(
    () => flights.flatMap((f) => f.ubxPaths).filter(Boolean),
    [flights],
  );
  const clicksPaths = useMemo(
    () => flights.map((f) => f.clicksPath).filter(Boolean),
    [flights],
  );
  const posPaths = useMemo(
    () => [...flights.flatMap((f) => f.posPaths).filter(Boolean), posPath].filter(Boolean),
    [flights, posPath],
  );
  const flightsMissingBaseObs = useMemo(
    () => flights.filter((f) => f.ubxPaths.length && !f.baseObsPaths.length && !sharedObsPaths.length && !baseObs),
    [flights, sharedObsPaths, baseObs],
  );
  function updateFlight(id: string, patch: Partial<FlightInput>) {
    setFlights((prev) => prev.map((flight) => (flight.id === id ? { ...flight, ...patch } : flight)));
  }

  function addFlight() {
    setFlights((prev) => [...prev, makeFlight(prev.length + 1)]);
  }

  function removeFlight(id: string) {
    setFlights((prev) => (prev.length > 1 ? prev.filter((flight) => flight.id !== id) : prev));
  }

  function logStep(line: string) {
    onLog?.(`[GNSS] ${line}`);
  }

  async function pickGnssFolder(
    title: string,
    setter: (v: string) => void,
    filesSetter: (files: string[]) => void,
  ) {
    const result = await browseDirectoryNative(title);
    if (!result?.path) {
      showToast("Folder picker needs the desktop app window");
      return null;
    }
    const folder = result.path;
    setter(folder);
    setError(null);
    try {
      const d = await gnssDiscover(folder);
      const listed = d.rinex_files?.length
        ? d.rinex_files
        : [...(d.obs_files || []), ...(d.nav_files || [])];
      filesSetter(listed);
      if (!listed.length && !(d.obs_files || []).length) {
        setError(
          `No RINEX files (.26O / .26P / .26B / .obs) found under:\n${folder}\n` +
            `Pick the folder that contains them (e.g. rov_base or the Reach_raw_…_RINEX_3_03 folder).`,
        );
      } else {
        showToast(`Found ${(d.obs_files || []).length} observation + ${listed.length} RINEX file(s)`);
      }
    } catch (e) {
      filesSetter([]);
      setError(e instanceof Error ? e.message : "Could not scan folder");
    }
    return folder;
  }

  async function runStatic() {
    if (!staticRoverDir) {
      setError("Select the rover base folder (Reach RINEX .26O / .obs).");
      return;
    }
    setBusy(true);
    setError(null);
    try {
      const res = await gnssStaticRun({
        rover_base_dir: staticRoverDir,
        cors_dir: staticCorsDir || null,
      });
      setStaticResult({
        lat: res.lat,
        lon: res.lon,
        alt: res.alt,
        rover_obs: res.rover_obs,
        message: res.message,
      });
      if (res.rover_obs) setBaseObs(res.rover_obs);
      showToast("Static base position ready");
    } catch (e) {
      setError(e instanceof Error ? e.message : "Static processing failed");
    } finally {
      setBusy(false);
    }
  }

  async function prepareUbxPaths(selectedUbx: string[]) {
    if (!selectedUbx.length) {
      setError("Select at least one UBX file first.");
      return null;
    }
    setBusy(true);
    setError(null);
    try {
      const results: Array<{ ubx: string; result: Awaited<ReturnType<typeof gnssUbxToRinex>> }> = [];
      for (const ubx of selectedUbx) {
        const result = await gnssUbxToRinex({ ubx_path: ubx });
        results.push({ ubx, result });
      }
      const first = results[0].result;
      setRoverObs(first.obs_file);
      setRoverNav(first.nav_file || "");
      setFlights((prev) =>
        prev.map((flight) => {
          const obsForFlight = results
            .filter((entry) => flight.ubxPaths.includes(entry.ubx))
            .map((entry) => entry.result.obs_file)
            .filter(Boolean);
          return obsForFlight.length && !flight.posPaths.length ? { ...flight } : flight;
        }),
      );
      showToast(`RINEX ready for ${results.length} flight log(s)`);
      return first;
    } catch (e) {
      setError(e instanceof Error ? e.message : "UBX → RINEX failed");
    } finally {
      setBusy(false);
    }
  }

  void prepareUbxPaths;

  async function runPpk() {
    const activeFlights = flights.filter((flight) => flight.ubxPaths.length);
    if (!activeFlights.length) {
      setError("Select UBX logs for at least one flight first.");
      return;
    }
    const defaultObs = sharedObsPaths[0] || baseObs;
    const missingObs = activeFlights.filter((flight) => !flight.baseObsPaths.length && !defaultObs);
    if (missingObs.length) {
      setError(`Select observation .O/.obs file(s) for: ${missingObs.map((flight) => flight.name).join(", ")}.`);
      return;
    }
    setBusy(true);
    setProcessingLabel("Preparing RINEX and PPK");
    setError(null);
    try {
      logStep(`PPK started for ${activeFlights.length} flight(s)`);
      const nextFlights = [...flights];
      const allPos: string[] = [];
      let totalEpochs = 0;
      for (const flight of activeFlights) {
        const flightPos: string[] = [];
        logStep(`${flight.name}: ${flight.ubxPaths.length} UBX log(s), base OBS ${flight.baseObsPaths[0] || defaultObs}`);
        for (const ubx of flight.ubxPaths) {
          logStep(`${flight.name}: converting ${ubx.split(/[\\/]/).pop()} to RINEX`);
          const rinex = await gnssUbxToRinex({ ubx_path: ubx });
          if (rinex.cached) logStep(`${flight.name}: reused existing RINEX ${rinex.obs_file}`);
          if (!roverObs) setRoverObs(rinex.obs_file);
          if (!roverNav && rinex.nav_file) setRoverNav(rinex.nav_file);
          logStep(`${flight.name}: running PPK for ${rinex.obs_file.split(/[\\/]/).pop()}`);
          const res = await gnssDronePpk({
            rover_obs: rinex.obs_file,
            base_obs: flight.baseObsPaths[0] || defaultObs,
            rover_nav: rinex.nav_file || null,
            base_lat: staticResult?.lat ?? null,
            base_lon: staticResult?.lon ?? null,
            base_alt: staticResult?.alt ?? null,
          });
          if (res.cached) logStep(`${flight.name}: reused existing PPK ${res.pos_file}`);
          flightPos.push(res.pos_file);
          allPos.push(res.pos_file);
          totalEpochs += res.epoch_count || 0;
          logStep(`${flight.name}: PPK output ${res.pos_file}`);
        }
        const index = nextFlights.findIndex((item) => item.id === flight.id);
        if (index >= 0) {
          nextFlights[index] = {
            ...nextFlights[index],
            posPaths: [...new Set([...(nextFlights[index].posPaths || []), ...flightPos])],
          };
        }
      }
      setFlights(nextFlights);
      setPosPath(allPos[0] || "");
      setBaseObs(activeFlights[0]?.baseObsPaths[0] || defaultObs);
      setEpochCount(totalEpochs);
      showToast(`PPK ready for ${activeFlights.length} flight(s)`);
      logStep(`PPK complete: ${allPos.length} position file(s), ${totalEpochs} epoch(s)`);
      setDroneStep("images");
    } catch (e) {
      setError(e instanceof Error ? e.message : "PPK failed");
    } finally {
      setBusy(false);
    }
  }

  async function importImages() {
    setBusy(true);
    setProcessingLabel("Loading image folder");
    setError(null);
    try {
      const picked = await browseImagesFolderNative("Select Camera Raw / images folder");
      if (!picked) {
        showToast("Folder picker needs the desktop app window");
        return;
      }
      const folder = picked.images_path || `${picked.project_path}\\${picked.dataset_name}`;
      logStep(`Scanning images from ${folder}`);
      const res = await scanImages({ folder });
      if (!res.count) {
        setError("No images found in the selected folder.");
        return;
      }
      setImagesFolder((prev) => (prev ? `${prev}; ${res.images_folder || folder}` : res.images_folder || folder));
      setScanItems((prev) => {
        const existing = new Set(prev.map((item) => item.path));
        return [...prev, ...res.images.filter((item) => !existing.has(item.path))];
      });
      setRemovedPaths(new Set());
      setPreview(null);
      if (!projectParent) setProjectParent(picked.project_path || folder.replace(/[\\/][^\\/]+$/, ""));
      if (!datasetName || datasetName === "project_tagged") setDatasetName((picked.dataset_name || "project") + "_tagged");
      if (res.sidecars.clicks_csv) setClicksPath(res.sidecars.clicks_csv);
      if (res.sidecars.ubx && !ubxPath) {
        setUbxPath(res.sidecars.ubx);
        updateFlight(flights[0].id, { ubxPaths: [res.sidecars.ubx] });
      }
      showToast(`${res.count} image(s) — review those without GPS clicks next`);
      logStep(`Images added from ${folder}: ${res.count}`);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Image import failed");
    } finally {
      setProcessingLabel("");
      setBusy(false);
    }
  }

  async function importImageFiles() {
    setBusy(true);
    setProcessingLabel("Loading image files");
    setError(null);
    try {
      const picked = await browseImageFilesNative("Select images from one or more flights");
      const files = picked?.image_files || [];
      if (!files.length) {
        showToast("File picker needs the desktop app window");
        return;
      }
      const res = await scanImages({ paths: files });
      if (!res.count) {
        setError("No images found in the selected files.");
        return;
      }
      setScanItems((prev) => {
        const existing = new Set(prev.map((item) => item.path));
        return [...prev, ...res.images.filter((item) => !existing.has(item.path))];
      });
      setImagesFolder((prev) => {
        const folder = res.images_folder || files[0].replace(/[\\/][^\\/]+$/, "");
        return prev ? `${prev}; ${folder}` : folder;
      });
      if (!projectParent) setProjectParent(picked?.project_path || files[0].replace(/[\\/][^\\/]+$/, ""));
      if (!datasetName || datasetName === "project_tagged") setDatasetName((picked?.dataset_name || "merged_flights") + "_tagged");
      setRemovedPaths(new Set());
      setPreview(null);
      showToast(`${res.count} selected image(s) loaded`);
      logStep(`Image files added: ${res.count}`);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Image import failed");
    } finally {
      setProcessingLabel("");
      setBusy(false);
    }
  }

  async function runPreview() {
    const allUbx = ubxPaths.length ? ubxPaths : [ubxPath].filter(Boolean);
    const allClicks = clicksPaths.length ? clicksPaths : [clicksPath].filter(Boolean);
    const allPos = posPaths.length ? posPaths : [posPath].filter(Boolean);
    if (!allClicks.length && !allUbx.length) {
      setError("clicks.csv is required (Psi / The / Phi attitude tags).");
      return;
    }
    // GNSS: one flight can span multiple UBX + clicks.csv — merge all under gps/
    const gpsFolder = commonParent([...allClicks, ...allUbx, ...allPos]);
    const useAutoPpk = Boolean(baseObs && gpsFolder);

    if (!useAutoPpk && !allPos.length && !allUbx.length) {
      setError("Need UBX / clicks and a base .O (or existing PPK .pos) before Match & review.");
      return;
    }
    if (!useAutoPpk && !allPos.length) {
      setError(
        "No PPK .pos yet and no base .O for auto-PPK. Go back to step 2–3, or pick base .O so Match can PPK every UBX log (like standard tools).",
      );
      return;
    }
    setBusy(true);
    setProcessingLabel("Matching images with GPS events");
    setError(null);
    try {
      const paths = activeImages.map((i) => i.path);
      logStep(`Matching ${paths.length || scanItems.length} image(s) with ${allClicks.length} click log(s) and ${allPos.length} PPK file(s)`);
      const res = await geotagPreview({
        image_paths: paths.length ? paths : scanItems.map((i) => i.path),
        ubx_path: allUbx[0] || undefined,
        clicks_csv_path: allClicks[0] || "",
        pos_path: allPos[0] || undefined,
        max_delta_sec: 5,
        auto_ppk: useAutoPpk,
        base_obs: baseObs || undefined,
        gps_folder: gpsFolder || undefined,
        base_lat: staticResult?.lat,
        base_lon: staticResult?.lon,
        base_alt: staticResult?.alt,
        clicks_csv_paths: allClicks,
        pos_paths: allPos,
        ubx_paths: allUbx,
      });
      const posFiles = (res as { pos_paths?: string[] }).pos_paths;
      if (posFiles?.length && !posPath) setPosPath(posFiles[0]);
      const nClicks = (res as { clicks_csv_paths?: string[] }).clicks_csv_paths?.length ?? 1;
      setPreview(res);
      setDroneStep("ppk");
      logStep(`Match complete: ${res.stats?.matched ?? 0}/${res.stats?.images ?? 0} image(s) matched`);
      showToast(
        `Matched ${res.stats?.matched ?? 0} / ${res.stats?.images ?? 0}` +
          (nClicks > 1 ? ` (merged ${nClicks} click logs)` : ""),
      );
    } catch (e) {
      setError(e instanceof Error ? e.message : "Geotag preview failed");
    } finally {
      setProcessingLabel("");
      setBusy(false);
    }
  }

  function removeImage(path: string) {
    setRemovedPaths((prev) => {
      const next = new Set(prev);
      next.add(path);
      return next;
    });
  }

  function restoreImage(path: string) {
    setRemovedPaths((prev) => {
      const next = new Set(prev);
      next.delete(path);
      return next;
    });
  }

  async function exportTagged() {
    if (!activeMatches.length) {
      setError("No matched images left. Restore images or fix clicks.csv / time sync.");
      return;
    }
    // Angles compulsory from clicks
    const missingAngles = activeMatches.filter(
      (m) => m.yaw == null || m.pitch == null || m.roll == null,
    );
    if (missingAngles.length) {
      setError(
        `clicks.csv must provide Psi/The/Phi for all matches (${missingAngles.length} missing).`,
      );
      return;
    }
    setBusy(true);
    setError(null);
    try {
      const parent = projectParent;
      if (!parent || !datasetName.trim()) {
        setError("Choose a Parallax3D project folder and project name first.");
        setBusy(false);
        return;
      }
      const outDir = `${parent}\\${datasetName || "project_tagged"}`;
      const ox = Number(cameraOffsetX) || 0;
      const oy = Number(cameraOffsetY) || 0;
      const oz = Number(cameraOffsetZ) || 0;
      const adjustedMatches = activeMatches.map((m) => applyCameraOffset(m, ox, oy, oz));
      if (ox || oy || oz) logStep(`Applying camera offset X=${ox}m Y=${oy}m Z=${oz}m before tagging`);
      const res = await geotagApply({
        matches: adjustedMatches.map((m) => ({
          path: m.path,
          lat: m.lat,
          lon: m.lon,
          alt: m.alt,
          name: m.name,
          click_index: m.click_index,
          click_time: m.click_time,
          image_time: m.image_time,
          delta_sec: m.delta_sec,
          yaw: m.yaw,
          pitch: m.pitch,
          roll: m.roll,
        })),
        copy_tagged: true,
        output_dataset_dir: outDir,
        write_geotxt: true,
      });
      showToast(`Tagged ${res.written} image(s) → ${res.dataset_name || datasetName}`);
      setTaggedResult({
        project_path: res.project_path || parent,
        dataset_name: res.dataset_name || datasetName,
        images_path: res.images_dir || `${outDir}\\images`,
        written: res.written,
      });
    } catch (e) {
      setError(e instanceof Error ? e.message : "Tagged export failed");
    } finally {
      setProcessingLabel("");
      setBusy(false);
    }
  }

  function finishWizard(result: WizardResult) {
    window.localStorage.removeItem(WIZARD_SESSION_KEY);
    window.dispatchEvent(new CustomEvent("parallax3d:wizard-session"));
    onDone(result);
  }

  function continueToMapping(result: WizardResult) {
    onProjectReady?.(result);
    setMappingReady(true);
    showToast("Tagged project ready for processing");
  }

  function startProcessingStage() {
    if (taggedResult && !mappingReady) continueToMapping(taggedResult);
    onStartProcessing?.();
  }

  if (mode === "home") {
    return (
      <section className="wizard wizard-modes-page">
        <div className="wizard-head">
          <div>
            <h2>New Project</h2>
            <p>Choose how you want to process this dataset.</p>
          </div>
          <button type="button" className="btn btn-secondary" onClick={onCancel}>
            Cancel
          </button>
        </div>

        <div className="wizard-modes">
          <button
            type="button"
            className="mode-card"
            onClick={() => {
              setMode("static");
              setError(null);
            }}
          >
            <span className="mode-card-kicker">Base station</span>
            <span className="mode-card-title">Static</span>
            <span className="mode-card-desc">
              Process rover base RINEX (.26O) with optional CORS. Saves a fixed base position for
              drone PPK.
            </span>
          </button>
          <button
            type="button"
            className="mode-card mode-card-primary"
            onClick={() => {
              setMode("drone");
              setDroneStep("ubx");
              setError(null);
            }}
          >
            <span className="mode-card-kicker">Recommended</span>
            <span className="mode-card-title">Drone Data Processing</span>
            <span className="mode-card-desc">
              UBX → RINEX, PPK, import images, clicks.csv attitude, export a tagged folder, then
              continue to mapping.
            </span>
          </button>
          <button type="button" className="mode-card" disabled>
            <span className="mode-card-kicker">Soon</span>
            <span className="mode-card-title">Kinematic</span>
            <span className="mode-card-desc">Coming soon.</span>
          </button>
        </div>
        {staticResult ? (
          <p className="validate ok" style={{ marginTop: 16 }}>
            Static base saved: {staticResult.lat.toFixed(8)}, {staticResult.lon.toFixed(8)},{" "}
            {staticResult.alt.toFixed(3)} m — continue with Drone Data Processing.
          </p>
        ) : null}
      </section>
    );
  }

  if (mode === "static") {
    return (
      <section className="wizard">
        <div className="wizard-head">
          <div>
            <h2>Static</h2>
            <p>Rover base folder that contains RINEX (files are nested OK). Folder dialogs do not list files — pick `rov_base` or the Reach_raw_… folder, then Run.</p>
          </div>
          <div className="wizard-mode-select">
            <select value={mode} onChange={(e) => setMode(e.target.value as Mode)} disabled={busy}>
              <option value="drone">Drone data processing</option>
              <option value="static">Static</option>
            </select>
            <button type="button" className="btn btn-secondary" onClick={onCancel} disabled={busy}>
              Close
            </button>
          </div>
        </div>
        {error ? <p className="validate bad">{error}</p> : null}
        <div className="card wizard-card">
          <div className="fields">
            <div className="field">
              <label>Rover base folder (.26B / .26O / .26P)</label>
              <div className="input-row">
                <input type="text" value={staticRoverDir} onChange={(e) => setStaticRoverDir(e.target.value)} />
                <button
                  type="button"
                  className="btn btn-secondary compact"
                  disabled={busy}
                  onClick={() => pickGnssFolder("Select rover base folder", setStaticRoverDir, setStaticRoverFiles)}
                >
                  Browse
                </button>
              </div>
              {staticRoverFiles.length > 0 ? (
                <ul className="review-list compact" style={{ marginTop: 8 }}>
                  {staticRoverFiles.slice(0, 12).map((f) => (
                    <li key={f}>
                      <span className="review-detail">{f}</span>
                    </li>
                  ))}
                  {staticRoverFiles.length > 12 ? (
                    <li>
                      <span className="review-detail">…and {staticRoverFiles.length - 12} more</span>
                    </li>
                  ) : null}
                </ul>
              ) : null}
            </div>
            <div className="field">
              <label>CORS / second base folder (optional)</label>
              <div className="input-row">
                <input type="text" value={staticCorsDir} onChange={(e) => setStaticCorsDir(e.target.value)} />
                <button
                  type="button"
                  className="btn btn-secondary compact"
                  disabled={busy}
                  onClick={() => pickGnssFolder("Select CORS / SOI base folder", setStaticCorsDir, setStaticCorsFiles)}
                >
                  Browse
                </button>
              </div>
              {staticCorsFiles.length > 0 ? (
                <ul className="review-list compact" style={{ marginTop: 8 }}>
                  {staticCorsFiles.slice(0, 12).map((f) => (
                    <li key={f}>
                      <span className="review-detail">{f}</span>
                    </li>
                  ))}
                </ul>
              ) : null}
            </div>
          </div>
          <div className="actions">
            <button type="button" className="btn btn-primary" onClick={runStatic} disabled={busy}>
              Run static
            </button>
            {staticResult ? (
              <button
                type="button"
                className="btn btn-secondary"
                onClick={() => {
                  setMode("drone");
                  setDroneStep("ubx");
                }}
              >
                Continue to Drone Data Processing
              </button>
            ) : null}
          </div>
          {staticResult ? (
            <p className="validate ok" style={{ marginTop: 12 }}>
              Base: {staticResult.lat.toFixed(8)}, {staticResult.lon.toFixed(8)},{" "}
              {staticResult.alt.toFixed(3)} m
              {staticResult.message ? ` — ${staticResult.message}` : ""}
            </p>
          ) : null}
        </div>
      </section>
    );
  }

  // Drone mode
  const steps: { id: DroneStep; label: string }[] = [
    { id: "ubx", label: "Data & Flights" },
    { id: "ppk", label: "Image Settings" },
    { id: "images", label: "Processing" },
    { id: "clicks", label: "Outputs" },
    { id: "review", label: "Reports & Export" },
  ];
  const visibleDroneStep: DroneStep = droneStep === "base" ? "ppk" : droneStep;
  const currentStepIndex = Math.max(0, steps.findIndex((step) => step.id === visibleDroneStep));
  const primaryFlight = flights[0];
  const firstBaseObs = sharedObsPaths[0] || baseObs;
  const loadedImageLabel = activeImages.length
    ? `${activeImages.length} image${activeImages.length === 1 ? "" : "s"} loaded`
    : "No images added yet";

  return (
    <section className="wizard new-project-ui">
      <aside className="np-sidebar">
        <div className="np-panel-title">Project Panel</div>
        <button type="button" className="np-project-action active">
          <span className="np-action-icon">▣</span>
          <span>
            <strong>New Project</strong>
            <small>Create a new drone data project</small>
          </span>
        </button>
        <button type="button" className="np-project-action" onClick={onCancel}>
          <span className="np-action-icon">□</span>
          <span>
            <strong>Open Project</strong>
            <small>Open an existing project</small>
          </span>
        </button>
        <button type="button" className="np-project-action" disabled>
          <span className="np-action-icon">○</span>
          <span>
            <strong>Recent Projects</strong>
            <small>View recently opened projects</small>
          </span>
        </button>
        <div className="np-workflow-title">Workflow Steps</div>
        <ol className="np-workflow-list">
          {steps.map((step, index) => (
            <li key={step.id}>
              <button
                type="button"
                className={`np-workflow-step ${index === currentStepIndex ? "active" : ""} ${index < currentStepIndex ? "done" : ""}`}
                onClick={() => setDroneStep(step.id)}
                disabled={busy || index > 2}
              >
                <span className="np-workflow-number">{index < currentStepIndex ? "✓" : index + 1}</span>
                <span>
                  <strong>{index + 1} {step.label}</strong>
                  <small>
                    {index === 0
                      ? "Import images and flight logs"
                      : index === 1
                        ? "Review image and PPK settings"
                        : index === 2
                          ? "Run the photogrammetry pipeline"
                          : index === 3
                            ? "Review results and exports"
                            : "Generate reports and maps"}
                  </small>
                </span>
              </button>
            </li>
          ))}
        </ol>
      </aside>

      <div className="np-main">
      <div className="wizard-head np-head">
        <div>
          <h2>{steps[currentStepIndex]?.label || "New Project"}</h2>
          <p>
            {droneStep === "ubx"
              ? "Set project details and flight logs to get started."
              : droneStep === "ppk"
                ? "Review and configure images, camera model, matching, PPK, and geotagging before processing."
              : "Continue through the existing Parallax3D project workflow."}
          </p>
        </div>
        <div className="wizard-mode-select">
          <select value={mode} onChange={(e) => setMode(e.target.value as Mode)} disabled={busy}>
            <option value="drone">Drone data processing</option>
            <option value="static">Static</option>
          </select>
          <button type="button" className="btn btn-secondary" onClick={onCancel} disabled={busy}>
            Close
          </button>
        </div>
      </div>

      <ol className="np-top-steps">
        {steps.map((s, index) => (
          <li key={s.id} className={droneStep === s.id ? "active" : index < currentStepIndex ? "done" : ""}>
            <button type="button" onClick={() => setDroneStep(s.id)} disabled={busy || index > 2}>
              <span>{index + 1}</span>
              {s.label}
            </button>
          </li>
        ))}
      </ol>

      {error ? <p className="validate bad">{error}</p> : null}
      {busy && processingLabel ? (
        <div className="progress-banner live wizard-progress-banner">
          <span className="progress-spinner" />
          <div>
            <strong>{processingLabel}</strong>
            <p className="sub">Working in the background. You can watch details in Log / Console.</p>
          </div>
        </div>
      ) : null}

      {droneStep !== "ubx" ? (
      <div className="card wizard-card project-location-card">
        <h3>Project location</h3>
        <p className="sub">
          Choose where Parallax3D should create the project folder. Tagged images, RINEX/PPK outputs,
          reports, and mapping products stay under this project.
        </p>
        <div className="fields two">
          <div className="field">
            <label>Parent folder</label>
            <div className="input-row">
              <input type="text" value={projectParent} onChange={(e) => setProjectParent(e.target.value)} />
              <button
                type="button"
                className="btn btn-secondary compact"
                disabled={busy}
                onClick={async () => {
                  const picked = await browseDirectoryNative("Select where to create the Parallax3D project");
                  if (picked?.path) setProjectParent(picked.path);
                }}
              >
                Browse
              </button>
            </div>
          </div>
          <div className="field">
            <label>Project folder name</label>
            <input type="text" value={datasetName} onChange={(e) => setDatasetName(e.target.value)} />
          </div>
        </div>
        {projectParent && datasetName ? (
          <p className="validate ok">Output: {projectParent}\{datasetName}</p>
        ) : null}
      </div>
      ) : null}

      {droneStep === "ubx" && (
        <div className="np-step-page">
          <section className="np-card">
            <h3>Project Settings</h3>
            <p className="sub">Define the project folder and basic settings for data organization.</p>
            <div className="np-form-grid">
              <div className="field">
                <label>Project folder</label>
                <div className="input-row">
                  <input type="text" value={projectParent} onChange={(e) => setProjectParent(e.target.value)} />
                  <button
                    type="button"
                    className="btn btn-secondary compact"
                    disabled={busy}
                    onClick={async () => {
                      const picked = await browseDirectoryNative("Select where to create the Parallax3D project");
                      if (picked?.path) setProjectParent(picked.path);
                    }}
                  >
                    Browse
                  </button>
                </div>
              </div>
              <div className="field">
                <label>Project name</label>
                <input type="text" value={datasetName} onChange={(e) => setDatasetName(e.target.value)} />
              </div>
            </div>
          </section>

          <section className="np-card">
            <h3>Flight Logs <span>(Optional)</span></h3>
            <p className="sub">Add flight logs for better geotagging accuracy and camera position estimation.</p>
            <div className="np-form-grid">
              <div className="field">
                <label>Flight log file <span className="np-pill">UBX / RINEX</span></label>
                <div className="input-row">
                  <input
                    type="text"
                    value={
                      primaryFlight?.ubxPaths.length
                        ? `${primaryFlight.ubxPaths.length} selected: ${primaryFlight.ubxPaths.map((p) => p.split(/[\\/]/).pop()).join(", ")}`
                        : ""
                    }
                    readOnly
                    placeholder="Select flight log file (.ubx / .rnx)"
                  />
                  <button
                    type="button"
                    className="btn btn-secondary compact"
                    disabled={busy || !primaryFlight}
                    onClick={async () => {
                      if (!primaryFlight) return;
                      const r = await browseUbxFilesNative(`Select all UBX logs for ${primaryFlight.name}`);
                      if (!r) {
                        showToast("File picker needs the desktop app window");
                        return;
                      }
                      if (r.error) {
                        setError(r.error);
                        return;
                      }
                      updateFlight(primaryFlight.id, {
                        ubxPaths: r.paths || [],
                        clicksPath: r.clicks_csv?.[0] || primaryFlight.clicksPath,
                        posPaths: r.pos || primaryFlight.posPaths,
                      });
                      setUbxPath(r.paths?.[0] || "");
                      if (r.clicks_csv?.[0]) setClicksPath(r.clicks_csv[0]);
                      if (r.clicks_csv?.length || r.pos?.length) {
                        showToast(
                          `${primaryFlight.name}: found ${r.clicks_csv?.length || 0} click log(s)` +
                            (r.pos?.length ? ` and ${r.pos.length} PPK file(s)` : ""),
                        );
                      }
                    }}
                  >
                    Browse
                  </button>
                </div>
              </div>
              <div className="field">
                <label>RINEX / PPK Log <span>(Optional)</span></label>
                <input
                  type="text"
                  value={primaryFlight?.posPaths.length ? primaryFlight.posPaths.map((p) => p.split(/[\\/]/).pop()).join(", ") : ""}
                  readOnly
                  placeholder="Auto-detected beside the selected flight log"
                />
              </div>
              <div className="field">
                <label>Base Observation File</label>
                <div className="input-row">
                  <input
                    type="text"
                    value={firstBaseObs}
                    onChange={(e) => {
                      setSharedObsPaths(e.target.value ? [e.target.value] : []);
                      setBaseObs(e.target.value);
                    }}
                    placeholder="Select base observation file (.obs)"
                  />
                  <button
                    type="button"
                    className="btn btn-secondary compact"
                    disabled={busy}
                    onClick={async () => {
                      const result = await browseObsFileNative("Select base observation file", imagesFolder || undefined);
                      if (!result?.path) {
                        showToast("File picker needs the desktop app window");
                        return;
                      }
                      setSharedObsPaths([result.path]);
                      setBaseObs(result.path);
                      setError(null);
                    }}
                  >
                    Browse
                  </button>
                </div>
              </div>
              <label className="np-toggle-field">
                <span>Use Base Observation File</span>
                <input type="checkbox" checked={Boolean(firstBaseObs)} readOnly />
                <small>Required for PPK processing</small>
              </label>
            </div>
            <div className="actions np-compact-actions">
              <button type="button" className="btn btn-secondary" onClick={addFlight} disabled={busy}>
                Add flight
              </button>
              {flights.length > 1 ? <span className="review-detail">{flights.length} flights configured</span> : null}
            </div>
            {flights.length > 1 ? (
              <ul className="np-extra-flights">
                {flights.slice(1).map((flight) => (
                  <li key={flight.id}>
                    <span>{flight.name}</span>
                    <button type="button" className="btn btn-ghost compact" onClick={() => removeFlight(flight.id)} disabled={busy}>
                      Remove
                    </button>
                  </li>
                ))}
              </ul>
            ) : null}
          </section>

          <div className="np-page-actions">
            <button type="button" className="btn btn-secondary" onClick={onCancel} disabled={busy}>
              Back
            </button>
            <button type="button" className="btn btn-primary" onClick={() => setDroneStep("ppk")} disabled={!ubxPaths.length}>
              Next: Image Settings
            </button>
          </div>
        </div>
      )}

      {droneStep === "base" && (
        <div className="card wizard-card">
          <h3>Observation files</h3>
          <p className="sub">
            Add the base observation file used for these flights. Add another observation file only when
            your base data is split into more than one file.
          </p>
          <div className="flight-table">
            {(sharedObsPaths.length ? sharedObsPaths : [""]).map((obs, index) => (
              <div className="flight-row" key={`obs-${index}`}>
                <label>
                  Observation file {index + 1}
                  <div className="input-row">
                    <input
                      type="text"
                      value={obs}
                      onChange={(e) => {
                        const next = [...(sharedObsPaths.length ? sharedObsPaths : [""])];
                        next[index] = e.target.value;
                        const cleaned = next.filter((p, i) => p || i === index);
                        setSharedObsPaths(cleaned);
                        setBaseObs(cleaned.find(Boolean) || "");
                      }}
                    />
                    <button
                      type="button"
                      className="btn btn-secondary compact"
                      disabled={busy}
                      onClick={async () => {
                        const startDir =
                          obs.replace(/[\\/][^\\/]+$/, "") ||
                          staticRoverDir ||
                          undefined;
                        const result = await browseObsFileNative(`Select observation file ${index + 1}`, startDir);
                        if (!result?.path) {
                          showToast("File picker needs the desktop app window");
                          return;
                        }
                        const next = [...(sharedObsPaths.length ? sharedObsPaths : [""])];
                        next[index] = result.path;
                        setSharedObsPaths(next);
                        setBaseObs(next.find(Boolean) || "");
                        setError(null);
                      }}
                    >
                      Browse
                    </button>
                    {index > 0 ? (
                      <button
                        type="button"
                        className="btn btn-ghost compact"
                        disabled={busy}
                        onClick={() => {
                          const next = sharedObsPaths.filter((_, i) => i !== index);
                          setSharedObsPaths(next);
                          setBaseObs(next.find(Boolean) || "");
                        }}
                      >
                        Remove
                      </button>
                    ) : null}
                  </div>
                </label>
              </div>
            ))}
          </div>
          {false ? (
          <div className="field">
            <label>Base .O / .obs file</label>
            <div className="input-row">
              <input type="text" value={baseObs} onChange={(e) => setBaseObs(e.target.value)} />
              <button
                type="button"
                className="btn btn-secondary compact"
                disabled={busy}
                onClick={async () => {
                  const startDir =
                    (staticResult?.rover_obs && staticResult.rover_obs.replace(/[\\/][^\\/]+$/, "")) ||
                    staticRoverDir ||
                    undefined;
                  const result = await browseObsFileNative(
                    "Select base observation (.26O / .obs)",
                    startDir,
                  );
                  if (!result?.path) {
                    showToast("File picker needs the desktop app window — restart Parallax3D.bat");
                    return;
                  }
                  setBaseObs(result.path);
                  setError(null);
                  showToast(`Base OBS: ${result.path.split(/[\\/]/).pop()}`);
                }}
              >
                Browse file…
              </button>
            </div>
          </div>
          ) : null}
          {staticResult ? (
            <p className="sub">
              Using Static base LLA: {staticResult.lat.toFixed(6)}, {staticResult.lon.toFixed(6)}
            </p>
          ) : null}
          <div className="actions">
            <button type="button" className="btn btn-secondary" onClick={() => setDroneStep("ubx")}>
              Back
            </button>
            <button
              type="button"
              className="btn btn-secondary"
              disabled={busy}
              onClick={() => setSharedObsPaths((prev) => [...(prev.length ? prev : [""]), ""])}
            >
              Add observation file
            </button>
            <button type="button" className="btn btn-primary" onClick={runPpk} disabled={Boolean(flightsMissingBaseObs.length) || busy}>
              Prepare PPK & continue
            </button>
          </div>
        </div>
      )}

      {droneStep === "ppk" && (
        <div className="np-step-page image-settings-page">
          <div className="image-settings-tools">
            <button type="button" className="btn btn-secondary compact" disabled>
              Load Preset
            </button>
            <button type="button" className="btn btn-secondary compact" disabled>
              Save Preset
            </button>
            <button type="button" className="btn btn-secondary compact" disabled>
              Reset to Default
            </button>
          </div>

          <section className="np-card image-settings-section">
            <h3>1. Image Import</h3>
            <div className="image-import-grid">
              <div className="image-import-box">
                <div className="image-import-icon">▧</div>
                <strong>Import images for the whole project</strong>
                <span className="review-detail">{loadedImageLabel}</span>
                <div className="actions np-compact-actions">
                  <button type="button" className="btn btn-primary" onClick={importImages} disabled={busy}>
                    Add Image Folder
                  </button>
                  <button type="button" className="btn btn-secondary" onClick={importImageFiles} disabled={busy}>
                    Add Image Files
                  </button>
                </div>
              </div>
              <div className="image-import-summary">
                <div className="image-import-details">
                  <div><span>Images Loaded</span><strong>{scanItems.length}</strong></div>
                  <div><span>Active Images</span><strong>{activeImages.length}</strong></div>
                  <div><span>Path</span><strong title={imagesFolder || undefined}>{imagesFolder || "No image path selected"}</strong></div>
                  <div><span>Supported Formats</span><strong>.JPG, .JPEG, .PNG, .TIF, .TIFF</strong></div>
                </div>
                <div className="image-import-actions">
                  <button type="button" className="btn btn-secondary compact" onClick={importImages} disabled={busy}>
                    Manage Images
                  </button>
                </div>
              </div>
            </div>
          </section>

          <section className="np-card image-settings-section">
            <h3>2. Camera & Matching Settings</h3>
            <div className="image-settings-grid four">
              <div className="settings-group">
                <h4>Camera Model</h4>
                <label>Focal Length (mm)<select disabled><option>Auto</option></select></label>
                <label>Sensor Size (mm)<select disabled><option>Auto</option></select></label>
                <label>Image Downscale<select disabled><option>1 (Original)</option></select></label>
                <label>Lens Distortion<select disabled><option>Auto</option></select></label>
              </div>
              <div className="settings-group">
                <h4>Image Matching</h4>
                <label>Keypoint Limit<select disabled><option>10,000</option></select></label>
                <label>Matching Quality<select disabled><option>High</option></select></label>
                <label>Tie Point Limit<select disabled><option>40,000</option></select></label>
                <label className="inline-toggle">Guided Matching <input type="checkbox" checked readOnly /></label>
              </div>
              <div className="settings-group">
                <h4>Keypoint Detection</h4>
                <label>Detector<select disabled><option>SIFT</option></select></label>
                <label>Peak Threshold<input type="text" value="0.04" readOnly /></label>
                <label>Edge Threshold<input type="text" value="10" readOnly /></label>
                <label>Max Keypoints<input type="text" value="10,000" readOnly /></label>
              </div>
              <div className="settings-group split">
                <h4>Masking</h4>
                <label className="inline-toggle">Use Image Masks <input type="checkbox" readOnly /></label>
                <label>Mask Directory<input type="text" placeholder="Select folder..." readOnly /></label>
                <h4>Image Groups</h4>
                <label className="inline-toggle">Group Images <input type="checkbox" readOnly /></label>
                <label>Group by Folder<select disabled><option>Off</option></select></label>
              </div>
            </div>
          </section>

          <section className="np-card image-settings-section">
            <h3>3. Georeferencing & Alignment</h3>
            <div className="image-settings-grid geo">
              <label>Georeferencing Source<select disabled><option>PPK (Recommended)</option></select></label>
              <label>Coordinate System<select disabled><option>WGS 84 (EPSG:4326)</option></select></label>
              <label className="inline-toggle">Use GCPs <input type="checkbox" readOnly /></label>
              <button type="button" className="btn btn-secondary compact" disabled>Manage GCPs</button>
            </div>
          </section>

          <section className="np-card image-settings-section">
            <h3>4. PPK Configuration & Geotagging</h3>
            <div className="np-settings-grid">
              <div>
                <span className="np-setting-label">Rover observation</span>
                <strong>{roverObs || "Not prepared yet"}</strong>
              </div>
              <div>
                <span className="np-setting-label">Base observation</span>
                <strong>{baseObs || firstBaseObs || "Not selected"}</strong>
              </div>
              <div>
                <span className="np-setting-label">PPK output</span>
                <strong>{posPath || "Run PPK to create position file"}</strong>
              </div>
              <div>
                <span className="np-setting-label">Click logs / PPK files</span>
                <strong>{clicksPaths.length || (clicksPath ? 1 : 0)} click log(s), {posPaths.length} PPK file(s)</strong>
              </div>
            </div>
            <div className="camera-offset-grid">
              <label>X forward (m)<input type="number" value={cameraOffsetX} onChange={(e) => setCameraOffsetX(e.target.value)} /></label>
              <label>Y right (m)<input type="number" value={cameraOffsetY} onChange={(e) => setCameraOffsetY(e.target.value)} /></label>
              <label>Z vertical (m)<input type="number" value={cameraOffsetZ} onChange={(e) => setCameraOffsetZ(e.target.value)} /></label>
            </div>
            <div className="actions np-compact-actions">
              <button type="button" className="btn btn-primary" onClick={runPpk} disabled={busy}>
                Run PPK
              </button>
              <button type="button" className="btn btn-secondary" onClick={runPreview} disabled={busy || !scanItems.length}>
                Match & Review
              </button>
              <button type="button" className="btn btn-primary" onClick={exportTagged} disabled={busy || !activeMatches.length || Boolean(taggedResult)}>
                Create tagged folder
              </button>
            </div>
          </section>

          <section className="np-card image-settings-section">
            <h3>5. Advanced Options</h3>
            <div className="advanced-options-row">
              <label className="inline-toggle">Remove Blurred Images <input type="checkbox" checked readOnly /></label>
              <label className="inline-toggle">Remove Duplicates <input type="checkbox" checked readOnly /></label>
              <label>Min Overlap (%)<input type="text" value="60" readOnly /></label>
              <label>Image Orientation<select disabled><option>Use EXIF</option></select></label>
              <label className="inline-toggle">Rolling Shutter Correction <input type="checkbox" readOnly /></label>
              <label className="inline-toggle">Radiometric Calibration <input type="checkbox" readOnly /></label>
            </div>
          </section>

          <section className="np-card image-settings-section">
            <h3>6. Preview & Quality Check <span>(After Geotagging)</span></h3>
            <div className="quality-grid">
              <div className="quality-card">
                <h4>Geotagging Status</h4>
                <p className={taggedResult ? "validate ok" : preview ? "validate ok" : "sub"}>
                  {taggedResult
                    ? "Images geotagged successfully"
                    : preview
                      ? "GPS/PPK matching ready"
                      : "Waiting for Match & Review"}
                </p>
                <div className="quality-stats">
                  <span>Total Images <strong>{scanItems.length}</strong></span>
                  <span>Matched <strong>{activeMatches.length}</strong></span>
                  <span>Failed <strong>{activeUnmatched.length}</strong></span>
                </div>
              </div>
              <div className="quality-card">
                <h4>Processing / Log Status</h4>
                <p className="sub">{processingLabel || (busy ? "Working..." : "Ready")}</p>
                <div className="quality-stats">
                  <span>Epochs <strong>{epochCount || 0}</strong></span>
                  <span>Removed <strong>{removedPaths.size}</strong></span>
                  <span>Tagged <strong>{taggedResult?.written || 0}</strong></span>
                </div>
              </div>
              <div className="quality-card">
                <h4>Image Preview</h4>
                <ul className="mini-review-list">
                  {activeMatches.map((m) => (
                    <li key={m.path}>
                      <div>
                        <strong>{m.name}</strong>
                        <span>{m.lat.toFixed(6)}, {m.lon.toFixed(6)}</span>
                      </div>
                      <button type="button" className="btn btn-stop compact" onClick={() => removeImage(m.path)}>
                        Remove
                      </button>
                    </li>
                  ))}
                  {!activeMatches.length ? <li><span>No matched images yet</span></li> : null}
                </ul>
              </div>
              <div className="quality-card">
                <h4>Quality Summary</h4>
                <p className="validate ok">Good Images {activeMatches.length}</p>
                <p className="validate bad">Needs Review {activeUnmatched.length}</p>
                {taggedResult ? <p className="validate ok">Tagged folder ready</p> : null}
              </div>
            </div>
          </section>

          {taggedResult ? (
            <section className="np-card project-location-card">
              <h3>Tagged folder ready</h3>
              <p className="sub">
                {taggedResult.written} image(s) were tagged with latitude, longitude, altitude, Psi, The, and Phi.
              </p>
              <p className="validate ok">
                {taggedResult.project_path}\{taggedResult.dataset_name}
              </p>
            </section>
          ) : null}

          <div className="np-page-actions">
            <button type="button" className="btn btn-secondary" onClick={() => setDroneStep("ubx")}>
              Back
            </button>
            <div className="actions np-inline-actions">
              <button
                type="button"
                className="btn btn-secondary"
                onClick={() => taggedResult && continueToMapping(taggedResult)}
                disabled={busy || !taggedResult}
              >
                Continue to Mapping
              </button>
              <button
                type="button"
                className="btn btn-primary"
                onClick={() => setDroneStep("images")}
                disabled={busy || !taggedResult || !mappingReady}
              >
                Next: Processing
              </button>
            </div>
          </div>
        </div>
      )}

      {droneStep === "images" && (
        <div className="np-step-page processing-stage-page">
          <section className="np-card processing-hero">
            <div className="processing-hero-icon">▶</div>
            <div>
              <h3>Processing</h3>
              <p className="sub">
                Configure processing products and start the existing Parallax3D photogrammetry pipeline.
              </p>
            </div>
          </section>

          <section className="np-card processing-products">
            <h3>Product Selection</h3>
            <p className="sub">Choose the outputs you want to generate. These products will be created from your processed data.</p>
            <div className="processing-product-grid">
              {[
                { id: "dsm", title: "Digital Surface Model (DSM)", text: "Elevation of rooftops, trees, and terrain.", image: dsmImage, enabled: processingProducts.dsm },
                { id: "dtm", title: "Digital Terrain Model (DTM)", text: "Bare-earth terrain model for surface analysis.", image: dtmImage, enabled: processingProducts.dtm },
                { id: "ortho", title: "Orthomosaic (RGB)", text: "Georeferenced mosaic from all images.", image: orthoImage, enabled: processingProducts.ortho },
                { id: "pointCloud", title: "Point Cloud (LAS/LAZ)", text: "Dense point cloud for measurements and inspection.", image: pointCloudImage, enabled: processingProducts.pointCloud },
                { id: "mesh", title: "3D Mesh (OBJ)", text: "Textured 3D model output.", image: meshImage, enabled: processingProducts.mesh },
                { id: "contours", title: "Contours", text: "Contour lines generated from elevation products.", image: contoursImage, enabled: processingProducts.contours },
              ].map((product) => (
                <label className={`processing-product-card ${product.enabled ? "selected" : ""}`} key={product.id}>
                  <input
                    type="checkbox"
                    checked={product.enabled}
                    onChange={(e) =>
                      setProcessingProducts((prev) => ({
                        ...prev,
                        [product.id]: e.target.checked,
                      }))
                    }
                  />
                  <img src={product.image} alt="" />
                  <span>
                    <strong>{product.title}</strong>
                    <small>{product.text}</small>
                  </span>
                  <select disabled>
                    <option>{product.id === "contours" ? "1.0 m interval" : product.id === "pointCloud" ? "High (Dense)" : "Medium (Recommended)"}</option>
                  </select>
                </label>
              ))}
              <div className="processing-estimate">
                <h4>Estimated Output Size</h4>
                <p className="sub">Based on selected products and current settings</p>
                <strong>~ {Math.max(1, Math.round((activeImages.length || scanItems.length || 1) * 0.08 * 10) / 10)} GB</strong>
              </div>
            </div>
          </section>

          <section className="np-card processing-advanced">
            <h3>Advanced Processing Settings</h3>
            <div className="advanced-options-row">
              <label className="inline-toggle">Use GPU Acceleration <input type="checkbox" checked readOnly /></label>
              <label className="inline-toggle">Generate DSM <input type="checkbox" checked={processingProducts.dsm} onChange={(e) => setProcessingProducts((prev) => ({ ...prev, dsm: e.target.checked }))} /></label>
              <label className="inline-toggle">Generate DTM <input type="checkbox" checked={processingProducts.dtm} onChange={(e) => setProcessingProducts((prev) => ({ ...prev, dtm: e.target.checked }))} /></label>
              <label>Point Cloud Quality<select disabled><option>Medium (Recommended)</option></select></label>
              <label>Ortho Resolution<input type="text" value="5 cm/px" readOnly /></label>
              <label className="inline-toggle">Fast Orthophoto <input type="checkbox" readOnly /></label>
            </div>
          </section>

          <section className="np-card processing-status-card">
            <h3>Processing Status</h3>
            <div className="review-stats">
              <span>Images <strong>{scanItems.length}</strong></span>
              <span>Active <strong>{activeImages.length}</strong></span>
              <span>Tagged <strong>{taggedResult?.written || 0}</strong></span>
              <span>Project <strong>{taggedResult?.dataset_name || datasetName}</strong></span>
            </div>
            <p className="sub">The Run Pipeline button below uses the same processing engine as the top toolbar.</p>
          </section>

          <div className="np-page-actions">
            <button type="button" className="btn btn-secondary" onClick={() => setDroneStep("ppk")}>
              Back
            </button>
            <button type="button" className="btn btn-primary" onClick={startProcessingStage} disabled={busy || !mappingReady}>
              Run Pipeline
            </button>
          </div>
        </div>
      )}

      {droneStep === "clicks" && (
        <div className="card wizard-card">
          <h3>Match images with GPS events</h3>
          {!clicksPaths.length && !clicksPath ? (
            <div className="field">
              <label>clicks.csv</label>
              <div className="input-row">
                <input type="text" value={clicksPath} onChange={(e) => setClicksPath(e.target.value)} />
                <button
                  type="button"
                  className="btn btn-secondary compact"
                  disabled={busy}
                  onClick={async () => {
                    const r = await browseClicksCsvNative("Select clicks.csv", imagesFolder || undefined);
                    if (!r) {
                      showToast("File picker needs the desktop app window");
                      return;
                    }
                    setClicksPath(r.path);
                  }}
                >
                  Browse
                </button>
              </div>
            </div>
          ) : (
            <p className="validate ok">
              Click logs ready: {clicksPaths.length || 1}
              {posPaths.length ? ` · PPK file(s): ${posPaths.length}` : ""}
            </p>
          )}
          <div className="field">
            <label>Tagged dataset name</label>
            <input type="text" value={datasetName} onChange={(e) => setDatasetName(e.target.value)} />
          </div>
          <div className="card wizard-card">
            <h3>Camera offset</h3>
            <p className="sub">
              Enter camera lever-arm offset from GPS antenna to camera center in meters. X is forward,
              Y is right, Z is vertical. Parallax3D rotates X/Y by Psi before writing image tags.
            </p>
            <div className="fields three">
              <div className="field">
                <label>X forward (m)</label>
                <input type="number" value={cameraOffsetX} onChange={(e) => setCameraOffsetX(e.target.value)} />
              </div>
              <div className="field">
                <label>Y right (m)</label>
                <input type="number" value={cameraOffsetY} onChange={(e) => setCameraOffsetY(e.target.value)} />
              </div>
              <div className="field">
                <label>Z vertical (m)</label>
                <input type="number" value={cameraOffsetZ} onChange={(e) => setCameraOffsetZ(e.target.value)} />
              </div>
            </div>
          </div>
          <div className="actions">
            <button type="button" className="btn btn-secondary" onClick={() => setDroneStep("images")}>
              Back
            </button>
            <button type="button" className="btn btn-primary" onClick={runPreview} disabled={busy}>
              Match & review
            </button>
          </div>
        </div>
      )}

      {droneStep === "review" && preview && (
        <div className="wizard-review">
          <div className="review-stats">
            <span>
              Matched <strong>{activeMatches.length}</strong>
            </span>
            <span>
              No click / remove? <strong>{activeUnmatched.length}</strong>
            </span>
            <span>
              Removed <strong>{removedPaths.size}</strong>
            </span>
            {preview.clicks_csv_paths && preview.clicks_csv_paths.length > 1 ? (
              <span>
                Click logs <strong>{preview.clicks_csv_paths.length}</strong>
              </span>
            ) : null}
          </div>

          <div className={`card wizard-card ${activeUnmatched.length ? "warn" : ""}`}>
            <h3>Images without GPS click</h3>
            <p className="sub">
              Not rejected automatically — remove from the tagged set if the shutter fired without a
              GPS event. Raw folder is never deleted.
            </p>
            {!activeUnmatched.length ? (
              <p className="sub">None — good.</p>
            ) : (
              <ul className="review-list">
                {activeUnmatched.map((m) => (
                  <li key={m.path}>
                    <div>
                      <strong>{m.name}</strong>
                      <div className="review-detail">{m.reason}</div>
                    </div>
                    <button type="button" className="btn btn-stop compact" onClick={() => removeImage(m.path)}>
                      Remove
                    </button>
                  </li>
                ))}
              </ul>
            )}
          </div>

          <div className="card wizard-card">
            <h3>Matched — will copy to tagged folder</h3>
            <ul className="review-list">
              {activeMatches.slice(0, 40).map((m) => (
                <li key={m.path}>
                  <div>
                    <strong>{m.name}</strong>
                    <div className="review-detail">
                      {m.lat.toFixed(6)}, {m.lon.toFixed(6)}
                      {m.yaw != null ? ` · Ψ ${m.yaw.toFixed(1)} Θ ${m.pitch?.toFixed(1)} Φ ${m.roll?.toFixed(1)}` : ""}
                    </div>
                  </div>
                  <button type="button" className="btn btn-stop compact" onClick={() => removeImage(m.path)}>
                    Remove
                  </button>
                </li>
              ))}
              {activeMatches.length > 40 ? (
                <li>
                  <span className="review-detail">…and {activeMatches.length - 40} more</span>
                </li>
              ) : null}
            </ul>
          </div>

          {removedPaths.size > 0 && (
            <div className="card wizard-card">
              <h3>Excluded from tagged set ({removedPaths.size})</h3>
              <ul className="review-list">
                {[...removedPaths].map((p) => (
                  <li key={p}>
                    <span>{p.split(/[\\/]/).pop()}</span>
                    <button type="button" className="btn btn-ghost compact" onClick={() => restoreImage(p)}>
                      Restore
                    </button>
                  </li>
                ))}
              </ul>
            </div>
          )}

          {taggedResult ? (
            <div className="card wizard-card project-location-card">
              <h3>Tagged folder ready</h3>
              <p className="sub">
                {taggedResult.written} image(s) were tagged with latitude, longitude, altitude,
                Psi, The, and Phi. Continue to point-cloud processing when you are ready.
              </p>
              <p className="validate ok">
                {taggedResult.project_path}\{taggedResult.dataset_name}
              </p>
              <div className="actions">
                <button type="button" className="btn btn-primary" onClick={() => finishWizard(taggedResult)}>
                  Continue to mapping
                </button>
              </div>
            </div>
          ) : null}

          <div className="actions">
            <button type="button" className="btn btn-secondary" onClick={() => setDroneStep("clicks")} disabled={busy}>
              Back
            </button>
            {!taggedResult ? (
              <button
                type="button"
                className="btn btn-primary"
                onClick={exportTagged}
                disabled={busy || !activeMatches.length}
              >
                Create tagged folder & continue to Mapping
              </button>
            ) : null}
          </div>
        </div>
      )}
      </div>
    </section>
  );
}

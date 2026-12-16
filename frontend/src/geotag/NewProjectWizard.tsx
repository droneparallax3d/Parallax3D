// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useMemo, useState } from "react";
import {
  browseClicksCsvNative,
  browseImageFilesNative,
  browseImagesFolderNative,
  browseUbxNative,
  geotagApply,
  geotagPreview,
  scanImages,
  type GeotagMatch,
  type GeotagPreview,
  type ImageScanItem,
  type OrphanClick,
  type UnmatchedImage,
} from "./api";


export type WizardResult = {
  project_path: string;
  dataset_name: string;
  images_path: string;
};

type Step = "import" | "geotag" | "review";

type Props = {
  onCancel: () => void;
  onDone: (result: WizardResult) => void;
  showToast: (msg: string) => void;
};

export default function NewProjectWizard({ onCancel, onDone, showToast }: Props) {
  const [step, setStep] = useState<Step>("import");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const [projectPath, setProjectPath] = useState("");
  const [datasetName, setDatasetName] = useState("");
  const [imagesFolder, setImagesFolder] = useState("");
  const [imagePaths, setImagePaths] = useState<string[]>([]);
  const [scanItems, setScanItems] = useState<ImageScanItem[]>([]);
  const [removedPaths, setRemovedPaths] = useState<Set<string>>(new Set());

  const [ubxPath, setUbxPath] = useState("");
  const [clicksPath, setClicksPath] = useState("");
  const [timeOffset, setTimeOffset] = useState("0");
  const [maxDelta, setMaxDelta] = useState("2");
  const [preview, setPreview] = useState<GeotagPreview | null>(null);

  const activeImages = useMemo(
    () => scanItems.filter((im) => !removedPaths.has(im.path)),
    [scanItems, removedPaths],
  );

  const activeMatches = useMemo(() => {
    if (!preview) return [] as GeotagMatch[];
    return preview.matched.filter((m) => !removedPaths.has(m.path));
  }, [preview, removedPaths]);

  const activeUnmatched = useMemo(() => {
    if (!preview) return [] as UnmatchedImage[];
    return preview.unmatched_images.filter((m) => !removedPaths.has(m.path));
  }, [preview, removedPaths]);

  async function runScan(folder: string | null, files: string[] | null | undefined, layout: {
    project_path: string;
    dataset_name: string;
    images_path: string | null;
  }) {
    setBusy(true);
    setError(null);
    try {
      const payload =
        files && files.length
          ? { paths: files }
          : { folder: folder || layout.images_path || undefined };
      const res = await scanImages(payload);
      if (!res.count) {
        setError("No images found in the selected location.");
        return;
      }
      setProjectPath(layout.project_path);
      setDatasetName(layout.dataset_name || "project");
      setImagesFolder(res.images_folder || layout.images_path || "");
      setImagePaths(res.images.map((i) => i.path));
      setScanItems(res.images);
      setRemovedPaths(new Set());
      setPreview(null);
      if (res.sidecars.ubx) setUbxPath(res.sidecars.ubx);
      if (res.sidecars.clicks_csv) setClicksPath(res.sidecars.clicks_csv);

      if (res.all_geotagged) {
        showToast(`All ${res.count} images already geotagged`);
        onDone({
          project_path: layout.project_path,
          dataset_name: layout.dataset_name || "project",
          images_path: res.images_folder || layout.images_path || "",
        });
        return;
      }
      showToast(`${res.geotagged_count}/${res.count} geotagged — continue to geotag`);
      setStep("geotag");
    } catch (e) {
      setError(e instanceof Error ? e.message : "Scan failed");
    } finally {
      setBusy(false);
    }
  }

  async function pickFolder() {
    const result = await browseImagesFolderNative("Select folder with drone images");
    if (!result) {
      showToast("Folder picker needs the desktop app window");
      return;
    }
    await runScan(result.images_path, null, result);
  }

  async function pickFiles() {
    const result = await browseImageFilesNative("Select image files");
    if (!result) {
      showToast("File picker needs the desktop app window");
      return;
    }
    await runScan(result.images_path, result.image_files, result);
  }

  async function pickUbx() {
    const startDir = ubxPath
      ? ubxPath.replace(/[\\/][^\\/]+$/, "")
      : imagesFolder || undefined;
    const result = await browseUbxNative("Select UBX GPS log", startDir);
    if (!result) {
      showToast("File picker needs the desktop app window");
      return;
    }
    setUbxPath(result.path);
    if (result.clicks_csv && !clicksPath) {
      setClicksPath(result.clicks_csv);
    }
  }

  async function pickClicks() {
    const startDir = clicksPath
      ? clicksPath.replace(/[\\/][^\\/]+$/, "")
      : ubxPath
        ? ubxPath.replace(/[\\/][^\\/]+$/, "")
        : imagesFolder || undefined;
    const result = await browseClicksCsvNative("Select clicks CSV", startDir);
    if (!result) {
      showToast("File picker needs the desktop app window");
      return;
    }
    setClicksPath(result.path);
  }

  async function runPreview() {
    if (!ubxPath || !clicksPath) {
      setError("Select both a .ubx file and a .clicks.csv file.");
      return;
    }
    setBusy(true);
    setError(null);
    try {
      const paths = activeImages.map((i) => i.path);
      const res = await geotagPreview({
        image_paths: paths.length ? paths : imagePaths,
        ubx_path: ubxPath,
        clicks_csv_path: clicksPath,
        time_offset_sec: Number(timeOffset) || 0,
        max_delta_sec: Number(maxDelta) || 2,
      });
      setPreview(res);
      setStep("review");
    } catch (e) {
      setError(e instanceof Error ? e.message : "Geotag preview failed");
    } finally {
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

  async function applyAndContinue() {
    if (!activeMatches.length) {
      setError("No matched images left to geotag. Adjust time offset or restore images.");
      return;
    }
    setBusy(true);
    setError(null);
    try {
      const datasetDir = imagesFolder
        ? imagesFolder.replace(/[\\/]+images$/i, "") === imagesFolder
          ? imagesFolder
          : imagesFolder.replace(/[\\/]+images$/i, "")
        : projectPath && datasetName
          ? `${projectPath}\\${datasetName}`
          : undefined;

      const res = await geotagApply({
        matches: activeMatches.map((m) => ({
          path: m.path,
          lat: m.lat,
          lon: m.lon,
          alt: m.alt,
          name: m.name,
          click_index: m.click_index,
          click_time: m.click_time,
          image_time: m.image_time,
          delta_sec: m.delta_sec,
        })),
        dataset_dir: datasetDir,
        write_geotxt: true,
      });
      if (res.errors?.length) {
        setError(`Tagged ${res.written} image(s), ${res.errors.length} failed.`);
      } else {
        showToast(`Geotagged ${res.written} image(s) in place`);
      }
      onDone({
        project_path: projectPath,
        dataset_name: datasetName,
        images_path: imagesFolder,
      });
    } catch (e) {
      setError(e instanceof Error ? e.message : "Failed to write GPS tags");
    } finally {
      setBusy(false);
    }
  }

  return (
    <section className="wizard">
      <div className="wizard-head">
        <div>
          <h2>New Project</h2>
          <p>
            {step === "import" && "Import images, then geotag only if GPS is missing."}
            {step === "geotag" && "Provide UBX + clicks.csv — tags are written in place (no copy folder)."}
            {step === "review" && "Review matches, remove sync problems, then apply tags."}
          </p>
        </div>
        <button type="button" className="btn btn-secondary" onClick={onCancel} disabled={busy}>
          Cancel
        </button>
      </div>

      <ol className="wizard-steps">
        <li className={step === "import" ? "active" : ""}>1. Images</li>
        <li className={step === "geotag" ? "active" : ""}>2. Geotag</li>
        <li className={step === "review" ? "active" : ""}>3. Review</li>
      </ol>

      {error ? <p className="validate bad">{error}</p> : null}

      {step === "import" && (
        <div className="card wizard-card">
          <h3>Import images</h3>
          <p className="sub">Choose a whole folder or multiple image files (JPG/TIFF/PNG).</p>
          <div className="center-actions" style={{ justifyContent: "flex-start" }}>
            <button type="button" className="btn btn-primary" onClick={pickFolder} disabled={busy}>
              Select image folder…
            </button>
            <button type="button" className="btn btn-secondary" onClick={pickFiles} disabled={busy}>
              Select image files…
            </button>
          </div>
        </div>
      )}

      {step === "geotag" && (
        <div className="card wizard-card">
          <h3>Geotag from UBX + clicks</h3>
          <p className="sub">
            {activeImages.length} image(s) selected
            {scanItems.length !== activeImages.length
              ? ` (${scanItems.length - activeImages.length} removed)`
              : ""}
            . Same as Euclid: UBX + clicks.csv. If a sibling{" "}
            <code>_events.pos</code> / <code>.pos</code> exists (PPK), it is used for
            positions so images are tagged in place — no second folder.
          </p>

          <div className="fields">
            <div className="field">
              <label>UBX file</label>
              <div className="input-row">
                <input type="text" value={ubxPath} onChange={(e) => setUbxPath(e.target.value)} />
                <button type="button" className="btn btn-secondary compact" onClick={pickUbx} disabled={busy}>
                  Browse
                </button>
              </div>
            </div>
            <div className="field">
              <label>Clicks CSV</label>
              <div className="input-row">
                <input type="text" value={clicksPath} onChange={(e) => setClicksPath(e.target.value)} />
                <button type="button" className="btn btn-secondary compact" onClick={pickClicks} disabled={busy}>
                  Browse
                </button>
              </div>
            </div>
            <div className="field-row-2">
              <div className="field">
                <label htmlFor="offset">Time offset (sec, image → GPS)</label>
                <input
                  id="offset"
                  type="number"
                  step={0.1}
                  value={timeOffset}
                  onChange={(e) => setTimeOffset(e.target.value)}
                />
              </div>
              <div className="field">
                <label htmlFor="delta">Max match delta (sec)</label>
                <input
                  id="delta"
                  type="number"
                  min={0.1}
                  step={0.1}
                  value={maxDelta}
                  onChange={(e) => setMaxDelta(e.target.value)}
                />
              </div>
            </div>
          </div>

          <div className="actions">
            <button type="button" className="btn btn-secondary" onClick={() => setStep("import")} disabled={busy}>
              Back
            </button>
            <button type="button" className="btn btn-primary" onClick={runPreview} disabled={busy}>
              Match & review
            </button>
          </div>
        </div>
      )}

      {step === "review" && preview && (
        <div className="wizard-review">
          <div className="review-stats">
            <span>
              Matched <strong>{activeMatches.length}</strong>
            </span>
            <span>
              Images without GPS click <strong>{activeUnmatched.length}</strong>
            </span>
            <span>
              Clicks without image <strong>{preview.orphan_clicks.length}</strong>
            </span>
            <span>
              Track points <strong>{preview.stats.track_points}</strong>
            </span>
          </div>

          <ReviewTable
            title="Matched — will be geotagged in place"
            empty="No matches. Try adjusting the time offset."
            rows={activeMatches.map((m) => ({
              key: m.path,
              name: m.name,
              detail: `Δ ${m.delta_sec}s · ${m.lat.toFixed(6)}, ${m.lon.toFixed(6)}`,
              onRemove: () => removeImage(m.path),
            }))}
          />

          <ReviewTable
            title="Images to remove (no click / no GPS / no datetime)"
            empty="None — good."
            tone="warn"
            rows={activeUnmatched.map((m) => ({
              key: m.path,
              name: m.name,
              detail: reasonLabel(m),
              onRemove: () => removeImage(m.path),
            }))}
          />

          <OrphanList orphans={preview.orphan_clicks} />

          {removedPaths.size > 0 && (
            <div className="card wizard-card">
              <h3>Removed from project ({removedPaths.size})</h3>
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

          <div className="actions">
            <button type="button" className="btn btn-secondary" onClick={() => setStep("geotag")} disabled={busy}>
              Back
            </button>
            <button
              type="button"
              className="btn btn-primary"
              onClick={applyAndContinue}
              disabled={busy || !activeMatches.length}
            >
              Write GPS in place & continue
            </button>
          </div>
        </div>
      )}
    </section>
  );
}

function reasonLabel(m: UnmatchedImage): string {
  if (m.reason === "no_datetime") return "No EXIF DateTimeOriginal";
  if (m.reason === "no_gps") return "Click found but no UBX position at that time";
  if (m.nearest_delta_sec != null) return `No click within tolerance (nearest ${m.nearest_delta_sec.toFixed(2)}s)`;
  return "No matching GPS click";
}

function ReviewTable({
  title,
  empty,
  rows,
  tone,
}: {
  title: string;
  empty: string;
  tone?: "warn";
  rows: { key: string; name: string; detail: string; onRemove: () => void }[];
}) {
  return (
    <div className={`card wizard-card ${tone === "warn" ? "warn" : ""}`}>
      <h3>{title}</h3>
      {!rows.length ? (
        <p className="sub">{empty}</p>
      ) : (
        <ul className="review-list">
          {rows.map((r) => (
            <li key={r.key}>
              <div>
                <strong>{r.name}</strong>
                <div className="review-detail">{r.detail}</div>
              </div>
              <button type="button" className="btn btn-stop compact" onClick={r.onRemove}>
                Remove
              </button>
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}

function OrphanList({ orphans }: { orphans: OrphanClick[] }) {
  return (
    <div className="card wizard-card warn">
      <h3>GPS clicks without an image</h3>
      <p className="sub">
        Shutter/GPS events with no matching photo (time sync or missed capture). These are not image
        files — nothing to remove from disk; they are skipped automatically.
      </p>
      {!orphans.length ? (
        <p className="sub">None — good.</p>
      ) : (
        <ul className="review-list compact">
          {orphans.slice(0, 80).map((o) => (
            <li key={o.click_index}>
              <div>
                <strong>
                  Click #{o.image_number ?? o.click_index + 1}
                </strong>
                <div className="review-detail">
                  {o.click_time}
                  {o.has_gps && o.lat != null ? ` · ${o.lat.toFixed(6)}, ${o.lon?.toFixed(6)}` : " · no position"}
                </div>
              </div>
            </li>
          ))}
          {orphans.length > 80 ? (
            <li>
              <span className="review-detail">…and {orphans.length - 80} more</span>
            </li>
          ) : null}
        </ul>
      )}
    </div>
  );
}

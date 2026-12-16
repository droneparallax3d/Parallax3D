// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useState } from "react";
import { createPortal } from "react-dom";
import { Settings2, X } from "lucide-react";
import { HeightIco } from "../../shared/icons";
import { runAction } from "../../actions/registry";
import type {
  GeoidModel,
  HeightDatumSetting,
  ImageCoordinateInfo,
  PhotoHeightDatum,
  ProjectInfo,
  UtmZoneChoice,
} from "../../actions/types";

type Props = {
  project: ProjectInfo;
  onNotice: (text: string, bad?: boolean) => void;
};

/** WGS 84 UTM zone from an EPSG code: 326zz north, 327zz south. */
function utmFromEpsg(epsg: number): UtmZoneChoice | null {
  if (epsg >= 32601 && epsg <= 32660) return { epsg, zone: epsg - 32600, hemisphere: "N" };
  if (epsg >= 32701 && epsg <= 32760) return { epsg, zone: epsg - 32700, hemisphere: "S" };
  return null;
}
const zoneName = (z: UtmZoneChoice) => `WGS 84 / UTM zone ${z.zone}${z.hemisphere}`;
const zoneShort = (z: UtmZoneChoice) => `UTM ${z.zone}${z.hemisphere}`;
const zoneWest = (z: UtmZoneChoice) => (z.zone - 1) * 6 - 180;

function neighbours(auto: UtmZoneChoice | null): UtmZoneChoice[] {
  if (!auto) return [];
  const base = auto.hemisphere === "N" ? 32600 : 32700;
  return [-1, 0, 1]
    .map((d) => auto.zone + d)
    .filter((z) => z >= 1 && z <= 60)
    .map((z) => ({ epsg: base + z, zone: z, hemisphere: auto.hemisphere }));
}

export default function CoordinatesCard({ project, onNotice }: Props) {
  const [height, setHeight] = useState<HeightDatumSetting | null>(null);
  const [info, setInfo] = useState<ImageCoordinateInfo | null>(null);
  const [open, setOpen] = useState(false);
  const [saving, setSaving] = useState(false);

  // Draft values while the dialog is open.
  const [datum, setDatum] = useState<PhotoHeightDatum>("ellipsoidal");
  const [geoid, setGeoid] = useState<GeoidModel>("EGM2008");
  const [crsMode, setCrsMode] = useState<"auto" | "epsg">("auto");
  const [epsgText, setEpsgText] = useState("");

  const { project_path, dataset_name, images_path, image_count } = project;

  const load = useCallback(async () => {
    try {
      const [h, i] = await Promise.all([
        runAction("get_height_datum", { project_path, dataset_name }),
        runAction("image_coordinate_info", { project_path, dataset_name, images_path }),
      ]);
      setHeight(h);
      setInfo(i);
    } catch {
      /* the card simply shows defaults until the backend answers */
    }
  }, [project_path, dataset_name, images_path]);

  useEffect(() => {
    void load();
  }, [load, image_count]);

  function openDialog() {
    setDatum(height?.photo_height_datum ?? "ellipsoidal");
    setGeoid(height?.geoid_model ?? "EGM2008");
    setCrsMode(info?.selected ? "epsg" : "auto");
    setEpsgText(info?.selected ? String(info.selected.epsg) : info?.auto ? String(info.auto.epsg) : "");
    setOpen(true);
  }

  const typed = /^\d{4,6}$/.test(epsgText.trim()) ? Number(epsgText.trim()) : null;
  const chosen = typed ? utmFromEpsg(typed) : null;
  const centreLon = info?.centre?.lon ?? null;
  const outside =
    chosen && centreLon != null ? centreLon < zoneWest(chosen) || centreLon > zoneWest(chosen) + 6 : false;
  const epsgError =
    crsMode === "epsg" && !chosen
      ? epsgText.trim() === ""
        ? "Enter an EPSG code."
        : "Only WGS 84 UTM zones are supported: EPSG 326xx (north) or 327xx (south)."
      : null;

  async function save() {
    if (epsgError) return;
    setSaving(true);
    try {
      const res = await runAction("save_height_datum", {
        project_path,
        dataset_name,
        photo_height_datum: datum,
        geoid_model: geoid,
      });
      await runAction("save_project_crs", { project_path, dataset_name, epsg: crsMode === "epsg" && chosen ? chosen.epsg : null });
      setOpen(false);
      await load();
      if (res.warnings?.length) onNotice(res.warnings[0], true);
      else onNotice("Coordinates & heights saved.");
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not save the settings", true);
    } finally {
      setSaving(false);
    }
  }

  const shownDatum = info?.datum || "WGS 84";
  const zone = info?.selected ?? info?.auto ?? null;
  const ortho = (height?.photo_height_datum ?? "ellipsoidal") === "orthometric";
  const suggestion = info?.height?.suggested ?? null;

  return (
    <>
      <section className="p3-tj-ic">
        <h3>
          <u><HeightIco size={16} /></u>Coordinates &amp; heights
          <button type="button" className="p3-tj-chg" onClick={openDialog}><Settings2 size={13} />Change</button>
        </h3>
        <div className="k2">
          <div><span>Datum</span><b>{shownDatum}</b></div>
          <div><span>Output system</span><b>{zone ? `${zoneShort(zone)} · ${info?.selected ? "Chosen" : "Auto"}` : "—"}</b></div>
          <div><span>Photo heights</span><b>{ortho ? "Orthometric" : "Ellipsoidal"}</b></div>
          <div><span>Geoid</span><b>{ortho ? height?.geoid_model : "Not used"}</b></div>
        </div>
      </section>

      {open ? createPortal(
        <div className="p3-tj-scrim" role="dialog" aria-modal="true" onMouseDown={() => !saving && setOpen(false)}>
          <div className="p3-co" onMouseDown={(e) => e.stopPropagation()}>
            <div className="p3-co-hd">
              <u><HeightIco size={24} /></u>
              <h2>Coordinates &amp; heights</h2>
              <button type="button" className="x" onClick={() => setOpen(false)} aria-label="Close"><X size={18} /></button>
            </div>
            <p className="p3-co-sub">How your photo positions are read. These are saved for this project.</p>

            <div className="p3-co-cols">
              <div>
                <div className="p3-co-cd">
                  <small>DATUM</small>
                  <b className="v">{shownDatum}</b>
                  <div className="d">EXIF GPS latitude / longitude</div>
                </div>

                <div className="p3-co-cd">
                  <small>OUTPUT COORDINATE SYSTEM</small>
                  <button type="button" className={`p3-co-tile ${crsMode === "auto" ? "on" : ""}`} onClick={() => setCrsMode("auto")}>
                    <i className="rd"><i /></i>
                    <div>
                      <b>Automatic <em className="tag">Default</em></b>
                      <span>{info?.auto ? <>UTM zone picked from your photos: <strong>{zoneName(info.auto)} (EPSG:{info.auto.epsg})</strong></> : "UTM zone picked from your photos."}</span>
                    </div>
                  </button>
                  <div className={`p3-co-tile ${crsMode === "epsg" ? "on" : ""}`} onClick={() => crsMode !== "epsg" && setCrsMode("epsg")} role="button" tabIndex={0}>
                    <i className="rd"><i /></i>
                    <div style={{ flex: 1 }}>
                      <b>Choose EPSG code</b>
                      <span>Pick a WGS 84 UTM zone yourself, for example 32643.</span>
                      {crsMode === "epsg" ? (
                        <>
                          <label className="p3-co-inp"><em>EPSG:</em>
                            <input
                              value={epsgText}
                              inputMode="numeric"
                              maxLength={6}
                              placeholder="32643"
                              autoFocus
                              onChange={(e) => setEpsgText(e.target.value.replace(/\D/g, ""))}
                            />
                          </label>
                          {chosen ? (
                            <div className="p3-co-res"><i>✓</i><div><b>{zoneName(chosen)}</b><span>Projected · metres · covers {zoneWest(chosen)}° to {zoneWest(chosen) + 6}°</span></div></div>
                          ) : epsgError ? (
                            <div className="p3-co-res bad"><i>!</i><div><span>{epsgError}</span></div></div>
                          ) : null}
                          {outside && chosen && info?.auto ? (
                            <div className="p3-co-wr"><i>!</i><span>Your photos are around {centreLon?.toFixed(1)}°E, which is outside this zone. {zoneName(info.auto)} (EPSG:{info.auto.epsg}) fits better.</span></div>
                          ) : null}
                          <div className="p3-co-ch">
                            {neighbours(info?.auto ?? null).map((z) => (
                              <button type="button" key={z.epsg} onClick={() => setEpsgText(String(z.epsg))}>{z.epsg} · {zoneShort(z)}</button>
                            ))}
                          </div>
                        </>
                      ) : null}
                    </div>
                  </div>
                </div>
              </div>

              <div>
                <div className="p3-co-cd">
                  <small>PHOTO GPS HEIGHTS</small>
                  <button type="button" className={`p3-co-tile ${datum === "ellipsoidal" ? "on" : ""}`} onClick={() => setDatum("ellipsoidal")}>
                    <i className="rd"><i /></i>
                    <div>
                      <b>Ellipsoidal <em className="tag">Default</em></b>
                      <span>Height above the WGS 84 ellipsoid. This is what PPK and drone logs give.</span>
                    </div>
                  </button>
                  <div className={`p3-co-tile ${datum === "orthometric" ? "on" : ""}`} onClick={() => setDatum("orthometric")} role="button" tabIndex={0}>
                    <i className="rd"><i /></i>
                    <div style={{ flex: 1 }}>
                      <b>Orthometric (geoid)</b>
                      <span>Height above mean sea level, as survey maps and GCP files use.</span>
                      <div className="p3-co-seg">
                        {(["EGM2008", "EGM96"] as const).map((m) => (
                          <button
                            type="button"
                            key={m}
                            className={geoid === m ? "on" : ""}
                            onClick={(e) => {
                              e.stopPropagation();
                              setDatum("orthometric");
                              setGeoid(m);
                            }}
                          >{m}</button>
                        ))}
                      </div>
                    </div>
                  </div>
                  <div className="p3-co-note">
                    {info?.height?.note ? `${info.height.note} ` : ""}
                    {suggestion ? `Your photo files suggest ${suggestion === "orthometric" ? "Orthometric" : "Ellipsoidal"}. ` : ""}
                    The geoid is used only when you pick Orthometric.
                  </div>
                </div>
              </div>
            </div>

            <div className="p3-co-ft">
              <button type="button" className="p3-tj-ghost" disabled={saving} onClick={() => setOpen(false)}>Cancel</button>
              <button type="button" className="p3-co-save" disabled={saving || !!epsgError} onClick={save}>{saving ? "Saving…" : "Save settings"}</button>
            </div>
          </div>
        </div>,
        document.querySelector(".p3-app") ?? document.body,
      ) : null}
    </>
  );
}

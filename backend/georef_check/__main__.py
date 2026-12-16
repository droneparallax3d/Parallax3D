# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Usage (from the backend folder):
    python -m georef_check "D:\\path\\to\\project\\dataset"
Checks (step 4): are photo heights and GCP heights in the same vertical system,
and is the GCP horizontal zone consistent with the photos?"""
import json
import os
import sys

# Typical size of a real GPS/base offset vs a vertical-datum (geoid) mismatch.
# A datum mismatch is tens of metres almost everywhere; a base/antenna error is metres.
OK_Z_M = 10.0
GEOID_MIN_M = 10.0


def _load(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return None


def check(ds):
    out = {"dataset": ds, "findings": []}
    add = lambda level, text: out["findings"].append({"level": level, "text": text})

    summ = _load(os.path.join(ds, "odm_georeferencing", "gcp_residuals_summary.json"))
    meta = _load(os.path.join(ds, "parallax3d_preview", "gcp_import_meta.json"))
    hd = _load(os.path.join(ds, "parallax3d_preview", "height_datum.json"))
    gps = _load(os.path.join(ds, "odm_georeferencing", "gps_residuals_summary.json"))

    if not summ or not (summ.get("correction") or {}).get("gps_only_mean"):
        add("info", "No GCP correction found in this project (GPS-only run). Height datum cannot be checked without GCPs.")
        if gps and gps.get("gps_bias_m") is None:
            add("info", "GPS-only run: a constant GPS offset cannot be seen without GCPs or an accurate base position.")
        return out

    corr = summ["correction"]
    dx, dy, dz = corr["gps_only_mean"]
    out["gps_only_offset_m"] = {"x": dx, "y": dy, "z": dz}
    out["correction_model"] = corr.get("model")
    out["checkpoint_rms_m"] = {"xy": corr.get("checkpoint_rms_xy"), "z": corr.get("checkpoint_rms_z")}

    hz = (dx * dx + dy * dy) ** 0.5
    h = (meta or {}).get("height") or {}
    N = h.get("geoid_undulation_m")
    # 1) vertical system.
    # A vertical-datum mismatch moves ONLY the heights, by the geoid undulation (tens of metres).
    # A wrong base position moves x, y and z together. So a big z offset with a big x/y offset
    # is a base-position error, not a datum problem.
    az = abs(dz)
    datum_bad = False
    if az <= OK_Z_M:
        add("ok", "Height: GCP and photo heights agree to %.2f m, so they are in the same vertical system "
                  "(a datum mismatch would show tens of metres). The %.2f m is a real offset (base / antenna height)." % (az, dz))
    elif hz > 2.0:
        add("warn", "Offset is large in x, y and z together (%.1f m horizontal, %.1f m height). That pattern is a wrong BASE position "
                    "(or antenna height), not a datum mismatch. Fix the base coordinate (step 1) or rely on the GCP correction." % (hz, dz))
        if N is not None and abs(az - abs(N)) < 3.0:
            add("warn", "The height offset is also close to the geoid undulation (%.1f m): part of it may be a datum mismatch as well." % N)
    else:
        datum_bad = True
        extra = ""
        if N is not None:
            extra = " The geoid undulation here is %.1f m (%s)." % (N, "close to this offset" if abs(az - abs(N)) < 3.0 else "not close to this offset")
        add("error", "Height only: GCP heights differ from the photos by %.1f m while x/y agree. That looks like a vertical-datum mismatch "
                     "(ellipsoidal vs orthometric/MSL).%s Check the Photo GPS Heights setting and the GCP file's height system." % (dz, extra))

    # 2) what the import knew vs guessed
    if h.get("file_elevation_datum") == "unknown":
        used = h.get("photo_height_system") or (hd or {}).get("description") or "photo system"
        if datum_bad:
            add("error", "GCP file does not state its height system and the app's assumption ('%s') does not fit the data." % used)
        else:
            add("warn", "GCP file does not state its height system; the app assumed '%s'. The numbers above do not contradict it "
                        "for THIS project. Other projects with the same file style still need the check." % used)

    # 3) horizontal zone
    c = (meta or {}).get("crs") or {}
    if c.get("easting_northing_zone_assumed"):
        d = c.get("gcp_to_photo_gps_distance_m")
        if d is not None and d < 20000:
            add("ok", "Zone: GCP Easting/Northing had no zone and were read in %s; they sit %.0f m from the photos, so the zone is consistent."
                      % (c.get("utm_zone"), d))
        else:
            add("error", "Zone was assumed and the GCPs are %s m from the photos: check the zone." % d)

    # 4) horizontal offset size
    add("info", "Horizontal GPS-only offset: %.2f m (x %.2f, y %.2f). Fix at the source with an accurate base coordinate (step 1)." % (hz, dx, dy))
    return out


def main(argv):
    if not argv:
        print(__doc__)
        return 1
    res = check(argv[0])
    print("Dataset:", res["dataset"])
    if "gps_only_offset_m" in res:
        o = res["gps_only_offset_m"]
        print("GPS-only offset (GCP - model): x %.3f  y %.3f  z %.3f m" % (o["x"], o["y"], o["z"]))
        print("Correction model: %s   check-point RMS: xy %s m, z %s m" % (
            res.get("correction_model"), res["checkpoint_rms_m"]["xy"], res["checkpoint_rms_m"]["z"]))
    for f in res["findings"]:
        print("[%s] %s" % (f["level"].upper(), f["text"]))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

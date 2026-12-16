// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useRef, useState } from "react";
import { runAction } from "../../actions/registry";
import type { GcpMeterResult, ProjectInfo } from "../../actions/types";
import type { GcpPoint, GcpProjectData } from "../../shared/types";

export type GcpState = "new" | "partial" | "done";

export type Gcps = {
  data: GcpProjectData | null;
  loading: boolean;
  error: string | null;
  sel: string | null;
  setSel: (label: string | null) => void;
  meters: Record<string, GcpMeterResult | undefined>;
  saving: boolean;
  reload: () => Promise<void>;
  manualOf: (g: GcpPoint) => GcpPoint["observations"];
  stateOf: (g: GcpPoint) => GcpState;
  mark: (g: GcpPoint, image: string, x: number, y: number) => Promise<void>;
  /** Mark a GCP where the user clicked in the point cloud (model coordinates). Returns how many photos got the mark. */
  markFromCloud: (g: GcpPoint, point: [number, number, number]) => Promise<number>;
};

/** The project's GCPs, which photo marks are the user's own, and how well each GCP is marked. */
export function useGcps(project: ProjectInfo | null, enabled: boolean): Gcps {
  const [data, setData] = useState<GcpProjectData | null>(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [sel, setSel] = useState<string | null>(null);
  const [meters, setMeters] = useState<Record<string, GcpMeterResult | undefined>>({});
  const [saving, setSaving] = useState(false);
  const run = useRef(0);
  const ds = project ? { project_path: project.project_path, dataset_name: project.dataset_name } : null;
  const dsKey = ds ? `${ds.project_path}|${ds.dataset_name}` : "";

  const manualOf = useCallback((g: GcpPoint) => {
    const st = data?.mark_status?.[g.label] ?? {};
    return g.observations.filter((o) => st[o.image_name] === "manual");
  }, [data]);

  const stateOf = useCallback((g: GcpPoint): GcpState => {
    const n = manualOf(g).length;
    if (!n) return "new";
    const m = meters[g.label];
    const done = m && m.available ? m.percent >= 100 : n >= 3;
    return done ? "done" : "partial";
  }, [manualOf, meters]);

  const meterFor = useCallback(async (d: GcpProjectData, g: GcpPoint, token: number) => {
    if (!ds) return;
    const st = d.mark_status?.[g.label] ?? {};
    const manual = g.observations.filter((o) => st[o.image_name] === "manual");
    if (!manual.length) {
      setMeters((m) => ({ ...m, [g.label]: undefined }));
      return;
    }
    try {
      const r = await runAction("gcp_meter", { ...ds, label: g.label, observations: manual });
      if (run.current === token) setMeters((m) => ({ ...m, [g.label]: r }));
    } catch {
      /* the meter is a guide; the marks themselves are saved either way */
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dsKey]);

  const reload = useCallback(async () => {
    if (!ds) return;
    const token = ++run.current;
    setLoading(true); setError(null);
    try {
      const r = await runAction("list_gcps", ds);
      if (run.current !== token) return;
      setData(r);
      setSel((s) => (s && r.gcps.some((g) => g.label === s) ? s : r.gcps[0]?.label ?? null));
      setLoading(false);
      for (const g of r.gcps) {
        if (run.current !== token) return;
        await meterFor(r, g, token);
      }
    } catch (e) {
      if (run.current === token) { setError(e instanceof Error ? e.message : "Could not read the GCPs"); setLoading(false); }
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dsKey, meterFor]);

  useEffect(() => {
    if (enabled) void reload();
  }, [enabled, reload]);

  const mark = useCallback(async (g: GcpPoint, image: string, x: number, y: number) => {
    if (!ds) return;
    setSaving(true); setError(null);
    try {
      // The backend counts a mark as the user's own only when it moved more than 0.05 px from the
      // suggestion, so a click exactly on the suggested spot is nudged by a hair (invisible).
      const old = g.observations.find((o) => o.image_name === image);
      const same = old && Math.abs(old.pixel_x - x) <= 0.05 && Math.abs(old.pixel_y - y) <= 0.05;
      const px = same ? x + 0.06 : x;
      const gcp: GcpPoint = {
        ...g,
        suggested: undefined,
        observations: g.observations.map((o) => (o.image_name === image ? { ...o, pixel_x: px, pixel_y: y } : o)),
      };
      const r = await runAction("save_gcp", { ...ds, gcp });
      setData(r);
      const next = r.gcps.find((q) => q.label === g.label);
      if (next) await meterFor(r, next, run.current);
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not save the mark");
    } finally {
      setSaving(false);
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dsKey, meterFor]);

  const markFromCloud = useCallback(async (g: GcpPoint, point: [number, number, number]) => {
    if (!ds) return 0;
    setSaving(true); setError(null);
    try {
      const found = await runAction("locate_gcp_point", { ...ds, point });
      if (!found.observations.length) throw new Error("No photo sees that spot. Click on the cloud where the target is.");
      const gcp: GcpPoint = { ...g, suggested: undefined, observations: found.observations };
      const r = await runAction("save_gcp", { ...ds, gcp });
      setData(r);
      const next = r.gcps.find((q) => q.label === g.label);
      if (next) await meterFor(r, next, run.current);
      return found.observations.length;
    } catch (e) {
      setError(e instanceof Error ? e.message : "Could not mark the point cloud");
      throw e;
    } finally {
      setSaving(false);
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dsKey, meterFor]);

  return { data, loading, error, sel, setSel, meters, saving, reload, manualOf, stateOf, mark, markFromCloud };
}

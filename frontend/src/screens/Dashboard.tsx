// Parallax3D - drone photogrammetry for Windows
// Copyright (C) 2026 Parallax3D Team, IIT Roorkee
// SPDX-License-Identifier: AGPL-3.0-or-later
import { useCallback, useEffect, useState } from "react";
import { Trash } from "lucide-react";
import { runAction } from "../actions/registry";
import type { ProjectInfo, ProjectPreview } from "../actions/types";
import { browseDirectoryNative } from "../shared/api/client";
import heroImage from "../../images/drone_hero_wide.png";
import "./dashboard.css";
import { FolderIco, NewProjectIco, PhotoIco } from "../shared/icons";

type Props = {
  onOpenProject: (project: ProjectInfo, existing?: boolean) => void;
  onNotice: (text: string, bad?: boolean) => void;
};

const CACHE_BUST = Date.now();

function splitProjectFolder(path: string) {
  const clean = path.trim().replace(/[\\/]+$/, "");
  const parts = clean.split(/[\\/]/).filter(Boolean);
  const dataset_name = parts.at(-1) || "";
  const project_path = clean.slice(0, Math.max(0, clean.length - dataset_name.length)).replace(/[\\/]+$/, "");
  return { project_path, dataset_name };
}

function thumbUrl(project: ProjectInfo): string | null {
  const ortho = project.products?.orthophoto || null;
  const isImg = (p: string | null) => Boolean(p && /\.(png|jpe?g|webp|gif|bmp)$/i.test(p));
  const rel = project.products?.orthophoto_preview || project.products?.area_preview || (isImg(ortho) ? ortho : null);
  if (!rel) return null;
  return `/api/products/file?${new URLSearchParams({
    project_path: project.project_path,
    dataset_name: project.dataset_name,
    rel,
    v: String(CACHE_BUST),
  }).toString()}`;
}

function cardMeta(project: ProjectInfo) {
  // the project's own date (when it was made); opening a project only moves it up the list
  const raw = project.created || project.modified;
  const d = raw ? new Date(raw) : null;
  const date = d && !Number.isNaN(d.getTime()) ? d.toLocaleDateString(undefined, { month: "short", day: "numeric" }) : "-";
  return `${date} · ${project.image_count.toLocaleString()} photos`;
}

export default function Dashboard({ onOpenProject, onNotice }: Props) {
  const [projects, setProjects] = useState<ProjectInfo[]>([]);
  const [loaded, setLoaded] = useState(false);
  const [busy, setBusy] = useState(false);
  const [newOpen, setNewOpen] = useState(false);
  const [deleting, setDeleting] = useState<ProjectInfo | null>(null);

  const refresh = useCallback(async () => {
    try {
      const res = await runAction("recent_projects", undefined);
      setProjects(res.projects);
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not load recent projects", true);
    } finally {
      setLoaded(true);
    }
  }, [onNotice]);

  useEffect(() => {
    void refresh();
  }, [refresh]);

  async function openParts(project_path: string, dataset_name: string) {
    setBusy(true);
    try {
      const opened = await runAction("open_project", { project_path, dataset_name });
      onOpenProject(opened.project, true);
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Open project failed", true);
    } finally {
      setBusy(false);
    }
  }

  async function browseOpen() {
    const picked = await browseDirectoryNative("Select existing Parallax3D project folder");
    if (!picked?.path) return;
    const { project_path, dataset_name } = splitProjectFolder(picked.path);
    if (!project_path || !dataset_name) {
      onNotice("Select a Parallax3D project folder.", true);
      return;
    }
    await openParts(project_path, dataset_name);
  }

  async function confirmDelete() {
    if (!deleting) return;
    const target = deleting;
    setDeleting(null);
    try {
      await runAction("delete_project", { project_path: target.project_path, dataset_name: target.dataset_name });
      onNotice(`Deleted "${target.dataset_name}".`);
      await refresh();
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Delete failed", true);
    }
  }

  return (
    <div className="p3-dash">
      <section className="p3-hero" style={{ ["--hero-img" as string]: `url(${heroImage})` }}>
        <h1>Welcome to<br />Parallax3D</h1>
        <p>Turn drone photos into orthomosaics, DSM and 3D models.</p>
        <div className="p3-hero-row">
          <button type="button" className="p3-btn primary" onClick={() => setNewOpen(true)}><NewProjectIco size={18} />New project</button>
          <button type="button" className="p3-btn light" onClick={browseOpen} disabled={busy}><FolderIco size={18} />Open project</button>
        </div>
      </section>

      <section className="p3-recent p3-glass">
        <h2>Recent projects</h2>
        {projects.length ? (
          <div className="p3-cards">
            {projects.map((project) => {
              const url = thumbUrl(project);
              return (
                <article className="p3-card" key={`${project.project_path}:${project.dataset_name}`} title={project.root}>
                  <div className="p3-card-img">{url ? <img src={url} alt="" loading="lazy" /> : <PhotoIco size={34} />}</div>
                  <h3>{project.dataset_name}</h3>
                  <p>{cardMeta(project)}</p>
                  <div className="p3-acts">
                    <button type="button" className="del" onClick={() => setDeleting(project)}><Trash size={15} />Delete</button>
                    <button type="button" className="open" disabled={busy} onClick={() => openParts(project.project_path, project.dataset_name)}><FolderIco size={15} />Open</button>
                  </div>
                </article>
              );
            })}
          </div>
        ) : (
          <div className="p3-empty">{loaded ? "No projects yet. Create one to get started." : "Loading…"}</div>
        )}
      </section>

      {newOpen ? <NewProjectModal onClose={() => setNewOpen(false)} onCreated={(project) => { setNewOpen(false); onOpenProject(project); }} onNotice={onNotice} /> : null}

      {deleting ? (
        <div className="p3-scrim" onMouseDown={() => setDeleting(null)}>
          <div className="p3-modal" onMouseDown={(e) => e.stopPropagation()} role="alertdialog" aria-label="Delete project">
            <h3>Delete “{deleting.dataset_name}”?</h3>
            <p className="p3-hint">This removes the whole project folder from disk, including photos and results. It cannot be undone.</p>
            <div className="p3-modal-acts">
              <button type="button" className="p3-btn ghost" onClick={() => setDeleting(null)}>Cancel</button>
              <button type="button" className="p3-btn danger" onClick={confirmDelete}><Trash size={16} />Delete</button>
            </div>
          </div>
        </div>
      ) : null}
    </div>
  );
}

function NewProjectModal({ onClose, onCreated, onNotice }: {
  onClose: () => void;
  onCreated: (project: ProjectInfo) => void;
  onNotice: (text: string, bad?: boolean) => void;
}) {
  const [parent, setParent] = useState("");
  const [name, setName] = useState("");
  const [preview, setPreview] = useState<ProjectPreview | null>(null);
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    if (!parent.trim() || !name.trim()) {
      setPreview(null);
      return;
    }
    let cancelled = false;
    const id = window.setTimeout(() => {
      runAction("project_preview", { parent_path: parent.trim(), project_name: name.trim() })
        .then((p) => !cancelled && setPreview(p))
        .catch(() => !cancelled && setPreview(null));
    }, 250);
    return () => {
      cancelled = true;
      window.clearTimeout(id);
    };
  }, [parent, name]);

  async function browse() {
    const picked = await browseDirectoryNative("Select project folder");
    if (picked?.path) setParent(picked.path);
  }

  async function create() {
    setBusy(true);
    try {
      const created = await runAction("create_project", { parent_path: parent.trim(), project_name: name.trim() });
      onCreated(created.project);
    } catch (error) {
      onNotice(error instanceof Error ? error.message : "Could not create project", true);
    } finally {
      setBusy(false);
    }
  }

  const ready = Boolean(parent.trim() && name.trim() && preview?.valid);

  return (
    <div className="p3-scrim" onMouseDown={onClose}>
      <div className="p3-modal" onMouseDown={(e) => e.stopPropagation()} role="dialog" aria-label="New project">
        <h3>New project</h3>
        <label htmlFor="p3-np-loc">Location</label>
        <div className="p3-field">
          <input id="p3-np-loc" value={parent} onChange={(e) => setParent(e.target.value)} placeholder="Choose a folder" />
          <button type="button" onClick={browse} aria-label="Browse"><FolderIco size={18} /></button>
        </div>
        <label htmlFor="p3-np-name">Name</label>
        <div className="p3-field">
          <input id="p3-np-name" value={name} onChange={(e) => setName(e.target.value)} placeholder="Project name" />
        </div>
        <p className={`p3-hint ${preview && !preview.valid ? "bad" : ""}`}>{preview ? preview.message : ""}</p>
        <div className="p3-modal-acts">
          <button type="button" className="p3-btn ghost" onClick={onClose}>Cancel</button>
          <button type="button" className="p3-btn primary" onClick={create} disabled={!ready || busy}>Create</button>
        </div>
      </div>
    </div>
  );
}

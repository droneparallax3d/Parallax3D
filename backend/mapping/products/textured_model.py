# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
"""A web-sized copy of the REAL textured 3D model.

The 3D Model screen could only ever show two things: the dense point cloud, or
the untextured Poisson mesh. The point cloud is colourful but full of holes
wherever the imagery saw nothing (ground under canopy, shadow, water), and the
bare mesh is a continuous surface with no colour at all and triangles about
half a metre across. Neither is what a survey deliverable's 3D model looks
like.

The textured model IS produced by the pipeline -- it is simply unservable as
it stands: this project's is 809 MB, 97 separate 8192x8192 PNG textures. That
is a texturing-quality choice and must not be degraded on disk, so the
deliverable is left exactly as it is and a smaller copy is built for the
viewer: same geometry, same UVs, same textures, only resampled.

Nothing is remodelled, simplified or repainted by default -- what the viewer
draws is the pipeline's own surface.
"""

from __future__ import annotations

import os
import re
import shutil
import tempfile
from typing import Any, Dict, List, Optional

# Browsers hold every texture in GPU memory at once, so the budget that matters
# is total texels, not file size. 97 textures at 1024px is ~100 M texels (about
# 400 MB uncompressed) -- comfortable next to the point cloud's own budget.
DEFAULT_TEXTURE_SIZE = 1024
_MAP_LINE = re.compile(r"^(\s*map_[A-Za-z_]+\s+)(.+?)\s*$")


def _texture_size() -> int:
    raw = os.environ.get("PARALLAX3D_MODEL_TEXTURE_SIZE", "").strip()
    if raw:
        try:
            value = int(float(raw))
            if 64 <= value <= 8192:
                return value
        except ValueError:
            pass
    return DEFAULT_TEXTURE_SIZE


def _mtl_for(obj_path: str) -> Optional[str]:
    """The .mtl the OBJ actually references, not a guess from its name."""
    folder = os.path.dirname(obj_path)
    try:
        with open(obj_path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                if line.lower().startswith("mtllib"):
                    name = line.split(None, 1)[1].strip()
                    candidate = os.path.join(folder, name)
                    return candidate if os.path.isfile(candidate) else None
                if line.startswith(("v ", "f ", "vt ")):
                    break  # past the header
    except OSError:
        return None
    return None


def _shrink_textures(mtl_path: str, out_dir: str, size: int) -> Dict[str, Any]:
    """Resample every texture the material file points at, into out_dir.

    Returns the rewritten .mtl path plus what was actually resampled, so the
    caller can report real numbers instead of assuming it worked.
    """
    from PIL import Image

    source_dir = os.path.dirname(mtl_path)
    lines: List[str] = []
    resized: List[str] = []
    skipped: List[str] = []

    with open(mtl_path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            match = _MAP_LINE.match(line.rstrip("\n"))
            if not match:
                lines.append(line.rstrip("\n"))
                continue
            prefix, texture = match.group(1), match.group(2)
            src = texture if os.path.isabs(texture) else os.path.join(source_dir, texture)
            if not os.path.isfile(src):
                skipped.append(texture)
                lines.append(line.rstrip("\n"))
                continue
            name = os.path.splitext(os.path.basename(texture))[0] + ".jpg"
            dst = os.path.join(out_dir, name)
            try:
                with Image.open(src) as image:
                    image = image.convert("RGB")
                    if max(image.size) > size:
                        image.thumbnail((size, size), Image.LANCZOS)
                    image.save(dst, "JPEG", quality=85, optimize=True)
                resized.append(name)
                lines.append(prefix + name)
            except Exception:
                skipped.append(texture)
                lines.append(line.rstrip("\n"))

    out_mtl = os.path.join(out_dir, os.path.basename(mtl_path))
    with open(out_mtl, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    return {"mtl": out_mtl, "resized": resized, "skipped": skipped}


def _make_materials_matte(scene) -> None:
    """Photo-textured surfaces are matte, never metal.

    glTF treats a material without metallicFactor as fully metallic, and a
    metal with nothing to reflect is drawn almost black in a browser. The
    texture already holds the real light of the scene, so the material is
    written explicitly non-metallic and fully rough.
    """
    import trimesh

    for geometry in getattr(scene, "geometry", {}).values():
        visual = getattr(geometry, "visual", None)
        material = getattr(visual, "material", None)
        if material is None:
            continue
        if not isinstance(material, trimesh.visual.material.PBRMaterial) and hasattr(material, "to_pbr"):
            material = material.to_pbr()
            visual.material = material
        if isinstance(material, trimesh.visual.material.PBRMaterial):
            material.metallicFactor = 0.0
            material.roughnessFactor = 1.0


def make_textured_model_preview(obj_path: str, out_glb: str,
                                texture_size: Optional[int] = None) -> Dict[str, Any]:
    """Write a glTF binary the browser can load, from the real textured OBJ."""
    import trimesh

    if not obj_path or not os.path.isfile(obj_path):
        raise FileNotFoundError(obj_path or "(no textured model)")
    size = texture_size or _texture_size()

    mtl_path = _mtl_for(obj_path)
    work = tempfile.mkdtemp(prefix="p3d_model_")
    try:
        if mtl_path:
            shrink = _shrink_textures(mtl_path, work, size)
            # The OBJ names its .mtl by file name, so the copy beside the
            # resampled textures is picked up without editing the geometry.
            staged_obj = os.path.join(work, os.path.basename(obj_path))
            shutil.copyfile(obj_path, staged_obj)
            source = staged_obj
        else:
            shrink = {"resized": [], "skipped": []}
            source = obj_path

        scene = trimesh.load(source, process=False, force="scene")
        _make_materials_matte(scene)
        os.makedirs(os.path.dirname(out_glb), exist_ok=True)
        tmp = out_glb + ".tmp"
        with open(tmp, "wb") as f:
            f.write(trimesh.exchange.gltf.export_glb(scene))
        if os.path.exists(out_glb):
            os.remove(out_glb)
        os.replace(tmp, out_glb)
    finally:
        shutil.rmtree(work, ignore_errors=True)

    faces = 0
    vertices = 0
    for geometry in getattr(scene, "geometry", {}).values():
        faces += int(getattr(geometry, "faces", []).__len__())
        vertices += int(getattr(geometry, "vertices", []).__len__())

    return {
        "path": out_glb,
        "source": obj_path,
        "faces": faces,
        "vertices": vertices,
        "textures": len(shrink.get("resized", [])),
        "textures_skipped": len(shrink.get("skipped", [])),
        "texture_size": size,
        "file_size_bytes": os.path.getsize(out_glb),
    }


def describe_textured_model_preview(obj_path: str, glb_path: str,
                                    texture_size: Optional[int] = None) -> Dict[str, Any]:
    """Facts about an already-built preview, without rebuilding it."""
    return {
        "path": glb_path,
        "source": obj_path,
        "texture_size": texture_size or _texture_size(),
        "file_size_bytes": os.path.getsize(glb_path),
        "cached": True,
    }

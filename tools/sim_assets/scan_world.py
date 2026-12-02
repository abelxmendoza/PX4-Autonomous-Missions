"""Metric room/building scan (GLB) -> static Gazebo model -> PX4 world.

Input: a textured triangle mesh in glTF convention (+Y up, metres), such as
SpAItial Echo-3 Mesh `textured_mesh.glb` (uncompressed variant) or any
other metric scan exported as GLB. Scale is taken as measured
(source_unit_m = 1.0), never rescaled to a guessed size.

What this adds on top of mesh_import / gz_model:
  * collision decimation: a whole-house scan is far above the 20k-triangle
    collision budget, so collision geometry is rebuilt by vertex clustering
    on a voxel grid that grows until it fits. The visual stays the original
    file, byte for byte. The voxel size is the stated geometric error bound
    and is written to the manifest.
  * spawn clearance: a vertical ray through the collision mesh gives the
    floor and ceiling at the spawn point, so an indoor flight plan knows its
    headroom before anything is launched.
  * a PX4 world that includes the scan at the origin, plus a record of what
    it was built from.

Single-storey assumption for clearance: floor = top of the lowest slab under
the spawn point, ceiling = underside of the next slab above it (surfaces
closer than 0.30 m count as one slab). Furniture above the spawn counts as
the ceiling, which is the conservative answer for a takeoff.
"""
from __future__ import annotations

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

from sim_assets import gz_model, mesh_import
from sim_assets.mesh_import import ImportSpec

# tools/ is on sys.path (tools/sim_asset.py entry point, tests).
from realmforge_to_sdf import px4_world

START_VOXEL_M = 0.01
VOXEL_GROWTH = 1.4
COARSE_WARN_M = 0.10       # above this, doorways and thin rails may close
# A static room collides only with the vehicle, so scans get a larger budget than
# props (unverified for real-time factor in Gazebo; crop the scan if it drags).
DEFAULT_SCAN_COLLISION_TRIS = 60000
SLAB_GAP_M = 0.30          # surfaces closer than this are one floor/ceiling slab


def cluster_decimate(mesh, voxel_m):
    """Vertex clustering: snap vertices to a voxel grid, merge each cell to
    its mean, drop collapsed and duplicate faces. Every vertex moves at most
    voxel_m * sqrt(3)."""
    keys = np.floor(mesh.vertices / voxel_m).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    merged = np.zeros((len(counts), 3))
    np.add.at(merged, inverse, mesh.vertices)
    merged /= counts[:, None]
    faces = inverse[mesh.faces]
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces = faces[keep]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    faces = faces[np.sort(first)]
    out = trimesh.Trimesh(merged, faces, process=False)
    out.remove_unreferenced_vertices()
    return out


def collision_within_budget(mesh, max_tris):
    """(collision mesh, voxel_m or None). None means no decimation needed."""
    if len(mesh.faces) <= max_tris:
        return mesh, None
    voxel = START_VOXEL_M
    while True:
        reduced = cluster_decimate(mesh, voxel)
        if len(reduced.faces) <= max_tris:
            return reduced, voxel
        voxel *= VOXEL_GROWTH
        if voxel > 5.0:
            raise ValueError("could not reach the collision budget below a 5 m voxel; "
                             "the scan is too large for one model")


def vertical_hits(mesh, x, y):
    """Sorted z of every triangle crossing the vertical line through (x, y).
    Plain numpy (no rtree/embree): a 2D point-in-triangle test in the XY
    projection, then barycentric interpolation of z."""
    tri = mesh.vertices[mesh.faces]
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v0, v1 = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2]
    v2 = np.array([x, y]) - a[:, :2]
    den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
    ok = np.abs(den) > 1e-12          # vertical triangles never cross a vertical line
    den = np.where(ok, den, 1.0)
    u = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den
    v = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
    eps = 1e-9
    hit = ok & (u >= -eps) & (v >= -eps) & (u + v <= 1 + eps)
    z = a[hit, 2] + u[hit] * (b[hit, 2] - a[hit, 2]) + v[hit] * (c[hit, 2] - a[hit, 2])
    return np.sort(z)


def slabs(zs, gap_m=SLAB_GAP_M):
    """Group surface hits closer than gap_m into (bottom, top) slabs: a scanned
    floor or ceiling may be one surface or a thick slab with two faces."""
    groups = []
    for z in zs:
        if groups and z - groups[-1][1] < gap_m:
            groups[-1][1] = z
        else:
            groups.append([z, z])
    return groups


def vertical_clearance(collision_mesh, x, y):
    """Floor top and ceiling underside (model frame) on the vertical through (x, y)."""
    lo, hi = collision_mesh.bounds
    if not (lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]):
        raise ValueError(f"spawn ({x}, {y}) is outside the scan footprint "
                         f"x[{lo[0]:.2f}, {hi[0]:.2f}] y[{lo[1]:.2f}, {hi[1]:.2f}]")
    groups = slabs(vertical_hits(collision_mesh, x, y))
    if not groups:
        raise ValueError(f"no surface under ({x}, {y}): a hole in the scan floor")
    floor = float(groups[0][1])
    ceiling = float(groups[1][0]) if len(groups) > 1 else None
    return {"x": x, "y": y, "floor_z": round(floor, 4),
            "ceiling_z": None if ceiling is None else round(ceiling, 4),
            "headroom_m": None if ceiling is None else round(ceiling - floor, 4)}


def import_scan(source, name, out_root, provenance, max_collision_tris=DEFAULT_SCAN_COLLISION_TRIS,
                up_axis="y", overwrite=False):
    """Write models/<name>/ for a metric scan; return (manifest, collision mesh)."""
    source = Path(source)
    if source.suffix.lower() != ".glb":
        raise ValueError("expected a .glb scan (self-contained, textures embedded)")
    raw = mesh_import.load_mesh(source)
    # Measured source: keep metres. Decimate ourselves, so lift the budget
    # inside normalise() and enforce it below instead.
    spec = ImportSpec(name=name, up_axis=up_axis, target_size_m=None, source_unit_m=1.0,
                      collision="mesh", static=True, max_collision_tris=len(raw.faces) + 1)
    result = mesh_import.normalise(raw, spec)
    collision, voxel = collision_within_budget(result.mesh, max_collision_tris)
    result.collision_mesh = collision
    result.warnings = [w for w in result.warnings if "not watertight" not in w]
    result.warnings.append("scan collision is a surface mesh: correct for a static "
                           "environment, not a closed solid")
    if voxel is not None:
        result.warnings.append(f"collision decimated on a {voxel:.3f} m voxel "
                               f"(max vertex shift {voxel * math.sqrt(3):.3f} m)")
        if voxel > COARSE_WARN_M:
            result.warnings.append("collision voxel above 0.10 m: narrow doorways or "
                                   "railings may be closed in collision; raise "
                                   "max_collision_tris or crop the scan")
    spec.max_collision_tris = max_collision_tris
    provenance = {**provenance, "scan": {
        "source_triangles": int(len(raw.faces)),
        "collision_triangles": int(len(collision.faces)),
        "collision_voxel_m": voxel,
        "scale_basis": "measured scan, metres (not rescaled)",
    }}
    manifest = gz_model.write_model(out_root, source, spec, result, provenance, overwrite)
    return manifest, collision


def build_world(world_name, model_name, manifest, spawn, out_sdf, models_dir):
    """PX4 world with the scan at the origin; writes OUT.sdf and OUT.record.json."""
    if not world_name or not all(c.isalnum() or c == "_" for c in world_name):
        raise ValueError("world name must be non-empty [A-Za-z0-9_]")
    ex, ey, _ = manifest["extents_m"]
    ground = math.ceil(max(ex, ey) + 20)
    sdf, world = px4_world(world_name, ground)
    inc = ET.SubElement(world, "include")
    ET.SubElement(inc, "uri").text = f"model://{model_name}"
    ET.SubElement(inc, "name").text = model_name
    ET.SubElement(inc, "pose").text = "0 0 0 0 0 0"
    ET.indent(sdf, space="  ")
    out_sdf = Path(out_sdf)
    out_sdf.parent.mkdir(parents=True, exist_ok=True)
    out_sdf.write_text(ET.tostring(sdf, encoding="unicode", xml_declaration=True) + "\n",
                       encoding="utf-8")
    manifest_path = Path(models_dir) / model_name / gz_model.MANIFEST
    record = {
        "format": "scan-world-record", "version": 1, "world": world_name,
        "model": model_name,
        "manifest_sha256": hashlib.sha256(manifest_path.read_bytes()).hexdigest(),
        "extents_m": manifest["extents_m"],
        "spawn": spawn,
        "px4_gz_model_pose": (None if spawn is None else
                              f"{spawn['x']},{spawn['y']},{round(spawn['floor_z'] + 0.2, 3)}"),
    }
    out_sdf.with_suffix(".record.json").write_text(json.dumps(record, indent=2) + "\n")
    return record

# Scanned environments: phone scan → PX4 Gazebo world

Fly SITL missions inside a real room, workshop or warehouse. A metric
textured mesh (SpAItial **Echo-3 Mesh**, or any metric +Y-up GLB) becomes a
static Gazebo model with a budgeted collision mesh, a spawn-headroom check
and a PX4 world.

```
phone capture ─► Echo-3 Mesh (app or API) ─► textured_mesh.glb ─► scan-import ─► models_scanned/NAME/
                                              (metric, +Y up)      (Z-up, collision      worlds_scanned/WORLD.sdf
                                                                     decimation, headroom)  + WORLD.record.json
```

## Quick start (no API, no credits from this repo)

1. Scan the space in the SpAItial iOS app with Echo-3 Mesh and export **GLB**.
2. Import it and build a world, checking headroom where the drone spawns:

```bash
python tools/sim_asset.py scan-import ~/Downloads/textured_mesh.glb \
  --name living_room --world living_room_scan --spawn=-1.5,0
```

The report prints the extents, collision triangle count and voxel error,
floor/ceiling at the spawn point, warnings, and a ready launch line:

```bash
GZ_SIM_RESOURCE_PATH=models_scanned:worlds_scanned:$GZ_SIM_RESOURCE_PATH \
PX4_GZ_WORLD=living_room_scan PX4_GZ_MODEL_POSE=-1.5,0.0,0.25 make px4_sitl gz_x500
```

Scans show the inside of a real place, so `models_scanned/`,
`worlds_scanned/` and the scan ledger are **gitignored**. Commit a scan only
on purpose (`--out models --worlds worlds`).

## Via the Developer API (spends credits)

`SPAITIAL_API_KEY` in the environment, or a chmod-600 file at
`~/.config/spaitial/api_key`. The capture ZIP layout (JPEG frames, pinhole
intrinsics, optional ARKit trajectory) is defined in the
[Echo-3 capture guide](https://docs.spaitial.ai/api/capture-worlds); host it
at a presigned HTTPS URL that supports Range requests and stays valid for
at least 2.5 hours.

```bash
python tools/sim_asset.py scan-quote 1200          # free: credits, balance, ETA
python tools/sim_asset.py scan-submit "$ZIP_URL" --frames 1200 \
  --title "Living room" --max-credits 3500          # dry run: prints the body, sends nothing
python tools/sim_asset.py scan-submit "$ZIP_URL" --frames 1200 \
  --title "Living room" --max-credits 3500 --confirm-spend
python tools/sim_asset.py scan-fetch req_...       # status, or download when COMPLETED
python tools/sim_asset.py scan-import sim_assets/raw/req_.../textured_mesh.glb --name living_room ...
```

Price as documented on 2026-12-01: **2,000 + 1 credit per frame**
($20 + $0.01/frame), typically 45 minutes to 3 hours. The client refuses
when the live quote disagrees with that formula, exceeds `--max-credits`,
or exceeds the balance; it logs an intent before sending, and never submits
the same capture twice (a re-signed URL for the same object counts as the
same capture). `scan-fetch` downloads the **uncompressed** GLB variant,
because the default meshopt-compressed GLB is not readable by trimesh,
plus `mesh_cameras.json` and the floorplan PNG/JSON when available. Signed
storage URLs are fetched without the API key and stripped from saved metadata.

## What is checked, and what is not

| Claim | Evidence |
|---|---|
| Metric scale kept (no rescale), +Y-up → +Z-up, footprint centred, base at z = 0 | `test_metric_scale_is_kept_and_y_up_becomes_z_up` |
| Visual GLB copied byte-for-byte; collision decimated to the budget | `test_collision_is_decimated_to_budget_and_visual_is_untouched` |
| Collision vertices move at most `voxel × √3` | `test_decimation_error_is_bounded_by_voxel` |
| Headroom over open floor vs. under a table | `test_clearance_open_floor_and_under_table` |
| No credits without confirmation, cap, quote cross-check, no double purchase, key never sent to storage | `tests/test_scan_world.py` (httpx MockTransport, no network) |

**Not verified yet:** loading a real Echo-3 Mesh scan in gz-sim, Gazebo
real-time factor with a 60k-triangle static collision mesh, and any flight
inside a scan. The first real scan should go through
`python tools/sim_asset.py accept NAME --probe X,Y` (headless drop test)
before a mission relies on it.

## Limits

- Collision is rebuilt by vertex clustering. The default budget is 60,000
  triangles; the manifest records the voxel used. Above 0.10 m the import
  warns that doorways or railings may close. Crop the scan to the flight
  area or raise `--max-collision-tris` instead of accepting a coarse voxel.
- The collision mesh is a surface, not a closed solid: right for a static
  environment, wrong for anything that should move.
- Headroom assumes one storey: floor = top of the lowest slab under the
  spawn point, ceiling = underside of the next one (surfaces within 0.30 m
  are one slab). Furniture overhead counts as the ceiling.
- Echo-3 fills unseen regions so they "match the surroundings". Filled
  geometry is plausible, not measured; do not plan clearances against areas
  the capture never saw.

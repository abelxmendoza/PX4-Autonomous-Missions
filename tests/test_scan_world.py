"""Contract tests for scanned environments (Echo-3 Mesh GLB -> PX4 world).

No network: the SpAItial client runs against httpx.MockTransport, so no
credits can be spent. The room scan is synthetic: a 6 x 4 x 2.5 m Y-up room
(glTF convention, metres) with a 0.75 m table, subdivided to exceed the
collision budget the way a real scan does.
"""
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

trimesh = pytest.importorskip("trimesh")
httpx = pytest.importorskip("httpx")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from sim_assets import scan_world, spaitial as sp  # noqa: E402

KEY = "sk_test_secret_key_value"


def room_glb(path, subdivisions=3):
    """Y-up room: x in [-3, 3], y (up) in [0, 2.5], z (depth) in [-2, 2];
    10 cm walls/floor/ceiling; table top at y = 0.75 centred at x = 1.5."""
    t = 0.1
    parts = [
        ((6 + 2 * t, t, 4 + 2 * t), (0, -t / 2, 0)),          # floor
        ((6 + 2 * t, t, 4 + 2 * t), (0, 2.5 + t / 2, 0)),    # ceiling
        ((t, 2.5, 4), (-3 - t / 2, 1.25, 0)),                 # walls
        ((t, 2.5, 4), (3 + t / 2, 1.25, 0)),
        ((6, 2.5, t), (0, 1.25, -2 - t / 2)),
        ((6, 2.5, t), (0, 1.25, 2 + t / 2)),
        ((1.2, 0.05, 0.8), (1.5, 0.725, 0)),                  # table top
    ]
    meshes = []
    for extents, centre in parts:
        box = trimesh.creation.box(extents=extents)
        for _ in range(subdivisions):
            box = box.subdivide()
        box.apply_translation(centre)
        meshes.append(box)
    trimesh.util.concatenate(meshes).export(path)
    return path


@pytest.fixture
def scan(tmp_path):
    return room_glb(tmp_path / "textured_mesh.glb")


def imported(tmp_path, scan, budget=1500):
    return scan_world.import_scan(scan, "living_room", tmp_path / "models",
                                  {"source": "test"}, max_collision_tris=budget)


# ------------------------------------------------------------- importing

def test_metric_scale_is_kept_and_y_up_becomes_z_up(tmp_path, scan):
    manifest, _ = imported(tmp_path, scan)
    np.testing.assert_allclose(manifest["extents_m"], [6.2, 4.2, 2.7], atol=1e-6)
    assert manifest["transform"]["scale"] == 1.0
    assert manifest["provenance"]["scan"]["scale_basis"].startswith("measured")


def test_collision_is_decimated_to_budget_and_visual_is_untouched(tmp_path, scan):
    manifest, collision = imported(tmp_path, scan, budget=1500)
    info = manifest["provenance"]["scan"]
    assert info["source_triangles"] > 1500
    assert len(collision.faces) <= 1500
    assert info["collision_triangles"] == len(collision.faces)
    assert info["collision_voxel_m"] is not None
    model = tmp_path / "models" / "living_room"
    assert (model / "meshes" / "collision.stl").is_file()
    copied = model / "meshes" / "textured_mesh.glb"
    assert hashlib.sha256(copied.read_bytes()).hexdigest() == hashlib.sha256(scan.read_bytes()).hexdigest()
    assert any("decimated" in w for w in manifest["warnings"])


def test_small_scan_is_not_decimated(tmp_path):
    glb = room_glb(tmp_path / "small.glb", subdivisions=0)
    manifest, _ = scan_world.import_scan(glb, "small_room", tmp_path / "models", {"source": "test"})
    assert manifest["provenance"]["scan"]["collision_voxel_m"] is None


def test_decimation_error_is_bounded_by_voxel():
    mesh = trimesh.creation.icosphere(subdivisions=4, radius=1.0)
    voxel = 0.1
    reduced = scan_world.cluster_decimate(mesh, voxel)
    assert len(reduced.faces) < len(mesh.faces)
    # each merged vertex is the mean of original vertices in one voxel cell
    d = np.linalg.norm(reduced.vertices[:, None, :] - mesh.vertices[None, :, :], axis=2)
    assert d.min(axis=1).max() <= voxel * np.sqrt(3) + 1e-9


def test_rejects_non_glb(tmp_path):
    with pytest.raises(ValueError, match="glb"):
        scan_world.import_scan(tmp_path / "scan.obj", "x", tmp_path, {})


# ---------------------------------------------------------- clearance

def test_clearance_open_floor_and_under_table(tmp_path, scan):
    _, collision = imported(tmp_path, scan, budget=4000)
    # model frame: base at z = 0, so the 10 cm floor slab's top is z = 0.1
    open_floor = scan_world.vertical_clearance(collision, -1.5, 0.0)
    assert open_floor["floor_z"] == pytest.approx(0.1, abs=0.06)
    assert open_floor["headroom_m"] == pytest.approx(2.5, abs=0.12)
    under_table = scan_world.vertical_clearance(collision, 1.5, 0.0)
    assert under_table["headroom_m"] < 1.0  # the table top, not the ceiling


def test_vertical_hits_match_trimesh_free_geometry():
    box = trimesh.creation.box(extents=[2, 2, 1])
    np.testing.assert_allclose(scan_world.vertical_hits(box, 0.3, -0.2), [-0.5, 0.5])
    assert scan_world.slabs([0.0, 0.1, 2.6, 2.7]) == [[0.0, 0.1], [2.6, 2.7]]


def test_spawn_outside_scan_rejected(tmp_path, scan):
    _, collision = imported(tmp_path, scan)
    with pytest.raises(ValueError, match="outside the scan"):
        scan_world.vertical_clearance(collision, 50.0, 0.0)


# -------------------------------------------------------------- world

def test_world_includes_scan_and_records_spawn(tmp_path, scan):
    models = tmp_path / "models"
    manifest, collision = imported(tmp_path, scan)
    spawn = scan_world.vertical_clearance(collision, -1.5, 0.0)
    out = tmp_path / "worlds" / "living_room_scan.sdf"
    record = scan_world.build_world("living_room_scan", "living_room", manifest, spawn, out, models)
    world = ET.parse(out).getroot().find("world")
    assert world.get("name") == "living_room_scan"
    assert world.find("include/uri").text == "model://living_room"
    assert world.find("model[@name='ground']") is not None
    saved = json.loads(out.with_suffix(".record.json").read_text())
    assert saved == record
    x, y, z = (float(v) for v in record["px4_gz_model_pose"].split(","))
    assert (x, y) == (-1.5, 0.0) and z == pytest.approx(spawn["floor_z"] + 0.2)


def test_world_name_validated(tmp_path, scan):
    manifest, _ = imported(tmp_path, scan)
    with pytest.raises(ValueError):
        scan_world.build_world("bad name", "living_room", manifest, None,
                               tmp_path / "w.sdf", tmp_path / "models")


# ------------------------------------------------------ SpAItial client

ZIP = "https://bucket.s3.amazonaws.com/captures/room.zip?X-Amz-Signature=abc"
SIGNED = "https://storage.example.com/obj?sig=secret"


class FakeApi:
    def __init__(self, required=None, has_enough=True, status="COMPLETED", create_status=202,
                 validation=None):
        self.required, self.has_enough = required, has_enough
        self.status, self.create_status, self.validation = status, create_status, validation
        self.posts, self.signed_auth = [], []

    def __call__(self, request):
        path, params = request.url.path, dict(request.url.params)
        if request.url.host == "storage.example.com":
            self.signed_auth.append(request.headers.get("authorization"))
            return httpx.Response(200, content=b"payload:" + params.get("sig", "").encode())
        assert request.headers["authorization"] == f"Bearer {KEY}"
        if path == "/v1/captures/process-quote":
            frames = int(params["frame_count"])
            req = self.required if self.required is not None else 2000 + frames
            return httpx.Response(200, json={"model": params["model"], "required_credits": req,
                                             "available_credits": 9000, "has_enough": self.has_enough,
                                             "estimated_duration_seconds": 4815})
        if path == "/v1/worlds" and request.method == "POST":
            self.posts.append(json.loads(request.content))
            if self.create_status != 202:
                return httpx.Response(self.create_status, json={"error": {"code": "INVALID_INPUT",
                                                                          "message": "bad"}})
            return httpx.Response(202, json={"request_id": "req_1"})
        if path.endswith("/status"):
            return httpx.Response(200, json={"status": self.status})
        if path == "/v1/worlds/requests/req_1":
            body = {"status": self.status, "world": {"viewer_url": "https://spaitial.ai/w/1"},
                    "mesh": {"glb_url": SIGNED, "cameras_url": "https://api.spaitial.ai/v1/x"}}
            if self.validation:
                body["validation"] = {"issues": self.validation}
            return httpx.Response(200, json=body)
        if path.endswith("/mesh"):
            assert params == {"variant": "uncompressed"}
            return httpx.Response(302, headers={"location": SIGNED})
        if path.endswith("/mesh/cameras"):
            return httpx.Response(404, json={"error": {"code": "NOT_FOUND"}})
        if path.endswith("/exports/floorplan") and params.get("download") == "1":
            return httpx.Response(302, headers={"location": SIGNED})
        if path.endswith("/exports/floorplan"):
            return httpx.Response(200, json={"status": "READY", "floorplan": {
                "coordinate_system": "spaitial-world-v1", "image": {"download_url": SIGNED}}})
        return httpx.Response(500, json={"error": {"message": f"unexpected {path}"}})


def client(api):
    return sp.Client(key=KEY, transport=httpx.MockTransport(api))


def ledger(tmp_path):
    return sp.Ledger(tmp_path / "spaitial_ledger.jsonl")


def test_submit_without_confirmation_sends_nothing(tmp_path):
    api, book = FakeApi(), ledger(tmp_path)
    with pytest.raises(sp.SpendNotConfirmed, match="3200 credits"):
        sp.submit(client(api), book, ZIP, 1200, "Living room", max_credits=5000)
    assert api.posts == [] and book.entries() == []


def test_cap_enforced_before_anything_is_sent(tmp_path):
    api, book = FakeApi(), ledger(tmp_path)
    with pytest.raises(sp.BudgetExceeded, match="cap"):
        sp.submit(client(api), book, ZIP, 1200, "Living room", max_credits=3000, confirm_spend=True)
    assert api.posts == [] and book.entries() == []


def test_price_change_or_low_balance_refused(tmp_path):
    for api, match in ((FakeApi(required=9999), "pricing changed"),
                       (FakeApi(has_enough=False), "balance")):
        with pytest.raises(sp.BudgetExceeded, match=match):
            sp.submit(client(api), ledger(tmp_path), ZIP, 1200, "Room", 20000, confirm_spend=True)
        assert api.posts == []


def test_intent_logged_before_request_and_capture_never_paid_twice(tmp_path):
    api, book = FakeApi(), ledger(tmp_path)
    entry = sp.submit(client(api), book, ZIP, 1200, "Living room", 5000, confirm_spend=True)
    assert entry["request_id"] == "req_1" and entry["credits"] == 3200
    assert [e["event"] for e in book.entries()] == ["intent", "submitted"]
    assert api.posts[0]["model"] == "echo-3-mesh"
    assert api.posts[0]["input"]["zip"]["zip_url"] == ZIP
    # same capture, freshly re-signed URL -> no second purchase
    resigned = ZIP.replace("abc", "xyz")
    again = sp.submit(client(api), book, resigned, 1200, "Living room", 5000, confirm_spend=True)
    assert again == entry and len(api.posts) == 1
    assert book.spent() == 3200


def test_rejected_request_is_refunded_in_ledger(tmp_path):
    api, book = FakeApi(create_status=400), ledger(tmp_path)
    with pytest.raises(sp.SpaitialError):
        sp.submit(client(api), book, ZIP, 100, "Room", 5000, confirm_spend=True)
    assert book.spent() == 0


def test_bad_zip_urls_rejected():
    for url in ("http://bucket/x.zip", "https://user:pw@bucket/x.zip", "s3://bucket/x.zip"):
        with pytest.raises(ValueError):
            sp.request_body(url, "t")


def test_fetch_downloads_without_key_and_strips_signed_urls(tmp_path):
    api, book = FakeApi(), ledger(tmp_path)
    sp.submit(client(api), book, ZIP, 1200, "Living room", 5000, confirm_spend=True)
    out = sp.fetch(client(api), "req_1", tmp_path / "raw", book)
    assert out["status"] == "COMPLETED"
    assert set(out["files"]) == {"textured_mesh.glb", "floorplan.png"}  # cameras 404 -> skipped
    raw = tmp_path / "raw" / "req_1"
    assert (raw / "textured_mesh.glb").read_bytes() == b"payload:secret"
    assert api.signed_auth == [None, None]  # the key never goes to storage
    stored = (raw / "spaitial_world.json").read_text() + (raw / "floorplan.json").read_text()
    assert "sig=secret" not in stored and "spaitial.ai/w/1" in stored
    assert book.entries()[-1]["event"] == "downloaded"


def test_fetch_pending_and_validation_failure(tmp_path):
    assert sp.fetch(client(FakeApi(status="PROCESSING")), "req_1", tmp_path, ledger(tmp_path)) == \
        {"status": "PROCESSING"}
    api, book = FakeApi(), ledger(tmp_path)
    sp.submit(client(api), book, ZIP, 100, "Room", 5000, confirm_spend=True)
    failed = FakeApi(status="FAILED", validation=[{"code": "EXIF_MISSING"}])
    out = sp.fetch(client(failed), "req_1", tmp_path / "raw", book)
    assert out["validation_issues"][0]["code"] == "EXIF_MISSING"
    assert book.spent() == 0


def test_key_never_leaks(monkeypatch, tmp_path):
    c = client(FakeApi())
    assert KEY not in repr(c)
    monkeypatch.delenv("SPAITIAL_API_KEY", raising=False)
    monkeypatch.setenv("SPAITIAL_API_KEY_FILE", str(tmp_path / "missing"))
    with pytest.raises(RuntimeError, match="SPAITIAL_API_KEY"):
        sp.Client()
    keyfile = tmp_path / "api_key"
    keyfile.write_text(KEY)
    keyfile.chmod(0o644)
    monkeypatch.setenv("SPAITIAL_API_KEY_FILE", str(keyfile))
    with pytest.raises(RuntimeError, match="chmod 600"):
        sp.Client()

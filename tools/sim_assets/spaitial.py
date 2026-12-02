"""OPTIONAL SpAItial Echo-3 Mesh client: phone scan -> metric textured GLB.

Nothing else in sim_assets imports this module. The scan importer
(scan_world.py) works on any metric +Y-up GLB, including one exported by
hand from the SpAItial iOS app, so the API is one source, not a dependency.

Facts used here come from docs.spaitial.ai (read 2026-12-01):
  * Auth: "Authorization: Bearer <key>" (key from developers.spaitial.ai)
  * POST /v1/worlds {model: "echo-3-mesh", input: {type: "capture_bundle",
    zip: {type: "url", zip_url}}} -> 202 {request_id, status_url, ...}.
    zip_url must be HTTPS, readable without auth, support Range requests
    and stay valid >= 2.5 h (a presigned S3/R2/GCS URL).
  * GET /v1/captures/process-quote?model=&frame_count= (free) ->
    {required_credits, available_credits, has_enough, estimated_duration_seconds}
  * GET /v1/captures/limits (free) -> {min_frames, max_frames, ...}
  * Developer API price for echo-3-mesh: 2,000 + frame_count credits
    ($20.00 + $0.01/frame); typical run 45 min to 3 h
  * GET /v1/worlds/requests/{id}/status -> {status}; terminal states
    COMPLETED | FAILED | CANCELLED. ZIP validation failures charge 0 credits.
  * GET .../mesh?variant=uncompressed -> 302 to a plain glTF 2.0 GLB
    (+Y up, metres). The default "meshopt" variant needs
    EXT_meshopt_compression, which trimesh cannot decode, so it is not used.
  * GET .../mesh/cameras -> 302 to mesh_cameras.json (when recorded)
  * Floorplan export is auto-started on Echo-3 worlds:
    GET .../exports/floorplan -> {status, floorplan: {...affine...}};
    ?download=1 -> 302 to the PNG
  * Signed storage URLs live ~5 min and must be fetched WITHOUT the key.

Safety rules enforced in code, mirroring projectsim.py:
  * the key comes from SPAITIAL_API_KEY or a chmod-600 file outside the repo
    (~/.config/spaitial/api_key) and is never written anywhere
  * nothing that costs credits is sent without confirm_spend=True, never
    above the caller's max_credits cap, and never when the free server
    quote says the balance is short
  * every spend is appended to a local JSONL ledger BEFORE the request
  * an identical request body is never submitted twice (ledger lookup;
    the API does not document an Idempotency-Key header)
  * signed URLs are stripped from stored metadata
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from urllib.parse import urlparse

import httpx

# Reuse the generic append-only ledger; its spent() logic is provider-neutral.
from sim_assets.projectsim import Ledger  # noqa: F401  (re-exported for callers)

BASE_URL = "https://api.spaitial.ai"
MODEL = "echo-3-mesh"
BASE_CREDITS = 2000          # echo-3-mesh Developer API: 2,000 + 1 per frame
TERMINAL = {"COMPLETED", "FAILED", "CANCELLED"}
COSTS_SOURCE = "https://docs.spaitial.ai/api/capture-worlds (read 2026-12-01)"
KEY_FILE = Path.home() / ".config" / "spaitial" / "api_key"


class SpaitialError(RuntimeError):
    def __init__(self, status, body):
        self.status = status
        self.body = body
        err = body.get("error", body) if isinstance(body, dict) else {}
        super().__init__(f"HTTP {status}: {err.get('code', '')} {err.get('message', '')}".strip())


class SpendNotConfirmed(RuntimeError):
    pass


class BudgetExceeded(RuntimeError):
    pass


def expected_credits(frame_count):
    """Local price formula, used to cross-check the server quote."""
    if type(frame_count) is not int or frame_count < 1:
        raise ValueError("frame_count must be a positive integer")
    return BASE_CREDITS + frame_count


def request_body(zip_url, title):
    parsed = urlparse(zip_url)
    if parsed.scheme != "https" or not parsed.netloc:
        raise ValueError("zip_url must be an https:// URL (presigned S3/R2/GCS)")
    if parsed.username or parsed.password:
        raise ValueError("zip_url must not embed Basic-Auth credentials")
    if not title or not isinstance(title, str):
        raise ValueError("title is required")
    return {"model": MODEL, "title": title,
            "input": {"type": "capture_bundle", "zip": {"type": "url", "zip_url": zip_url}}}


def request_key(body):
    """Stable key for a request. The presigned query string changes on every
    re-sign, so only scheme+host+path of the archive identify the capture."""
    zip_url = body["input"]["zip"]["zip_url"]
    p = urlparse(zip_url)
    canonical = json.dumps([body["model"], f"{p.scheme}://{p.netloc}{p.path}"], separators=(",", ":"))
    return "scan-" + hashlib.sha256(canonical.encode()).hexdigest()[:40]


def read_key_file(path=None):
    path = Path(path or os.environ.get("SPAITIAL_API_KEY_FILE") or KEY_FILE)
    if not path.is_file():
        return None
    if path.stat().st_mode & 0o077:
        raise RuntimeError(f"{path} is readable by other users; run: chmod 600 {path}")
    return path.read_text(encoding="utf-8").strip() or None


def strip_signed(obj):
    """Deep copy without signed storage URLs (they are bearer credentials).
    Permanent api.spaitial.ai endpoint URLs are kept."""
    if isinstance(obj, dict):
        return {k: strip_signed(v) for k, v in obj.items()
                if not (isinstance(v, str) and v.startswith("http") and "?" in v
                        and urlparse(v).netloc != urlparse(BASE_URL).netloc)}
    if isinstance(obj, list):
        return [strip_signed(v) for v in obj]
    return obj


class Client:
    def __init__(self, key=None, transport=None, base_url=BASE_URL):
        key = key or os.environ.get("SPAITIAL_API_KEY") or read_key_file()
        if not key:
            raise RuntimeError(f"SPAITIAL_API_KEY is not set and {KEY_FILE} does not exist")
        self._http = httpx.Client(base_url=base_url, transport=transport, timeout=30.0,
                                  headers={"Authorization": f"Bearer {key}"})
        # Signed storage URLs are fetched with a separate, key-less client.
        self._download = httpx.Client(transport=transport, timeout=300.0, follow_redirects=True)

    def __repr__(self):
        return "<spaitial.Client key=***>"

    def _json(self, response, expected):
        if response.status_code not in expected:
            try:
                body = response.json()
            except ValueError:
                body = {"error": {"message": response.text[:200]}}
            raise SpaitialError(response.status_code, body)
        return response.json()

    def limits(self):
        return self._json(self._http.get("/v1/captures/limits"), {200})

    def quote(self, frame_count):
        return self._json(self._http.get("/v1/captures/process-quote",
                                         params={"model": MODEL, "frame_count": frame_count}), {200})

    def create(self, body):
        return self._json(self._http.post("/v1/worlds", json=body), {202})

    def status(self, request_id):
        return self._json(self._http.get(f"/v1/worlds/requests/{request_id}/status"), {200})

    def result(self, request_id):
        return self._json(self._http.get(f"/v1/worlds/requests/{request_id}"), {200})

    def export_status(self, request_id, kind):
        return self._json(self._http.get(f"/v1/worlds/requests/{request_id}/exports/{kind}"), {200})

    def download(self, path, dest, params=None):
        """Resolve an authenticated 302 and stream the signed file to dest.
        Returns the sha256, or None when the API answers 404 (not recorded)."""
        r = self._http.get(path, params=params)
        if r.status_code == 404:
            return None
        if r.status_code != 302 or "location" not in r.headers:
            self._json(r, set())  # raises with the API's error envelope
        dest = Path(dest)
        dest.parent.mkdir(parents=True, exist_ok=True)
        h = hashlib.sha256()
        with self._download.stream("GET", r.headers["location"]) as s:
            s.raise_for_status()
            with dest.open("wb") as out:
                for chunk in s.iter_bytes(1 << 20):
                    out.write(chunk)
                    h.update(chunk)
        return h.hexdigest()


# --------------------------------------------------------------- workflows

def submit(client, ledger, zip_url, frame_count, title, max_credits, confirm_spend=False):
    """Create one Echo-3 Mesh world. Refuses without confirm_spend, above
    max_credits, or when the free server quote says the balance is short."""
    body = request_body(zip_url, title)
    key = request_key(body)
    existing = ledger.submission(key)
    if existing:
        return existing  # already submitted; never pay twice for one capture
    expected = expected_credits(frame_count)
    quote = client.quote(frame_count)  # free
    cost = int(quote["required_credits"])
    if cost != expected:
        raise BudgetExceeded(f"server quotes {cost} credits but the documented price is "
                             f"{expected}; pricing changed - re-read {COSTS_SOURCE}")
    if type(max_credits) is not int or cost > max_credits:
        raise BudgetExceeded(f"scan costs {cost} credits (${cost / 100:.2f}), above the "
                             f"--max-credits cap of {max_credits}")
    if not quote.get("has_enough", False):
        raise BudgetExceeded(f"balance {quote.get('available_credits')} < {cost} credits")
    if not confirm_spend:
        raise SpendNotConfirmed(f"scan costs {cost} credits (${cost / 100:.2f}); "
                                "pass confirm_spend after approval")
    ledger.record("intent", key=key, item=title, credits=cost, endpoint=MODEL,
                  frame_count=frame_count)
    try:
        created = client.create(body)
    except SpaitialError as err:
        if 400 <= err.status < 500:  # synchronous rejection creates nothing
            ledger.record("refunded", key=key, item=title, reason=f"rejected HTTP {err.status}")
        raise
    return ledger.record("submitted", key=key, item=title, credits=cost,
                         request_id=created["request_id"],
                         eta_seconds=quote.get("estimated_duration_seconds"))


def fetch(client, request_id, raw_root, ledger):
    """Download a finished Echo-3 Mesh world into raw_root/<request_id>/:
    textured_mesh.glb, mesh_cameras.json (if recorded), floorplan.png +
    floorplan.json (if ready) and spaitial_world.json (no signed URLs)."""
    status = client.status(request_id).get("status")
    sub = next((e for e in ledger.entries()
                if e.get("request_id") == request_id and e["event"] == "submitted"), None)
    if status in {"FAILED", "CANCELLED"}:
        detail = client.result(request_id)
        issues = (detail.get("validation") or {}).get("issues") or []
        # The docs only promise 0 credits for archive validation failures.
        if sub and issues and not any(e["event"] == "refunded" and e["key"] == sub["key"]
                                      for e in ledger.entries()):
            ledger.record("refunded", key=sub["key"], item=sub["item"],
                          reason="ZIP validation failed (documented 0-credit charge)")
        return {"status": status, "validation_issues": issues}
    if status != "COMPLETED":
        return {"status": status or "UNKNOWN"}

    dest = Path(raw_root) / request_id
    base = f"/v1/worlds/requests/{request_id}"
    files = {"textured_mesh.glb": client.download(f"{base}/mesh", dest / "textured_mesh.glb",
                                                  params={"variant": "uncompressed"})}
    if files["textured_mesh.glb"] is None:
        raise SpaitialError(404, {"error": {"message": "world has no textured mesh; "
                                            "was it created with model=echo-3-mesh?"}})
    cams = client.download(f"{base}/mesh/cameras", dest / "mesh_cameras.json")
    if cams:
        files["mesh_cameras.json"] = cams
    floor = client.export_status(request_id, "floorplan")
    if floor.get("status") == "READY":
        files["floorplan.png"] = client.download(f"{base}/exports/floorplan", dest / "floorplan.png",
                                                 params={"download": 1})
        (dest / "floorplan.json").write_text(json.dumps(strip_signed(floor.get("floorplan")), indent=2) + "\n")
    (dest / "spaitial_world.json").write_text(
        json.dumps(strip_signed(client.result(request_id)), indent=2) + "\n")
    ledger.record("downloaded", request_id=request_id, item=sub["item"] if sub else None, files=files)
    return {"status": status, "files": files, "dir": str(dest)}

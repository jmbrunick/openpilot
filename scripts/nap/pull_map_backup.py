#!/usr/bin/env python3
"""Pull and restore Endless Voyage (EV) user map backups via comma API / Athena.

Snapshots are written on the comma device to:
  /data/media/0/realdata/boot/ev_map_backup_YYYY-MM-DD.json

Because boot/ is in openpilot's immediate upload folders, the car uploads new
snapshots to comma's bootlogs bucket automatically on Wi-Fi (as .json.zst).
This script also queries Athena on demand to trigger upload of any newer
snapshot still sitting on the device.

Rolling retention:
  Each successful pull is written to a dated folder:
    <backup-dir>/YYYY-MM-DD/
  containing the verified bundle JSON, manifest.json, and extracted user map
  files. After each pull, the oldest dated folders beyond --keep (default: 12)
  are automatically pruned so storage stays bounded.

Exit codes:
  0  Success (backup saved to YYYY-MM-DD folder, or restore completed)
  2  Car offline / unreachable via Athena and no newer snapshot on comma server
  3  Car online, but no ev_map_backup_*.json snapshot exists on the device yet
  1  Other error (missing COMMA_JWT, API error, checksum mismatch, I/O error)
"""
from __future__ import annotations

import argparse
import base64
import sqlite3
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any

DEFAULT_DONGLE_ID = "1c95345a3286a5db"
DEFAULT_BACKUP_DIR = "/workspace/ev-map-backups"
DEFAULT_KEEP = 12
DEFAULT_DEVICE_EV_DIR = "/data/media/0/ev"

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_OFFLINE = 2
EXIT_NO_SNAPSHOT = 3

DATE_DIR_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
SNAP_NAME_RE = re.compile(r"ev_map_backup_(\d{4}-\d{2}-\d{2})\.json(?:\.zst)?$")
SQLITE_FILES = ("map_user.sqlite",)


def _sqlite_ok(raw: bytes) -> bool:
  if not raw.startswith(b"SQLite format 3\x00"):
    return False
  fd, tmp = tempfile.mkstemp(suffix=".sqlite")
  try:
    with os.fdopen(fd, "wb") as f:
      f.write(raw)
    con = sqlite3.connect(tmp)
    try:
      return con.execute("PRAGMA quick_check").fetchone()[0] == "ok"
    finally:
      con.close()
  except sqlite3.Error:
    return False
  finally:
    try:
      os.unlink(tmp)
    except OSError:
      pass


def _sha256_bytes(raw: bytes) -> str:
  return hashlib.sha256(raw).hexdigest()


def _decompress_zst(raw: bytes) -> bytes:
  try:
    import zstandard
    return zstandard.ZstdDecompressor().decompress(raw)
  except ImportError:
    pass
  proc = subprocess.run(["zstd", "-d", "-c"], input=raw, capture_output=True, check=True)
  return proc.stdout


def _api_json(url: str, jwt: str, payload: Any | None = None, timeout: int = 30) -> Any:
  headers = {"Authorization": f"JWT {jwt}"}
  data = None
  if payload is not None:
    headers["Content-Type"] = "application/json"
    data = json.dumps(payload).encode("utf-8")
  req = urllib.request.Request(url, data=data, headers=headers)
  with urllib.request.urlopen(req, timeout=timeout) as resp:
    return json.loads(resp.read().decode("utf-8"))


def _athena_rpc(dongle_id: str, jwt: str, method: str, params: dict[str, Any], timeout: int = 20) -> Any:
  return _api_json(
    f"https://athena.comma.ai/{dongle_id}",
    jwt,
    {"method": method, "params": params, "jsonrpc": "2.0", "id": 0},
    timeout=timeout,
  )


def _list_bootlog_snapshots(dongle_id: str, jwt: str) -> list[tuple[str, str, str]]:
  """Return [(date_str, filename, url), ...] sorted newest-first from comma bootlogs API."""
  urls = _api_json(f"https://api.commadotai.com/v1/devices/{dongle_id}/bootlogs", jwt, timeout=30)
  out: list[tuple[str, str, str]] = []
  for url in urls:
    path = urllib.parse.urlparse(url).path
    fname = os.path.basename(path)
    m = SNAP_NAME_RE.search(fname)
    if m:
      out.append((m.group(1), fname, url))
  out.sort(key=lambda x: (x[0], x[1]), reverse=True)
  return out


def _download_snapshot_bundle(url: str, fname: str) -> dict[str, Any]:
  with urllib.request.urlopen(url, timeout=60) as resp:
    raw = resp.read()
  if fname.endswith(".zst") or raw[:4] == b"\x28\xb5\x2f\xfd":
    raw = _decompress_zst(raw)
  bundle = json.loads(raw.decode("utf-8"))
  if not isinstance(bundle, dict) or not isinstance(bundle.get("files"), dict):
    raise ValueError("Invalid snapshot bundle structure")
  return bundle


def verify_and_write_backup(bundle: dict[str, Any], backup_dir: str, keep: int) -> str:
  """Verify checksums in bundle, write atomically to <backup_dir>/YYYY-MM-DD/, and prune old sets."""
  files = bundle.get("files")
  if not isinstance(files, dict) or not files:
    raise ValueError("Snapshot bundle contains no files")

  day = bundle.get("date")
  if not isinstance(day, str) or not DATE_DIR_RE.match(day):
    day = datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%d")

  verified_files: dict[str, bytes] = {}
  for name, entry in files.items():
    if "/" in name or "\\" in name or name in (".", ".."):
      raise ValueError(f"Unsafe filename in bundle: {name!r}")
    data = entry.get("data")
    if name in SQLITE_FILES or entry.get("encoding") == "base64":
      if not isinstance(data, str):
        raise ValueError(f"Invalid data for {name}")
      canonical = base64.b64decode(data, validate=True)
      if not _sqlite_ok(canonical):
        raise ValueError(f"{name} in snapshot is not a valid SQLite database")
    else:
      if not isinstance(data, dict):
        raise ValueError(f"Invalid data for {name}")
      canonical = json.dumps(data, separators=(",", ":"), sort_keys=True).encode("utf-8")
    expected_sha = entry.get("sha256")
    actual_sha = _sha256_bytes(canonical)
    if expected_sha and actual_sha != expected_sha:
      raise ValueError(f"SHA-256 mismatch for {name}: expected {expected_sha}, got {actual_sha}")
    verified_files[name] = canonical

  os.makedirs(backup_dir, exist_ok=True)
  target_dir = os.path.join(backup_dir, day)
  stage_dir = tempfile.mkdtemp(dir=backup_dir, prefix=f".stage_{day}_")
  try:
    bundle_path = os.path.join(stage_dir, f"ev_map_backup_{day}.json")
    with open(bundle_path, "wb") as f:
      f.write(json.dumps(bundle, separators=(",", ":"), sort_keys=True).encode("utf-8"))
      f.flush()
      os.fsync(f.fileno())

    manifest = {
      "version": bundle.get("version", 1),
      "date": day,
      "created_at": bundle.get("created_at"),
      "pulled_at": datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
      "content_sha256": bundle.get("content_sha256"),
      "files": {
        name: {"sha256": _sha256_bytes(raw), "bytes": len(raw)}
        for name, raw in verified_files.items()
      },
    }
    with open(os.path.join(stage_dir, "manifest.json"), "wb") as f:
      f.write((json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode("utf-8"))
      f.flush()
      os.fsync(f.fileno())

    for name, raw in verified_files.items():
      with open(os.path.join(stage_dir, name), "wb") as f:
        f.write(raw)
        f.flush()
        os.fsync(f.fileno())

    if os.path.isdir(target_dir):
      old_dir = target_dir + ".old"
      if os.path.exists(old_dir):
        shutil.rmtree(old_dir)
      os.replace(target_dir, old_dir)
      os.replace(stage_dir, target_dir)
      shutil.rmtree(old_dir, ignore_errors=True)
    else:
      os.replace(stage_dir, target_dir)
  except Exception:
    shutil.rmtree(stage_dir, ignore_errors=True)
    raise

  prune_rolling_backups(backup_dir, keep)
  return target_dir


def prune_rolling_backups(backup_dir: str, keep: int) -> list[str]:
  if keep <= 0 or not os.path.isdir(backup_dir):
    return []
  dated = sorted(
    [d for d in os.listdir(backup_dir) if DATE_DIR_RE.match(d) and os.path.isdir(os.path.join(backup_dir, d))],
    reverse=True,
  )
  removed: list[str] = []
  for old in dated[keep:]:
    shutil.rmtree(os.path.join(backup_dir, old), ignore_errors=True)
    removed.append(old)
  return removed


def _local_content_hash(backup_dir: str, day: str) -> str | None:
  manifest_path = os.path.join(backup_dir, day, "manifest.json")
  if not os.path.isfile(manifest_path):
    return None
  try:
    with open(manifest_path) as f:
      return json.load(f).get("content_sha256")
  except (OSError, ValueError):
    return None


def pull_backup(args: argparse.Namespace) -> int:
  jwt = os.environ.get("COMMA_JWT", "").strip()
  if not jwt:
    print("ERROR: COMMA_JWT environment variable is not set.", file=sys.stderr)
    return EXIT_ERROR

  dongle = args.dongle
  car_offline = False
  athena_files: list[str] = []

  try:
    boot_snaps = _list_bootlog_snapshots(dongle, jwt)
  except Exception as e:
    print(f"ERROR: failed to list comma bootlogs: {e}", file=sys.stderr)
    return EXIT_ERROR

  uploaded_dates = {d for d, _, _ in boot_snaps}

  if not args.bootlogs_only:
    try:
      resp = _athena_rpc(dongle, jwt, "listDataDirectory", {"prefix": "boot/ev_map_backup_"}, timeout=args.athena_timeout)
      if isinstance(resp, dict) and "error" in resp:
        car_offline = True
      else:
        athena_files = sorted(
          [f for f in (resp.get("result") or []) if SNAP_NAME_RE.search(os.path.basename(f))],
          reverse=True,
        )
    except Exception:
      car_offline = True

    if athena_files:
      newest_rel = athena_files[0]
      m = SNAP_NAME_RE.search(os.path.basename(newest_rel))
      newest_date = m.group(1) if m else ""
      if newest_date and (newest_date not in uploaded_dates or args.force):
        try:
          urls = _api_json(
            f"https://api.commadotai.com/v1/{dongle}/upload_urls/",
            jwt,
            {"paths": [newest_rel], "expiry_days": 1},
            timeout=20,
          )
          u0 = urls[0]
          _athena_rpc(
            dongle,
            jwt,
            "uploadFilesToUrls",
            {"files_data": [{"fn": newest_rel, "url": u0["url"], "headers": u0["headers"], "allow_cellular": False}]},
            timeout=20,
          )
          deadline = time.monotonic() + args.wait_s
          while time.monotonic() < deadline:
            time.sleep(3)
            boot_snaps = _list_bootlog_snapshots(dongle, jwt)
            if any(d == newest_date for d, _, _ in boot_snaps):
              break
        except Exception as e:
          print(f"WARN: on-demand Athena upload request failed: {e}", file=sys.stderr)

  if not boot_snaps:
    if car_offline:
      print("Car is offline and no map backup snapshots are on comma servers yet.", file=sys.stderr)
      return EXIT_OFFLINE
    print("Car is online, but no ev_map_backup_*.json snapshot exists on device yet.", file=sys.stderr)
    return EXIT_NO_SNAPSHOT

  latest_date, latest_fname, latest_url = boot_snaps[0]
  try:
    bundle = _download_snapshot_bundle(latest_url, latest_fname)
  except Exception as e:
    print(f"ERROR: failed to download/parse {latest_fname}: {e}", file=sys.stderr)
    return EXIT_ERROR

  local_hash = _local_content_hash(args.backup_dir, latest_date)
  if car_offline and not args.force and local_hash and local_hash == bundle.get("content_sha256"):
    print(f"Car is offline; newest server snapshot ({latest_date}) is already backed up locally.", file=sys.stderr)
    return EXIT_OFFLINE

  try:
    saved_dir = verify_and_write_backup(bundle, args.backup_dir, args.keep)
  except Exception as e:
    print(f"ERROR: backup verification/write failed: {e}", file=sys.stderr)
    return EXIT_ERROR

  file_list = ", ".join(sorted(bundle["files"].keys()))
  print(f"Saved verified map backup to {saved_dir} ({file_list})")
  return EXIT_OK


def _resolve_restore_dir(backup_dir: str, ref: str) -> str:
  if ref == "latest":
    dated = sorted(
      [d for d in os.listdir(backup_dir) if DATE_DIR_RE.match(d) and os.path.isdir(os.path.join(backup_dir, d))],
      reverse=True,
    )
    if not dated:
      raise FileNotFoundError(f"No dated backup folders found in {backup_dir}")
    return os.path.join(backup_dir, dated[0])
  candidate = os.path.join(backup_dir, ref) if not os.path.isabs(ref) else ref
  if not os.path.isdir(candidate):
    raise FileNotFoundError(f"Backup folder not found: {candidate}")
  return candidate


def restore_backup(args: argparse.Namespace) -> int:
  try:
    src_dir = _resolve_restore_dir(args.backup_dir, args.restore)
    with open(os.path.join(src_dir, "manifest.json")) as f:
      manifest = json.load(f)
    files_meta = manifest.get("files", {})
    if not files_meta:
      raise ValueError("manifest.json has no files")

    verified: list[tuple[str, str]] = []
    for name, meta in files_meta.items():
      src_path = os.path.join(src_dir, name)
      with open(src_path, "rb") as f:
        raw = f.read()
      if _sha256_bytes(raw) != meta["sha256"]:
        raise ValueError(f"Checksum mismatch in local backup for {name}")
      verified.append((name, src_path))
  except Exception as e:
    print(f"ERROR: restore pre-check failed: {e}", file=sys.stderr)
    return EXIT_ERROR

  if args.dry_run:
    print(f"[dry-run] Would restore {len(verified)} files from {src_dir}: {[n for n, _ in verified]}")
    return EXIT_OK

  if args.target_dir:
    os.makedirs(args.target_dir, exist_ok=True)
    for name, src_path in verified:
      dst = os.path.join(args.target_dir, name)
      if os.path.isfile(dst):
        shutil.copy2(dst, dst + ".pre_restore.bak")
      tmp = dst + ".restore.tmp"
      with open(src_path, "rb") as sf, open(tmp, "wb") as df:
        df.write(sf.read())
        df.flush()
        os.fsync(df.fileno())
      os.replace(tmp, dst)
      if name in SQLITE_FILES:
        for side in (dst + "-wal", dst + "-shm"):
          if os.path.exists(side):
            os.unlink(side)
    print(f"Restored {len(verified)} map files from {src_dir} -> {args.target_dir}")
    return EXIT_OK

  if args.ssh:
    remote_dir = args.remote_ev_dir
    for name, src_path in verified:
      remote_tmp = f"{remote_dir}/.{name}.restore.tmp"
      remote_dst = f"{remote_dir}/{name}"
      subprocess.run(["scp", "-q", src_path, f"{args.ssh}:{remote_tmp}"], check=True)
      cmd = " && ".join([
        f"mkdir -p {remote_dir}",
        f"([ -f {remote_dst} ] && cp -p {remote_dst} {remote_dst}.pre_restore.bak || true)",
        "sync",
        f"mv -f {remote_tmp} {remote_dst}",
        "sync",
      ] + ([f"rm -f {remote_dst}-wal {remote_dst}-shm"] if name in SQLITE_FILES else []))

      subprocess.run(["ssh", args.ssh, cmd], check=True)
    print(f"Restored {len(verified)} map files from {src_dir} -> {args.ssh}:{remote_dir}")
    return EXIT_OK

  print("ERROR: --restore requires either --ssh <user@host> or --target-dir <dir> (or --dry-run).", file=sys.stderr)
  return EXIT_ERROR


def main(argv: list[str] | None = None) -> int:
  p = argparse.ArgumentParser(
    description="Pull and restore EV user map backups from comma device.",
    formatter_class=argparse.RawDescriptionHelpFormatter,
    epilog="""Rolling retention:
  Backups are stored in <backup-dir>/YYYY-MM-DD/. After each pull, the oldest
  dated folders beyond --keep (default: 12) are pruned automatically.

Exit codes:
  0  Success
  2  Car offline / unreachable and no newer snapshot available on comma server
  3  Car online, no ev_map_backup snapshot on device yet
  1  Other error
""",
  )
  p.add_argument("--dongle", default=os.environ.get("COMMA_DONGLE_ID", DEFAULT_DONGLE_ID), help="Comma dongle ID")
  p.add_argument("--backup-dir", default=DEFAULT_BACKUP_DIR, help=f"Local backup root (default: {DEFAULT_BACKUP_DIR})")
  p.add_argument("--keep", type=int, default=DEFAULT_KEEP, help=f"Rolling dated folders to keep (default: {DEFAULT_KEEP})")
  p.add_argument("--athena-timeout", type=int, default=20, help="Athena RPC timeout in seconds (default: 20)")
  p.add_argument("--wait-s", type=int, default=60, help="Seconds to wait for on-demand upload (default: 60)")
  p.add_argument("--bootlogs-only", action="store_true", help="Skip Athena RPC; download latest already-uploaded snapshot only")
  p.add_argument("--force", action="store_true", help="Force re-download / re-upload even if today's hash matches")
  p.add_argument("--restore", metavar="YYYY-MM-DD|latest", help="Restore a saved backup folder to device or --target-dir")
  p.add_argument("--ssh", metavar="USER@HOST", help="SSH target for --restore (e.g. comma@192.168.0.10)")
  p.add_argument("--remote-ev-dir", default=DEFAULT_DEVICE_EV_DIR, help=f"Remote EV dir for --restore (default: {DEFAULT_DEVICE_EV_DIR})")
  p.add_argument("--target-dir", help="Local target directory for --restore (for testing or offline image restore)")
  p.add_argument("--dry-run", action="store_true", help="Verify restore checksums without writing")
  args = p.parse_args(argv)
  if args.restore:
    return restore_backup(args)
  return pull_backup(args)


if __name__ == "__main__":
  raise SystemExit(main())

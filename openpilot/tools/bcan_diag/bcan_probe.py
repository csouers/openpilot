#!/usr/bin/env python3
"""Temporary B-CAN KWP discovery probe for the comma four (parked, pandad stopped).

Runs with the panda opened directly, switched to SAFETY_HONDA_BODY (100) so TX is
unrestricted. That mode only exists in DEBUG panda firmware; if the firmware lacks it
this prints the version and exits before sending anything.

Because mode 100 has no payload gate, this script enforces its own:
  ALLOWED services: 21 (readDataByLocalId), 1A (readEcuId), 18/17/13 (read DTC)
  everything else refused by assert, in one tx() helper.

Run (with openpilot stopped so pandad does not own the panda):
  sudo systemctl stop comma
  sudo /usr/local/venv/bin/python3 /data/openpilot/openpilot/tools/bcan_diag/bcan_probe.py --wide
  sudo systemctl start comma
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

# repo root (<root>/openpilot/tools/bcan_diag/bcan_probe.py) provides `panda` and `opendbc`
ROOT = str(Path(__file__).resolve().parents[3])
if ROOT not in sys.path:
  sys.path.insert(0, ROOT)
from panda import Panda  # noqa: E402

SAFETY_NO_OUTPUT = 19
SAFETY_HONDA_BODY = 100

# read-only KWP services only. never send 14 (clear), 10 (session), 2E/2F (write),
# 30/31 (IO control) -- this is the whole safety story while mode 100 is active.
ALLOWED_SERVICES = (0x21, 0x1A, 0x18, 0x17, 0x13)
OUR_SA = 0xF0
TESTER_PREFIX = 0x16F1

# 29-bit ids of frames that only exist on the body side of a Honda
BODY_PREFIXES = (0x0AF8, 0x12F8, 0x0EF8, 0x16F1, 0x1E12, 0x1610)

TIMEOUT_S = 0.25
WINDOW_RESULT_S = 1.5
OUT_DIR = "/data/bcan_probe"


def pandad_running() -> list[str]:
  try:
    out = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True, text=True, timeout=5).stdout
  except Exception:
    return []
  hits = []
  for line in out.splitlines():
    if "selfdrive.pandad" in line and "bcan_probe" not in line and "grep" not in line:
      hits.append(line.strip())
  return hits


def tester_addr(dst: int) -> int:
  # layout 0x16F1 <dst> <src>, we are the tester so src = 0xF0
  return (TESTER_PREFIX << 16) | (dst << 8) | OUR_SA


def is_reply_to_us(addr: int) -> bool:
  return (addr >> 16) == TESTER_PREFIX and ((addr >> 8) & 0xFF) == OUR_SA


def is_body_id(addr: int) -> bool:
  return (addr >> 16) in BODY_PREFIXES


class Probe:
  def __init__(self, panda: Panda, bus: int | None, window: float, logf):
    self.p = panda
    self.bus = bus
    self.window = window
    self.logf = logf
    self.n = 0

  def log(self, rec: dict) -> None:
    self.n += 1
    rec = {"i": self.n, "t": round(time.monotonic(), 3), **rec}
    self.logf.write(json.dumps(rec) + "\n")
    self.logf.flush()

  def detect_bus(self, listen_s: float = 1.0, speeds: tuple[int, ...] = (500, 125)) -> tuple[int, int] | None:
    """Find (bus, speed_kbps) carrying body-id frames. Tries both common Honda speeds
    because the body-harness panda is on the real 125k B-CAN while the four's is 500k."""
    best = None  # (body_count, bus, speed)
    for speed in speeds:
      for b in (0, 1, 2):
        self.p.set_can_speed_kbps(b, speed)
      time.sleep(0.05)
      counts = {0: 0, 1: 0, 2: 0}
      body = {0: 0, 1: 0, 2: 0}
      seen = {0: {}, 1: {}, 2: {}}
      self.p.can_clear(0xFFFF)
      t_end = time.monotonic() + listen_s
      while time.monotonic() < t_end:
        for addr, dat, src in self.p.can_recv():
          if src in counts:
            counts[src] += 1
            if len(seen[src]) < 400:
              seen[src][hex(addr)] = seen[src].get(hex(addr), 0) + 1
            if is_body_id(addr):
              body[src] += 1
        time.sleep(0.002)
      self.log({"ev": "detect", "speed": speed, "counts": counts, "body": body})
      for bus in (0, 1, 2):
        print(f"  {speed}k bus{bus}: {counts[bus]} frames, {body[bus]} body-id frames"
              f"  top={sorted(seen[bus].items(), key=lambda kv: -kv[1])[:3]}")
      b = max(body, key=lambda x: body[x])
      if body[b] > 0 and (best is None or body[b] > best[0]):
        best = (body[b], b, speed)
    if best is None:
      return None
    _, bus, speed = best
    self.p.set_can_speed_kbps(bus, speed)
    return bus, speed

  def tx(self, sa: int, payload: bytes) -> None:
    assert payload and payload[0] in ALLOWED_SERVICES, f"refusing service {payload[:1].hex()} to 0x{sa:02X}"
    assert sa != OUR_SA
    data = bytes(payload).ljust(8, b"\x00")[:8]
    addr = tester_addr(sa)
    self.log({"ev": "tx", "sa": f"0x{sa:02X}", "addr": f"0x{addr:08X}", "data": data.hex()})
    self.p.can_send(addr, data, self.bus)

  def request(self, sa: int, payload: bytes, timeout: float | None = None) -> dict:
    """Send one KWP request and return {'payload': bytes, 'src': int, 'others': [...]} or {'payload': None}."""
    timeout = self.window if timeout is None else timeout
    self.p.can_clear(self.bus)
    self.tx(sa, payload)
    t_end = time.monotonic() + timeout
    ans = None
    others = []
    while time.monotonic() < t_end:
      for addr, dat, src in self.p.can_recv():
        if src != self.bus:
          continue
        if is_reply_to_us(addr):
          resp = {"addr": f"0x{addr:08X}", "src": addr & 0xFF, "data": bytes(dat)}
          self.log({"ev": "rx", "ask": f"0x{sa:02X}", **{**resp, "data": resp["data"].hex()}})
          if resp["src"] == sa and ans is None:
            ans = resp
          else:
            others.append(resp)
      if ans is not None:
        break
      time.sleep(0.002)
    if ans is None:
      return {"payload": None, "others": others}
    return {"payload": ans["data"], "src": ans["src"], "others": others}

  def sweep(self, sas: list[int]) -> dict[int, dict]:
    out = {}
    for sa in sas:
      r = self.request(sa, b"\x21\x14\x01")
      dat = r["payload"]
      entry = {"sa": sa, "state": "silent", "ident": None, "nrc": None}
      if dat is not None:
        if dat[0] == 0x61 and len(dat) >= 2 and dat[1] == 0x14:
          entry["state"] = "alive"
          entry["ident"] = dat[2:].split(b"\x00")[0].decode("ascii", "replace").strip()
        elif dat[0] == 0x7F:
          entry["state"] = "partial"
          entry["nrc"] = f"0x{dat[2]:02X}" if len(dat) > 2 else "?"
        else:
          entry["state"] = "odd"
          entry["raw"] = dat.hex()
      if r["others"]:
        entry["others"] = [f"0x{o['src']:02X}:{o['data'].hex()}" for o in r["others"]]
      out[sa] = entry
      mon = {"alive": "alive", "partial": "alive", "silent": "silent"}.get(entry["state"], entry["state"])
      ident = f" {entry['ident']}" if entry["ident"] else (f" nrc={entry['nrc']}" if entry["nrc"] else "")
      print(f"  0x{sa:02X}  {mon:6s}{ident}" + (f"  others={entry['others']}" if "others" in entry else ""), flush=True)
      time.sleep(0.03)
      # skip the rest of the window if we already have the answer quickly
      del dat
    return out

  def negotiate(self, sas: list[int]) -> dict[int, dict]:
    out = {}
    for sa in sas:
      entry = {"sa": sa, "service": None, "dtcs": [], "truncated": False, "negatives": []}
      found = False
      for payload, want in ((b"\x18\xFF\x00", 0x58), (b"\x17\xFF\x00", 0x57), (b"\x13", 0x53)):
        r = self.request(sa, payload)
        dat = r["payload"]
        if dat is None:
          continue
        if dat[0] == 0x7F:
          nrc = dat[2] if len(dat) > 2 else 0
          entry["negatives"].append(f"svc=0x{payload[0]:02X}:nrc=0x{nrc:02X}")
          if nrc == 0x11:
            continue  # service not supported -> try the next one
          break
        if dat[0] == want:
          entry["service"] = f"0x{payload[0]:02X}"
          n = dat[1] if len(dat) > 1 else 0
          body = dat[2:]
          if want == 0x58:
            need = n * 3
            if need > len(body):
              entry["truncated"] = True
              entry["raw"] = dat.hex()
              entry["claimed_count"] = n
            else:
              for i in range(n):
                hi, lo, st = body[i * 3:i * 3 + 3]
                entry["dtcs"].append({"raw": f"0x{hi:02X}{lo:02X}", "status": f"0x{st:02X}"})
          else:
            entry["raw"] = dat.hex()
          found = True
          break
      if not found and entry["service"] is None:
        entry["notes"] = "no DTC service answered"
      out[sa] = entry
      print(f"  0x{sa:02X}  dtc_service={entry['service']} n={len(entry['dtcs'])}"
            + (" TRUNCATED" if entry["truncated"] else "")
            + (f" neg={entry['negatives']}" if entry["negatives"] else ""), flush=True)
      time.sleep(0.03)
    return out

  def capture_window(self, sa: int, seconds: float = WINDOW_RESULT_S) -> list[dict]:
    """Listen for anything addressed to us; used to settle multi-frame replies."""
    frames = []
    self.p.can_clear(self.bus)
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
      for addr, dat, src in self.p.can_recv():
        if src != self.bus:
          continue
        rec = {"addr": f"0x{addr:08X}", "src": addr & 0xFF, "data": bytes(dat).hex()}
        self.log({"ev": "capture", "for": f"0x{sa:02X}", **rec})
        frames.append(rec)
      time.sleep(0.002)
    return frames

  def identity_lids(self, sas: list[int]) -> dict[int, dict]:
    out = {}
    for sa in sas:
      got = {}
      for lid in (0x10, 0xF0):
        r = self.request(sa, bytes((0x21, lid, 0x01)))
        dat = r["payload"]
        if dat is not None:
          got[f"lid_0x{lid:02X}"] = dat.hex()
      out[sa] = got
      if got:
        print(f"  0x{sa:02X}  lids={got}", flush=True)
      time.sleep(0.03)
    return out


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--wide", action="store_true", help="sweep 0x10..0xAE")
  ap.add_argument("--sas", help="comma separated hex list instead of a sweep, e.g. 18,30,50,51,54,72,a2")
  ap.add_argument("--include-immo", action="store_true", help="include 0x96 in a wide sweep")
  ap.add_argument("--bus", type=int, default=None, help="force bus instead of autodetect")
  ap.add_argument("--speed", type=int, default=None, help="force bus speed in kbps instead of autodetect")
  ap.add_argument("--window", type=float, default=TIMEOUT_S)
  ap.add_argument("--no-dtc", action="store_true")
  ap.add_argument("--no-lids", action="store_true")
  ap.add_argument("--out", default=OUT_DIR)
  args = ap.parse_args()

  running = pandad_running()
  if running:
    print("REFUSING: pandad is running (stop openpilot first):")
    for line in running:
      print("  " + line)
    return 2

  os.makedirs(args.out, exist_ok=True)
  ts = time.strftime("%Y%m%d-%H%M%S")
  log_path = os.path.join(args.out, f"run-{ts}.jsonl")
  logf = open(log_path, "w", buffering=1)

  if args.sas:
    sas = [int(x, 16) for x in args.sas.split(",") if x.strip()]
  elif args.wide:
    sas = [sa for sa in range(0x10, 0xAF) if sa != OUR_SA and (args.include_immo or sa != 0x96)]
  else:
    sas = [0x18, 0x30, 0x50, 0x51, 0x54, 0x72, 0xA2, 0x9F, 0xA7]

  p = Panda(cli=False, can_speed_kbps=500)
  prev_mode = None
  try:
    print(f"panda: version={p.get_version()} serial={p.get_serial()}")
    prev_mode = p.health()["safety_mode"]
    print(f"safety mode before: {prev_mode}")

    p.set_safety_mode(SAFETY_HONDA_BODY, 0)
    time.sleep(0.05)
    now = p.health()["safety_mode"]
    if now != SAFETY_HONDA_BODY:
      print(f"ABORT: firmware did not accept SAFETY_HONDA_BODY (100), reads back {now}.")
      print("       This looks like a RELEASE panda firmware (mode 100 is ALLOW_DEBUG only).")
      return 3
    print("safety mode set to 100 (unrestricted TX)")

    pr = Probe(p, args.bus, args.window, logf)
    if args.bus is not None:
      bus, speed = args.bus, args.speed if args.speed is not None else 500
      if args.speed is not None:
        for b in (0, 1, 2):
          p.set_can_speed_kbps(b, args.speed)
    else:
      det = pr.detect_bus(speeds=(args.speed,) if args.speed else (500, 125))
      if det is None:
        print("ABORT: no body-id frames seen on any bus (asleep / not tapped).")
        return 4
      bus, speed = det
    pr.bus = bus
    print(f"using bus {bus} at {speed} kbps")

    print(f"identity sweep: {len(sas)} SAs")
    sweep = pr.sweep(sas)
    responders = [sa for sa, e in sweep.items() if e["state"] in ("alive", "partial", "odd")]
    print(f"responders: {[f'0x{s:02X}' for s in responders]}")

    lids = {}
    if responders and not args.no_lids:
      print("identity lids (21 10 / 21 F0):")
      lids = pr.identity_lids(responders)

    dtc = {}
    captures = {}
    if responders and not args.no_dtc:
      print("DTC negotiation:")
      dtc = pr.negotiate(responders)
      for sa, e in dtc.items():
        if e.get("truncated"):
          print(f"capturing 1.5 s for truncated reply from 0x{sa:02X}...")
          captures[sa] = pr.capture_window(sa)

    summary = {
      "ts": ts, "panda_version": p.get_version(), "bus": bus, "speed_kbps": speed, "sweep": sweep,
      "lids": lids, "dtc": dtc, "captures": captures,
    }
    summary_path = os.path.join(args.out, f"run-{ts}.json")
    with open(summary_path, "w") as f:
      json.dump(summary, f, indent=2, default=str)
    print(f"\nlog:     {log_path}\nsummary: {summary_path}")
    return 0
  finally:
    try:
      p.set_safety_mode(SAFETY_NO_OUTPUT, 0)
      print(f"safety mode restored: {p.health()['safety_mode']} (was {prev_mode})")
    finally:
      p.close()
      logf.close()


if __name__ == "__main__":
  raise SystemExit(main())

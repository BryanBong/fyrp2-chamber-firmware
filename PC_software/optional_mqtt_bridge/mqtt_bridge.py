"""Publish the running chamber session to MQTT for the dashboard (runs beside run_logger.py).

Reads only the logger's files in the newest runs/<folder>/ (mega_raw.txt, uno_raw.txt,
sequencer_log.txt, session.json) and publishes to two free public brokers (no login) over
secure WebSockets. It never opens a serial port. The dashboard (dashboard/, deployed on
Vercel) is the subscriber. No AI service is involved anywhere.

Operator buttons: the bridge subscribes to one topic, cmd, for four flags the student sets
on the dashboard: sensors_on, sensors_off, present (at the lab) and away. Each must be
signed with the student's passphrase (HMAC-SHA256 with a PBKDF2 key; the passphrase is in
optional_mqtt_bridge/operator_pass.txt on this laptop and never in the page). Valid flags are appended to
runs/operator_log.txt (and the run's operator_inputs.txt) for the sequencer, and answered on
ack. Nothing from the brokers is ever written to send_to_*.txt: they cannot reach the boards.

Topics, under the root in bridge_config.json (payloads are JSON with "v": 1):
    live              every Uno row (~1 Hz; Mega rows while the Uno is silent)
    status            retained, every 10 s: session, condition, settle gate, failsafe, alarms
    events            retained, on change: the last 60 events
    history/climate   retained, every 60 s: last 12 h of 60 s means (Temp, RH, setpoints)
    history/sensors   retained, every 60 s: last 12 h of 60 s means (MOS1-4, heater V)
    ramp/last         retained, after each ramp: its rows
    bridge            retained: online, or offline (last will) when the laptop drops
    ack               the answer to each operator flag (subscribed: cmd)

Usage:
    python optional_mqtt_bridge\\mqtt_bridge.py                       # follow the newest folder in runs/
    python optional_mqtt_bridge\\mqtt_bridge.py --run runs\\<folder>   # one fixed folder
    python optional_mqtt_bridge\\mqtt_bridge.py --run <folder> --once  # parse it, print the status, exit
    python optional_mqtt_bridge\\mqtt_bridge.py --dry-run              # parse and log sizes, publish nothing
    python optional_mqtt_bridge\\mqtt_bridge.py --clear                # remove the retained messages (after a test)
Start it in its own window:  start "mqtt bridge" cmd /k python optional_mqtt_bridge\\mqtt_bridge.py
"""

from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import math
import queue
import re
import secrets
import ssl
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Path(__file__).with_name("bridge_config.json")
V = 1                                  # payload version, checked by the dashboard

HISTORY_S = 12 * 3600
BUCKET_S = 60
STATUS_EVERY_S = 10
HISTORY_EVERY_S = 60
SILENT_S = 60
WARMUP_S = 2400
GATE_MAX_S = 900
FS_WINDOW_S = 600
FS_AUTO_MAX = 3
REF_CELL = {"T": (23.5, 26.5), "RH": (52.0, 68.0)}
MEGA_COLUMNS = {
    3: "t_sec,Temp,RH",
    14: "t_sec,sample,Temp,RH,DewPt,heater_duty,heater_on,hum_duty,hum_mode,hum_power,phase,cond,T_set,RH_set",
    15: "t_sec,sample,Temp,RH,DewPt,heater_duty,heater_on,hum_duty,hum_mode,hum_power,phase,cond,cycle,T_set,RH_set",
}
ALARM_WORDS = ("# ALERT", "# ABORT", "# FAILSAFE", "# FS_PAUSE", "# SAFE_HOLD", "# ERR",
               "# RAMP_ABORT", "# HEATER_LIMIT", "# HEATER_OVER", "WATCHDOG", "over_temperature")
WARN_WORDS = ("OFF_TARGET", "# GATE timeout", "# SKIP", "# WARN", "# MIST_HOLD_EXPIRED",
              "VSET_REJECTED", "NOT reached", "port lost", "outside", "silent", "!!")
RETAINED = ("status", "events", "history/climate", "history/sensors", "ramp/last", "bridge")
PASS_FILE = Path(__file__).with_name("operator_pass.txt")
OP_CMDS = ("sensors_on", "sensors_off", "present", "away")
PBKDF2_ITER = 200_000                  # must match the dashboard
CMD_SKEW_S = 120
DEBUG_PREFIXES = ("# STATUS", "# VSTATUS", "# UPTIME", "# VCC", "# HUM t=", "# GATE_STATE",
                  "# COLUMNS", "# hum_mode", "# cond ", "# STEP", "# HCAL V=", "# VSET", "# LEVEL",
                  "# KIND", "# RAMPS", "# RAMP_CLEAN")


def dew_point(t: float, rh: float) -> float:
    g = math.log(max(rh, 0.1) / 100.0) + 17.62 * t / (243.12 + t)
    return 243.12 * g / (17.62 - g)


def kv(text: str) -> dict[str, str]:
    return dict(re.findall(r"(\w+)=([^\s|]+)", text))


def num(x, default=None):
    try:
        f = float(x)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def rnd(x, n):
    return None if x is None else round(x, n)


def load_config(path: Path) -> dict:
    if not path.exists():
        cfg = {"topic_root": f"fyrp-{secrets.token_hex(8)}/rig1",
               "brokers": [{"name": "EMQX", "host": "broker.emqx.io", "port": 8084, "path": "/mqtt"},
                           {"name": "HiveMQ", "host": "broker.hivemq.com", "port": 8884, "path": "/mqtt"}]}
        path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
        print(f"wrote a new {path.name} (topic root {cfg['topic_root']}); the dashboard's "
              "config.js must use the same root")
    return json.loads(path.read_text(encoding="utf-8"))


# ------------------------------------------------------------------ files
class Tail:
    """Follow a growing text file line by line, from its start."""

    def __init__(self, path: Path):
        self.path, self.f, self.buf = path, None, ""

    def lines(self) -> list[str]:
        if self.f is None:
            if not self.path.exists():
                return []
            self.f = open(self.path, encoding="utf-8", errors="replace", newline="")
        chunk = self.f.read()
        if not chunk:
            return []
        self.buf += chunk
        if "\n" not in self.buf:
            return []
        *done, self.buf = self.buf.split("\n")
        return [d.rstrip("\r") for d in done]


def raw_parts(line: str):
    """pc_time,pc_epoch,<line> -> (epoch, line)"""
    p = line.split(",", 2)
    if len(p) < 3:
        return None
    t = num(p[1])
    return None if t is None else (t, p[2])


def seq_parts(line: str):
    """<ISO time> <text> -> (epoch, text)"""
    head, _, text = line.partition(" ")
    try:
        return datetime.fromisoformat(head).timestamp(), text
    except ValueError:
        return None


# ------------------------------------------------------------------ the session state
class Session:
    def __init__(self, run: Path):
        self.run = run
        self.columns: list[str] | None = None
        self.mega: dict = {}
        self.t_mega = None
        self.uno: dict = {}
        self.t_uno = None
        self.heater_set = None
        self.pots = None
        self.vcc = None
        self.uptime = None
        self.session_json: dict = {}
        self.session_mtime = None
        self.config = {"session": None, "list": [], "ref_first": False, "text": None}
        self.room_dp: list[float] = []
        self.cond = None
        self.phase = None
        self.settle_t = None
        # Uno ramp tracking
        self.mode = "hold"
        self.ramp_id = None
        self.ramp_row = None
        self.ramp_step = None
        self.ramp_rows: list = []
        self.ramp_dRH = None
        self.ramp_last = None
        self.mist_hold = False
        self.rh_ramp = None
        # sequencer
        self.seq_state = None
        self.gate = {"state": None, "cond": None, "since": None, "waiting_for": [], "failed": None}
        self.kind = None
        self.ramps = {}
        self.sweep = None
        self.power_up = None
        # failsafe and stops
        self.fs = {"state": "idle", "since": None, "auto_used": 0}
        self.stopped = None
        self.safe_hold = False
        self.heater_limit_t = None
        self.zero = {"sumT": 0.0, "sumRH": 0.0, "n": 0}
        self.events = deque(maxlen=60)
        self.events_dirty = False
        self.buckets: deque = deque()
        self.done = False

    # ---------------- events
    def add_event(self, t, board, text, live=True):
        if text.startswith(DEBUG_PREFIXES):
            return
        level = "info"
        if any(w in text for w in ALARM_WORDS):
            level = "alarm"
        elif any(w in text for w in WARN_WORDS):
            level = "warn"
        x = text[2:202] if text.startswith("# ") else text[:200]
        last = self.events[-1] if self.events else None
        if last and last["b"] == board and last["x"][:30] == x[:30] and t - last["t"] < 300:
            last.update(t=round(t, 1), x=x, n=last.get("n", 1) + 1)   # repeated line (ALERT every minute)
        else:
            self.events.append({"t": round(t, 1), "b": board, "l": level, "x": x})
        self.events_dirty = True

    # ---------------- history
    def bucket(self, t):
        b = int(t // BUCKET_S) * BUCKET_S
        if not self.buckets or self.buckets[-1]["t"] < b:
            self.buckets.append({"t": b, "n": {}, "s": {}, "last": {}, "settle": 0})
            while self.buckets and self.buckets[0]["t"] < b - HISTORY_S:
                self.buckets.popleft()
        return self.buckets[-1] if self.buckets[-1]["t"] == b else None

    def add_point(self, t, values: dict, last: dict, settle: bool):
        bk = self.bucket(t)
        if bk is None:
            return
        for k, v in values.items():
            if v is not None:
                bk["s"][k] = bk["s"].get(k, 0.0) + v
                bk["n"][k] = bk["n"].get(k, 0) + 1
        bk["last"].update({k: v for k, v in last.items() if v is not None})
        if settle:
            bk["settle"] = 1

    def settling(self):
        if self.gate["state"] == "waiting":
            return True
        return self.gate["state"] is None and self.phase == 0

    # ---------------- Mega
    def on_mega(self, t, line):
        if line.startswith("#"):
            self.on_mega_event(t, line)
            return
        fields = line.split(",")
        if len(fields) == 3 and fields[1] == "" and fields[2] == "":
            return
        if self.columns and len(self.columns) == len(fields):
            names = self.columns
        elif len(fields) in MEGA_COLUMNS:
            names = MEGA_COLUMNS[len(fields)].split(",")
        else:
            return
        try:
            rec = dict(zip(names, (float(f) for f in fields)))
        except ValueError:
            return
        self.mega, self.t_mega = rec, t
        if "phase" in rec:
            self.phase = int(rec["phase"])
        if "cond" in rec:
            self.cond = int(rec["cond"])
        if "DewPt" in rec and len(self.room_dp) < 60:
            self.room_dp.append(rec["DewPt"])
        ref_now = (self.cond == 0 and self.config["ref_first"]) or (
            rec.get("T_set") == 25.0 and rec.get("RH_set") == 60.0)
        if ref_now and self.phase == 1 and not self.settling():
            self.zero["sumT"] += rec.get("Temp", 0.0)
            self.zero["sumRH"] += rec.get("RH", 0.0)
            self.zero["n"] += 1
        self.add_point(t, {"Temp": rec.get("Temp"), "RH": rec.get("RH")},
                       {"T_set": rec.get("T_set"), "RH_set": rec.get("RH_set")}, self.settling())

    def on_mega_event(self, t, line):
        if line.startswith("# COLUMNS"):
            self.columns = line.split(None, 2)[2].strip().split(",")
            return
        if line.startswith("# CONFIG"):
            k = kv(line)
            self.config["session"] = k.get("session", self.config["session"])
            self.config["ref_first"] = k.get("ref_first", "0") == "1"
            self.config["list"] = [c for c in k.get("list", "").split(",") if c]
            self.config["text"] = line[2:200]
            # a CONFIG line means the Mega (re)started: any pause or stop before it is over
            self.fs.update(state="idle", since=t)
            self.stopped, self.safe_hold, self.done = None, False, False
        elif line.startswith("# SETTLE"):
            self.settle_t = t
            if self.gate["state"] is None or self.gate.get("derived"):
                self.gate = {"state": "waiting", "cond": None, "since": t, "waiting_for": [],
                             "failed": None, "derived": True}
        elif line.startswith("# REC ") and self.gate.get("derived"):
            # no sequencer gate markers (old runs): the Mega's own REC ends the settling
            self.gate.update(state="timeout" if "OFF_TARGET" in line else "passed")
        elif line.startswith("# FAILSAFE"):
            if self.fs["state"] != "heating":
                self.fs.update(state="heating", since=t)
        elif line.startswith("# FS_PAUSE"):
            self.fs.update(state="paused", since=t)
        elif line.startswith("# FS_AUTO_RESUME"):
            m = re.search(r"n=(\d+)", line)
            self.fs.update(state="idle", since=t,
                           auto_used=int(m.group(1)) if m else self.fs["auto_used"] + 1)
        elif line.startswith("# FS_RESUME"):
            self.fs.update(state="idle", since=t)
        elif line.startswith("# ALERT") and "STOPPED" in line:
            self.stopped = {"t": t, "x": line[2:160]}
        elif line.startswith("# ABORT"):
            self.stopped = {"t": t, "x": line[2:160]}
        elif line.startswith("# RESUME"):
            self.stopped = None
        elif line.startswith("# SAFE_HOLD"):
            self.safe_hold = True
        elif line.startswith("# MIST_HOLD"):
            self.mist_hold = " on" in line and "EXPIRED" not in line
        elif line.startswith("# RH_RAMP"):
            k = kv(line)
            if "start" in line:
                self.rh_ramp = {"dRH": num(k.get("dRH")), "from": num(k.get("from")), "t": t}
            else:
                self.rh_ramp = None
        elif line.startswith("# DONE") or line.startswith("# END"):
            self.done = True
        self.add_event(t, "mega", line)

    # ---------------- Uno
    def on_uno(self, t, line):
        if line.startswith("#"):
            self.on_uno_event(t, line)
            return
        if "Heater Voltage:" not in line:
            return
        head, _, heater = line.partition("Heater Voltage:")
        fields = [f for f in head.split(",") if f.strip()]
        if len(fields) != 5:
            return
        try:
            vals = [float(f) for f in fields]
            hv = float(heater)
        except ValueError:
            return
        self.uno = {"MOS1": vals[1], "MOS2": vals[2], "MOS3": vals[3], "MOS4": vals[4], "hV": hv}
        self.t_uno = t
        if self.mode == "clean":
            self.ramp_row = 0
        elif self.mode == "ramp":
            self.ramp_row = (self.ramp_row or 0) + 1
        if self.mode in ("clean", "ramp"):
            self.ramp_rows.append([self.ramp_row, round(t, 1), hv, self.heater_set, *vals[1:5],
                                   self.mega.get("RH"), self.mega.get("Temp")])
        if self.sweep and self.sweep.get("counting"):
            self.sweep["rows"] += 1
        self.add_point(t, {"MOS1": vals[1], "MOS2": vals[2], "MOS3": vals[3], "MOS4": vals[4], "hV": hv},
                       {"hVs": self.heater_set}, self.settling())

    def on_uno_event(self, t, line):
        k = kv(line)
        if line.startswith("# BOOT"):
            if "pots" in k:
                self.pots = k["pots"]
            self.mode = "hold"
        elif line.startswith("# POTS FIXED"):
            m = re.findall(r"(\d{4})=(\d+)", line)
            self.pots = "/".join(v for _, v in m)
        elif line.startswith("# VSET "):
            self.heater_set = num(line.split()[2], self.heater_set)
            if self.mode == "hcal":
                pass
        elif line.startswith("# VSTATUS"):
            self.heater_set = num(k.get("set"), self.heater_set)
        elif line.startswith("# VCC"):
            self.vcc = num(k.get("mV"))
        elif line.startswith("# UPTIME"):
            self.uptime = num(k.get("s"))
        elif line.startswith("# HCAL") and not line.startswith("# HCAL_TOPCHECK"):
            self.mode = "hcal"
        elif line.startswith("# HCAL_TOPCHECK"):
            self.mode = "hcal"
        elif line.startswith("# RAMP_START"):
            self.ramp_id, self.ramp_rows, self.ramp_row, self.ramp_step = k.get("id"), [], None, None
            self.ramp_dRH = None
            self.mode = "clean"
        elif line.startswith("# RAMP_CLEAN"):
            self.mode = "clean"
        elif line.startswith("# STEP"):
            self.mode = "ramp"
            self.ramp_step = int(num(k.get("k"), 0))
            self.heater_set = num(k.get("V"), self.heater_set)
            if self.ramp_step == 0:
                self.ramp_row = 0
        elif line.startswith("# RAMP_END"):
            if self.rh_ramp:
                self.ramp_dRH = self.rh_ramp.get("dRH")
            self.ramp_last = {"id": self.ramp_id, "t": round(t, 1), "cond": self.cond,
                              "dRH": self.ramp_dRH, "rows": self.ramp_rows}
            self.mode, self.ramp_row, self.ramp_step = "rest", None, None
        elif line.startswith("# RAMP_ABORT"):
            self.mode, self.ramp_row, self.ramp_step, self.ramp_rows = "rest", None, None, []
        elif line.startswith("# HEATER_LIMIT"):
            self.heater_limit_t = t
        self.add_event(t, "uno", line)

    # ---------------- sequencer
    def on_seq(self, t, text):
        if not text.startswith("# "):
            self.seq_state = text[:160]
            self.add_event(t, "seq", text)
            return
        k = kv(text)
        if text.startswith("# SESSION"):
            self.power_up = num(k.get("power_up_epoch"), self.power_up)
        elif text.startswith("# POWER_ON"):
            self.power_up = self.power_up or t
        elif text.startswith("# GATE start"):
            self.gate = {"state": "waiting", "cond": k.get("cond"), "since": t, "waiting_for": [], "failed": None}
        elif text.startswith("# GATE pass"):
            self.gate.update(state="passed", cond=k.get("cond"), waiting_for=[])
        elif text.startswith("# GATE timeout"):
            self.gate.update(state="timeout", cond=k.get("cond"), failed=k.get("failed"), waiting_for=[])
        elif text.startswith("# GATE_STATE"):
            self.gate["waiting_for"] = [n for n in ("T", "RH", "MOS") if k.get(n) == "wait"]
        elif text.startswith("# KIND"):
            self.kind = text.split()[2] if len(text.split()) > 2 else None
        elif text.startswith("# RAMPS"):
            self.ramps = {"cond": k.get("cond"), "done": int(num(k.get("done"), 0)),
                          "total": int(num(k.get("total"), 0))}
        elif text.startswith("# SWEEP start"):
            self.sweep = {"cond": k.get("cond"), "level": None, "i": 0, "rows": 0, "of": 1000, "counting": False}
        elif text.startswith("# LEVEL") and self.sweep is not None:
            m = re.search(r"n=(\d+)/(\d+)", text)
            self.sweep.update(level=num(k.get("V")), i=int(m.group(1)) if m else self.sweep["i"] + 1,
                              rows=0, of=int(num(k.get("rows"), 1000)), counting=True)
        elif text.startswith("# SWEEP end"):
            self.sweep = None
        elif text.startswith("# STATE"):
            self.seq_state = text[8:168]
        self.add_event(t, "seq", text)

    def read_session_json(self):
        p = self.run / "session.json"
        try:
            mt = p.stat().st_mtime
        except OSError:
            return
        if mt != self.session_mtime:
            self.session_mtime = mt
            try:
                self.session_json = json.loads(p.read_text(encoding="utf-8"))
                self.power_up = num(self.session_json.get("power_up_epoch"), self.power_up)
            except (OSError, ValueError):
                pass

    # ---------------- payloads
    def live(self, t):
        u, m = self.uno, self.mega
        return {"v": V, "t": round(t, 2),
                "u": None if self.t_uno is None else {
                    "t": round(self.t_uno, 2), "m1": u.get("MOS1"), "m2": u.get("MOS2"),
                    "m3": u.get("MOS3"), "m4": u.get("MOS4"), "hv": u.get("hV"), "hs": self.heater_set,
                    "mode": self.mode, "ramp": self.ramp_id if self.mode in ("clean", "ramp") else None,
                    "row": self.ramp_row, "k": self.ramp_step},
                "m": None if self.t_mega is None else {
                    "t": round(self.t_mega, 2), "T": m.get("Temp"), "RH": m.get("RH"), "dp": m.get("DewPt"),
                    "Ts": m.get("T_set"), "RHs": m.get("RH_set"), "hd": m.get("heater_duty"),
                    "hp": m.get("hum_power"), "ph": self.phase, "c": self.cond},
                "settle": self.settling()}

    def conditions(self):
        out = []
        room = sorted(self.room_dp)[len(self.room_dp) // 2] if self.room_dp else None
        items = (["25/60"] if self.config["ref_first"] else []) + self.config["list"]
        first = 0 if self.config["ref_first"] else 1
        for i, c in enumerate(items, start=first):
            T, _, R = c.partition("/")
            T = num(T)
            free = R.strip().lower() in ("free", "-1", "") or (num(R) is not None and num(R) < 0)
            RH = None if free else num(R)
            dp = None if (T is None or RH is None) else round(dew_point(T, RH), 1)
            reach = None if (dp is None or room is None) else dp >= room - 0.5
            state = None if self.cond is None else ("done" if i < self.cond else "now" if i == self.cond else "next")
            out.append({"i": i, "T": T, "RH": RH, "free": free, "dp": dp, "reach": reach, "state": state})
        return out

    def alarms(self, now):
        a = []
        if self.fs["state"] == "heating":
            a.append({"k": "fs_heat", "l": "alarm", "x": "Humidity failsafe: heating the chamber to dry it"})
        elif self.fs["state"] == "paused":
            left = FS_WINDOW_S - (now - (self.fs["since"] or now))
            if self.fs["auto_used"] < FS_AUTO_MAX and left > 0:
                a.append({"k": "fs_pause", "l": "alarm", "needs": False, "left": round(left),
                          "x": f"Failsafe paused: resumes by itself if RH drops ({left / 60:.0f} min left, "
                               f"{self.fs['auto_used']}/{FS_AUTO_MAX} auto resumes used)"})
            else:
                a.append({"k": "fs_pause", "l": "alarm", "needs": True,
                          "x": "Failsafe paused: needs you at the laptop. Check the chamber before sending r"})
        if self.stopped:
            a.append({"k": "stopped", "l": "alarm", "needs": "over_temperature" in self.stopped["x"],
                      "x": self.stopped["x"]})
        if self.safe_hold:
            a.append({"k": "safe_hold", "l": "alarm", "needs": True, "x": "Safe hold: heater off, humidifier cut"})
        for board, tl in (("Mega", self.t_mega), ("Uno", self.t_uno)):
            if tl is not None and now - tl > SILENT_S and not self.done:
                a.append({"k": f"silent_{board}", "l": "alarm", "x": f"{board} silent for {(now - tl) / 60:.0f} min"})
        if self.heater_limit_t and now - self.heater_limit_t < 600:
            a.append({"k": "heater_limit", "l": "warn", "x": "Sensor heater could not reach its target (HEATER_LIMIT)"})
        if self.gate["state"] == "timeout":
            a.append({"k": "gate_timeout", "l": "warn",
                      "x": f"Condition did not settle in 15 min; recording anyway ({self.gate.get('failed') or 'see events'})"})
        return a

    def status(self, now):
        zero = None
        if self.zero["n"]:
            T, RH = self.zero["sumT"] / self.zero["n"], self.zero["sumRH"] / self.zero["n"]
            inside = REF_CELL["T"][0] <= T <= REF_CELL["T"][1] and REF_CELL["RH"][0] <= RH <= REF_CELL["RH"][1]
            zero = {"T": round(T, 2), "RH": round(RH, 1), "n": self.zero["n"],
                    "ok": inside and self.zero["n"] >= 10}
        gate = dict(self.gate)
        gate.pop("derived", None)
        if gate.get("since") and gate["state"] == "waiting":
            gate["waited"] = round(now - gate["since"])
            gate["max"] = GATE_MAX_S
        sweep = None if not self.sweep else {k: self.sweep[k] for k in ("cond", "level", "i", "rows", "of")}
        pu = self.power_up
        return {"v": V, "t": round(now, 1), "run": self.run.name,
                "session": self.config["session"] or self.session_json.get("session"),
                "power_up": pu, "t_power": None if pu is None else round(now - pu),
                "warmup_left": None if pu is None else max(0, round(WARMUP_S - (now - pu))),
                "pots": self.pots, "vcc": self.vcc, "cond": self.cond, "phase": self.phase,
                "conds": self.conditions(),
                "room_dp": None if not self.room_dp else round(sorted(self.room_dp)[len(self.room_dp) // 2], 1),
                "gate": gate, "kind": self.kind, "seq": self.seq_state, "ramps": self.ramps,
                "sweep": sweep, "fs": dict(self.fs), "mist_hold": self.mist_hold, "rh_ramp": self.rh_ramp,
                "age_mega": None if self.t_mega is None else round(now - self.t_mega, 1),
                "age_uno": None if self.t_uno is None else round(now - self.t_uno, 1),
                "alarms": self.alarms(now), "zero": zero, "done": self.done}

    def history(self):
        cols_c = {"Temp": 2, "RH": 1}
        cols_s = {"MOS1": 4, "MOS2": 4, "MOS3": 4, "MOS4": 4, "hV": 3}
        bks = list(self.buckets)
        t0 = bks[0]["t"] if bks else 0

        def col(name, nd):
            return [rnd(b["s"][name] / b["n"][name], nd) if b["n"].get(name) else None for b in bks]

        base = {"v": V, "t0": t0, "dt": BUCKET_S, "t": [(b["t"] - t0) // BUCKET_S for b in bks]}
        climate = dict(base, **{k: col(k, nd) for k, nd in cols_c.items()},
                       Ts=[b["last"].get("T_set") for b in bks], RHs=[b["last"].get("RH_set") for b in bks],
                       settle=[b["settle"] for b in bks])
        sensors = dict(base, **{k: col(k, nd) for k, nd in cols_s.items()},
                       hVs=[b["last"].get("hVs") for b in bks])
        return climate, sensors

    def ramp_payload(self):
        r = self.ramp_last
        cols = ["row", "t", "hv", "hs", "m1", "m2", "m3", "m4", "RH", "T"]
        return {"v": V, "t": r["t"], "id": r["id"], "cond": r["cond"], "dRH": r["dRH"],
                "cols": cols, "rows": r["rows"]}


# ------------------------------------------------------------------ operator buttons
class Operator:
    """Signed flags from the dashboard's buttons. They are only recorded, for the sequencer."""

    def __init__(self, runs: Path, root: str, pass_file: Path):
        self.log = runs / "operator_log.txt"
        self.key = None
        if pass_file.exists():
            phrase = pass_file.read_text(encoding="utf-8").strip()
            if phrase:
                self.key = hashlib.pbkdf2_hmac("sha256", phrase.encode("utf-8"), root.encode("utf-8"),
                                               PBKDF2_ITER, dklen=32)
        self.seen: deque = deque(maxlen=500)
        self.last_reject = 0.0
        self.state = {"present": None, "present_t": None, "sensors": None, "sensors_t": None}
        if self.log.exists():
            for line in self.log.read_text(encoding="utf-8", errors="replace").splitlines():
                p = line.split()
                if len(p) >= 3 and p[2] in OP_CMDS and num(p[1]) is not None:
                    self.apply(num(p[1]), p[2])

    def apply(self, t, cmd):
        if cmd in ("sensors_on", "sensors_off"):
            self.state.update(sensors="on" if cmd == "sensors_on" else "off", sensors_t=t)
        else:
            self.state.update(present=cmd == "present", present_t=t)

    def public(self):
        return dict(self.state, pass_set=self.key is not None)

    def handle(self, raw: bytes, run: Path | None):
        """Check one cmd message; return the ack to publish, or None (duplicate or noise)."""
        try:
            m = json.loads(raw.decode("utf-8"))
            cid, t, cmd, sig = str(m["id"]), int(m["t"]), str(m["cmd"]), str(m["sig"])
        except (ValueError, KeyError, TypeError, UnicodeDecodeError):
            return None
        if m.get("v") != V or not re.fullmatch(r"[0-9a-f]{8,32}", cid) or cmd not in OP_CMDS or cid in self.seen:
            return None
        self.seen.append(cid)                        # the same message arrives from both brokers
        now = time.time()

        def reject(reason):
            if now - self.last_reject < 5:
                return None
            self.last_reject = now
            print(f"{datetime.now():%H:%M:%S} operator flag {cmd} rejected: {reason}", flush=True)
            return {"v": V, "id": cid, "t": round(now), "ok": False, "reason": reason}

        if self.key is None:
            return reject("no passphrase set on the lab laptop (optional_mqtt_bridge/operator_pass.txt)")
        if abs(now - t) > CMD_SKEW_S:
            return reject("clock difference over 2 min")
        good = hmac.new(self.key, f"{cid}|{t}|{cmd}".encode("utf-8"), hashlib.sha256).hexdigest()
        if not hmac.compare_digest(good, sig.lower()):
            return reject("wrong passphrase")
        iso = datetime.fromtimestamp(t).isoformat(timespec="seconds")
        line = f"{iso} {t} {cmd} dashboard\n"
        self.log.parent.mkdir(parents=True, exist_ok=True)
        with open(self.log, "a", encoding="utf-8") as f:
            f.write(line)
        if run is not None:
            with open(run / "operator_inputs.txt", "a", encoding="utf-8") as f:
                f.write(line)
        self.apply(t, cmd)
        print(f"{datetime.now():%H:%M:%S} operator flag recorded: {cmd} at {iso}", flush=True)
        return {"v": V, "id": cid, "t": round(now), "ok": True, "cmd": cmd, "at": t}


# ------------------------------------------------------------------ MQTT
class Brokers:
    def __init__(self, cfg: dict, dry: bool, listen: bool = True):
        self.root, self.dry, self.clients = cfg["topic_root"].rstrip("/"), dry, []
        self.listen = listen
        self.inbox: queue.Queue = queue.Queue()
        if dry:
            return
        import paho.mqtt.client as mqtt
        offline = json.dumps({"v": V, "state": "offline"})
        for b in cfg["brokers"]:
            c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"fyrp-bridge-{secrets.token_hex(4)}",
                            transport="websockets", protocol=mqtt.MQTTv311)
            c.ws_set_options(path=b.get("path", "/mqtt"))
            c.tls_set(cert_reqs=ssl.CERT_REQUIRED)
            c.will_set(f"{self.root}/bridge", offline, qos=1, retain=True)
            c.reconnect_delay_set(min_delay=2, max_delay=60)
            c.user_data_set(b["name"])
            c.on_connect = self.on_connect
            c.on_disconnect = self.on_disconnect
            c.on_message = lambda client, name, msg: self.inbox.put(msg.payload)
            c.connect_async(b["host"], int(b["port"]), keepalive=30)
            c.loop_start()
            self.clients.append(c)

    def on_connect(self, client, name, flags, reason, props):
        ok = not reason.is_failure
        print(f"{datetime.now():%H:%M:%S} broker {name}: {'connected' if ok else f'refused ({reason})'}", flush=True)
        if ok:
            client.publish(f"{self.root}/bridge", json.dumps({"v": V, "state": "online", "t": round(time.time())}),
                           qos=1, retain=True)
            if self.listen:
                client.subscribe(f"{self.root}/cmd", qos=1)     # operator flags only (see Operator)

    def on_disconnect(self, client, name, flags, reason, props):
        print(f"{datetime.now():%H:%M:%S} broker {name}: disconnected ({reason}); retrying", flush=True)

    def publish(self, sub: str, payload: dict, qos=0, retain=False) -> int:
        data = json.dumps(payload, separators=(",", ":"))
        if len(data) > 64000:
            print(f"!! {sub}: {len(data)} bytes, over the 64 kB limit; not sent", flush=True)
            return len(data)
        for c in self.clients:
            if c.is_connected() or qos > 0:
                c.publish(f"{self.root}/{sub}", data, qos=qos, retain=retain)
        return len(data)

    def clear(self):
        """Remove every retained message under the root (e.g. after a test)."""
        deadline = time.time() + 20
        while time.time() < deadline and not all(c.is_connected() for c in self.clients):
            time.sleep(0.5)
        for c in self.clients:
            for sub in RETAINED:
                c.publish(f"{self.root}/{sub}", b"", qos=1, retain=True).wait_for_publish(5)
        for c in self.clients:
            c.disconnect()
            c.loop_stop()

    def close(self):
        for c in self.clients:
            try:
                c.publish(f"{self.root}/bridge", json.dumps({"v": V, "state": "offline", "t": round(time.time())}),
                          qos=1, retain=True).wait_for_publish(3)
            except Exception:
                pass
            c.disconnect()
            c.loop_stop()


# ------------------------------------------------------------------ main loop
def newest_run(runs: Path) -> Path | None:
    if not runs.exists():
        return None
    dirs = [p for p in runs.iterdir() if p.is_dir() and ((p / "mega_raw.txt").exists() or (p / "uno_raw.txt").exists())]
    return max(dirs, key=lambda p: p.name) if dirs else None


class Follower:
    def __init__(self, run: Path):
        self.s = Session(run)
        self.tails = {"mega": Tail(run / "mega_raw.txt"), "uno": Tail(run / "uno_raw.txt"),
                      "seq": Tail(run / "sequencer_log.txt")}

    def pump(self) -> tuple[int, bool, bool]:
        """Read every new line. Returns (lines read, any new Uno row, any new Mega row)."""
        s, n, new_u, new_m = self.s, 0, False, False
        s.read_session_json()
        streams = []
        for name in ("mega", "uno"):
            for line in self.tails[name].lines():
                p = raw_parts(line)
                if p:
                    streams.append((p[0], name, p[1]))
        for line in self.tails["seq"].lines():
            p = seq_parts(line)
            if p:
                streams.append((p[0], "seq", p[1]))
        streams.sort(key=lambda x: x[0])
        for t, name, text in streams:
            n += 1
            if name == "mega":
                before = s.t_mega
                s.on_mega(t, text)
                new_m |= s.t_mega != before
            elif name == "uno":
                before = s.t_uno
                s.on_uno(t, text)
                new_u |= s.t_uno != before
            else:
                s.on_seq(t, text)
        return n, new_u, new_m


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default=str(ROOT / "runs"), help="folder holding the run folders")
    ap.add_argument("--run", help="follow this one run folder instead of the newest")
    ap.add_argument("--config", default=str(CONFIG))
    ap.add_argument("--dry-run", action="store_true", help="parse and print payload sizes; publish nothing")
    ap.add_argument("--once", action="store_true", help="parse the run, print its status, exit")
    ap.add_argument("--clear", action="store_true", help="remove the retained messages under the root, exit")
    ap.add_argument("--pass-file", default=str(PASS_FILE), help="the operator passphrase (one line)")
    args = ap.parse_args()

    cfg = load_config(Path(args.config))
    if args.clear:
        Brokers(cfg, dry=False, listen=False).clear()
        print(f"cleared the retained messages under {cfg['topic_root']}")
        return
    pick = (lambda: Path(args.run)) if args.run else (lambda: newest_run(Path(args.runs)))

    if args.once:
        run = pick()
        if run is None:
            sys.exit("no run folder found")
        f = Follower(run)
        n, _, _ = f.pump()
        st = f.s.status(f.s.t_uno or f.s.t_mega or time.time())
        cl, se = f.s.history()
        print(json.dumps(st, indent=1)[:6000])
        print(f"\n{n} lines; history {len(cl['t'])} buckets: climate {len(json.dumps(cl, separators=(',', ':')))} B, "
              f"sensors {len(json.dumps(se, separators=(',', ':')))} B; events {len(f.s.events)}; "
              f"last ramp {None if not f.s.ramp_last else (f.s.ramp_last['id'], len(f.s.ramp_last['rows']))}")
        return

    brokers = Brokers(cfg, args.dry_run)
    operator = Operator(Path(args.runs), brokers.root, Path(args.pass_file))
    print(f"bridge started; topic root {brokers.root}; {'DRY RUN' if args.dry_run else 'publishing to ' + ', '.join(b['name'] for b in cfg['brokers'])}",
          flush=True)
    if operator.key is None:
        print(f"!! no operator passphrase in {args.pass_file}: the dashboard's buttons will be refused", flush=True)
    stop = threading.Event()
    follower, last_status, last_hist, last_events, last_check, sent = None, 0.0, 0.0, 0.0, 0.0, 0
    published_ramp = None
    try:
        while not stop.is_set():
            now = time.time()
            if follower is None or (not args.run and now - last_check > 10):
                last_check = now
                run = pick()
                if run is not None and (follower is None or run != follower.s.run):
                    print(f"{datetime.now():%H:%M:%S} following {run}", flush=True)
                    follower = Follower(run)
                    n, _, _ = follower.pump()             # catch up: history and state, no live messages
                    print(f"  caught up on {n} lines", flush=True)
                    published_ramp = follower.s.ramp_last and follower.s.ramp_last["t"]
                    last_status = last_hist = 0.0
                    follower.s.events_dirty = True
            if follower is None:
                time.sleep(2)
                continue
            s = follower.s
            while not brokers.inbox.empty():
                ack = operator.handle(brokers.inbox.get_nowait(), s.run)
                if ack:
                    brokers.publish("ack", ack, qos=1)
                    last_status = 0.0                        # show the new state at once
            n, new_u, new_m = follower.pump()
            if new_u or (new_m and (s.t_uno is None or now - s.t_uno > 2.5)):
                sent += brokers.publish("live", s.live(now))
            if s.ramp_last and s.ramp_last["t"] != published_ramp:
                published_ramp = s.ramp_last["t"]
                sent += brokers.publish("ramp/last", s.ramp_payload(), qos=1, retain=True)
            if s.events_dirty and now - last_events > 1.0:
                last_events, s.events_dirty = now, False
                sent += brokers.publish("events", {"v": V, "t": round(now, 1), "list": list(s.events)}, qos=1, retain=True)
            if now - last_status >= STATUS_EVERY_S:
                last_status = now
                st = s.status(now)
                st["operator"] = operator.public()
                sent += brokers.publish("status", st, qos=1, retain=True)
            if now - last_hist >= HISTORY_EVERY_S:
                last_hist = now
                cl, se = s.history()
                sent += brokers.publish("history/climate", cl, qos=1, retain=True)
                sent += brokers.publish("history/sensors", se, qos=1, retain=True)
                if args.dry_run:
                    print(f"{datetime.now():%H:%M:%S} {sent / 1024:.0f} kB so far; history climate "
                          f"{len(json.dumps(cl))} B sensors {len(json.dumps(se))} B", flush=True)
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        brokers.close()
        print("bridge stopped")


if __name__ == "__main__":
    main()

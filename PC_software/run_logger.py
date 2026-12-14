"""Log the chamber Mega and the MOS Uno against one PC clock, then merge the run.

One script for both stages:

  * each board is opened WITHOUT resetting it (DTR held low), so opening a port or
    reconnecting never restarts a chamber run;
  * every line from both boards is stamped with the PC time, so the two logs line up;
  * a board that drops off USB is waited for and logging carries on in the same files;
  * warnings (with a beep) for ALERT / ABORT / SAFE_HOLD / sensor errors, a board going
    quiet for a minute, the Uno in calibration mode, and the heater voltage out of band;
  * Stage 2 (STEPPED_HEATER = True): at every chamber recording ("# REC") the Uno's heater
    is stepped through HEATER_VOLTS, READINGS_PER_STEP readings each, then 'a' is sent
    to the Mega so it moves to the next condition;
  * on Ctrl+C the run is merged into merged.csv (one row per MOS reading, with the
    nearest chamber reading).

Settings are the constants below. Usage:
    python run_logger.py                          log a new run (Ctrl+C stops and merges)
    python run_logger.py --run-dir runs/<folder>  carry on in an existing run folder
    python run_logger.py --merge runs/<folder>    only merge a run folder again
    python run_logger.py --reset-mega             restart the Mega: begins a NEW chamber run

Typed in the window + Enter: n (skip condition), r (resume after a failsafe pause) and
other single letters go to the Mega; V4.3 sets the Uno heater (Stage 2 sketch only).

Files, in runs/<start time>/:
    mega_raw.txt  uno_raw.txt   every line received: pc_time,pc_epoch,<line>
    events.txt                  '#' lines from both boards and the logger's own notes
    sequencer_log.txt           heater steps (Stage 2 only)
    merged.csv                  written when the logger stops, or with --merge
Close the Arduino Serial Monitor and any terminal program first: one program per port.
"""
from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:                 # --merge works without it; logging checks in main()
    serial = list_ports = None

# ============================== USER SETTINGS ==============================
STEPPED_HEATER = False            # False: Stage 1 sketches (fixed 4.5 V heater)
                                  # True:  Stage 2 sketches (heater stepped every condition)
HEATER_VOLTS = [round(4.0 + 0.1 * i, 1) for i in range(11)]   # Stage 2 steps: 4.0 ... 5.0 V
READINGS_PER_STEP = 1000          # Stage 2: Uno readings (about 1 s each) per heater step
REACH_TIMEOUT_S = 300             # Stage 2: count anyway if a step is not reached in this time
FIXED_HEATER_V = 4.5              # Stage 1 heater voltage the warning checks against
HEATER_V_BAND = 0.05              # warn when the heater is this far off its target for a minute

MEGA_PORT = None                  # e.g. "COM5"; None = find the boards automatically
UNO_PORT = None                   # e.g. "COM6"
RUNS_FOLDER = Path(__file__).resolve().with_name("runs")
MERGE_TOLERANCE_S = 1.0           # pair a MOS reading with a chamber reading this close in time
SILENCE_S = 60                    # warn when a board sends nothing for this long
SUMMARY_S = 60                    # print a one-line summary this often
# =========================== END OF USER SETTINGS ==========================

MEGA_BAUD, UNO_BAUD = 115200, 9600
ARDUINO_VIDS = {0x2341, 0x2A03}
MEGA_PIDS = {0x0010, 0x0042, 0x0242}
UNO_PIDS = {0x0001, 0x0043, 0x0243}
HEATER_V_GRACE_S = 60
WARN_WORDS = ("ALERT", "ABORT", "SAFE_HOLD", "# ERR", "WARN", "SENSOR_RESTART",
              "WATCHDOG", "RH_RISING", "FAILSAFE", "FS_PAUSE")
SWEEP_CANCEL = ("# REC_ABORTED", "# SETTLE", "# CONFIG", "# FAILSAFE", "# ABORT",
                "# SAFE_HOLD", "# SKIP", "# ALERT STOPPED")


# ------------------------------------------------------------------ helpers
def stamp() -> tuple[float, str]:
    t = time.time()
    return t, datetime.fromtimestamp(t).isoformat(timespec="milliseconds")


def beep() -> None:
    try:
        import winsound
        winsound.MessageBeep(winsound.MB_ICONEXCLAMATION)
    except Exception:
        print("\a", end="", flush=True)


_print_lock = threading.Lock()


def say(text: str, warn: bool = False) -> None:
    with _print_lock:
        print(("!! " if warn else "   ") + text, flush=True)
    if warn:
        beep()


def is_float(text: str) -> bool:
    try:
        float(text)
        return True
    except ValueError:
        return False


def looks_like_mega(line: str) -> bool:
    return line.startswith("# ") or line.count(",") >= 12


def looks_like_uno(line: str) -> bool:
    if "Heater Voltage" in line or "POTS FIXED" in line:
        return True
    parts = line.split(",")
    return len(parts) == 4 and all(is_float(p) for p in parts)   # calibration mode


def open_quiet(device: str, baud: int, timeout: float = 1.0) -> serial.Serial:
    """Open a port without resetting the Arduino behind it."""
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = device, baud, timeout
    ser.dtr = False               # an asserted DTR is what resets an Arduino
    ser.rts = False
    ser.open()
    return ser


def sniff(device: str, baud: int, seconds: float = 3.5) -> list[str]:
    try:
        ser = open_quiet(device, baud, 0.5)
    except (serial.SerialException, OSError):
        return []
    lines, end = [], time.time() + seconds
    try:
        while time.time() < end and len(lines) < 4:
            raw = ser.readline()
            if raw:
                lines.append(raw.decode("ascii", errors="replace").strip())
    finally:
        ser.close()
    return lines


def find_boards(mega: str | None, uno: str | None) -> dict[str, str]:
    found = {k: v for k, v in (("mega", mega), ("uno", uno)) if v}
    ports = [p for p in list_ports.comports() if p.device not in found.values()]
    for p in ports:                                   # genuine boards say what they are
        if p.vid in ARDUINO_VIDS:
            if p.pid in MEGA_PIDS and "mega" not in found:
                found["mega"] = p.device
            elif p.pid in UNO_PIDS and "uno" not in found:
                found["uno"] = p.device
    for p in ports:                                   # clones look alike: listen to them
        if len(found) == 2:
            break
        if p.device in found.values():
            continue
        if "mega" not in found and any(looks_like_mega(l) for l in sniff(p.device, MEGA_BAUD)):
            found["mega"] = p.device
        elif "uno" not in found and any(looks_like_uno(l) for l in sniff(p.device, UNO_BAUD)):
            found["uno"] = p.device
    return found


# ------------------------------------------------------------------ monitor
class Monitor:
    """Echoes events, keeps the latest readings, raises warnings."""

    def __init__(self, run_dir: Path):
        self.events = open(run_dir / "events.txt", "a", encoding="utf-8", newline="\n")
        self.lock = threading.Lock()
        self.last_seen: dict[str, float] = {}
        self.silent: set[str] = set()
        self.last_status = ""
        self.last_uno = ""
        self.uno_calibrating = False
        self.heater_bad_since: float | None = None
        self.heater_warned = False
        self.heater_target = FIXED_HEATER_V          # follows "# VSET" from the Stage 2 Uno
        self.listeners = []                          # the heater sequencer, in Stage 2

    def event(self, board: str, text: str, iso: str, warn: bool = False) -> None:
        with self.lock:
            self.events.write(f"{iso},{board},{text}\n")
            self.events.flush()
        say(f"{iso[11:19]} {board}: {text}", warn)

    def line(self, board: str, line: str, t: float, iso: str) -> None:
        for listener in self.listeners:
            listener.feed(board, line)
        self.last_seen[board] = t
        if board in self.silent:
            self.silent.discard(board)
            self.event(board, "# LOGGER data flowing again", iso)
        if board == "mega":
            if line.startswith("# STATUS"):
                self.last_status = line          # summarised each minute, not echoed
            elif line.startswith("#"):
                self.event(board, line, iso, warn=any(w in line for w in WARN_WORDS))
            return
        if line.startswith("#"):
            m = re.match(r"# (?:VSET |VSTATUS set=)([\d.]+)", line)
            if m:
                target = float(m.group(1))
                if abs(target - self.heater_target) > 1e-3:
                    self.heater_target = target
                    self.heater_bad_since, self.heater_warned = None, False
            if not line.startswith("# VSTATUS"):         # once a minute: raw file only
                self.event(board, line, iso)
        elif "Heater Voltage:" in line:
            if self.uno_calibrating:
                self.uno_calibrating = False
                self.event(board, "# LOGGER Uno back in normal mode", iso)
            self.last_uno = line
            self.check_heater(line, t, iso)
        elif looks_like_uno(line) and not self.uno_calibrating:   # 4 voltages, no time
            self.uno_calibrating = True
            self.event(board, "# LOGGER Uno is in CALIBRATION mode (switch on pin 2): "
                              "pots being trimmed, no time_sec", iso, warn=True)

    def check_heater(self, line: str, t: float, iso: str) -> None:
        try:
            volts = float(line.split("Heater Voltage:")[1])
        except (IndexError, ValueError):
            return
        lo, hi = self.heater_target - HEATER_V_BAND, self.heater_target + HEATER_V_BAND
        if lo <= volts <= hi:
            if self.heater_warned:
                self.event("uno", f"# LOGGER heater voltage back in range ({volts:.3f} V)", iso)
            self.heater_bad_since, self.heater_warned = None, False
            return
        if self.heater_bad_since is None:
            self.heater_bad_since = t
        if not self.heater_warned and t - self.heater_bad_since >= HEATER_V_GRACE_S:
            self.heater_warned = True
            self.event("uno", f"# LOGGER heater voltage {volts:.3f} V outside "
                              f"{lo:.2f}-{hi:.2f} V for a minute", iso, warn=True)

    def check_silence(self, boards) -> None:
        t, iso = stamp()
        for board in boards:
            seen = self.last_seen.get(board)
            if seen is not None and t - seen > SILENCE_S and board not in self.silent:
                self.silent.add(board)
                self.event(board, f"# LOGGER no data for {t - seen:.0f} s", iso, warn=True)

    def summary(self) -> None:
        d = dict(re.findall(r"(\w+)=(\S+)", self.last_status))
        mega = (f"phase={d.get('phase', '?')} cond={d.get('cond', '?')} "
                f"T={d.get('T', '?')} RH={d.get('RH', '?')} burst={d.get('burst_s', '?')}s"
                if d else "no STATUS yet")
        uno = "no data yet"
        if self.last_uno:
            head, _, hv = self.last_uno.partition("Heater Voltage:")
            fields = [f for f in head.split(",") if f.strip()]
            uno = f"MOS={','.join(fields[1:5])} heater={hv.strip()} V"
        say(f"{datetime.now():%H:%M} | mega {mega} | uno {uno}")


# ------------------------------------------------------------------ serial link
class BoardLink(threading.Thread):
    """Reads one board, writes its raw file, survives the port vanishing."""

    def __init__(self, name: str, device: str, baud: int, run_dir: Path,
                 monitor: Monitor, stop: threading.Event):
        super().__init__(daemon=True, name=name)
        self.board, self.device, self.baud = name, device, baud
        self.monitor, self.stop = monitor, stop
        info = next((p for p in list_ports.comports() if p.device == device), None)
        self.serial_number = getattr(info, "serial_number", None)
        self.out = open(run_dir / f"{name}_raw.txt", "a", encoding="utf-8", newline="\n")
        self.file_lock = threading.Lock()
        self.ser: serial.Serial | None = None

    def write(self, iso: str, t: float, text: str) -> None:
        with self.file_lock:
            self.out.write(f"{iso},{t:.3f},{text}\n")
            self.out.flush()

    def note(self, text: str, warn: bool = False) -> None:
        t, iso = stamp()
        self.write(iso, t, f"# LOGGER {text}")
        self.monitor.event(self.board, f"# LOGGER {text}", iso, warn)

    def connect(self) -> None:
        self.ser = open_quiet(self.device, self.baud)

    def locate(self) -> str | None:
        """Where the board is now: by USB serial number when it has one."""
        ports = list_ports.comports()
        if self.serial_number:
            for p in ports:
                if p.serial_number == self.serial_number:
                    return p.device
        return self.device if any(p.device == self.device for p in ports) else None

    def reconnect(self) -> None:
        lost_at = time.time()
        while not self.stop.is_set():
            device = self.locate()
            if device:
                try:
                    self.device = device
                    self.connect()
                    self.note(f"reconnected on {device} after {time.time() - lost_at:.0f} s "
                              "(board not reset)")
                    return
                except (serial.SerialException, OSError):
                    pass
            self.stop.wait(2.0)

    def send(self, text: str) -> bool:
        if self.ser is None:
            return False
        try:
            self.ser.write(text.encode("ascii", errors="ignore"))
            return True
        except (serial.SerialException, OSError):
            return False

    def run(self) -> None:
        while not self.stop.is_set():
            if self.ser is None:
                self.reconnect()
                continue
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError) as exc:
                self.note(f"port {self.device} lost ({exc}); waiting for it to come back",
                          warn=True)
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                continue
            if not raw:
                continue
            t, iso = stamp()
            line = raw.decode("ascii", errors="replace").rstrip("\r\n")
            self.write(iso, t, line)
            self.monitor.line(self.board, line, t, iso)
        if self.ser is not None:
            self.ser.close()
        self.out.close()


# ------------------------------------------------------------------ Stage 2 heater steps
class HeaterSequencer:
    """At every "# REC" from the Mega, step the Uno heater through HEATER_VOLTS.

    For each voltage: send "V<volts>", wait for the Uno's "# VREACHED <volts>" (or
    REACH_TIMEOUT_S), count READINGS_PER_STEP readings. After the last step send 'a' to
    the Mega (-> "# REC_DONE", next condition) and return to the first voltage so the
    sensors settle there while the chamber settles. A recording that ends early (a skip,
    a failsafe, a restart) cancels the sweep; the next "# REC" starts it again. It never
    sends 'r': a failsafe pause still needs a person.
    """

    def __init__(self, run_dir: Path, links: dict):
        self.links = links
        self.lock = threading.Lock()
        self.log_file = open(run_dir / "sequencer_log.txt", "a", encoding="utf-8", newline="\n")
        self.state = "idle"          # idle | reaching | counting
        self.step = 0
        self.count = 0
        self.step_started = 0.0
        self.cond = None
        self.sweeps_done = 0

    def log(self, text: str) -> None:
        line = f"{datetime.now().isoformat(timespec='seconds')} {text}"
        say("seq: " + text)
        self.log_file.write(line + "\n")
        self.log_file.flush()

    def send(self, board: str, cmd: str) -> None:
        link = self.links.get(board)
        if link is None or not link.send(cmd):
            self.log(f"could not send {cmd.strip()!r} to the {board}: not connected")

    def set_voltage(self, volts: float) -> None:
        self.send("uno", f"V{volts:.1f}\n")

    def start_step(self, i: int) -> None:
        self.step, self.count = i, 0
        self.state = "reaching"
        self.step_started = time.time()
        self.set_voltage(HEATER_VOLTS[i])
        self.log(f"cond {self.cond}: step {i + 1}/{len(HEATER_VOLTS)} -> {HEATER_VOLTS[i]:.1f} V")

    def cancel(self, why: str) -> None:
        if self.state != "idle":
            self.log(f"cond {self.cond}: sweep cancelled at step {self.step + 1} ({why}); "
                     f"it restarts from {HEATER_VOLTS[0]:.1f} V at the next # REC")
        self.state = "idle"
        self.set_voltage(HEATER_VOLTS[0])

    def feed(self, board: str, line: str) -> None:
        with self.lock:
            if board == "mega":
                self.on_mega(line)
            else:
                self.on_uno(line)

    def on_mega(self, line: str) -> None:
        if line.startswith("# REC ") or line.startswith("# REC\t"):
            self.cond = line.split("|")[0].replace("# REC", "").strip()
            self.log(f"recording started ({self.cond}): sweep {HEATER_VOLTS[0]}-{HEATER_VOLTS[-1]} V, "
                     f"{READINGS_PER_STEP} readings per step")
            self.start_step(0)
        elif line.startswith("# DONE") or line.startswith("# END"):
            self.cancel("sequence done")
            self.set_voltage(FIXED_HEATER_V)
            self.log(f"chamber sequence finished; {self.sweeps_done} sweeps completed; "
                     f"heater back to {FIXED_HEATER_V} V")
        elif any(line.startswith(w) for w in SWEEP_CANCEL) and "sequence=continues" not in line:
            if self.state != "idle":           # a humidity stop that only blocks mist keeps the sweep
                self.cancel(line[:60])

    def on_uno(self, line: str) -> None:
        if self.state == "reaching":
            if line.startswith(f"# VREACHED {HEATER_VOLTS[self.step]:.2f}"):
                self.state = "counting"
                self.log(f"  {HEATER_VOLTS[self.step]:.1f} V reached after "
                         f"{time.time() - self.step_started:.0f} s; counting {READINGS_PER_STEP}")
            elif time.time() - self.step_started > REACH_TIMEOUT_S:
                self.state = "counting"
                self.log(f"  {HEATER_VOLTS[self.step]:.1f} V NOT reached in {REACH_TIMEOUT_S} s; "
                         "counting anyway")
        elif self.state == "counting" and "Heater Voltage:" in line and not line.startswith("#"):
            self.count += 1
            if self.count >= READINGS_PER_STEP:
                if self.step + 1 < len(HEATER_VOLTS):
                    self.start_step(self.step + 1)
                else:
                    self.sweeps_done += 1
                    self.log(f"cond {self.cond}: sweep complete -> 'a' to the Mega")
                    self.send("mega", "a")
                    self.state = "idle"
                    self.set_voltage(HEATER_VOLTS[0])

    def join_running_block(self, run_dir: Path) -> None:
        """Carrying on in an existing run? If the Mega is recording now, start the sweep now."""
        last = None
        path = run_dir / "mega_raw.txt"
        if path.exists():
            with open(path, encoding="utf-8", errors="replace") as f:
                for raw in f:
                    p = raw.rstrip("\n").split(",", 2)
                    if len(p) == 3 and p[2].startswith("#"):
                        t = p[2]
                        if t.startswith("# REC ") or t.startswith("# DONE") or t.startswith("# REC_DONE") \
                                or (any(t.startswith(w) for w in SWEEP_CANCEL)
                                    and "sequence=continues" not in t):
                            last = t
        with self.lock:
            if last and last.startswith("# REC "):
                self.log("the Mega is already recording: joining that block now")
                self.on_mega(last)
            else:
                self.set_voltage(HEATER_VOLTS[0])


# ------------------------------------------------------------------ merge
MEGA_COLUMNS = {   # used only when the logger started after the Mega's "# COLUMNS" line
    14: ("t_sec,sample,Temp,RH,DewPt,heater_duty,heater_on,hum_duty,hum_mode,"
         "hum_power,phase,cond,T_set,RH_set"),
    15: ("t_sec,sample,Temp,RH,DewPt,heater_duty,heater_on,hum_duty,hum_mode,"
         "hum_power,phase,cond,cycle,T_set,RH_set"),
}


def read_raw(path: Path) -> list[tuple[str, float, str]]:
    rows = []
    if not path.exists():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split(",", 2)
        if len(parts) < 3:
            continue
        try:
            rows.append((parts[0], float(parts[1]), parts[2]))
        except ValueError:
            continue
    return rows


def parse_mega(rows):
    import pandas as pd
    columns: list[str] | None = None
    records = []
    for _iso, epoch, raw in rows:
        if raw.startswith("# COLUMNS"):
            columns = raw.split(None, 2)[2].strip().split(",")
            continue
        if raw.startswith("#"):
            continue
        fields = raw.split(",")
        if columns and len(columns) == len(fields):
            names = columns
        elif len(fields) in MEGA_COLUMNS:
            names = MEGA_COLUMNS[len(fields)].split(",")
        else:
            continue
        try:
            values = [float(f) for f in fields]
        except ValueError:
            continue                              # a line cut short by a reset
        record = dict(zip(names, values))
        record["pc_epoch"] = epoch
        records.append(record)
    df = pd.DataFrame(records)
    return df.rename(columns={"t_sec": "mega_t_sec", "sample": "mega_sample"})


def parse_uno(rows):
    import pandas as pd
    records = []
    heater_set = None                    # Stage 2: "# VSET 4.30" / "# VSTATUS set=4.30"
    for iso, epoch, raw in rows:
        if raw.startswith("# VSET ") or raw.startswith("# VSTATUS set="):
            try:
                heater_set = float(raw.split()[2] if raw.startswith("# VSET ")
                                   else raw.split("set=")[1].split()[0])
            except (IndexError, ValueError):
                pass
            continue
        if "Heater Voltage:" not in raw:
            continue
        head, _, heater = raw.partition("Heater Voltage:")
        fields = [f for f in head.split(",") if f.strip()]
        if len(fields) != 5:
            continue
        try:
            values = [float(f) for f in fields]
            heater_v = float(heater)
        except ValueError:
            continue
        records.append({"pc_epoch": epoch, "pc_time": iso, "uno_time_sec": values[0],
                        "MOS1": values[1], "MOS2": values[2], "MOS3": values[3],
                        "MOS4": values[4], "heater_V": heater_v, "heater_V_set": heater_set})
    return pd.DataFrame(records)


def gaps(epochs) -> str:
    d = epochs.sort_values().diff().dropna()
    big = d[d > 5.0]
    return "no gaps" if big.empty else f"{len(big)} gaps over 5 s, longest {big.max():.0f} s"


def merge(run: Path) -> Path | None:
    """runs/<folder>/mega_raw.txt + uno_raw.txt -> merged.csv.

    Every MOS reading is kept once and paired with the chamber reading nearest in PC
    time (within MERGE_TOLERANCE_S). t_sec counts PC seconds from the first MOS reading,
    so the time axis stays continuous across board resets and USB dropouts.
    Columns MOS1..MOS4 = TGS2600, TGS2602, TGS2620, TGS2611 (output voltages, V).
    """
    try:
        import pandas as pd
    except ImportError:
        say("pandas is missing (pip install -r requirements.txt): run not merged", warn=True)
        return None
    mega = parse_mega(read_raw(run / "mega_raw.txt"))
    uno = parse_uno(read_raw(run / "uno_raw.txt"))
    say(f"mega: {len(mega)} readings, {gaps(mega.pc_epoch) if len(mega) else 'none'}")
    say(f"uno : {len(uno)} readings, {gaps(uno.pc_epoch) if len(uno) else 'none'}")
    if uno.empty:
        say("no Uno readings in normal mode: nothing to merge", warn=True)
        return None
    uno = uno.sort_values("pc_epoch")
    if mega.empty:
        merged = uno.copy()
    else:
        merged = pd.merge_asof(uno, mega.sort_values("pc_epoch"), on="pc_epoch",
                               direction="nearest", tolerance=MERGE_TOLERANCE_S)
    merged.insert(0, "t_sec", (merged.pc_epoch - merged.pc_epoch.iloc[0]).round(3))
    front = ["t_sec", "pc_time", "Temp", "RH", "DewPt", "heater_duty", "T_set", "RH_set",
             "MOS1", "MOS2", "MOS3", "MOS4", "heater_V", "heater_V_set"]
    front = [c for c in front if c in merged.columns]
    merged = merged[front + [c for c in merged.columns if c not in front]]
    if "Temp" in merged:
        say(f"merged: {len(merged)} rows, {int(merged.Temp.isna().sum())} MOS readings with no "
            f"chamber reading within {MERGE_TOLERANCE_S:.0f} s")
    out = run / "merged.csv"
    merged.to_csv(out, index=False)
    say(f"wrote {out}")
    return out


# ------------------------------------------------------------------ main
def keyboard(links: dict) -> None:
    """Typed lines: V<volts> goes to the Uno, anything else to the Mega."""
    for text in sys.stdin:
        text = text.strip()
        if not text:
            continue
        board, payload = ("uno", text + "\n") if re.fullmatch(r"[Vv]\d(\.\d+)?", text) else ("mega", text)
        link = links.get(board)
        if link is not None and link.send(payload):
            link.note(f"sent {text!r} to the {board.capitalize()}")
        else:
            say(f"not sent: the {board} is not connected", warn=True)


def pulse_reset(link, what: str) -> None:
    link.ser.dtr = True
    time.sleep(0.2)
    link.ser.dtr = False
    link.note(what)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--merge", metavar="RUN_DIR", help="only merge this run folder, then exit")
    ap.add_argument("--run-dir", help="carry on in this existing run folder (after a logger restart)")
    ap.add_argument("--reset-mega", action="store_true",
                    help="pulse DTR once so the Mega restarts and begins a NEW chamber run")
    ap.add_argument("--reset-uno", action="store_true",
                    help="pulse DTR once so the Uno restarts (its '# POTS FIXED' line gets logged)")
    args = ap.parse_args()

    if args.merge:
        merge(Path(args.merge))
        return
    if serial is None:
        sys.exit("pyserial is missing:  pip install -r requirements.txt")

    boards = find_boards(MEGA_PORT, UNO_PORT)
    for name in ("mega", "uno"):
        if name not in boards:
            say(f"{name} not found: close the Serial Monitor, check the USB cable, "
                f"or set {name.upper()}_PORT at the top of this script", warn=True)
    if not boards:
        sys.exit(1)

    run_dir = Path(args.run_dir) if args.run_dir else RUNS_FOLDER / datetime.now().strftime("%Y-%m-%d_%H%M")
    run_dir.mkdir(parents=True, exist_ok=True)
    stop = threading.Event()
    monitor = Monitor(run_dir)
    links: dict[str, BoardLink] = {}
    for name, device in boards.items():
        link = BoardLink(name, device, MEGA_BAUD if name == "mega" else UNO_BAUD,
                         run_dir, monitor, stop)
        try:
            link.connect()
            link.note(f"opened {device} at {link.baud} baud with DTR low (board not reset)")
        except (serial.SerialException, OSError) as exc:
            link.note(f"could not open {device} ({exc}); will keep trying", warn=True)
        links[name] = link

    mega, uno = links.get("mega"), links.get("uno")
    if args.reset_mega and mega is not None and mega.ser is not None:
        pulse_reset(mega, "DTR pulsed: the Mega restarts and begins a NEW run")
    if args.reset_uno and uno is not None and uno.ser is not None:
        pulse_reset(uno, "DTR pulsed: the Uno restarts (pots re-applied, time_sec from 0)")

    sequencer = None
    if STEPPED_HEATER:
        sequencer = HeaterSequencer(run_dir, links)
        monitor.listeners.append(sequencer)
        sequencer.log(f"stepped heater on: {HEATER_VOLTS} V, {READINGS_PER_STEP} readings per step")
    for link in links.values():
        link.start()
    if sequencer is not None:
        time.sleep(2.0)                      # let the Uno link settle before the first command
        sequencer.join_running_block(run_dir)
    threading.Thread(target=keyboard, args=(links,), daemon=True).start()
    say(f"logging to {run_dir.resolve()}  ({'Stage 2, stepped' if STEPPED_HEATER else 'Stage 1, fixed'} heater)")
    say("type n + Enter to skip a chamber condition, r + Enter to resume after a "
        "failsafe pause; Ctrl+C to stop and merge")

    last_summary = time.time()
    try:
        while True:
            time.sleep(1)
            monitor.check_silence(links)
            if time.time() - last_summary >= SUMMARY_S:
                last_summary = time.time()
                monitor.summary()
    except KeyboardInterrupt:
        say("stopping ...")
        stop.set()
        for link in links.values():
            link.join(timeout=3)
        monitor.events.close()
        merge(run_dir)


if __name__ == "__main__":
    main()

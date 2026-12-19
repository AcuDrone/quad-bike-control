#!/usr/bin/env python3
"""Host side of the USB brake bench console (firmware >= 1.6.10, BrakeDiag).

Quad Control_v0 board on USB-C, brake linear actuator on X7, bench or wheels off the ground.
The script talks to the firmware's USB-CDC console only (115200, line commands). It drives the
actuator only through the firmware's own paths (test stroke, applyBrake target), and every
command ends by itself; on exit and on Ctrl-C it sends `brake abort` + `brake stop`, so the
actuator is never left driven by this script.

Firmware commands (see include/BrakeDiag.h for the full contract):
  brake status | brake help
  brake stream [<s>] [every=<n>] | brake stream off
  brake rec arm | brake rec stop | brake rec dump
  brake test <duty -100..100> <ms 100..4000> | brake test 0 | brake abort
  brake set <0..100> | brake stop
  brake boot | brake journal [<n 1..500>]     (read-only; added 2026-12-18)
Refused (E,<cmd>,mavlink|gear|speed) while MAVLink owns the brake, during a gear change, or moving.

Firmware output lines:
  OK <cmd>[,k=v..]    E,<cmd>,<reason>    I,brake_status,k=v,..    I,brake_test,end,reason=..
  B,<t_ms>,<drive>,<ch>,<mv>                         stream sample (10 ms ticks)
  I,brake_trace,begin,..  <CSV of GET /api/brake/trace>  I,brake_trace,end,..
  I,brake_boot,boot=..,reset=..,uptime_ms=..,heap=..,heap_min=..,replay=0|1,replay_n=..,..
  I,brake_journal,begin,..  J,<journal line> ..  I,brake_journal,end,lines=..,trunc=..
  K                    keepalive of the steering console (ignored, only in raw.log)

Every run writes into --out (default ./brake-logs/<timestamp>/): raw.log (every line), and the
CSVs of the subcommand. The trace CSVs are byte-for-byte the web download's format.

Examples (run with ~/.platformio/penv/bin/python, which has pyserial):
  brake_diag.py status
  brake_diag.py stream 5 --every 1
  brake_diag.py normal --pct 100 --hold 2
  brake_diag.py test -100 3000
  brake_diag.py cycles 5 --extend-ms 3000 --rest 30
  brake_diag.py boot
  brake_diag.py journal            (whole journal -> journal.log)
  brake_diag.py journal --tail 50
  brake_diag.py analyze file1.csv file2.csv
"""

import argparse
import csv
import datetime
import glob
import os
import statistics
import sys
import time

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover - environment dependent
    serial = None

BAUD = 115200
TRACE_ROW_FIELDS = 6  # t_ms,drive,ch,mv,in5,sat


def die(msg, code=1):
    print("error: " + msg, file=sys.stderr)
    sys.exit(code)


def parse_kv(fields):
    out = {}
    for f in fields:
        if "=" in f:
            k, v = f.split("=", 1)
            out[k] = v
    return out


def is_noise(text):
    return text == "" or text == "K"


class BrakeConsole:
    def __init__(self, port, out_dir, verbose=False):
        if serial is None:
            die("pyserial is not installed (use ~/.platformio/penv/bin/python)")
        self.out_dir = out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.raw = open(os.path.join(out_dir, "raw.log"), "a", buffering=1)
        self.verbose = verbose
        self.buf = b""
        self.drove = False  # a command that can move the actuator was sent
        # Open without toggling DTR/RTS (an edge can reset the ESP32-S3 USB-Serial/JTAG).
        s = serial.Serial()
        s.baudrate = BAUD
        s.timeout = 0.05
        s.dtr = False
        s.rts = False
        s.port = port
        try:
            s.open()
        except serial.SerialException as exc:
            die("cannot open %s: %s" % (port, exc))
        self.ser = s

    # --- low level ---------------------------------------------------------
    def send(self, line):
        self.raw.write("%.3f > %s\n" % (time.time(), line))
        self.ser.write((line + "\n").encode("ascii"))
        self.ser.flush()

    def readline(self, timeout=0.05):
        end = time.time() + timeout
        while True:
            if b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip()
                self.raw.write("%.3f < %s\n" % (time.time(), text))
                if is_noise(text):
                    continue
                if self.verbose:
                    print("  < " + text)
                return text
            try:
                chunk = self.ser.read(512)
            except serial.SerialException as exc:
                die("serial read failed (board reset or unplugged?): %s" % exc)
            if chunk:
                self.buf += chunk
                continue
            if time.time() >= end:
                return None

    def wait_for(self, pred, timeout, on_line=None):
        end = time.time() + timeout
        while time.time() < end:
            line = self.readline(min(0.1, max(0.0, end - time.time())))
            if line is None:
                continue
            if on_line:
                on_line(line)
            if line.startswith("I,brake_diag,ready") or line.startswith("I,steer_diag,ready"):
                print("  ! board banner seen (reset?): " + line)
            if pred(line):
                return line
        return None

    def command(self, line, ok_prefix, err_prefix, timeout=3.0):
        """Send a command, return the OK line; die on E or no answer."""
        self.send(line)
        got = self.wait_for(lambda l: l.startswith(ok_prefix) or l.startswith(err_prefix), timeout)
        if got is None:
            die("no answer to '%s' within %.0f s" % (line, timeout))
        if got.startswith("E,"):
            die("'%s' refused: %s" % (line, got))
        return got

    # --- protocol ----------------------------------------------------------
    def connect(self, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            self.send("brake status")
            line = self.wait_for(lambda l: l.startswith("I,brake_status") or l.startswith("E,brake"), 1.0)
            if line is None:
                continue
            if line.startswith("E,brake"):
                die("firmware does not know the brake console (%s) - flash >= 1.6.10" % line)
            return parse_kv(line.split(",")[2:])
        die("no answer from the firmware within %.0f s (is it >= 1.6.10, is this the right port?)" % timeout)

    def status(self):
        for _ in range(2):
            self.send("brake status")
            line = self.wait_for(lambda l: l.startswith("I,brake_status"), 3.0)
            if line is not None:
                return parse_kv(line.split(",")[2:])
        die("no brake status reply (3 s, resent once)")

    def safe_stop(self):
        """Never leave the actuator driven: abort a test stroke and release a target set here."""
        try:
            self.send("brake abort")
            self.wait_for(lambda l: l.startswith("OK brake_abort"), 1.5)
            self.send("brake stop")
            self.wait_for(lambda l: l.startswith("OK brake_stop"), 1.5)
        except Exception:  # pragma: no cover - best effort on the way out
            pass

    def wait_drive_zero(self, timeout, poll=0.1):
        """Poll status until the drive is 0 and no test stroke runs. Returns the last status."""
        end = time.time() + timeout
        st = {}
        while time.time() < end:
            st = self.status()
            if st.get("drive") == "0" and st.get("test") == "0":
                return st, True
            time.sleep(poll)
        return st, False

    def dump_trace(self, path, timeout=30.0):
        """`brake rec dump` -> CSV file (exact web format). Returns the number of data rows."""
        self.send("brake rec dump")
        first = self.wait_for(lambda l: l.startswith("OK brake_rec_dump") or l.startswith("E,brake_rec_dump"), 3.0)
        if first is None or first.startswith("E,"):
            die("dump refused: %s" % first)
        lines = []
        state = {"in": False, "end": None}

        def collect(l):
            if l.startswith("I,brake_trace,begin"):
                state["in"] = True
                return
            if l.startswith("I,brake_trace,end") or l.startswith("E,brake_trace"):
                state["end"] = l
                return
            if state["in"] and (l.startswith("#") or l.startswith("t_ms,") or l[:1].isdigit()):
                lines.append(l)

        got = self.wait_for(lambda l: l.startswith("I,brake_trace,end") or l.startswith("E,brake_trace"),
                            timeout, on_line=collect)
        if got is None:
            die("trace dump did not finish within %.0f s" % timeout)
        if got.startswith("E,"):
            die("trace dump aborted: %s" % got)
        rows = [l for l in lines if l[:1].isdigit()]
        bad = [l for l in rows if len(l.split(",")) != TRACE_ROW_FIELDS]
        want = int(parse_kv(got.split(",")[2:]).get("rows", "-1"))
        if bad or want != len(rows):
            die("trace dump corrupt: %d rows received, %d announced, %d malformed" % (len(rows), want, len(bad)))
        with open(path, "w") as f:
            for l in lines:
                f.write(l + "\n")
        return len(rows)

    def boot(self, timeout=3.0):
        """`brake boot` -> dict (boot, reset, uptime_ms, heap, heap_min, replay, replay_n, ...)."""
        for _ in range(2):
            self.send("brake boot")
            line = self.wait_for(lambda l: l.startswith("I,brake_boot") or l.startswith("E,brake"), timeout)
            if line is None:
                continue
            if line.startswith("E,"):
                die("firmware does not know `brake boot` (%s) - flash >= 1.6.10 with the boot command" % line)
            return parse_kv(line.split(",")[2:])
        die("no brake boot reply (%.0f s, resent once)" % timeout)

    def journal(self, tail=0, timeout=60.0):
        """`brake journal [n]` -> (list of journal lines, end-line kv). Dies on abort / timeout."""
        self.send("brake journal %d" % tail if tail else "brake journal")
        first = self.wait_for(lambda l: l.startswith("OK brake_journal") or l.startswith("E,brake"), 3.0)
        if first is None or first.startswith("E,"):
            die("journal refused: %s" % first)
        lines = []
        state = {"begin": None}

        def collect(l):
            if l.startswith("I,brake_journal,begin"):
                state["begin"] = l
            elif l.startswith("J,"):
                lines.append(l[2:])

        got = self.wait_for(lambda l: l.startswith("I,brake_journal,end") or l.startswith("E,brake_journal"),
                            timeout, on_line=collect)
        if got is None:
            die("journal dump did not finish within %.0f s" % timeout)
        if got.startswith("E,"):
            die("journal dump aborted: %s" % got)
        end = parse_kv(got.split(",")[3:])
        if int(end.get("lines", "-1")) != len(lines):
            die("journal dump corrupt: %d lines received, %s announced" % (len(lines), end.get("lines")))
        end["begin"] = state["begin"]
        return lines, end

    def close(self):
        try:
            self.raw.close()
        finally:
            self.ser.close()


# --- analysis ---------------------------------------------------------------

def load_trace(path):
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#") or line.startswith("t_ms"):
                continue
            p = line.strip().split(",")
            if len(p) != TRACE_ROW_FIELDS:
                continue
            rows.append(tuple(int(x) for x in p))
    return rows


def segments(rows):
    """Contiguous runs of the same drive value (full drive, hold drive, stopped are separate)."""
    out = []
    cur = None
    for r in rows:
        if cur is None or cur["drive"] != r[1]:
            cur = {"drive": r[1], "rows": []}
            out.append(cur)
        cur["rows"].append(r)
    return out


def seg_summary(seg):
    """First-look numbers of one segment. Collapse = first sample after 200 ms at < 100 mV with the
    next 3 also < 100 mV, after the current was seen (median >= 200 mV over the 200 ms before).
    Steady window = 300 ms after the start to 50 ms before the collapse (or the segment end)."""
    rows = seg["rows"]
    drive = seg["drive"]
    mv = [(r[0], r[3]) for r in rows if r[3] >= 0]
    t0, t1 = rows[0][0], rows[-1][0]
    s = {"dir": "extend" if drive > 0 else ("retract" if drive < 0 else "stopped"), "drive": drive,
         "t0": t0, "dur_ms": t1 - t0, "n": len(rows), "ch": rows[-1][2], "sat_n": sum(1 for r in rows if r[5])}
    if not mv:
        return s
    vals = [v for _, v in mv]
    pk_t, pk = max(mv, key=lambda x: x[1])
    s.update({"peak_mv": pk, "peak_at_ms": pk_t - t0, "mean_mv": statistics.mean(vals),
              "min_mv": min(vals), "max_mv": max(vals)})
    collapse = None
    for i, (t, v) in enumerate(mv):
        if t < t0 + 200 or v >= 100:
            continue
        nxt = [x for _, x in mv[i + 1:i + 4]]
        before = [x for tt, x in mv if t - 200 <= tt < t]
        if len(nxt) == 3 and all(x < 100 for x in nxt) and before and statistics.median(before) >= 200:
            collapse = t
            break
    if collapse is not None:
        s["collapse_at_ms"] = collapse - t0
    # Inrush: from the start until the first sample within 1.25 x the steady median
    end_w = (collapse - 50) if collapse is not None else t1
    win = [v for t, v in mv if t0 + 300 <= t <= end_w]
    if len(win) >= 5:
        med = statistics.median(win)
        s.update({"steady_mean": statistics.mean(win), "steady_min": min(win), "steady_max": max(win),
                  "steady_std": statistics.pstdev(win), "steady_median": med})
        for t, v in mv:
            if v <= 1.25 * med:
                s["inrush_ms"] = t - t0
                break
        # Rise: a later 50 ms window whose mean exceeds 1.3 x the steady median (stall / contact)
        tail = [(t, v) for t, v in mv if t > t0 + 300]
        for i in range(len(tail)):
            w = [v for t, v in tail[i:] if t < tail[i][0] + 50]
            if len(w) >= 3 and statistics.mean(w) > 1.3 * med and statistics.mean(w) - med > 100:
                s["rise_at_ms"] = tail[i][0] - t0
                s["rise_mean_mv"] = statistics.mean(w)
                break
    return s


def analyze(path):
    rows = load_trace(path)
    segs = [seg_summary(g) for g in segments(rows)]
    return rows, segs


def fmt(v, nd=0):
    if v is None:
        return "-"
    if isinstance(v, float):
        return ("%%.%df" % nd) % v
    return str(v)


def print_analysis(path):
    rows, segs = analyze(path)
    print("%s: %d samples" % (path, len(rows)))
    hdr = ["dir", "drive", "t0", "dur_ms", "ch", "peak_mv", "peak_at_ms", "inrush_ms", "steady_mean",
           "steady_min", "steady_max", "steady_std", "rise_at_ms", "collapse_at_ms", "sat_n"]
    print("  " + " ".join("%-11s" % h[:11] for h in hdr))
    for s in segs:
        print("  " + " ".join("%-11s" % fmt(s.get(h), 1) for h in hdr))
    return segs


# --- subcommands ------------------------------------------------------------

def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        die("no /dev/cu.usbmodem* port found - plug the board in or pass --port")
    return ports[0]


def print_status(st):
    keys = ["fw", "valid", "ch", "mv", "pk", "sat", "rec", "n", "target", "pos", "drive", "in5", "src",
            "test", "gear_chg", "speed", "speedValid", "travel_ms", "hold_pwm"]
    print("  " + "  ".join("%s=%s" % (k, st.get(k, "?")) for k in keys))


def cmd_status(d, a):
    print_status(d.status())


def cmd_stream(d, a):
    path = os.path.join(d.out_dir, "stream.csv")
    d.send("brake stream %d every=%d" % (a.seconds, a.every))
    n = 0
    end_line = None
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "drive", "ch", "mv"])
        deadline = time.time() + a.seconds + 5
        while time.time() < deadline:
            l = d.readline(0.2)
            if l is None:
                continue
            if l.startswith("B,"):
                w.writerow(l.split(",")[1:])
                n += 1
            elif l.startswith("I,brake_stream,end"):
                end_line = l
                break
            elif l.startswith("E,brake_stream"):
                die("stream refused: %s" % l)
    if end_line is None:
        d.send("brake stream off")
    print("  %d samples -> %s  (%s)" % (n, path, end_line or "no end line, stream turned off"))


def wait_test_end(d, timeout):
    line = d.wait_for(lambda l: l.startswith("I,brake_test,end"), timeout)
    if line is None:
        die("no test-stroke end line within %.1f s" % timeout)
    return parse_kv(line.split(",")[3:])


def finish_recording(d, st, path):
    """Stop the recorder if it still runs, dump, analyse."""
    if d.status().get("rec") in ("armed", "recording"):
        d.command("brake rec stop", "OK brake_rec_stop", "E,brake_rec")
    n = d.dump_trace(path)
    print("  %d samples -> %s" % (n, path))
    print_analysis(path)


def cmd_normal(d, a):
    """Normal slider stroke: target 0 (wait), arm, target P, hold H s after the estimate gets there, 0."""
    st = d.status()
    travel = int(st.get("travel_ms", "1500"))
    bound_s = 2 * travel / 1000.0 + 1.5
    d.drove = True
    d.command("brake set 0", "OK brake_set", "E,brake_set")
    _, ok = d.wait_drive_zero(bound_s)
    if not ok:
        die("drive did not stop within %.1f s after target 0" % bound_s)
    d.command("brake rec arm", "OK brake_rec_arm", "E,brake_rec")
    t_set = time.time()
    d.command("brake set %d" % a.pct, "OK brake_set", "E,brake_set")
    # Wait for the estimate to reach the target (extend at full drive), then hold.
    end = time.time() + travel / 1000.0 * a.pct / 100.0 + 2.0
    while time.time() < end:
        if float(d.status().get("pos", "0")) >= a.pct - 2:
            break
        time.sleep(0.05)
    t_reached = time.time() - t_set
    time.sleep(a.hold)
    d.command("brake set 0", "OK brake_set", "E,brake_set")
    t_release = time.time() - t_set
    _, ok = d.wait_drive_zero(bound_s)
    t_stopped = time.time() - t_set
    print("  target reached after %.2f s, release at %.2f s, drive 0 at %.2f s%s" %
          (t_reached, t_release, t_stopped, "" if ok else " (NOT stopped - timeout)"))
    finish_recording(d, st, os.path.join(d.out_dir, "normal_%d_hold%.1f.csv" % (a.pct, a.hold)))


def run_test(d, duty, ms, path):
    st = d.status()
    travel = int(st.get("travel_ms", "1500"))
    d.drove = True
    d.command("brake test %d %d" % (duty, ms), "OK brake_test", "E,brake_test")
    end = wait_test_end(d, ms / 1000.0 + 3.0)
    print("  test %+d %% %d ms ended: %s after %s ms" % (duty, ms, end.get("reason"), end.get("ran_ms")))
    # After a test stroke the estimate is 100 %: with target 0 the normal control retracts under
    # the retract time bound (2 x travel_ms). Wait for it to end.
    _, ok = d.wait_drive_zero(2 * travel / 1000.0 + 1.5)
    if not ok:
        print("  ! drive still on after the retract bound")
    finish_recording(d, st, path)


def cmd_test(d, a):
    path = os.path.join(d.out_dir, "test_%+d_%d.csv" % (a.duty, a.ms))
    run_test(d, a.duty, a.ms, path)


def cmd_cycles(d, a):
    """N x (full retract test stroke, extend test stroke to stall / internal limit), one CSV each."""
    summary = []
    for i in range(1, a.n + 1):
        print("cycle %d/%d" % (i, a.n))
        run_test(d, -100, a.retract_ms, os.path.join(d.out_dir, "cycle%02d_retract.csv" % i))
        path = os.path.join(d.out_dir, "cycle%02d_extend.csv" % i)
        run_test(d, a.duty, a.extend_ms, path)
        _, segs = analyze(path)
        ext = next((s for s in segs if s["drive"] > 0), {})
        ret = next((s for s in segs if s["drive"] < 0), {})
        summary.append({"cycle": i, "ext_peak_mv": ext.get("peak_mv"), "ext_steady_mean": ext.get("steady_mean"),
                        "ext_steady_max": ext.get("steady_max"), "ext_collapse_ms": ext.get("collapse_at_ms"),
                        "ret_steady_mean": ret.get("steady_mean"), "ret_collapse_ms": ret.get("collapse_at_ms")})
        if i < a.n and a.rest > 0:
            print("  rest %.0f s (actuator duty rating)" % a.rest)
            time.sleep(a.rest)
    path = os.path.join(d.out_dir, "cycles_summary.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)
    print("summary -> %s" % path)


def cmd_boot(d, a):
    b = d.boot()
    print("  " + "  ".join("%s=%s" % (k, v) for k, v in b.items()))


def cmd_journal(d, a):
    lines, end = d.journal(a.tail)
    path = os.path.join(d.out_dir, "journal.log" if not a.tail else "journal_tail%d.log" % a.tail)
    with open(path, "w") as f:
        for l in lines:
            f.write(l + "\n")
    if a.print:
        for l in lines:
            print(l)
    print("  %d lines (%s truncated) -> %s" % (len(lines), end.get("trunc"), path))


def build_parser():
    p = argparse.ArgumentParser(description="USB brake bench console (firmware >= 1.6.10)")
    p.add_argument("--port", help="serial port (default: first /dev/cu.usbmodem*)")
    p.add_argument("--out", help="output directory (default ./brake-logs/<timestamp>)")
    p.add_argument("-v", "--verbose", action="store_true", help="echo every received line")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="one status line")
    sp = sub.add_parser("stream", help="live samples for N seconds to stream.csv")
    sp.add_argument("seconds", type=int)
    sp.add_argument("--every", type=int, default=1, help="one line per N 10 ms ticks (default 1)")
    sp = sub.add_parser("normal", help="normal slider stroke 0 -> P %% -> hold -> 0, recorded")
    sp.add_argument("--pct", type=int, default=100)
    sp.add_argument("--hold", type=float, default=2.0, help="hold time after reaching the target, s")
    sp = sub.add_parser("test", help="bench test stroke, recorded")
    sp.add_argument("duty", type=int, help="-100..100 %%, + = extend")
    sp.add_argument("ms", type=int, help="100..4000")
    sp = sub.add_parser("cycles", help="N x (retract test stroke, extend test stroke), one CSV each + summary")
    sp.add_argument("n", type=int)
    sp.add_argument("--duty", type=int, default=100, help="extend duty %% (default 100)")
    sp.add_argument("--extend-ms", type=int, default=3000)
    sp.add_argument("--retract-ms", type=int, default=3000)
    sp.add_argument("--rest", type=float, default=30.0, help="s between cycles (default 30)")
    sub.add_parser("boot", help="boot counter, reset reason, uptime, heap, RTC replay (read-only)")
    sp = sub.add_parser("journal", help="event journal over USB to journal.log (read-only)")
    sp.add_argument("--tail", type=int, default=0, help="last N lines (1..500), default: the whole journal")
    sp.add_argument("--print", action="store_true", help="also print the lines")
    sp = sub.add_parser("analyze", help="first-look numbers of trace CSVs (offline)")
    sp.add_argument("files", nargs="+")
    return p


def main():
    a = build_parser().parse_args()
    if a.cmd == "analyze":
        for f in a.files:
            print_analysis(f)
        return
    out = a.out or os.path.join("brake-logs", datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
    d = BrakeConsole(a.port or find_port(), out, a.verbose)
    try:
        st = d.connect()
        print("connected: fw=%s src=%s valid=%s -> %s" % (st.get("fw"), st.get("src"), st.get("valid"), out))
        {"status": cmd_status, "stream": cmd_stream, "normal": cmd_normal, "test": cmd_test,
         "cycles": cmd_cycles, "boot": cmd_boot, "journal": cmd_journal}[a.cmd](d, a)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        if d.drove:
            d.safe_stop()
        d.close()


if __name__ == "__main__":
    main()

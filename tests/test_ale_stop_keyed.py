#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""ale-link stops while a frame is on the key, and the controller's key window still closes (mARScom-link#16).

  GALE_REHEARSE_CORE=... GALE_CHAIN_MODEM=... GALE_CHAIN_WEB=... DRAWS_PI_BIN=... \\
      python3 -I tests/test_ale_stop_keyed.py          (in the assembled station tree)

Real, on the two stations of the T1 stand (tests/rt_stand.py): appliance-core, the station controller (gale_rx.py,
with tools/ale_ctl.py's Manager in it), ale-link, and on station A gale-key; on station B, the radio head, the Pi's own
draws-send, draws-txwav and draws-ptt, set up as tests/test_unit_cut_core.py sets them up (RealCore.real_pi).
Simulated: the air, the FT-897D's CAT and the PTT port of station A, and on station B ssh (an order for the Pi runs on
this host), the PTT pin, sox and aplay (tests/test_unit_cut_core.py). No radio and no Pi.

Each case: the operator's ALE call, with its y. While the call's frame is on the key, ale-link dies (SIGKILL, as a
crash): the controller sees its control socket close and stops ALE link control (ale_ctl Manager.fail_proc, stop).
The key ends by itself, at the frame's end. Then the controller's claim of the call must show no key within
WINDOW_S, and the claim must go (its release waited for the key's end: gale_rx Runner.release, release_deferred).
Before the repair, stop() forgot the frame, order_done returned early, key_off was never called: the claim stayed
keyed and held the radio, and every later burst on it read as the station's own (gale_rx own_transmission).

It uses T1's fixed ports, under T1's lock. ale-link is found in the controller unit's own cgroup, never by name on the
whole host. A missing program is a failure under the harness (HARNESS_UNIT_DIR), and a skip that unittest counts
elsewhere."""
import json
import os
import signal
import subprocess
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [HERE, os.path.join(REPO, "tools")]

import test_unit_cut_core as UC  # noqa: E402  imported as a module: its tests are not collected a second time

# From the key's end (station A: the PTT port low; station B: the Pi's pin low) to the claim shown without a key. The
# program's own way back is gale-key's answer (or draws-send's exit) and the controller's next pass, well under a
# second on this host. A plain number on purpose: it is the stand's allowance, not a value of the program.
WINDOW_S = 5.0
IN_FRAME_S = 0.3  # ale-link dies this long after PTT on: in the call's frame, which lasts longer (checked, not assumed)


class AleStopsDuringFrame(unittest.TestCase):
    """mARScom-link#16, "Done when": a test stops the manager during a frame and shows the window closed, on a
    gale-key radio (station A) and on a radio on a Pi (station B)."""

    @classmethod
    def missing(cls, why):
        if os.environ.get("HARNESS_UNIT_DIR"):
            raise AssertionError(f"{why}: the end of the key when ale-link stops is not proven")
        raise unittest.SkipTest(why)

    @classmethod
    def setUpClass(cls):
        for name in ("GALE_CHAIN_MODEM", "GALE_CHAIN_WEB"):
            if not os.path.isdir(os.environ.get(name) or ""):
                cls.missing(f"{name} names no folder")
        from test_setup_never_keys import core_binary
        core = core_binary()
        if not os.access(core, os.X_OK):
            cls.missing(f"no appliance-core at {core} (GALE_REHEARSE_CORE)")
        for name in UC.PI_PROGRAMS:
            if not os.access(os.path.join(UC.pi_programs(), name), os.X_OK):
                cls.missing(f"no {name} in {UC.pi_programs()} (DRAWS_PI_BIN)")
        import agent_walk
        import rt_stand
        cls.rt = rt_stand
        cls.enterClassContext(agent_walk.t1_ports_lock())
        cls.stand = rt_stand.Stand(core, os.environ["GALE_CHAIN_MODEM"], os.environ["GALE_CHAIN_WEB"], groundzero=True)
        cls.addClassCleanup(cls.stand.close)
        cls.a, cls.b = cls.stand.st
        cls.b.build_pi = lambda: UC.RealCore.real_pi.__func__(cls)  # the Pi's own programs on station B
        cls.stand.up()

    # ---- what the stations show ----
    def until(self, st, cond, seconds, what):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if cond():
                return
            time.sleep(0.02)
        self.fail(f"{what} did not come in {seconds} s{st.logs()}")

    def claims(self, st):
        """The claims on st's radios, as its controller shows them (gale_rx claim_view)."""
        return [r["claim"] for r in st.ctl({"cmd": "status"})["radios"] if r.get("claim")]

    def at_rest(self, st):
        """No claim, no link and no waiting send, so the next PTT on is this case's frame."""
        def rest():
            s = st.ctl({"cmd": "status"})
            return not s["waiting"] and not s["linked"] and not any(x["claim"] for x in s["radios"])
        self.until(st, rest, 120, f"station {st.k} at rest")
        self.until(st, lambda: st.ctl({"cmd": "status"})["ale"]["running"], 60, f"ale-link on station {st.k}")
        self.until(st, lambda: any(x["service"] == self.rt.SERVICE and x.get("voice_clip_max_bytes")
                                   for x in st.api(cmd="services_list").get("services") or []),
                   60, f"station {st.k}'s core sender bound")

    def stops_logged(self, st):
        with open(st.p("priv/gale-rx.log")) as f:
            return sum(1 for x in map(json.loads, f) if x.get("event") == "ale-link-stop")

    def ptt_a(self, high, since):
        """Station A's fake PTT port: the times it went high (or low), after since."""
        with open(self.a.p("gk/ptt.fake")) as f:
            rows = [json.loads(x) for x in f if x.endswith("\n") and x.strip()]
        return [r["t"] for r in rows if bool(r["rts"] or r["dtr"]) == high and r["t"] > since]

    def pin_b(self, level, since):
        """Station B's Pi pin (test_unit_cut_core's pinctrl log): dh PTT on, dl PTT off, after since."""
        try:
            with open(self.b.p("pi/ptt.log")) as f:
                rows = [x.split() for x in f.read().splitlines()]
        except OSError:
            return []
        return [float(x[1]) for x in rows if x[0] == level and float(x[1]) > since]

    # ---- the operator, and the crash ----
    def call(self, st, to):
        """The operator's ALE call to `to`, and the y, on one connection of st's core."""
        line = self.rt.Line(st.s["api"])
        try:
            p = line(cmd="ale_call_prepare", to=self.rt.address(to.s), service=self.rt.SERVICE,
                     channel=self.rt.park_channel(self.rt.SERVICE))
            self.assertTrue(p.get("ok"), p)
            time.sleep(1)  # the dialog's least time
            r = line(cmd="ale_call_confirm", prepare_id=p["prepare_id"], confirm="Y")
        finally:
            line.close()
        self.assertTrue(r.get("ok"), r)
        return r

    def kill_ale_link(self, st):
        """SIGKILL to each ale-link in st's controller unit (its cgroup alone). Returns the time of the kill."""
        unit = st.units.name(st.kind("rx"))
        cg = subprocess.run(["systemctl", "--user", "show", "-p", "ControlGroup", "--value", unit],
                            capture_output=True, text=True, check=True, timeout=30).stdout.strip()
        self.assertTrue(cg, f"no cgroup for {unit}")
        with open(os.path.join("/sys/fs/cgroup", cg.lstrip("/"), "cgroup.procs")) as f:
            pids = [int(x) for x in f.read().split()]
        kids = []
        for pid in pids:
            try:
                with open(f"/proc/{pid}/comm") as f:
                    if f.read().strip() == "ale-link":
                        kids.append(pid)
            except OSError:
                pass
        self.assertTrue(kids, f"no ale-link in {unit}")
        t = time.time()
        for pid in kids:
            os.kill(pid, signal.SIGKILL)
        return t

    def window_closes(self, st, off, kill, stops):
        """After the key's end: ale-link did stop during the frame, and the claim shows no key, then goes."""
        self.assertGreater(off, kill, "the frame ended before ale-link died: this case cannot show #16")
        self.until(st, lambda: self.stops_logged(st) > stops, 10, "the controller's ale-link-stop")
        t_off = time.monotonic()
        end = t_off + WINDOW_S
        while time.monotonic() < end and any(c.get("keyed") for c in self.claims(st)):
            time.sleep(0.05)
        keyed = [c for c in self.claims(st) if c.get("keyed")]
        print(f"station {st.k}: PTT off to no claim keyed: "
              f"{'over ' if keyed else ''}{time.monotonic() - t_off:.2f} s", flush=True)
        self.assertEqual(keyed, [], f"station {st.k}: the key window stays open after the frame's end{st.logs()}")
        self.until(st, lambda: not self.claims(st), WINDOW_S, f"station {st.k}: the call's claim released")

    # ---- the cases ----
    def test_a_gale_key_radio(self):
        """Station A: the frame is with gale-key when ale-link dies."""
        self.at_rest(self.a)
        stops, t0 = self.stops_logged(self.a), time.time()
        self.call(self.a, self.b)
        self.until(self.a, lambda: self.ptt_a(True, t0), 90, "station A's PTT on")
        on = self.ptt_a(True, t0)[0]
        time.sleep(IN_FRAME_S)
        kill = self.kill_ale_link(self.a)
        self.until(self.a, lambda: self.ptt_a(False, on), 130, "station A's PTT off")
        off = self.ptt_a(False, on)[0]
        print(f"station A: ale-link killed {kill - on:.2f} s after PTT on, PTT off {off - on:.2f} s after it",
              flush=True)
        self.window_closes(self.a, off, kill, stops)

    def test_b_radio_on_a_pi(self):
        """Station B, the radio head: the frame is with draws-send (the Pi keys it) when ale-link dies."""
        self.at_rest(self.b)
        stops, t0 = self.stops_logged(self.b), time.time()
        self.call(self.b, self.a)
        self.until(self.b, lambda: self.pin_b("dh", t0), 90, "the Pi's PTT on")
        on = self.pin_b("dh", t0)[0]
        time.sleep(IN_FRAME_S)
        kill = self.kill_ale_link(self.b)
        self.until(self.b, lambda: self.pin_b("dl", on), 130, "the Pi's PTT off")
        off = self.pin_b("dl", on)[0]
        print(f"station B: ale-link killed {kill - on:.2f} s after PTT on, PTT off {off - on:.2f} s after it",
              flush=True)
        self.window_closes(self.b, off, kill, stops)


if __name__ == "__main__":
    unittest.main()

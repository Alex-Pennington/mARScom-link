#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A 2G individual call that goes on to the next channel (tools/ale_ctl.py, "a round"; MIL-STD-188-141B A.5.4.5.1,
A.5.5.2.3, A.5.5.3.1). No radio. The link control is the real one; the station controller and, in all but the last
class, ale-link are stand-ins that keep a record of every frame that went on the air.

  python3 -IB tests/test_ale_round.py

It needs the station's tools (services, scan_set, channels): MARSCOM_STATION, else ../mARScom-station. RoundOnAir
runs two real ale-link programs ($ALE_LINK, else build/ale-link), in real time, with simulated audio.

Every address, label and dial is made up.
"""
import array
import os
import random
import shutil
import sys
import tempfile
import threading
import time
import types
import unittest
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
STATION = os.environ.get("MARSCOM_STATION") or os.path.join(os.path.dirname(REPO), "mARScom-station")
ALE_LINK = os.environ.get("ALE_LINK") or os.path.join(REPO, "build", "ale-link")
if not os.path.exists(os.path.join(STATION, "tools", "scan_set.py")):
    print(f"SKIP: no station tools at {STATION} (set MARSCOM_STATION to a checkout of mARScom-station)")
    sys.exit(0)
sys.path.insert(0, os.path.join(STATION, "tools"))
sys.path.insert(0, os.path.join(REPO, "tools"))
import ale_ctl  # noqa: E402

SVC, ME, PEER = "test", "TSA", "TSB"
LABELS = ("ALFA", "BRAVO", "CHARLIE", "DELTA")
OFF = "ECHO"  # a channel of the service that its network does not scan


class Now:
    """A thread that runs at start(): the order is made in the test's own step."""

    def __init__(self, target, args=(), daemon=None):
        self.run = lambda: target(*args)

    def start(self):
        self.run()


class Modem:
    """ale-link's lines for one call at a time. far: what each channel does (answer, twas; else silent)."""

    def __init__(self, host):
        self.host, self.service, self.address = host, SVC, ME
        self.far, self.busy, self.out, self.sent = {}, {}, [], []
        self.n, self.state, self.linked = 0, None, False

    def connected(self):
        return True

    def stop(self):
        pass

    def frame(self, state):
        self.n, self.state = self.n + 1, state
        self.out.append(f"TX {self.n} {state} {PEER} {self.host.txdir}/{self.n}.wav 1568")

    def send(self, line):
        self.sent.append(line)
        t, at = line.split(), (self.host.at or {}).get("channel")
        if t[0] == "LINK":
            if self.busy.get(at, 0) > 0:
                self.busy[at] -= 1
                self.out.append(f"FAILED {PEER} channel busy")
            else:
                self.frame("calling")
        elif t[0] == "TXDONE" and self.state == "calling":
            far, self.state = self.far.get(at), "wait"
            if far == "answer":
                self.frame("acknowledging")
            elif far == "twas":
                self.out.append(f"FAILED {PEER} rejected (TWAS)")
            elif far != "hang":
                self.out.append(f"FAILED {PEER} no response (1 call)")
        elif t[0] == "TXDONE" and self.state == "acknowledging":
            self.state, self.linked = None, True
            self.out.append(f"LINKED {PEER} caller rx=2/20 tx=3/18")
        elif t[0] == "TXDONE" and self.state == "terminating":
            self.state, self.linked = None, False
            self.out.append(f"UNLINKED {PEER} released")
        elif t[0] == "TXFAIL" and self.state not in (None, "released"):
            self.state = None
            self.out.append(f"FAILED {PEER} not keyed: " + line.split(" ", 2)[2])
        elif t[0] == "RELEASE":
            if self.linked:
                self.frame("terminating")
            else:
                self.out.append(f"FAILED {PEER} released while linking")
                self.state = "released"


class Host:
    """The part of the station controller (gale_rx Runner) that the link control uses, as it behaves at the claim,
    the tune, the order, the release and EMCON. air: every frame that went on the air, (state, channel)."""

    def __init__(self, root, labels=LABELS):
        self.root, self.pdir = root, os.path.join(root, "run")
        self.txdir = os.path.join(self.pdir, "tx")
        os.makedirs(self.txdir)
        os.makedirs(os.path.join(root, "local"))
        with open(os.path.join(root, "local", "id.txt"), "w") as f:
            f.write(ME + "\n")
        self.chans = {x: [{"label": x, "service": SVC, "dial_hz": 1000 * (i + 1), "mode": "USB"}]
                      for i, x in enumerate(tuple(labels) + (OFF,))}
        self.plan(labels)
        self.conf = {"ale-link": "ale-link", "audio-source": "rtp:239.0.0.1:5004", "ale-lqa-max-age-s": "3600"}
        self.host = {"outbox": self.txdir}
        self.radios = {"radio": {"ptt": "gale-key", "transmit": True}}
        self.tables = {SVC: {"service": SVC, "radio": {"waveforms": ["ale"]}, "receive": {"scan_plan": "scan.plan"},
                             "keying": {"identity_file": "id.txt", "call_pattern": "[A-Z]+"}}}
        self.claims, self.line, self.grants, self.at = {}, [], {}, {"channel": OFF, "service": SVC}
        self.emcon, self.emcon_ended, self.stopped = False, frozenset(), False
        self.air, self.tunes, self.late, self.waiting, self.logs = [], [], [], None, []
        self.refuse, self.hold_key, self.no_answer, self.tuner_stuck, self.bad_tune = set(), False, False, False, None

    def plan(self, labels, rate="scan_rate 2\n"):
        with open(os.path.join(self.root, "scan.plan"), "w") as f:
            f.write(rate + "".join(f"window {self.chans[x][0]['dial_hz']} {self.chans[x][0]['dial_hz']}\n" for x in labels))

    unit = lambda self: False
    cat_radio = lambda self: "radio"
    local_dir = lambda self: os.path.join(self.root, "local")
    now_text = lambda self: "2027-01-01T00:00:00Z"
    log = lambda self, *a, **k: self.logs.append((a, k))
    remove_spool = lambda self, path: None
    sha256_of = lambda self, path: "0"
    order_timeout = lambda self: 1
    tuner_busy = lambda self: self.tuner_stuck
    pick_radio = lambda self, row=None, receive=False: ("radio", None)
    send_channel = lambda self, svc: "BRAVO"
    claim_by_id = lambda self, cid: next((c for c in list(self.claims.values()) + self.line if c["claim"] == cid), None)

    def channel_of(self, svc, label):
        rows = self.chans.get(label)
        return (rows[0], None) if rows else (None, f"channel `{label}` is not in the channel table")

    def table_refusal(self, table, row, c, dial=None):
        return f"the table refuses `{row['label']}`" if row["label"] in self.refuse else None

    def claim_tune(self, c, row):
        self.tunes.append(row["label"])
        if row["label"] == self.bad_tune:
            return "read back differs"
        self.at = {"channel": row["label"], "service": c["service"]}

    def release(self, c, why):
        if c.get("keyed") and self.claims.get(c["radio"]) is c:
            c.setdefault("release_after_key", why)
            return
        c.pop("release_after_key", None)
        if self.claims.get(c["radio"]) is c:
            del self.claims[c["radio"]]

    def ask_thread(self, tag, n, order, timeout):
        """The order thread and gale-key. hold_key: the frame stays on the air until finish()."""
        why = None
        if self.m.frames[n]["state"] != "terminating":
            why = self.m.round_stopped(order["claim"])
        if why is None and self.emcon:
            why = "EMCON is on"
        if why:
            self.m.order_done(n, True, {"ok": False, "exit": 3, "keyed": False, "reason": why}, None)
            return
        self.air.append((self.m.frames[n]["state"], order["channel"]))
        if self.stopped and self.m.frames[n]["state"] != "terminating":
            self.late.append(order["channel"])
        self.waiting = n
        if not self.hold_key:
            self.finish()

    def finish(self):
        n, self.waiting = self.waiting, None
        if self.no_answer:
            self.m.order_done(n, True, None, "timed out")
        else:
            self.m.order_done(n, True, {"ok": True, "exit": 0, "keyed": True, "seconds": 1.5}, None)

    def emcon_on(self):
        """As gale_rx: the keyer refuses from now on; its watch then ends the claim (arq_emcon_end)."""
        self.emcon = self.stopped = True

    def emcon_watch(self):
        for c in list(self.claims.values()):
            if c["claim"] not in self.emcon_ended:
                self.emcon_ended |= {c["claim"]}
                if c.get("ale") not in ("linking", "linked", "moving", "releasing", "ending"):
                    self.m.note(c, "failed", "EMCON is on: the call is not placed")
                self.m.release(c, "EMCON is on: the link is ended")


class Base(unittest.TestCase):
    def setUp(self):
        base = os.environ.get("TMPDIR") or os.path.join(REPO, ".tmp")
        os.makedirs(base, exist_ok=True)
        self.root = tempfile.mkdtemp(prefix="ale-round.", dir=base)
        self.addCleanup(shutil.rmtree, self.root, ignore_errors=True)
        was = ale_ctl.threading
        ale_ctl.threading = types.SimpleNamespace(Thread=Now)
        self.addCleanup(setattr, ale_ctl, "threading", was)
        self.fresh()

    def fresh(self, labels=LABELS):
        self.t = 1000.0
        self.h = Host(tempfile.mkdtemp(dir=self.root), labels)
        self.m = self.h.m = ale_ctl.Manager(self.h)
        self.m.clock = lambda: self.t
        self.modem = self.m.proc = Modem(self.h)
        return self.h

    def call(self, channels=LABELS, max_s=300, amd=None):
        """The claim as gale_rx makes it after the y."""
        c = {"claim": "C-1", "radio": "radio", "owner": "core", "service": SVC, "kind": "operator", "caller": True,
             "channel": channels[0], "to": PEER, "generation": "2g", "granted": True, "since_mono": self.t,
             "keyed": False, "hold_s": 110}
        if amd:
            c["amd"] = amd
        self.h.claims["radio"] = c
        if len(channels) > 1:
            self.assertIsNone(self.m.round_refusal(SVC, PEER, list(channels), max_s))
            self.m.round_begin(c, list(channels), max_s)
        self.c = c
        return c

    def step(self, dt=0.5):
        self.t += dt
        if self.modem.out:
            self.m.on_line(self.modem.out.pop(0))
        self.m.round_watch(self.t)
        self.m.claims(self.t)
        why = self.c.get("release_after_key")
        if why is not None and not self.c["keyed"]:
            self.h.release(self.c, why)

    def run_until(self, done, limit=400):
        for _ in range(limit):
            if done():
                return
            self.step()
        self.fail(f"not reached: {self.view()}, sent {self.modem.sent}")

    def view(self):
        return self.m.view()["rounds"][0] if self.m.rounds else None

    def ended(self):
        return self.view()["state"] == "ended" and not self.modem.out and (
            self.view()["end"] == "linked" or not self.h.claims)

    def results(self):
        return {e["channel"]: e["result"] for e in self.view()["channels"]}

    def calls(self):
        return [ch for state, ch in self.h.air if state == "calling"]


class RoundList(Base):
    def remember(self, label, pair, age=0):
        self.m.lqa_memory[(SVC, PEER, label)] = (self.t - age, pair)

    def labels(self):
        got, why = self.m.round_list(SVC, PEER)
        self.assertIsNone(why)
        return [e["channel"] for e in got["channels"]]

    def test_order_both_directions_then_unmeasured_then_recent_failure(self):
        # Figure A-27, station B, as BER codes: 1+4 is before 3+3; the failed one is last.
        self.remember("ALFA", None)
        self.remember("CHARLIE", ((3, 20), (3, 20)))
        self.remember("DELTA", ((1, 20), (4, 20)))
        self.assertEqual(self.labels(), ["DELTA", "CHARLIE", "BRAVO", "ALFA"])
        got = self.m.round_list(SVC, PEER)[0]
        self.assertEqual([e["why"] for e in got["channels"]],
                         ["measured", "measured", "not_measured", "recent_failure"])
        self.assertEqual(got["channels"][0]["tx"], {"ber": 4, "sinad": 20})
        self.assertEqual(got["calls_per_channel"], 1)

    def test_equal_sum_takes_the_balanced_path_first(self):
        self.remember("ALFA", ((1, 20), (11, 20)))
        self.remember("BRAVO", ((5, 20), (7, 20)))
        self.assertEqual(self.labels()[:2], ["BRAVO", "ALFA"])

    def test_old_measurement_and_old_failure_do_not_count(self):
        self.remember("DELTA", ((0, 30), (0, 30)), age=3601)
        self.remember("ALFA", None, age=3601)
        self.assertEqual(self.labels(), list(LABELS))

    def test_only_usable_channels_of_the_scan_set(self):
        self.assertNotIn(OFF, self.labels())
        self.h.refuse.add("ALFA")
        self.h.chans["BRAVO"][0]["ale_2g"] = False
        self.h.chans["CHARLIE"][0]["ale_role"] = "data"
        self.assertEqual(self.labels(), ["DELTA"])

    def test_no_scan_no_round(self):
        self.h.plan(LABELS, rate="")
        self.assertEqual(self.labels(), [])

    def test_time_limit_is_bounded(self):
        got = self.m.round_list(SVC, PEER, 90)[0]
        self.assertTrue(1 <= got["max_s"] <= ale_ctl.ROUND_MAX_S)
        many = self.fresh(tuple(f"CH{i}" for i in range(30)))
        self.assertEqual(len(many.chans), 31)
        self.assertEqual(self.m.round_list(SVC, PEER)[0]["max_s"], ale_ctl.ROUND_MAX_S)

    def test_refusals_of_a_claim(self):
        ok = lambda x, s=300, to=PEER: self.m.round_refusal(SVC, to, x, s)
        self.assertIsNone(ok(["DELTA", "ALFA"]))  # any order: the operator saw it
        for bad in (None, "ALFA,BRAVO", ["ALFA"], ["ALFA", "ALFA"], ["ALFA", 1], ["ALFA", ""], ["ALFA", OFF],
                    ["ALFA", "NONE"]):
            self.assertTrue(ok(bad), bad)
        for bad in (None, True, 0, 301, 120.0, "120", 5):
            self.assertTrue(ok(["ALFA", "BRAVO"], bad), bad)
        self.assertTrue(ok(["ALFA", "BRAVO"], to="TSB,TSC"))
        self.h.refuse.add("BRAVO")
        self.assertIn("ask again", ok(["ALFA", "BRAVO"]))


class Round(Base):
    def test_link_on_the_second_channel(self):
        self.modem.far["BRAVO"] = "answer"
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.view()["end"], "linked")
        self.assertEqual(self.calls(), ["ALFA", "BRAVO"])
        self.assertEqual(self.h.tunes, ["ALFA", "BRAVO"])
        self.assertEqual(self.results(), {"ALFA": "no_answer", "BRAVO": "answered", "CHARLIE": "not_tried",
                                          "DELTA": "not_tried"})
        self.assertEqual((self.c["ale"], self.c["ale_channel"]), ("linked", "BRAVO"))
        self.assertEqual([e["result"] for e in self.m.last], ["linked"])
        # The failure is remembered: the next list has that channel last.
        self.assertEqual([e["channel"] for e in self.m.round_list(SVC, PEER)[0]["channels"]],
                         ["BRAVO", "CHARLIE", "DELTA", "ALFA"])
        # The link ends as any link: its TWAS is keyed, and the round stays linked.
        self.m.release(self.c, "released")
        self.run_until(lambda: not self.h.claims)
        self.assertEqual(self.h.air[-1], ("terminating", "BRAVO"))
        self.assertEqual(self.view()["end"], "linked")

    def test_every_visit_asks_for_a_full_listen_and_carries_the_text(self):
        self.call(amd="HELLO")
        self.run_until(self.ended)
        links = [x for x in self.modem.sent if x.startswith("LINK")]
        self.assertEqual(len(links), 4)
        for x in links:
            self.assertRegex(x, r"^LINK TSB SCAN \d+ VISIT 6000 AMD HELLO$")

    def test_busy_channel_is_skipped_and_visited_again(self):
        self.modem.busy["ALFA"] = 1
        self.modem.far["ALFA"] = "answer"
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.h.tunes, ["ALFA", "BRAVO", "CHARLIE", "DELTA", "ALFA"])
        self.assertEqual(self.calls(), ["BRAVO", "CHARLIE", "DELTA", "ALFA"])
        self.assertEqual(self.view()["end"], "linked")

    def test_busy_at_both_visits(self):
        self.modem.busy = {"ALFA": 9, "CHARLIE": 9}
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.h.tunes, ["ALFA", "BRAVO", "CHARLIE", "DELTA", "ALFA", "CHARLIE"])
        self.assertEqual(self.results(), {"ALFA": "busy", "BRAVO": "no_answer", "CHARLIE": "busy", "DELTA": "no_answer"})
        self.assertEqual(self.view()["end"], "no_answer")

    def test_all_channels_used(self):
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.calls(), list(LABELS))
        self.assertEqual(set(self.results().values()), {"no_answer"})
        v = self.view()
        self.assertEqual((v["end"], v["of"], v["why"]), ("no_answer", 4, "no answer on any channel"))
        self.assertEqual(self.h.claims, {}, "back to scanning")
        self.assertEqual([e["result"] for e in self.m.last], ["failed"], "one outcome for the call")

    def test_the_shown_order_is_kept_when_the_quality_changes(self):
        shown = ["DELTA", "ALFA", "CHARLIE", "BRAVO"]
        self.m.lqa_memory[(SVC, PEER, "BRAVO")] = (self.t, ((0, 30), (0, 30)))
        self.m.lqa_memory[(SVC, PEER, "DELTA")] = (self.t, None)
        self.call(shown)
        self.step()
        self.m.lqa_memory[(SVC, PEER, "CHARLIE")] = (self.t, ((0, 30), (0, 30)))
        self.run_until(self.ended)
        self.assertEqual(self.calls(), shown)

    def test_a_channel_outside_the_list_is_never_called(self):
        self.call(("CHARLIE", "ALFA"))
        self.run_until(self.ended)
        self.assertEqual(self.h.tunes, ["CHARLIE", "ALFA"])
        # The label gets another dial after the y: not the channel the operator permitted.
        self.fresh()
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"])
        self.h.chans["BRAVO"] = [dict(self.h.chans["BRAVO"][0], dial_hz=9999)]
        self.run_until(self.ended)
        self.assertEqual(self.h.tunes, ["ALFA"])
        self.assertEqual(self.view()["end"], "failed")
        # And between the tune and the frame.
        self.fresh()
        self.call()
        self.step()
        self.assertTrue(self.modem.out[0].startswith("TX 1 calling"))
        self.h.chans["ALFA"] = [dict(self.h.chans["ALFA"][0], dial_hz=9999)]
        self.run_until(self.ended)
        self.assertEqual(self.h.air, [])

    def test_a_second_call_on_one_channel_is_refused(self):
        self.modem.far["ALFA"] = "hang"
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"])
        self.modem.frame("calling")
        self.run_until(self.ended)
        self.assertEqual(self.calls(), ["ALFA"])

    def test_the_station_called_answers_between_two_channels(self):
        """A response asked for while no channel is in work is not keyed: the radio is about to move."""
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"] and self.modem.out)
        self.m.on_line(self.modem.out.pop(0))
        self.m.on_line(f"TX 99 responding {PEER} {self.h.txdir}/99.wav 1568")
        self.assertNotIn(("responding", "ALFA"), self.h.air)

    def test_one_channel_is_the_call_of_today(self):
        self.call(("BRAVO",))
        self.step()
        self.assertEqual(self.h.tunes, ["BRAVO"])
        self.assertRegex(self.modem.sent[0], r"^LINK TSB SCAN \d+$")
        self.run_until(lambda: not self.h.claims)
        self.assertEqual(self.m.view()["rounds"], [])

    def test_a_refusal_by_the_called_station_ends_the_round(self):
        self.modem.far["ALFA"] = "twas"
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.calls(), ["ALFA"])
        self.assertEqual(self.view()["end"], "failed")
        self.assertIn("rejected", self.view()["why"])

    def test_faults_end_the_round(self):
        self.h.bad_tune = "BRAVO"
        self.call()
        self.run_until(self.ended)
        self.assertEqual((self.calls(), self.view()["end"]), (["ALFA"], "failed"))
        self.fresh()
        self.h.tuner_stuck = True
        self.call()
        self.run_until(self.ended)
        self.assertEqual((self.h.air, self.view()["end"]), ([], "failed"))
        self.fresh()
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"] and self.modem.out)
        self.m.on_line(self.modem.out.pop(0))
        self.assertEqual(self.c["ale"], "next")
        self.m.stop("gone", ok=False)
        self.assertEqual(self.view()["end"], "failed")
        self.assertEqual(self.h.claims, {})

    def test_a_keyer_that_does_not_answer_is_not_known(self):
        self.h.no_answer = True
        self.call()
        self.run_until(self.ended)
        self.assertEqual(self.results()["ALFA"], "not_known")
        self.assertEqual((self.calls(), self.view()["end"]), (["ALFA"], "failed"))

    def test_a_release_by_the_controller_shows_an_ended_round(self):
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"])
        self.h.release(self.c, "held past hold_s")
        self.assertEqual(self.view()["state"], "ended")
        self.assertIsNotNone(self.m.round_stopped("C-1"))

    def test_hold_s_does_not_cut_a_running_round(self):
        self.call()
        self.assertTrue(self.m.holds_link(self.c))
        self.run_until(self.ended)
        self.assertFalse(self.m.holds_link(self.c))

    def test_the_time_limit(self):
        self.modem.far["ALFA"] = "hang"
        self.call(max_s=60)
        t0 = self.t
        self.run_until(self.ended)
        self.assertLessEqual(self.t - t0, 62)
        self.assertEqual((self.calls(), self.view()["end"]), (["ALFA"], "failed"))
        self.assertIn("time limit", self.view()["why"])
        # No room for one more call: it is not started.
        self.fresh()
        self.call(max_s=45)
        self.run_until(lambda: self.calls() == ["ALFA"])
        self.step(20)
        self.run_until(self.ended)
        self.assertEqual(self.h.tunes, ["ALFA"])


class RoundStop(Base):
    def quiet_after(self, end):
        """The stop is made: the round is over, and nothing but a TWAS keys, also when EMCON is off again."""
        before = list(self.calls())
        self.h.emcon = False
        for _ in range(60):
            self.step()
        self.assertEqual(self.calls(), before)
        self.assertEqual(self.h.late, [])
        self.assertEqual(self.h.claims, {})
        self.assertEqual(self.view()["end"], end)
        self.assertNotIn("waits", self.results().values())
        self.assertEqual(len(self.m.last), 1, self.m.last)

    def stop(self):
        self.h.stopped = True
        self.m.release(self.c, "released", break_first=True)

    def between(self):
        self.call()
        self.run_until(lambda: self.calls() == ["ALFA"] and self.modem.out)
        self.m.on_line(self.modem.out.pop(0))  # no response, and the next channel is not begun yet
        self.assertEqual((self.c["ale"], self.calls()), ("next", ["ALFA"]))

    def test_emcon_between_two_channels(self):
        self.between()
        self.h.emcon_on()
        self.h.emcon_watch()
        self.assertEqual(self.view()["end"], "emcon")
        self.quiet_after("emcon")

    def test_emcon_between_two_channels_before_the_watch_sees_it(self):
        self.between()
        self.h.emcon_on()
        self.run_until(self.ended)  # the keyer refuses the next frame, and that ends the round
        self.quiet_after("emcon")

    def test_emcon_during_a_call(self):
        self.h.hold_key = True
        self.call()
        self.run_until(lambda: self.h.waiting is not None)
        self.h.emcon_on()
        self.h.emcon_watch()
        self.assertEqual(self.view()["end"], "emcon")
        self.h.finish()
        self.quiet_after("emcon")

    def test_emcon_while_listening(self):
        self.call()
        self.step()
        self.assertEqual(self.c["ale"], "linking")
        self.h.emcon_on()
        self.h.emcon_watch()
        self.quiet_after("emcon")
        self.assertEqual(self.h.air, [])

    def test_stop_between_two_channels(self):
        self.between()
        self.stop()
        self.quiet_after("stopped")

    def test_stop_in_the_tuner_wait(self):
        self.h.tuner_stuck = True
        self.call()
        self.step()
        self.assertEqual(self.c["ale"], "tuner")
        self.stop()
        self.h.tuner_stuck = False
        self.quiet_after("stopped")
        self.assertEqual(self.h.air, [])

    def test_stop_before_the_first_tune(self):
        self.call()
        self.stop()
        self.quiet_after("stopped")
        self.assertEqual(self.h.tunes, [])

    def test_stop_during_a_call(self):
        self.h.hold_key = True
        self.call()
        self.run_until(lambda: self.h.waiting is not None)
        self.stop()
        self.assertEqual(self.results()["ALFA"], "not_known")
        self.h.finish()
        self.assertEqual(self.results()["ALFA"], "no_answer")
        self.quiet_after("stopped")

    def test_stop_with_the_frame_announced_and_not_ordered(self):
        self.call()
        self.step()
        self.assertIn("calling", self.modem.out[0])
        self.stop()
        self.quiet_after("stopped")
        self.assertEqual(self.h.air, [])

    def test_stop_in_the_order_thread(self):
        """The order waits in its thread (the tuner) when the stop comes: round_stopped refuses it there."""
        self.call()
        self.step()
        ask = self.h.ask_thread

        def late(*args):
            self.stop()
            ask(*args)
        self.h.ask_thread = late
        self.step()
        self.h.ask_thread = ask
        self.quiet_after("stopped")
        self.assertEqual(self.h.air, [])

    def test_any_mix_ends_and_holds_the_promises(self):
        """Random channels, faults and stops: always an end in time, one call a channel at most, only listed channels,
        nothing but a TWAS after a stop."""
        ends = set()
        for seed in range(600):
            rng = random.Random(seed)
            self.fresh()
            labels = rng.sample(LABELS, rng.randint(2, 4))
            self.modem.far = {x: rng.choice(("", "", "", "answer", "twas", "hang")) for x in LABELS}
            self.modem.busy = {x: rng.choice((0, 0, 1, 2)) for x in LABELS}
            self.h.hold_key = rng.random() < 0.3
            self.h.no_answer = rng.random() < 0.05
            self.h.bad_tune = rng.choice((None,) * 9 + LABELS)
            self.call(labels)
            t0, steps = self.t, 0
            stop_at = rng.choice((None, rng.randint(1, 40)))
            kind = rng.choice((self.stop, self.h.emcon_on))
            while not (self.view()["state"] == "ended" and (not self.h.claims or self.view()["end"] == "linked")):
                steps += 1
                self.assertLess(self.t - t0, 300 + 40, f"seed {seed}: {self.view()} {self.c}")
                if steps == stop_at:
                    kind()
                elif self.h.emcon and rng.random() < 0.3:
                    self.h.emcon_watch()
                if self.h.waiting is not None and rng.random() < 0.3:
                    self.h.finish()
                self.step(rng.choice((0.2, 0.5, 3)))
            for _ in range(20):
                if self.h.waiting is not None:
                    self.h.finish()
                self.step()
            calls = self.calls()
            self.assertEqual(self.h.late, [], f"seed {seed}")
            self.assertEqual(len(calls), len(set(calls)), f"seed {seed}: {calls}")
            self.assertTrue({ch for _, ch in self.h.air} <= set(labels), f"seed {seed}")
            self.assertTrue(set(self.h.tunes) <= set(labels), f"seed {seed}")
            self.assertFalse({"waits", "listening", "calling"} & set(self.results().values()), f"seed {seed}")
            ends.add(self.view()["end"])
        self.assertEqual(ends, {"linked", "no_answer", "stopped", "emcon", "failed"})


@unittest.skipUnless(os.path.exists(ALE_LINK), f"{ALE_LINK} is not built")
class RoundOnAir(unittest.TestCase):
    """Two real ale-link programs: this station under the link control, frames as WAVs played by the stand-in host,
    and a far station that hears and is heard on BRAVO only. 48 kHz audio with noise, in real time."""
    BLOCK = 480  # 10 ms

    def setUp(self):
        base = os.environ.get("TMPDIR") or os.path.join(REPO, ".tmp")
        os.makedirs(base, exist_ok=True)
        self.root = tempfile.mkdtemp(prefix="ale-round-air.", dir=base)
        self.addCleanup(shutil.rmtree, self.root, ignore_errors=True)

    def test_link_on_the_second_channel(self):
        import socket
        import subprocess
        ports = []
        for _ in range(2):
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                ports.append(s.getsockname()[1])
        h = Host(self.root, LABELS[:3])
        m = h.m = ale_ctl.Manager(h)
        ra, wa = os.pipe()
        p = m.proc = ale_ctl.Proc(SVC, ME, [ALE_LINK, "--self", ME, "--control", f"127.0.0.1:{ports[0]}", "--tx-dir",
                                            h.txdir, "--rate", "48000"], None, os.path.join(self.root, "a.log"))
        p.stdin = ra
        p.start(time.monotonic())
        os.close(ra)
        self.addCleanup(p.stop)
        far = subprocess.Popen([ALE_LINK, "--self", PEER, "--control", f"127.0.0.1:{ports[1]}", "--rate", "48000"],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.addCleanup(lambda: (far.kill(), far.wait(), far.stdin.close(), far.stdout.close()))
        os.set_blocking(far.stdout.fileno(), False)
        os.set_blocking(wa, False)
        rng, keys, play, done = random.Random(7), [], [], []
        noise = [array.array("h", [int(rng.gauss(0, 300)) for _ in range(self.BLOCK)]) for _ in range(64)]

        def ask(tag, n, order, timeout):
            with wave.open(order["wav"]) as w:
                audio = array.array("h", w.readframes(w.getnframes()))
            keys.append((m.frames[n]["state"], order["channel"], time.monotonic()))
            play.append([n, order["channel"], audio, 0])
        h.ask_thread = ask
        tunes, tune = [], h.claim_tune
        h.claim_tune = lambda c, row: (tunes.append((row["label"], time.monotonic())), tune(c, row))[1]
        c = {"claim": "C-1", "radio": "radio", "owner": "core", "service": SVC, "kind": "operator", "caller": True,
             "channel": "ALFA", "to": PEER, "generation": "2g", "granted": True, "since_mono": time.monotonic(),
             "keyed": False}
        buf, start, nxt, n, asked = bytearray(), time.monotonic(), time.monotonic(), 0, False
        while time.monotonic() - start < 90:
            now = time.monotonic()
            self.assertIsNone(p.poll(now, ports[0]))
            if p.connected():
                for line in p.lines():
                    m.on_line(line)
            if not asked and now - start > 4:  # quiet for long on the channel before: that listen must not count
                asked, h.claims["radio"] = True, c
                self.assertIsNone(m.round_refusal(SVC, PEER, ["ALFA", "BRAVO", "CHARLIE"], 300))
                m.round_begin(c, ["ALFA", "BRAVO", "CHARLIE"], 300)
            m.round_watch(now)
            m.claims(now)
            while done:
                m.order_done(*done.pop())
            while nxt <= time.monotonic():
                nxt += self.BLOCK / 48000
                n += 1
                try:
                    buf += far.stdout.read(65536) or b""
                except BlockingIOError:
                    pass
                a, b = noise[n % 64], noise[(n * 7 + 3) % 64]
                on_far = (h.at or {}).get("channel") == "BRAVO"
                if play:
                    k, ch, audio, at = play[0]
                    part = audio[at:at + self.BLOCK]
                    a = array.array("h", bytes(2 * self.BLOCK))  # half duplex: deaf while keyed
                    if ch == "BRAVO":
                        b = array.array("h", [max(-32768, min(32767, x + y)) for x, y in
                                              zip(b, part + array.array("h", bytes(2 * (self.BLOCK - len(part)))))])
                    play[0][3] += self.BLOCK
                    if play[0][3] >= len(audio):
                        play.pop()
                        done.append((k, True, {"ok": True, "exit": 0, "keyed": True, "played_end": time.time(),
                                               "seconds": len(audio) / 48000}, None))
                if len(buf) >= 2 * self.BLOCK:
                    sig = array.array("h", bytes(buf[:2 * self.BLOCK]))
                    del buf[:2 * self.BLOCK]
                    b = array.array("h", bytes(2 * self.BLOCK))
                    if on_far and not play:
                        a = array.array("h", [max(-32768, min(32767, x + y)) for x, y in zip(a, sig)])
                for fd, x in ((wa, a), (far.stdin.fileno(), b)):
                    try:
                        os.write(fd, x.tobytes())
                    except BlockingIOError:
                        pass
            if asked and m.rounds[0]["view"]["end"]:
                break
            time.sleep(0.003)
        os.close(wa)
        v = m.view()["rounds"][0]
        self.assertEqual(v["end"], "linked", v)
        self.assertEqual([(s, ch) for s, ch, _ in keys],
                         [("calling", "ALFA"), ("calling", "BRAVO"), ("acknowledging", "BRAVO")])
        for (label, at), key in zip(tunes, keys):
            self.assertEqual(label, key[1])
            self.assertGreaterEqual(key[2] - at, 2.5, "the full listen on the new channel")
        print("on the air:", [(s, ch, round(t - start, 1)) for s, ch, t in keys], file=sys.stderr)


if __name__ == "__main__":
    unittest.main()

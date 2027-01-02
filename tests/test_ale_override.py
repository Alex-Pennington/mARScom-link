#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The operator's order on ale-link's control line (LINK-OVERRIDE, MIL-STD-188-141B A.5.4.7.3), with one
real ale-link under --tx-dir and made noise on its receive input, in real time. No radio.

  cmake --build build --target ale-link
  python3 -I tests/test_ale_override.py
"""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_ale_link as base  # noqa: E402


class OverrideTest(base.TxDirTest):
    def test_the_ordered_call_goes_without_listening_and_only_once(self):
        time.sleep(0.2)  # the floor is not learned yet: the channel is not known, and not clear
        self.c.send("STATUS")
        _, line = self.c.wait(r"^STATUS ", 3)
        self.assertNotIn("chan=clear", line)
        start = time.time()
        self.c.send("LINK-OVERRIDE TSB")
        t, fr = self.tx(start)
        self.assertLess(t - start, 1.0, "no listen before transmit")
        self.c.send("STATUS")
        _, line = self.c.wait(r"^STATUS ", 3, start)
        self.assertIn("override=operator:TSB", line)
        self.c.send(f"TXFAIL {fr['n']} EMCON")
        self.c.wait(r"^FAILED TSB", 3, start)
        again = time.time()
        self.c.send("STATUS")
        _, line = self.c.wait(r"^STATUS ", 3, again)
        self.assertNotIn("override=", line)
        self.c.send("LINK TSB")
        t2, _ = self.tx(again)
        self.assertGreaterEqual(t2 - again, 0.9, "the next call listens")

    def test_the_order_ends_with_its_client(self):
        time.sleep(2.5)
        port = self.c.s.getpeername()[1]
        other = base.Control(port)
        other.send("HOLD")
        self.assertIsNotNone(other.wait(r"^HELD", 5)[1])
        orderer = base.Control(port)
        orderer.send("LINK-OVERRIDE TSB")
        time.sleep(0.3)
        orderer.s.shutdown(socket.SHUT_RDWR)  # close() alone leaves it open while its reader waits in recv
        time.sleep(0.3)
        start = time.time()
        self.c.send("STATUS")
        _, line = self.c.wait(r"^STATUS ", 3, start)
        self.assertNotIn("override=", line)
        other.close()

    def status(self, after):
        self.c.send("STATUS")
        _, line = self.c.wait(r"^STATUS ", 3, after)
        return line

    def test_not_clear_while_the_silence_is_not_counted(self):
        # A.5.4.7: audio that may be late (another transmitter's key, a dial change) does not read clear.
        time.sleep(2.5)
        self.assertIn("chan=clear", self.status(time.time()))
        for commands in (("LOCAL-TX ON", "LOCAL-TX OFF"), ("DIAL-CHANGED made/USB",)):
            for command in commands:
                self.c.send(command)
            time.sleep(0.5)
            self.assertNotIn("chan=clear", self.status(time.time()), commands)
            time.sleep(2.5)
            self.assertIn("chan=clear", self.status(time.time()), commands)

    def test_not_clear_while_a_hold_waits_for_a_block(self):
        time.sleep(2.5)
        after = time.time()
        self.c.s.sendall(b"HOLD\nSTATUS\n")
        _, line = self.c.wait(r"^STATUS ", 3, after)
        if "wait=audio" in line:
            self.assertNotIn("chan=clear", line)

    def test_only_one_address_and_no_other_argument(self):
        for command in ("LINK-OVERRIDE AAA,BBB", "LINK-OVERRIDE TSB AQC 1", "LINK-OVERRIDE TSB VISIT 5000"):
            start = time.time()
            self.c.send(command)
            self.assertIsNotNone(self.c.wait(r"^ERROR", 3, start)[1], command)


def load_tests(loader, tests, pattern):
    # Only the cases here: TxDirTest's own run from test_ale_link.py.
    suite = unittest.TestSuite()
    for name in loader.getTestCaseNames(OverrideTest):
        if name in OverrideTest.__dict__:
            suite.addTest(OverrideTest(name))
    return suite


if __name__ == "__main__":
    unittest.main(verbosity=2)

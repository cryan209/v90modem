import unittest
from contextlib import redirect_stdout
from io import StringIO

from summarize import apple, cx, summarize

DIAL = b"\n[   5.20] >> ATDT123\n"
REPORT = (b"\n[  55.20] >> AT&V1\nLAST TX rate 26400\rLAST RX rate 52000\r"
          b"Local Retrain 0\rRemote Retrain 2\r")
FRAME = bytes.fromhex("7e ff 7d23 c021 7d21 7d21 7d20 7d24 d1b5 7e")


class SummaryTest(unittest.TestCase):
    def test_retries(self):
        row = apple("""[BENCH] attempt 1
[BENCH] attempt 1: USB IN silent at start; resetting the device
usb reset ok /dev/test
[BENCH] attempt 2
[BENCH] attempt 2: TX bursts in CM; hung up; resetting the device and redialling
[BENCH] attempt 3
[BENCH] attempt 3: TX bursts in Ri; hung up; resetting the device and redialling
[BENCH] attempt 4
[BENCH] attempt 4: SIT before answer (misdial); redialling
[BENCH] attempt 5
[ME] V.90 analogue: Tone B; §9.5.2 retrain 1 (3200/21600)
[TRACE +123ms] V90 retrain attempt=1 profile=3200/21600
[ME] V.90 analogue startup complete after B1d (upstream V.34 24000 bps, downstream PCM 45333 bps)
PPP verified: exact_echo_cookie=1
""".encode())
        self.assertEqual((row['silent'], row['sit'], row['resets'], row['retrains']), (1, 1, 1, 1))
        with redirect_stdout(StringIO()) as output:
            summarize("Apple", [row, apple(b"[BENCH] attempt 1\nPPP verified: exact_echo_cookie=0")])
        for value in ("PPP 1/2", "burst redials 2 on 1 call", "down bps: 45333 x1", "up bps: 24000 x1"):
            self.assertIn(value, output.getvalue())

    def test_last_attempt(self):
        row = apple(b"[BENCH] attempt 1\nPPP verified: exact_echo_cookie=1\n[BENCH] attempt 2\n")
        self.assertFalse(row['ppp'])
        self.assertTrue(row['incomplete'])

    def test_serial(self):
        connected = DIAL + b"\r\nCONNECT 52000\r\n"
        row = cx(connected + FRAME + REPORT)
        self.assertTrue(row['ppp'])
        self.assertEqual((row['down'], row['up'], row['local'], row['remote']), (52000, 26400, 0, 2))
        bad = cx(connected + FRAME.replace(b'\xd1', b'\xd2'))
        self.assertTrue(bad['flags'])
        self.assertFalse(bad['ppp'])
        self.assertIsNone(bad['local'])
        busy = cx(DIAL + b"BUSY\r" + REPORT)
        self.assertIsNone(busy['down'])
        self.assertIsNone(busy['remote'])
        with self.assertRaises(ValueError):
            cx(b"ATI3\rOK")


if __name__ == "__main__":
    unittest.main()

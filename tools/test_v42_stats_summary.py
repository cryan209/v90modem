#!/usr/bin/env python3
"""V42STAT reporting: legacy logs, recovery periods, and selective counters."""
import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from v42_stats_summary import summarise


ROW = ("[V42STAT] answerer rate=48000 k=15/15 n401=128/128 | "
       "tx I=1 (0 retx) 128 oct/s rx I=1 128 oct/s RR=1 | "
       "line: I 3% ctrl 1% idle-window 0% idle-busy 0% idle-nodata 96% idle-other 0% | "
       "ack rtt ms n=1 avg 20 min 20 max 20 outstanding<=1"
       " | err badfcs=1 rej rx=2 tx=3 t401=4")


class StatsTest(unittest.TestCase):
    def report(self, lines):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log"
            path.write_text("\n".join(lines) + "\n")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                summarise(path)
            return out.getvalue()

    def test_legacy(self):
        out = self.report([ROW])
        self.assertIn("bad FCS=1, REJ rx/tx=2/3, T401=4", out)
        self.assertNotIn("selective recovery", out)

    def test_selective_includes_idle(self):
        idle = ROW.replace("128 oct/s", "0 oct/s")
        out = self.report([ROW + " | srej rx=1 tx=2 retx=1",
                           idle + " | srej rx=3 tx=4 retx=2", ROW])
        self.assertIn("bad FCS=3, REJ rx/tx=6/9, T401=12", out)
        self.assertIn("SREJ rx/tx=4/6, selective retransmits=3 (2/3 periods)", out)


if __name__ == "__main__":
    unittest.main()

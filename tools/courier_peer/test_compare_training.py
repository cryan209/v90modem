"""Self-contained regression for the training-tap comparator."""
import json
import random
import tempfile
import unittest
from pathlib import Path
from compare_training import attempts, capture, compare


class TrainingTest(unittest.TestCase):
    def test_disjoint_alignment(self):
        rng = random.Random(42)
        x = bytes(rng.randrange(256) for _ in range(5000))
        # Second trace is 17 samples later than true alignment.
        raw = x + x
        result = compare(raw, (0, 4900), (5017, 9917))
        self.assertEqual(result["alignment_samples"], -17)
        self.assertEqual(result["fit_matches"], result["fit_samples"])
        self.assertEqual(result["held_out_matches"], result["held_out_samples"])
        # A single held-out changed codeword must not change the fit.
        damaged = bytearray(raw)
        damaged[5000+4000] ^= 1
        result = compare(damaged, (0, 4900), (5017, 9917))
        self.assertEqual(result["alignment_samples"], -17)
        self.assertEqual(result["held_out_matches"], result["held_out_samples"]-1)

    def test_incomplete_attempt_and_reneg(self):
        def attempt(t, complete):
            lines = [f"[TRACE +{t+i*1000}ms] V90 tx stage -> {p}"
                     for i,p in enumerate(("Sd","TRN1d","DIL","Ri","TRN2d"))]
            lines += ["[V90] Phase 4: CPt accepted; TRN2d (3996 mapped symbols, D=24, K=19)"]
            if complete:
                lines += [f"[TRACE +{t+5000}ms] V90 tx stage -> DATA"]
            return "\n".join(lines)
        log = "\n".join((attempt(0,False),attempt(8000,True),attempt(16000,True),
                         "[TRACE +24000ms] V90 tx stage -> TRN2d",
                         "[TRACE +25000ms] V90 tx stage -> DATA"))
        result=attempts(log)
        self.assertEqual([r["number"] for r in result],[2,3])
        self.assertEqual([r["trn2d"] for r in result],[3996,3996])

    def test_capture_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/"x.g711"
            p.write_bytes(b"abc")
            status={"state":"complete","error":0,"rejected_bytes":0,
                    "offered_bytes":3,"accepted_bytes":3,"written_bytes":3}
            side=p.with_suffix(".g711.status.json")
            side.write_text(json.dumps(status))
            self.assertEqual(capture(p),b"abc")
            status["rejected_bytes"]=1
            side.write_text(json.dumps(status))
            with self.assertRaises(ValueError):
                capture(p)


if __name__ == "__main__":
    unittest.main()

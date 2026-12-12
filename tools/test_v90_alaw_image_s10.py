#!/usr/bin/env python3
"""V.250 §6.3.12 on the PCMU receive leg of a captured V.90 call."""

import os
from pathlib import Path
import subprocess
import tempfile


FIXTURE = Path('reference-data/artifacts/diva-v90d-ulaw-alaw-image')
CONNECTED = 'V90 enter DATA after B1'
EXPIRED = 'no line signal for 500 ms after data mode (S10=5)'
LATCHED = 'RX A-law image: 16000 codes in a row'


def main():
    rx = (FIXTURE / 'live-rx.g711').read_bytes()[:26 * 8000]
    # Start halfway through a 20 ms RX block, well after B1. Replace, rather
    # than insert, samples so that the captured echo reference stays aligned.
    start = 25 * 8000 + 80
    env = dict(os.environ, ME_MODE='v90', ME_V90_MAX_TX_DBM0_CODE='21',
               ME_V90_TRN2D_SYMBOLS='6000', ME_V90_DIL_AUTOTERMINATE_CYCLES='0',
               V90_INFO0D_B39='0', VPCM_ME_VERBOSE='1')
    with tempfile.TemporaryDirectory() as tmp:
        case = Path(tmp)
        (case / 'live-tx.g711').symlink_to((FIXTURE / 'live-tx.g711').resolve())
        for ms, image, expires in [(498, True, False), (502, True, True), (502, False, False)]:
            # G.711 Tables 1a/2a: A-law idle (+/-8) re-encoded in mu-law.
            idle = bytes.fromhex('fe 7e') * (ms * 4)
            tap = case / 'live-rx.g711'
            tap.write_bytes(rx[:start] + idle + rx[start + len(idle):])
            result = subprocess.run(
                ['./v90_engine_replay', str(tap), 'ulaw', '--fast', '--sync',
                 '--echo-ref', '--sip-answer', '--at', 'ATS10=5',
                 '--pty-link', str(case / 'pty')],
                env=dict(env, ME_RX_ALAW_IMAGE=str(int(image))), check=False,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            )
            log = result.stdout
            connected = log.find(CONNECTED)
            expired = log.find(EXPIRED)
            if (result.returncode or connected < 0 or (LATCHED in log) != image
                    or (expired > connected) != expires
                    or ('state=DATA modulation=V90' in log) == expires):
                print(log)
                raise SystemExit(f'FAIL: {ms} ms, A-law image={image}, expected S10 expiry={expires}')
            print(f'PASS: {ms} ms, A-law image={image}, S10 expired={expires}')


if __name__ == '__main__':
    main()

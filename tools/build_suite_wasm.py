#!/usr/bin/env python3
"""Build the browser test suite: engine_pair_test and v90_engine_peer as WASM.

Two modules, written to web/modem-lab/dist/suite/:

  suite-driver.mjs/.wasm  engine_pair_test.c unchanged but for spawn(), plus
                          web/modem-lab/suite/suite_driver.c
  suite-peer.mjs/.wasm    the whole engine (SRCS less sip_modem.c), all of
                          SpanDSP, v90_engine_peer.c without main(), and
                          web/modem-lab/suite/suite_peer.c (with the lab's
                          analogue line, web/modem-lab/wasm/line_model.c)

web/modem-lab/suite/suite-runner.mjs joins them; docs/labs.md says what it
can and cannot run.  Objects are cached under reference-data/artifacts/
and never mixed with native ones.  Requires Emscripten 4.0.16 (EMCC).

Fax rows are out of scope: SpanDSP's T.4/T.42 code is compiled against the
host's libtiff/libjpeg headers but not linked, so those symbols stay
undefined and abort if a fax path is ever reached.  The link step fails if
anything else is left undefined.
"""
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SUITE = ROOT / 'web/modem-lab/suite'
OUT = ROOT / 'web/modem-lab/dist/suite'
BUILD = ROOT / 'reference-data/artifacts/wasm-suite-build'
EMCC = os.environ.get('EMCC', shutil.which('emcc') or 'emcc')
# Headers only (declarations for SpanDSP's fax/image code); never linked.
HOST_INCLUDES = [p for p in ('/opt/homebrew/opt/libtiff/include', '/opt/homebrew/opt/jpeg-turbo/include',
                             '/usr/local/include', '/usr/include') if Path(p, 'tiffio.h').exists() or Path(p, 'jpeglib.h').exists()]
UNDEFINED_OK = re.compile(r'^(TIFF|_TIFF|jpeg_|tj)')


def main():
    BUILD.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    db = subprocess.run(['make', '-pn'], cwd=ROOT, capture_output=True, text=True).stdout
    engine = [s for s in re.search(r'^SRCS :?= (.+)$', db, re.M)[1].split() if s != 'sip_modem.c']
    spandsp = [p for p in sorted((ROOT/'spandsp-master/src').glob('*.c')) if not p.name.startswith('make_')]
    peer_sources = [ROOT/s for s in engine] + spandsp + [ROOT/'v90_engine_peer.c', SUITE/'suite_peer.c', ROOT/'web/modem-lab/wasm/line_model.c']
    driver_sources = [ROOT/'engine_pair_test.c', ROOT/'fdm_bank.c', SUITE/'suite_driver.c']
    flags = ['-O0', '-g0', '-I'+str(SUITE), '-I'+str(ROOT), '-I'+str(ROOT/'spandsp-master/src'),
             '-I'+str(ROOT/'port'), *['-I'+p for p in HOST_INCLUDES],
             '-include', str(SUITE/'suite_config.h'), '-DDI_EXTERNAL_READER', '-DV90_ENGINE_PEER_NO_MAIN',
             '-Wno-unused-command-line-argument', '-w']
    headers = sorted(ROOT.glob('*.h')) + sorted((ROOT/'spandsp-master/src').rglob('*.h')) \
        + sorted(SUITE.glob('*.h')) + sorted((ROOT/'web/modem-lab/wasm').glob('*.h'))
    digest = hashlib.sha256(' '.join(flags).encode())
    for p in headers:
        digest.update(p.read_bytes())
    header_key = digest.hexdigest()

    def compile_one(source):
        obj = BUILD / (str(source.relative_to(ROOT)).replace('/', '_')+'.o')
        key = hashlib.sha256(header_key.encode()+source.read_bytes()).hexdigest()
        stamp = obj.with_suffix('.key')
        if not obj.exists() or not stamp.exists() or stamp.read_text() != key:
            result = subprocess.run([EMCC, *flags, '-c', str(source), '-o', str(obj)], capture_output=True, text=True)
            if result.returncode:
                raise RuntimeError(str(source)+'\n'+result.stderr)
            stamp.write_text(key)
        return str(obj)

    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        peer_objects = list(pool.map(compile_one, peer_sources))
        driver_objects = list(pool.map(compile_one, driver_sources))

    common = ['-O0', '-sMODULARIZE=1', '-sEXPORT_ES6=1', '-sALLOW_MEMORY_GROWTH=1',
              '-sINITIAL_MEMORY=67108864', '-sSTACK_SIZE=4194304', '-sFORCE_FILESYSTEM=1',
              '-sENVIRONMENT=web,worker,node']
    peer = subprocess.run([EMCC, *peer_objects, *common, '-sEXPORT_NAME=createSuitePeer',
                           '-sERROR_ON_UNDEFINED_SYMBOLS=0', '-sWARN_ON_UNDEFINED_SYMBOLS=1',
                           '-sEXPORTED_FUNCTIONS=["_peer_setup","_peer_frame","_peer_finish","_peer_is_linear","_peer_events","_peer_ring","_peer_connected","_peer_disconnected","_suite_line_config","_di_reader_step","_malloc","_free"]',
                           '-sEXPORTED_RUNTIME_METHODS=["FS","ENV","HEAPU8","HEAP16","stringToUTF8","lengthBytesUTF8"]',
                           '-o', str(OUT/'suite-peer.mjs')], capture_output=True, text=True)
    undefined = sorted(set(re.findall(r'undefined symbol: (\w+)', peer.stderr)))
    unexpected = [u for u in undefined if not UNDEFINED_OK.match(u)]
    if peer.returncode or unexpected:
        sys.exit('peer link failed\n' + peer.stderr[-4000:] + ('\nunexpected undefined: '+' '.join(unexpected) if unexpected else ''))
    subprocess.run([EMCC, *driver_objects, *common, '-sEXPORT_NAME=createSuiteDriver', '-sINVOKE_RUN=0',
                    '-sEXIT_RUNTIME=1', '-sEXPORTED_RUNTIME_METHODS=["FS","ENV","callMain"]',
                    '-o', str(OUT/'suite-driver.mjs')], check=True)
    for loader in (OUT/'suite-peer.mjs', OUT/'suite-driver.mjs'):
        loader.write_text('\n'.join(line.rstrip() for line in loader.read_text().splitlines()).rstrip()+'\n')
    provenance = {
        'compiler': subprocess.check_output([EMCC, '--version'], text=True).splitlines()[0],
        'flags': [f.replace(str(ROOT), '$REPO') for f in flags],
        'undefined_fax_symbols': undefined,
        'sources': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in peer_sources + driver_sources},
        'headers_sha256': header_key,
    }
    (OUT/'build-info.json').write_text(json.dumps(provenance, indent=2)+'\n')
    # The panel reads tests/fast.list live when the repository is served
    # (make labs); this copy is its fallback.
    rows = subprocess.run(['node', '--input-type=module', '-e',
                           "import {engineRows} from './web/modem-lab/dist/suite/suite-runner.mjs';"
                           "import fs from 'node:fs';"
                           "process.stdout.write(JSON.stringify(engineRows(fs.readFileSync('tests/fast.list','utf8'))))"],
                          cwd=ROOT, capture_output=True, text=True, check=True).stdout
    (OUT/'rows.json').write_text(rows+'\n')
    print('Built', OUT/'suite-peer.wasm', 'and', OUT/'suite-driver.wasm')


if __name__ == '__main__':
    main()

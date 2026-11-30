import subprocess,json,time,sys,hashlib
from pathlib import Path
root=Path('/home/ivy/robotics/FALCON-deploy');ev=root/'evidence/remote-disconnect-validation';base=root.parent/'FALCON-remote-baseline-7dcb8c6'
frozen=json.loads((ev/'frozen-candidate.json').read_text())['files']
def check():assert all(hashlib.sha256((root/p).read_bytes()).hexdigest()==h for p,h in frozen.items())
def run(name,cmd):
    check();start=time.monotonic()
    with (ev/(name+'-console.log')).open('x') as log:r=subprocess.run(cmd,cwd=root,stdout=log,stderr=subprocess.STDOUT)
    print(name,r.returncode,'wall',time.monotonic()-start,flush=True);return r.returncode
series=json.loads((ev/'series-summary.json').read_text())
assert len(series)==10
assert all(r['summary']['experiment_status']=='PASS' for r in series[:6])
prefix=['unshare','-Urn','bash','-lc']
baselinecmd=prefix+['ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" "$@"','falcon','evidence/remote-disconnect-validation/tools/run_baseline.py','--variant','M','--seconds','40','--remote-scenario','dropout','--grounded','--release-at','11.0','--observe-after-s','6','--output',str(ev/'B-forward')]
run('B-forward',baselinecmd)
s=json.loads((ev/'B-forward/summary.json').read_text());assert s['sim']['fall'] and s['controller']['result']['status']=='FAIL'
check()
testcmd=prefix+['ip link set lo up; export FALCON_NATIVE_TESTS=1; exec scripts/test.sh --split-files --output-dir evidence/remote-disconnect-validation/final-regression -- -q']
assert run('final-regression',testcmd)==0
assert json.loads((ev/'final-regression/summary.json').read_text())['counts']['skipped']==0
normalcmd=prefix+['ip link set lo up; source scripts/common.sh; exec "$FALCON_PYTHON" scripts/dds_sim2sim.py --variant M --seconds 600 --scenario motion --grounded --release-at 11.0 --output evidence/remote-disconnect-validation/M-normal-600']
assert run('M-normal-600',normalcmd)==0
s=json.loads((ev/'M-normal-600/summary.json').read_text());assert s['experiment_status']=='PASS';c=s['controller']['result'];assert c['successful_cycles']==30000 and c['failed_cycles']==0 and c['skipped_cycles']==0
check();print('ALL REQUIRED SERIAL RUNS COMPLETE',flush=True)

"""Hash all retained final-round data, including failed/invalid runs."""
from pathlib import Path
import hashlib,json,subprocess
root=Path(__file__).resolve().parents[3];ev=root/'evidence/final-remote-validation'
tracked=set(subprocess.check_output(['git','ls-files','-z'],cwd=root).decode().split('\0'))
rows=[]
for p in sorted(ev.rglob('*')):
    if not p.is_file() or '__pycache__' in p.parts or p.name in ['raw-artifacts.json','final-changes.patch','delivery-check.json']:continue
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    name=str(p.relative_to(root));rows.append(dict(path=name,bytes=p.stat().st_size,sha256=h.hexdigest(),in_git=name in tracked))
result=dict(base='8b58a36',scope='All retained final-remote-validation data; previous rounds remain in place. Excludes this self-manifest, final patch and mutable delivery check to avoid recursive hashes.',
            files=rows,total_bytes=sum(r['bytes'] for r in rows),real_robot_authorized=False)
(ev/'raw-artifacts.json').write_text(json.dumps(result,indent=2)+'\n')
print('inventoried',len(rows),'files',result['total_bytes'],'bytes')

"""Package only the self-contained new prototype, its provenance and actual evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT=Path(__file__).resolve().parents[1]


def package(destination):
    destination=Path(destination).resolve()
    files=[]
    for path in (ROOT/'safe_improvement').rglob('*'):
        if not path.is_file():continue
        parts=path.relative_to(ROOT/'safe_improvement').parts
        if {'development','__pycache__','build','install','log'} & set(parts) or path.suffix=='.pyc':continue
        if any(p.startswith('local_') for p in parts):continue
        files.append(path)
    for name in ('__init__.py','policy_search.py'):
        files.append(ROOT/'navigation_2d/navlab_agent_v2'/name)
    for name in ('audit_safenavlab_release.py','summarize_safenavlab.py','package_safenavlab.py','run_safenavlab_contact_control.py','build_safenavlab_trace.py','build_safenavlab_report.py'):
        files.append(ROOT/'tools'/name)
    report=ROOT/'output/pdf/SafeNavLab_Project_Report.pdf'
    if report.exists():files.append(report)
    manifest={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}
    destination.parent.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(destination,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
        for path in sorted(files):archive.write(path,path.relative_to(ROOT).as_posix())
        archive.writestr('PACKAGE_SHA256.json',json.dumps(manifest,indent=2)+'\n')
        archive.writestr('README_FIRST.txt','SafeNavLab by stella星\nStart with safe_improvement/README.md and COMPANY_BRIEF.md.\nActual experiment results: safe_improvement/RESULTS.md\nRun from the extracted root: python tools/audit_safenavlab_release.py safe_improvement/results/ros_release_20261211\n')
    with zipfile.ZipFile(destination) as archive:
        if archive.testzip() is not None:raise ValueError('Archive CRC failed')
        for name,sha in manifest.items():
            if hashlib.sha256(archive.read(name)).hexdigest()!=sha:raise ValueError('Archive bytes changed')
    print(json.dumps(dict(path=str(destination),files=len(files),bytes=destination.stat().st_size,sha256=hashlib.sha256(destination.read_bytes()).hexdigest()),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('destination');a=p.parse_args();package(a.destination)

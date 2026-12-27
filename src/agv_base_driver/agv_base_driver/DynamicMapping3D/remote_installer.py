"""Strictly scoped installer/rollback, executed with python -B over ordinary SSH."""
import argparse
import ast
import base64
from datetime import datetime,timezone
import hashlib
import json
import os
from pathlib import Path,PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import zipfile


def sha(data): return hashlib.sha256(data).hexdigest()


def target(root,name):
    path=PurePosixPath(name)
    if (path.is_absolute() or '..' in path.parts or '\\' in name or ':' in name
            or len(path.parts)<2 or path.parts[0]!='DynamicMapping3D'):
        raise ValueError('Unsafe deployment path: '+name)
    result=root.joinpath(*path.parts)
    if not result.resolve().is_relative_to((root/'DynamicMapping3D').resolve()):
        raise ValueError('Deployment path escaped the independent folder')
    current=result
    while current != root:
        if current.is_symlink(): raise ValueError('Symlink deployment target: '+name)
        current=current.parent
    return result


def protected(root):
    result={}
    for p in (root/'FirstAutoTestV8').rglob('*'):
        if (p.is_file() and p.suffix in ('.py','.md','.json')
                and not any(part in ('.git','logs','__pycache__') for part in p.parts)):
            result[p.relative_to(root).as_posix()]=sha(p.read_bytes())
    return result


def validate_bundle(path):
    with zipfile.ZipFile(path) as archive:
        manifest=json.loads(archive.read('manifest.json'))
        if manifest.get('owner')!='DynamicMapping3D' or manifest.get('version')!=1 or not manifest.get('files'):
            raise ValueError('Invalid independent module bundle')
        data={}
        for row in manifest['files']:
            name=row['path']
            target(Path('/workspace'),name)
            p=PurePosixPath(name)
            owned = len(p.parts)==2 or p.parts[1]=='head_lidar'
            excluded={'__pycache__','.pytest_cache','_deploy','_backups','_artifacts','runs','logs','backups','build'}
            allowed=(p.suffix in ('.py','.md','.ps1')
                     or p.name.endswith('config.example.json')
                     or (p.parts[1]=='head_lidar' and
                         (p.suffix in ('.cpp','.html','.js','.css') or p.name=='CMakeLists.txt'
                          or ('fixtures' in p.parts and p.suffix=='.json')
                          or (len(p.parts)==3 and p.name.startswith('_native.') and p.suffix=='.so'))))
            if not owned or not allowed or any(part in excluded for part in p.parts):
                raise ValueError('Bundle contains non-source or runtime data')
            if name in data: raise ValueError('Duplicate bundle file')
            value=archive.read(name)
            if sha(value)!=row['sha256']: raise ValueError('Bundle checksum mismatch')
            if name.endswith('.py'): ast.parse(value.decode('utf-8'),filename=name)
            data[name]=value
        return manifest,data


def inspect(root,manifest):
    if not (root/'FirstAutoTestV8/main.py').is_file():
        raise ValueError('Remote root does not contain the existing FirstAutoTestV8 package')
    installed=root/'DynamicMapping3D/_deploy/installed_manifest.json'
    previous={}
    if installed.is_file():
        record=json.loads(installed.read_text())
        previous={r['path']:r['sha256'] for r in record.get('files',[])}
    result=[]
    for row in manifest['files']:
        p=target(root,row['path'])
        actual=sha(p.read_bytes()) if p.is_file() else None
        reviewed = row.get('merged_from_sha256')
        state=('current' if actual==row['sha256'] else 'ready'
               if actual is None or actual==previous.get(row['path'])
               or (reviewed is not None and actual==reviewed) else 'conflict')
        result.append({'path':row['path'],'state':state,'remote_sha256':actual})
    return result


def preflight(root,url):
    import websocket
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if int(proc.name)==os.getpid(): continue
            args=proc.joinpath('cmdline').read_bytes().split(b'\0')
            if (b'experiments.head_lidar_mapping' in args and
                    any(b'--stage'==a or a.startswith(b'--stage=') for a in args)):
                raise RuntimeError('Retired head-lidar vehicle program still running: PID '+proc.name)
            if any(len(a)<250 and any(t in a for t in (b'DynamicMapping3D.main',b'FirstAutoTestV8.main',
                                                       b'FirstAutoTestV8.fixed_main',b'map3d_stationary')) for a in args):
                raise RuntimeError('Vehicle program still running: PID '+proc.name)
        except (OSError,ValueError):pass
    sys.path.insert(0,str(root))
    from FirstAutoTestV8.table_api import get_agv_status
    ws=websocket.create_connection(url,timeout=3)
    try: s=get_agv_status(ws)
    finally: ws.close()
    v=s.get('agvSpeed') or {}
    if (s.get('movement') not in (0,False,'0') or abs(float(v.get('x',999)))>.001
            or abs(float(v.get('t',999)))>.001 or s.get('inbuildmap') or s.get('statuCode') in (5,'5')):
        raise RuntimeError('Installation requires a stationary vehicle and no active mapping')


def write_atomic(path,data,mode=0o644):
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.dm3d-',dir=path.parent)
    try:
        with os.fdopen(fd,'wb') as f:
            f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,mode)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def smoke(root):
    code="""import sys,socket
sys.path.insert(0,sys.argv[1])
socket.create_connection=lambda *a,**kw:(_ for _ in ()).throw(AssertionError('Import attempted network I/O'))
import DynamicMapping3D.main,DynamicMapping3D.adapters,DynamicMapping3D.workflow
from FirstAutoTestV8.transport.map3d_client import Map3DClient
from FirstAutoTestV8.workflows.mapping_wheel import WheelMappingController
assert 'rclpy' not in sys.modules
assert DynamicMapping3D.main.main([])==0
"""
    result=subprocess.run([sys.executable,'-B','-c',code,str(root)],capture_output=True,text=True,timeout=30)
    if result.returncode:raise RuntimeError('Import/help smoke check failed: '+result.stderr)


def rollback(backup):
    record=json.loads((backup/'restore_manifest.json').read_text())
    root=Path(record['root']).resolve()
    for row in record['files']:
        p=target(root,row['path'])
        actual=sha(p.read_bytes()) if p.is_file() else None
        if actual==row['before']:continue
        if actual!=row['after']:raise RuntimeError('Concurrent edit; refusing rollback of '+row['path'])
        saved=backup/'files'/Path(row['path']).relative_to('DynamicMapping3D')
        if row['before'] is None:
            p.unlink(missing_ok=True)
        else:
            data=saved.read_bytes()
            if sha(data)!=row['before']:raise RuntimeError('Backup checksum failed')
            write_atomic(p,data,row['mode'])
    record['state']='rolled_back'
    (backup/'restore_manifest.json').write_text(json.dumps(record,indent=2))
    return record


def install(root,bundle,url):
    manifest,payloads=validate_bundle(bundle)
    rows=inspect(root,manifest)
    if any(r['state']=='conflict' for r in rows):
        raise RuntimeError('Remote-only independent-module changes; merge before install: '+json.dumps(rows))
    preflight(root,url)
    before=protected(root)
    backup=root/'DynamicMapping3D/_backups'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    backup.mkdir(parents=True,exist_ok=False)
    shutil.copy2(__file__,backup/'remote_installer.py')
    record={'owner':'DynamicMapping3D','root':str(root),'state':'backed_up','files':[],'protected_before':before}
    metadata='DynamicMapping3D/_deploy/installed_manifest.json'
    payloads[metadata]=json.dumps(manifest,indent=2).encode()
    for name,data in payloads.items():
        p=target(root,name)
        old=p.read_bytes() if p.is_file() else None
        row={'path':name,'before':sha(old) if old is not None else None,'after':sha(data),
             'mode':p.stat().st_mode&0o777 if p.is_file() else 0o644}
        record['files'].append(row)
        if old is not None:
            saved=backup/'files'/Path(name).relative_to('DynamicMapping3D')
            saved.parent.mkdir(parents=True,exist_ok=True);saved.write_bytes(old)
    (backup/'restore_manifest.json').write_text(json.dumps(record,indent=2))
    try:
        for row in record['files']:
            p=target(root,row['path'])
            actual=sha(p.read_bytes()) if p.is_file() else None
            if actual!=row['before']:raise RuntimeError('Concurrent edit before replacement')
            write_atomic(p,payloads[row['path']],row['mode'])
            if sha(p.read_bytes())!=row['after']:raise RuntimeError('Installed checksum mismatch')
        smoke(root)
        if protected(root)!=before:raise RuntimeError('Existing mode source changed during installation')
        record.update(state='installed',protected_unchanged=True)
    except BaseException:
        rollback(backup)
        raise
    (backup/'restore_manifest.json').write_text(json.dumps(record,indent=2))
    receipt={'installed':True,'backup':str(backup),'files':rows,'protected_unchanged':True,
             'legacy_file_count':len(before),'imports_and_help':'passed','vehicle_motion_started':False,
             'rollback':'python3 '+str(backup/'remote_installer.py')+' rollback --backup '+str(backup)}
    (root/'DynamicMapping3D/_deploy/receipt.json').write_text(json.dumps(receipt,indent=2))
    return receipt


def main(argv=None):
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=('inspect','install','rollback'))
    parser.add_argument('--root');parser.add_argument('--bundle');parser.add_argument('--manifest')
    parser.add_argument('--backup');parser.add_argument('--url',default='ws://192.168.31.7:6060')
    args=parser.parse_args(argv)
    if args.action=='rollback':result=rollback(Path(args.backup))
    elif args.action=='inspect':
        manifest=json.loads(base64.b64decode(args.manifest))
        result=inspect(Path(args.root).resolve(),manifest)
    else:result=install(Path(args.root).resolve(),Path(args.bundle),args.url)
    print(json.dumps(result,ensure_ascii=True,indent=2))


if __name__=='__main__':main()

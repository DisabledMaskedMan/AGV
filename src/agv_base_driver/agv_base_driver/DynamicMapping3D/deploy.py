"""Build/inspect/install only this folder. Default SSH/SCP prompts locally."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import uuid
import zipfile


def build(folder):
    names=[]
    excluded={'__pycache__','.pytest_cache','_deploy','_backups','_artifacts','runs','logs','backups','build'}
    for p in folder.rglob('*'):
        rel=p.relative_to(folder)
        if any(part in excluded for part in rel.parts): continue
        if len(rel.parts)>1 and rel.parts[0]!='head_lidar': continue
        allowed=(p.suffix in ('.py','.md','.ps1')
                 or p.name.endswith('config.example.json')
                 or (rel.parts[0]=='head_lidar' and
                     (p.suffix in ('.cpp','.html','.js','.css') or p.name=='CMakeLists.txt'
                      or ('fixtures' in rel.parts and p.suffix=='.json')
                      or (len(rel.parts)==2 and p.name.startswith('_native.') and p.suffix=='.so'))))
        if p.is_file() and allowed:
            names.append(p)
    rows=[{'path':'DynamicMapping3D/'+p.relative_to(folder).as_posix(),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in sorted(names)]
    manifest={'owner':'DynamicMapping3D','version':1,'files':rows}
    archive=folder/'_deploy/payload.zip';archive.parent.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('manifest.json',json.dumps(manifest,indent=2))
        for p in names:z.writestr('DynamicMapping3D/'+p.relative_to(folder).as_posix(),p.read_bytes())
    return archive,manifest


class NativeSSH:
    def __init__(self,host):self.host=host
    def run(self,command):
        result=subprocess.run(['ssh','-o','StrictHostKeyChecking=yes',self.host,command],text=True,capture_output=True)
        if result.returncode:raise RuntimeError(result.stderr or result.stdout)
        return result.stdout
    def put(self,files,remote):
        subprocess.run(['scp','-o','StrictHostKeyChecking=yes',*[str(p) for p in files],self.host+':'+remote+'/'],check=True)
    def close(self):pass


class StdinSSH:
    """Optional local automation transport; password is never written to a file."""
    def __init__(self,host):
        import paramiko
        user,address=host.split('@',1)
        client=paramiko.SSHClient();client.load_system_host_keys()
        known=Path.home()/'.ssh/known_hosts'
        if known.is_file():client.load_host_keys(str(known))
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
        password=sys.stdin.readline().rstrip('\r\n')
        client.connect(address,username=user,password=password,timeout=6,auth_timeout=6,look_for_keys=False,allow_agent=False)
        password=None
        self.client=client
    def run(self,command):
        _,out,err=self.client.exec_command(command,timeout=60)
        text=out.read().decode('utf-8','replace');error=err.read().decode('utf-8','replace')
        if out.channel.recv_exit_status():raise RuntimeError(error or text)
        return text
    def put(self,files,remote):
        with self.client.open_sftp() as sftp:
            for p in files:sftp.put(str(p),remote+'/'+p.name)
    def close(self):self.client.close()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install',action='store_true',help='默认仅检查；显式安装才备份替换')
    parser.add_argument('--build-only',action='store_true')
    parser.add_argument('--host',default='neardi@192.168.20.199')
    parser.add_argument('--remote-root',default='/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver')
    parser.add_argument('--password-stdin',action='store_true',help='可选：从本机stdin读密码，不保存')
    parser.add_argument('--url',default='ws://192.168.31.7:6060')
    args=parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9_.-]+@[A-Za-z0-9_.:-]+',args.host):parser.error('Invalid SSH host')
    folder=Path(__file__).resolve().parent
    archive,manifest=build(folder)
    if args.build_only:
        print(json.dumps(manifest,indent=2));return 0
    ssh=StdinSSH(args.host) if args.password_stdin else NativeSSH(args.host)
    installer=folder/'remote_installer.py'
    try:
        common=' --root '+shlex.quote(args.remote_root)
        encoded=base64.b64encode(json.dumps(manifest).encode()).decode()
        output=ssh.run('python3 -B -c '+shlex.quote(installer.read_text(encoding='utf-8'))+' inspect'+common+' --manifest '+encoded)
        print(output)
        (folder/'_deploy/inspection.json').write_text(output,encoding='utf-8')
        states=json.loads(output)
        if any(r['state']=='conflict' for r in states):raise RuntimeError('Remote changes need merging; nothing installed')
        if args.install:
            stage='/tmp/dm3d-deploy-'+uuid.uuid4().hex
            ssh.run('mkdir -m 700 -- '+shlex.quote(stage))
            ssh.put([archive,installer],stage)
            output=ssh.run('python3 -B '+shlex.quote(stage+'/remote_installer.py')+' install'+common+
                           ' --bundle '+shlex.quote(stage+'/payload.zip')+' --url '+shlex.quote(args.url))
            print(output)
            (folder/'_deploy/receipt.json').write_text(output,encoding='utf-8')
        return 0
    finally:ssh.close()


if __name__=='__main__':
    try:raise SystemExit(main())
    except (RuntimeError,OSError,subprocess.SubprocessError) as exc:
        print('[同步失败] '+str(exc),file=sys.stderr);raise SystemExit(1)

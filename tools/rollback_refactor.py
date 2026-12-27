#!/usr/bin/env python3
"""Restore only this refactor's files, refusing independently edited targets."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt',required=True,type=Path)
    parser.add_argument('--apply',action='store_true',help='实际回退；省略时只检查')
    args=parser.parse_args()
    r=json.loads(args.receipt.read_text(encoding='utf8'))
    root=Path(r['workspace']).resolve();backup=Path(r['backup']).resolve()
    if r['status']!='installed':raise SystemExit('receipt does not describe an installed update')
    def target(rel):
        p=root/rel
        if not p.resolve().is_relative_to(root):raise RuntimeError('path outside workspace')
        return p
    for row in r['files']:
        p=target(row['path'])
        if not p.is_file() or sha(p)!=row['after']:raise RuntimeError('file independently edited: '+row['path'])
    for row in r['moves']:
        src,dst=target(row['from']),target(row['to'])
        if src.exists() or not dst.is_file() or sha(dst)!=row['sha256']:raise RuntimeError('archive path changed')
    interface=Path.home()/'agv_turn_interface'
    current={str(p.relative_to(interface)):sha(p) for p in interface.rglob('*')
             if p.is_file() and '__pycache__' not in p.parts}
    if r['interface_swapped'] and current!=r['interface_after']:
        raise RuntimeError('portable interface independently edited')
    print('Rollback checks passed for',len(r['files']),'files and',len(r['moves']),'archive moves')
    if not args.apply:return
    for row in reversed(r['moves']):os.replace(target(row['to']),target(row['from']))
    # Keep the running rollback tool until all other originals have been restored.
    for row in reversed(r['files']):
        p=target(row['path'])
        if row['before'] is None:p.unlink()
        else:shutil.copy2(backup/'changed_originals'/row['path'],p)
    if r['interface_swapped']:
        os.replace(interface,backup/'interface_after_rollback')
        os.replace(Path(r['interface_previous']),interface)
    r['status']='rolled_back'
    args.receipt.write_text(json.dumps(r,indent=2),encoding='utf8')
    print('Rollback complete; no services restarted')


if __name__=='__main__':main()

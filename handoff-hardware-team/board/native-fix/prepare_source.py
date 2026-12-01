#!/usr/bin/env python3
"""Materialize the pinned handoff source and patched dependency. No board writes."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tarfile
import urllib.request

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('destination',type=Path)
p.add_argument('--archive',type=Path,default=Path(__file__).resolve().parents[2]/'source/microduck-2f87ace.tar.gz')
p.add_argument('--crate',type=Path,help='optional cached rustypot-1.6.0.crate')
a=p.parse_args()
def verified(path,want):
    if hashlib.sha256(path.read_bytes()).hexdigest()!=want:raise SystemExit('checksum mismatch: '+str(path))
verified(a.archive,'e776c6ca7a4a5ddb9f01e299c2aa0c6c805551410a7eef091d05e262c37ac22c')
a.destination.mkdir(parents=True,exist_ok=True)
source=a.destination/'microduck'
if source.exists():raise SystemExit('destination already contains microduck; use a fresh build directory')
crate=a.crate or a.destination/'rustypot-1.6.0.crate'
if not crate.exists():
    with urllib.request.urlopen('https://static.crates.io/crates/rustypot/rustypot-1.6.0.crate',timeout=60) as r:
        crate.write_bytes(r.read())
verified(crate,'ab36a098e48013e3dcf9b5e99a5bc802159fd021452bc56bc5e492235413fc33')
for archive,dest in [(a.archive,a.destination),(crate,a.destination)]:
    with tarfile.open(archive) as t:
        t.extractall(dest,filter='data')
vendor=source/'vendor/rustypot';vendor.parent.mkdir()
shutil.move(str(a.destination/'rustypot-1.6.0'),vendor)
patch=Path(__file__).resolve().parent
subprocess.run(['patch','-p1','--input',str(patch/'rustypot-v1.patch')],cwd=vendor,check=True)
shutil.copy2(patch/'v1_stream.rs',vendor/'src/dynamixel_protocol/v1_stream.rs')
cargo=source/'Cargo.toml';cargo.write_text(cargo.read_text()+'\n[patch.crates-io]\nrustypot = { path = "vendor/rustypot" }\n')
# The only lockfile change is replacing this exact registry crate with its patched path.
lock=source/'Cargo.lock';text=lock.read_text()
old='name = "rustypot"\nversion = "1.6.0"\nsource = "registry+https://github.com/rust-lang/crates.io-index"\nchecksum = "ab36a098e48013e3dcf9b5e99a5bc802159fd021452bc56bc5e492235413fc33"'
assert text.count(old)==1
lock.write_text(text.replace(old,'name = "rustypot"\nversion = "1.6.0"'))
print(source)

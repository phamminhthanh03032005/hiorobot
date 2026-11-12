#!/usr/bin/env python3
"""Package only the Pi/ROS source; leave generated archives outside the project."""
import argparse
import io
from pathlib import Path
import tarfile


def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('/tmp/hiorobot_release'))
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    files=[root/name for name in ('CMakeLists.txt','package.xml','motion2350_plugin.xml','LICENSE.md','README.md')]
    for folder in ('config','description','launch','worlds','include','src','srv','docs','scripts','firmware'):
        files.extend(p for p in (root/folder).rglob('*') if p.is_file()
                     and '__pycache__' not in p.parts and p.suffix!='.pyc')
    files=sorted(set(files))
    archive=args.output/'hiorobot-source.tar.gz'
    with tarfile.open(archive,'w:gz') as tar:
        for path in files:tar.add(path,arcname=str(path.relative_to(root)),recursive=False)
        manifest=('\n'.join(str(p.relative_to(root)) for p in files)+'\n').encode()
        info=tarfile.TarInfo('source-files.txt');info.size=len(manifest);info.mode=0o644
        tar.addfile(info,io.BytesIO(manifest))
    print(f'Pi source package: {archive} ({len(files)} files)')
    print('Includes source/firmware/notes; excludes Windows binaries, saved maps and personal documents.')


if __name__=='__main__':main()

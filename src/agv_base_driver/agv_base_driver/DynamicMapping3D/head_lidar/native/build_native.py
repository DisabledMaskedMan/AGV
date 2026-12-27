"""Build on the target board; never connects to or starts vehicle software."""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys
import sysconfig

def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);a=p.parse_args()
    source=Path(__file__).resolve().parent;project=source.parent
    build=a.build_dir.resolve()
    subprocess.run(['cmake','-S',str(source),'-B',str(build),'-DHEAD_NATIVE_OUTPUT='+str(project),'-DPython3_EXECUTABLE='+sys.executable],check=True)
    subprocess.run(['cmake','--build',str(build),'-j2'],check=True)
    binary=project/('_native'+sysconfig.get_config_var('EXT_SUFFIX'))
    manifest=dict(api_version=2,build_version='head-cpp-v2-'+digest(source/'kernels.cpp')[:16],
                  machine=platform.machine(),python=sys.version,binary=binary.name,
                  binary_sha256=digest(binary),source_sha256=digest(source/'kernels.cpp'),
                  cmake_sha256=digest(source/'CMakeLists.txt'),fast_math=False,
                  libraries=['Eigen3','LAPACK','BLAS','pybind11'],build_dir=str(build))
    (source/'build_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))

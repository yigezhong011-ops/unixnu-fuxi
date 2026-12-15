"""Mesa 85fda3b3 static compiler libraries for NativeMetal on iOS 27 (fuxi).
Ported from FoXLinne/UniXNU_marble scripts/build_marble_mesa.py (port/ios18.7.11-marble);
only paths, the deployment target and the tool locations differ."""
import os
from pathlib import Path
import subprocess
import sys

HOME = Path.home()
NM = HOME / 'nm'
MESA_SRC = NM / 'mesa-85fda3b3'
MESA_BLD = NM / 'mesa-native-ios27'
PATCH = NM / 'marble/patches/mesa/native-metal-ios18.patch'
REV = '85fda3b36405bcaea8bffc64aa4f2651dc90770d'
URL = 'https://chromium.googlesource.com/external/gitlab.freedesktop.org/mesa/mesa'
MESA_LIBS = (
    'src/freedreno/ir3/libfreedreno_ir3.a',
    'src/freedreno/isa/libir3encode.a',
    'src/freedreno/isa/libir3decode.a',
    'src/freedreno/common/libfreedreno_common.a',
    'src/compiler/nir/libnir.a',
    'src/compiler/isaspec/libisaspec.a',
    'src/compiler/libcompiler.a',
    'src/util/libmesa_util.a',
    'src/c11/impl/libmesa_util_c11.a',
    'src/util/libmesa_util_simd.a',
    'src/util/blake3/libblake3.a',
)
OPTIONS = """buildtype=release gallium-drivers= vulkan-drivers=freedreno freedreno-kmds=kgsl
platforms=macos glx=disabled egl=disabled gbm=disabled opengl=false gles1=disabled
gles2=disabled llvm=disabled shared-glapi=disabled xmlconfig=disabled shader-cache=disabled
tools= build-tests=false video-codecs= vulkan-layers= libunwind=disabled lmsensors=disabled
valgrind=disabled expat=disabled zstd=disabled b_ndebug=true""".split()


def xcrun(*args):
    return subprocess.check_output(['xcrun', '--sdk', 'iphoneos', *args], text=True).strip()


def main():
    os.environ['PATH'] = os.pathsep.join([str(Path(sys.executable).parent), str(HOME / 'ci/env/bin'),
                                         str(HOME / 'ci/work/UniXNU/.cache/mesa-tools/bin'), os.environ['PATH']])
    os.environ['PYTHONHASHSEED'] = '0'
    MESA_SRC.mkdir(exist_ok=True, parents=True)

    def git(*params):
        subprocess.run(['git', '-C', MESA_SRC, *params], check=True)

    if not (MESA_SRC / '.git').exists():
        git('init', '-q')
    if subprocess.run(['git', '-C', MESA_SRC, 'rev-parse', '--verify', '-q', 'HEAD'], stdout=subprocess.DEVNULL).returncode:
        git('fetch', '--depth=1', URL, REV)
        git('checkout', '-q', '--detach', REV)
    head = subprocess.check_output(['git', '-C', MESA_SRC, 'rev-parse', 'HEAD'], text=True).strip()
    if head != REV:
        raise SystemExit(f'Unexpected Mesa revision {head}')
    if not subprocess.check_output(['git', '-C', MESA_SRC, 'diff', 'HEAD']):
        git('apply', PATCH)
    cross = MESA_BLD.with_suffix('.cross')
    flags = ['-target', 'arm64e-apple-ios27.0', '-isysroot', xcrun('--show-sdk-path'), '-fstack-protector-strong']
    lines = ['[binaries]']
    for key, tool in [('c', 'clang'), ('cpp', 'clang++'), ('objc', 'clang'), ('ar', 'ar'), ('strip', 'strip')]:
        lines.append(f"{key} = {xcrun('--find', tool)!r}")
    lines += ["pkg-config = '/usr/bin/false'", '[host_machine]', "system = 'darwin'",
              "cpu_family = 'aarch64'", "cpu = 'arm64'", "endian = 'little'",
              '[properties]', 'needs_exe_wrapper = true', '[built-in options]']
    lines += [f'{lang}_{kind} = {flags!r}' for lang in ('c', 'cpp', 'objc') for kind in ('args', 'link_args')]
    cross.write_text('\n'.join(lines) + '\n')
    setup = [sys.executable, '-m', 'mesonbuild.mesonmain', 'setup', MESA_BLD, MESA_SRC,
             '--cross-file', cross, *['-D' + opt for opt in OPTIONS]]
    if (MESA_BLD / 'build.ninja').exists():
        setup.append('--reconfigure')
    subprocess.run([str(c) for c in setup], check=True)
    subprocess.run(['ninja', '-C', MESA_BLD, '-j4', *MESA_LIBS], check=True)
    print('MESA DONE')


if __name__ == '__main__':
    main()

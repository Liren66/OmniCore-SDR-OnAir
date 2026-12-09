#!/usr/bin/env python3
"""Package a verified UCRT64 build without copying build logs or test DLLs."""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[2]
VERSION = re.search(r'project\(OnAir VERSION ([0-9.]+)', (ROOT / 'CMakeLists.txt').read_text()).group(1)


def run(*args, cwd=ROOT):
    return subprocess.check_output([str(a) for a in args], cwd=cwd, text=True, errors='replace')


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def verify_pe_images(out):
    """Ensure every packaged EXE/DLL is a valid x64 PE image under 2 GiB and passes Windows' loader."""
    load_lib = free_lib = None
    if os.name == 'nt':
        k32 = ctypes.WinDLL('kernel32', use_last_error=True)
        load_lib = k32.LoadLibraryExW
        load_lib.argtypes = [ctypes.c_wchar_p, ctypes.c_void_p, ctypes.c_uint32]
        load_lib.restype = ctypes.c_void_p
        free_lib = k32.FreeLibrary
        free_lib.argtypes = [ctypes.c_void_p]
        free_lib.restype = ctypes.c_int

    binaries = sorted(list(out.rglob('*.exe')) + list(out.rglob('*.dll')))
    for path in binaries:
        data = path.read_bytes()
        if len(data) < 0x40 or data[:2] != b'MZ':
            raise SystemExit(f'Invalid PE (missing MZ): {path.name}')
        pe_off = struct.unpack_from('<I', data, 0x3c)[0]
        if pe_off + 24 > len(data) or data[pe_off:pe_off + 4] != b'PE\0\0':
            raise SystemExit(f'Invalid PE signature: {path.name}')
        mach, nsects, _, _, _, opt_sz, _ = struct.unpack_from('<HHIIIHH', data, pe_off + 4)
        opt_off = pe_off + 24
        if mach != 0x8664 or opt_off + opt_sz > len(data) or opt_sz < 112:
            raise SystemExit(f'Unsupported PE machine/header in {path.name}: machine=0x{mach:x}')
        magic = struct.unpack_from('<H', data, opt_off)[0]
        if magic != 0x20b:
            raise SystemExit(f'Expected PE32+ image in {path.name}, got 0x{magic:x}')
        size_of_image = struct.unpack_from('<I', data, opt_off + 56)[0]
        if size_of_image == 0 or size_of_image >= 0x80000000:
            raise SystemExit(f'PE SizeOfImage out of range in {path.name}: 0x{size_of_image:x}')
        sec_off = opt_off + opt_sz
        if sec_off + nsects * 40 > len(data):
            raise SystemExit(f'Truncated PE section table in {path.name}')
        for i in range(nsects):
            s = sec_off + i * 40
            sname = data[s:s + 8].split(b'\0', 1)[0].decode('ascii', 'replace')
            if sname in ('.llvmbc', '.llvmcmd'):
                raise SystemExit(f'Disallowed LLVM bitcode section {sname} in {path.name}')
            vsz, vrva, rsz, rptr = struct.unpack_from('<IIII', data, s + 8)
            if rptr + rsz > len(data) or vrva + vsz > size_of_image:
                raise SystemExit(f'Invalid PE section {sname} bounds in {path.name}')
        if load_lib is not None:
            handle = load_lib(str(path), None, 0x00000020)  # LOAD_LIBRARY_AS_IMAGE_RESOURCE
            if not handle:
                err = ctypes.get_last_error()
                raise SystemExit(f'Windows PE loader rejected {path.name} (WinError {err})')
            free_lib(handle)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host-build', type=Path, required=True)
    parser.add_argument('--host-source', type=Path, required=True)
    parser.add_argument('--skip-checks', action='store_true', help='Skip optional package audits; do not run any executable tests.')
    args = parser.parse_args()
    build = ROOT / 'build-release'
    built_version = re.search(r'^ONAIR_VERSION:STRING=(.*)$', (build / 'CMakeCache.txt').read_text(), re.M)
    if not built_version or built_version.group(1).strip() != VERSION:
        raise SystemExit('Build version does not match upstream: reconfigure and rebuild before packaging.')
    host = args.host_build.resolve()
    source = args.host_source.resolve()
    if not (source / 'include').is_dir() or not (host / 'CMakeCache.txt').is_file():
        raise SystemExit('A real OmniCore Host source and build tree are required.')
    host_dll = host / 'omnicore.dll'
    exports = run('objdump', '-p', host_dll)
    if 'fake_get' in exports or 'fake_set' in exports or 'och_open' not in exports:
        raise SystemExit('The OmniCore library is not a production Host library.')
    release = ROOT / 'release'
    release.mkdir(exist_ok=True)
    out = release / f'OmniCore-SDR-OnAir-{VERSION}-windows-x64'
    out.mkdir()  # Never overwrite a previously packaged release.
    binaries = {
        'dect2.exe': 'OmniCore-SDR-OnAir.exe',
        'dect2cli.exe': 'onair-cli.exe',
        'dect2scan.exe': 'onair-scan.exe',
        'onair-server.exe': 'onair-server.exe',
        'onair-plugin-host.exe': 'onair-plugin-host.exe',
        'omnicore_probe.exe': 'omnicore_probe.exe',
    }
    for src, dst in binaries.items():
        subprocess.check_call(['strip', '-o', str(out / dst), str(build / src)])
    subprocess.check_call(['strip', '-o', str(out / 'omnicore.dll'), str(host_dll)])
    # OmniCore Host loads this transport at run time, so PE imports do not find it.
    shutil.copy2(host / 'libusbK.dll', out / 'libusbK.dll')

    ucrt = Path(shutil.which('gcc')).resolve().parent
    search = [ucrt, build / 'deps/ffmpeg/bin', host, host / 'stage/bin', build / 'third_party/whisper/src',
              build / 'third_party/whisper/ggml/src', build / 'third_party/whisper/ggml/src/ggml-cpu']
    # Only real optional libraries from the toolchain; never build/omnicore_fake.
    for name in ['libcodec2.dll', 'librtlsdr.dll', 'libairspy.dll', 'libairspyhf.dll',
                 'libbladeRF.dll', 'libLimeSuite.dll', 'libiio.dll']:
        choices = [build / name, ucrt / name] if name == 'libcodec2.dll' else [ucrt / name]
        for candidate in choices:
            if candidate.is_file():
                shutil.copy2(candidate, out / name)
                break
    queue = list(out.glob('*.exe')) + list(out.glob('*.dll'))
    seen = set()
    provenance = {}
    system = Path(os.environ['SystemRoot']) / 'System32'
    while queue:
        path = queue.pop()
        if path.name.lower() in seen:
            continue
        seen.add(path.name.lower())
        for dll in re.findall(r'DLL Name:\s*(\S+)', run('objdump', '-p', path)):
            if (out / dll).is_file():
                continue
            candidate = next((p / dll for p in search if (p / dll).is_file()), None)
            if candidate:
                shutil.copy2(candidate, out / dll)
                provenance[dll] = candidate.name
                queue.append(out / dll)
            elif dll.lower().startswith(('api-ms-win-', 'ext-ms-win-')) or (system / dll).is_file():
                continue
            else:
                raise SystemExit(f'Missing dependency: {path.name} -> {dll}')

    for filename in ['LICENSE', 'THIRD_PARTY.md', 'README.md', 'README.zh-CN.md', 'README.upstream.md', 'DEVICES.md']:
        if (ROOT / filename).is_file():
            shutil.copy2(ROOT / filename, out / filename)
    shutil.copytree(ROOT / 'web/onair-web', out / 'web/onair-web')
    if (ROOT / 'web/onair-app').is_dir():
        shutil.copytree(ROOT / 'web/onair-app', out / 'web/onair-app')
    shutil.copy2(ROOT / 'LICENSE', out / 'LICENSE.txt')
    shutil.copytree(ROOT / 'LICENSES', out / 'LICENSES')
    licenses = out / 'LICENSES'
    for name in ['LICENSE', 'README-OnAir.md']:
        shutil.copy2(ROOT / 'third_party/openjpeg' / name, licenses / ('OpenJPEG-' + name))
    licenses.mkdir(exist_ok=True)
    shutil.copy2(source / 'LICENSE', licenses / 'OmniCore-Host-LICENSE.txt')
    shutil.copytree(source / 'third_party/driver/libusbK-3.1.0.0-src/license', licenses / 'libusbK')
    shutil.copy2(build / 'deps/ffmpeg/share/ffmpeg-configuration.txt', licenses / 'ffmpeg-configuration.txt')
    shutil.copy2(ROOT / 'tools/package/build_ffmpeg.sh', licenses / 'build_ffmpeg.sh')
    msys_licenses = ucrt.parent / 'share/licenses'
    # Carry the installed dependency notices, including GCC runtime exceptions.
    if msys_licenses.is_dir():
        shutil.copytree(msys_licenses, licenses / 'msys2')
    och_ver_match = re.search(r'#define\s+OCH_VERSION\s+"([^"]+)"', (source / 'include/omnicore/och.h').read_text(encoding='utf-8'))
    och_version = och_ver_match.group(1) if och_ver_match else 'unknown'
    (out / 'LICENSE-NOTICES-BINARIES.md').write_text(
        '# Binary source and licence notices\n\n'
        'OmniCore-SDR-OnAir: GPL-3.0-or-later; https://github.com/Liren66/OmniCore-SDR-OnAir.\n'
        'Based on OnAir by Kristijonas Adomaitis and contributors. Includes the original OnAir icon; its separate copyright notice is preserved in THIRD_PARTY.md. This is an independent fork.\n\n'
        'FFmpeg 8.0: LGPL-2.1-or-later, dynamically linked without GPL/nonfree/version3 options. '
        'Source: https://ffmpeg.org/releases/ffmpeg-8.0.tar.xz. '
        'See LICENSES/ffmpeg-configuration.txt and build_ffmpeg.sh. Replaceable with a compatible build of the same major versions.\n\n'
        f'OmniCore Host {och_version}: GPL-3.0; https://github.com/Liren66/OmniCore-SDR-Host. '
        'Exact source: https://github.com/Liren66/OmniCore-SDR-Host/tree/' + run('git', 'rev-parse', 'HEAD', cwd=source).strip() + '. Commit and DLL hash are in BUILD-INFO.json.\n\n'
        'libusbK 3.1.0.0: bundled USB transport; notices are in LICENSES/libusbK, '
        'and corresponding sources are in the OmniCore Host source snapshot.\n\n'
        'Whisper, GGML and codec2 are built from third_party/ in the application source archive; '
        'their notices are in THIRD_PARTY.md and LICENSES/. MSYS2 runtime dependency notices are in LICENSES/msys2/. '
        'MSYS2 source recipes: https://github.com/msys2/MINGW-packages; '
        'corresponding package versions are recorded in BUILD-INFO.json.\n', encoding='utf-8')
    subprocess.check_call([sys.executable, 'tools/package/scrub_paths.py', str(out)], cwd=ROOT)
    verify_pe_images(out)
    info = {
        'product': 'OmniCore-SDR-OnAir', 'version': VERSION,
        'source_commit': run('git', 'rev-parse', 'HEAD').strip(),
        'source_dirty': bool(run('git', 'status', '--porcelain', '--untracked-files=no').strip()),
        'upstream_commit': os.environ.get('ONAIR_UPSTREAM_COMMIT') or run('git', 'rev-parse', 'upstream/main').strip(),
        'host_commit': run('git', 'rev-parse', 'HEAD', cwd=source).strip(),
        'host_build_dll_sha256': sha(host_dll),
        'host_packaged_dll_sha256': sha(out / 'omnicore.dll'),
        'ffmpeg_source_sha256': sha(build / 'deps/ffmpeg-8.0.tar.xz'),
        'toolchain_packages': run('pacman', '-Q').splitlines(),
        'files_sha256': {p.name: sha(p) for p in sorted(out.glob('*')) if p.is_file()},
    }
    (out / 'BUILD-INFO.json').write_text(json.dumps(info, indent=2) + '\n', encoding='utf-8')
    bash = shutil.which('bash')
    out_posix = run('cygpath', '-u', out).strip()
    if not args.skip_checks:
        for exe in binaries.values():
            subprocess.check_call([bash, 'tools/package/check_lgpl_bundle.sh', f'{out_posix}/{exe}', out_posix], cwd=ROOT)
        subprocess.check_call([bash, 'tools/package/check_win_dlls.sh', out_posix], cwd=ROOT)
    archive = Path(str(out) + '.zip')
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for path in sorted(out.rglob('*')):
            if path.is_file():
                z.write(path, path.relative_to(release))
    print(archive)


if __name__ == '__main__':
    main()

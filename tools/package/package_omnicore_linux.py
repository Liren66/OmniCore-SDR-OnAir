import hashlib, json, os, re, shutil, subprocess, tarfile
from pathlib import Path

root = Path(__file__).resolve().parents[2]
version = re.search(r'project\(OnAir VERSION ([0-9.]+)', (root / 'CMakeLists.txt').read_text()).group(1)
build = root / 'build-release'
built_version = re.search(r'^ONAIR_VERSION:STRING=(.*)$', (build / 'CMakeCache.txt').read_text(), re.M)
if not built_version or built_version.group(1).strip() != version:
    raise SystemExit('Build version does not match upstream: reconfigure and rebuild before packaging.')

host_src = build / 'omnicore-host-source'
och_ver_match = re.search(r'#define\s+OCH_VERSION\s+"([^"]+)"', (host_src / 'include/omnicore/och.h').read_text(encoding='utf-8'))
och_version = och_ver_match.group(1) if och_ver_match else '1.0.3'
run = lambda *args, cwd=root: subprocess.check_output(args, cwd=cwd, text=True).strip()
host_commit = run('git', 'rev-parse', 'HEAD', cwd=host_src)

release = root / 'release'
release.mkdir(exist_ok=True)
out = release / f'OmniCore-SDR-OnAir-{version}-linux-x86_64'
out.mkdir()
(out / 'bin').mkdir()
(out / 'lib').mkdir()
(out / 'lib/ffmpeg').mkdir()

names = {
    'dect2': 'OmniCore-SDR-OnAir',
    'dect2cli': 'onair-cli',
    'dect2scan': 'onair-scan',
    'onair-server': 'onair-server',
    'onair-plugin-host': 'onair-plugin-host',
    'omnicore_probe': 'omnicore_probe',
}
for src, dst in names.items():
    bin_path = out / 'bin' / dst
    subprocess.run(['strip', '-o', str(bin_path), str(build / src)], check=True)
    subprocess.run(['patchelf', '--set-rpath', '$ORIGIN/../lib/ffmpeg:$ORIGIN/../lib', str(bin_path)], check=True)
    wrapper = out / dst
    wrapper.write_text(
        '#!/bin/sh\n'
        'base=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)\n'
        'export LD_LIBRARY_PATH="$base/lib/ffmpeg:$base/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"\n'
        'exec "$base/bin/' + dst + '" "$@"\n'
    )
    wrapper.chmod(0o755)

och_lib_name = f'libomnicore.so.{och_version}'
for src, dst in [(build / 'omnicore-host' / och_lib_name, och_lib_name), (build / 'libcodec2.so.1.2.0', 'libcodec2.so.1.2.0')]:
    subprocess.run(['strip', '-o', str(out / 'lib' / dst), str(src)], check=True)
for name, target in [
    ('libomnicore.so', och_lib_name),
    ('libomnicore.so.1', och_lib_name),
    ('libcodec2.so', 'libcodec2.so.1.2.0'),
    ('libcodec2.so.1.2', 'libcodec2.so.1.2.0'),
]:
    (out / 'lib' / name).symlink_to(target)

ffmpeg_lib_dir = build / 'deps/ffmpeg/lib'
for src in sorted(ffmpeg_lib_dir.glob('lib*.so.*')):
    if src.is_symlink():
        (out / 'lib/ffmpeg' / src.name).symlink_to(os.readlink(src))
    elif src.is_file():
        dst = out / 'lib/ffmpeg' / src.name
        shutil.copy2(src, dst)
        subprocess.run(['patchelf', '--set-rpath', '$ORIGIN', str(dst)], check=True)

subprocess.run([str(root / 'tools/package/check_lgpl_bundle.sh'), str(out / 'bin/OmniCore-SDR-OnAir'), str(out / 'lib/ffmpeg')], check=True)
subprocess.run([str(root / 'tools/package/check_lgpl_bundle.sh'), str(out / 'bin/onair-server'), str(out / 'lib/ffmpeg')], check=True)

for name in ['LICENSE', 'README.md', 'README.zh-CN.md', 'README.upstream.md', 'THIRD_PARTY.md', 'DEVICES.md']:
    if (root / name).is_file():
        shutil.copy2(root / name, out / name)
shutil.copytree(root / 'LICENSES', out / 'LICENSES')
for name in ['LICENSE', 'README-OnAir.md']:
    shutil.copy2(root / 'third_party/openjpeg' / name, out / 'LICENSES' / ('OpenJPEG-' + name))
shutil.copytree(root / 'packaging/icons', out / 'icons')
shutil.copy2(root / 'packaging/linux/install-omnicore-desktop.sh', out / 'install-desktop.sh')
(out / 'install-desktop.sh').chmod(0o755)
shutil.copy2(host_src / 'LICENSE', out / 'LICENSES/OmniCore-Host-LICENSE.txt')
shutil.copy2(build / 'deps/ffmpeg/share/ffmpeg-configuration.txt', out / 'LICENSES/ffmpeg-configuration.txt')
shutil.copy2(root / 'tools/package/build_ffmpeg.sh', out / 'LICENSES/build_ffmpeg.sh')
shutil.copytree(root / 'web/onair-web', out / 'web/onair-web')
if (root / 'web/onair-app').is_dir():
    shutil.copytree(root / 'web/onair-app', out / 'web/onair-app')
shutil.copy2(root / 'packaging/linux/60-onair-sdr.rules', out / '60-onair-sdr.rules')

(out / 'RUN-LINUX.txt').write_text(
    f'OmniCore-SDR-OnAir {version}, Ubuntu 24.04 x86-64\n\n'
    'Run ./OmniCore-SDR-OnAir from a graphical desktop, as your normal user.\n'
    f'The root-level launchers load the bundled OmniCore Host {och_version}, codec2, and shared LGPL FFmpeg.\n'
    'System dependencies: sudo apt install libglfw3 libhackrf0 libusb-1.0-0 libasound2t64 libgl1\n'
    'USB access: install the included 60-onair-sdr.rules in /etc/udev/rules.d/, reload udev rules and reconnect.\n'
    'Use the normal desktop account; do not launch with sudo.\n'
    'Use ./omnicore_probe --help for manual diagnostics; --tx enables actual RF transmission.\n\n'
    'Sources: https://github.com/Liren66/OmniCore-SDR-OnAir\n'
    f'OmniCore Host source: https://github.com/Liren66/OmniCore-SDR-Host/tree/{host_commit}\n'
    'FFmpeg source: https://ffmpeg.org/releases/ffmpeg-8.0.tar.xz\n'
    'Run ./install-desktop.sh to add the original OnAir icon to your application menu.\n'
    'Icon copyright is separate from the code licence; see THIRD_PARTY.md.\n'
    'FFmpeg is shared LGPL-2.1-or-later, without GPL/nonfree/version3 options; rebuild or replace with a compatible build of the same major versions.\n'
    'See LICENSE, THIRD_PARTY.md and LICENSES for notices.\n'
)

sha = lambda p: hashlib.file_digest(p.open('rb'), 'sha256').hexdigest()
host_archive = build / f'sources/OmniCore-Host-{och_version}-source.tar.gz'
info = {
    'product': 'OmniCore-SDR-OnAir',
    'version': version,
    'platform': 'Ubuntu 24.04 x86-64',
    'source_commit': run('git', 'rev-parse', 'HEAD'),
    'source_dirty': bool(run('git', 'status', '--porcelain', '--untracked-files=no')),
    'host_version': och_version,
    'host_commit': host_commit,
    'host_source_archive_sha256': sha(host_archive) if host_archive.exists() else None,
    'files_sha256': {str(p.relative_to(out)): sha(p) for p in sorted(out.rglob('*')) if p.is_file() and not p.is_symlink()},
}
(out / 'BUILD-INFO.json').write_text(json.dumps(info, indent=2) + '\n')

archive = Path(str(out) + '.tar.gz')
with tarfile.open(archive, 'w:gz') as tar:
    tar.add(out, arcname=out.name)
print(archive)
print(sha(archive))

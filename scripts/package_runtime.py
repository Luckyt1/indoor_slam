#!/usr/bin/env python3
"""Stage an OTA runtime package without C++ or Python business source files."""

import argparse
from pathlib import Path
import py_compile
import shutil


RUNTIME_FILES = (
    '.version', 'start.sh', 'stop.sh', 'scripts/postinstall.sh',
    'pcd2pgm_headless', 'scans_nav2_map.cfg',
)
SOURCE_SUFFIXES = {'.c', '.cc', '.cpp', '.cxx', '.h', '.hh', '.hpp', '.hxx', '.inl'}
LICENSE_NAMES = {'license', 'license.txt', 'license.md', 'notice', 'notice.txt',
                 'notice.md', 'copying'}
MAPPING_WRAPPER = '''#!/usr/bin/python3
"""Run the installed mapping controller bytecode."""
from pathlib import Path
import runpy

if __name__ == "__main__":
    runpy.run_path(str(Path(__file__).with_suffix(".pyc")), run_name="__main__")
'''


def ignore_development_files(directory, names):
    ignored = []
    for name in names:
        path = Path(directory) / name
        if (name in {'include', 'cmake', 'pkgconfig', '__pycache__', 'SOURCES.txt'}
                or path.suffix in SOURCE_SUFFIXES | {'.a', '.pyc', '.pyo'}):
            ignored.append(name)
    return ignored


def compile_module(path, package_root):
    py_compile.compile(
        str(path), cfile=str(path) + 'c',
        dfile=path.relative_to(package_root).as_posix(),
        doraise=True, optimize=0,
    )


def prepare_runtime(workspace, destination):
    workspace = workspace.resolve()
    destination = destination.resolve()
    if (workspace == destination or workspace in destination.parents
            or destination in workspace.parents):
        raise ValueError('runtime staging must be separate from the build workspace')
    for name in RUNTIME_FILES:
        if not (workspace / name).is_file():
            raise FileNotFoundError(workspace / name)
    if not (workspace / 'install/setup.bash').is_file():
        raise FileNotFoundError(workspace / 'install/setup.bash')

    destination.mkdir(parents=True, exist_ok=False)
    shutil.copytree(workspace / 'install', destination / 'install',
                    ignore=ignore_development_files)
    for name in RUNTIME_FILES:
        target = destination / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(workspace / name, target)

    # Preserve all existing third-party license/notice files before omitting src/.
    for path in (workspace / 'src').rglob('*'):
        if path.is_file() and (
            path.name.lower() in LICENSE_NAMES or path.name.lower().endswith('.license')
        ):
            target = destination / 'licenses' / path.relative_to(workspace / 'src')
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)

    modules = 0
    for path in sorted((destination / 'install').rglob('*.py')):
        if 'site-packages' in path.parts or 'dist-packages' in path.parts:
            compile_module(path, destination)
            path.unlink()
            modules += 1

    controller = destination / 'install/lib/point_lio/mapping_control_node.py'
    compile_module(controller, destination)
    controller.write_text(MAPPING_WRAPPER, encoding='utf-8')
    controller.chmod(0o755)

    # Only ROS launch/configuration and generated environment helpers stay readable.
    for path in (destination / 'install').rglob('*'):
        if not path.is_file():
            continue
        if path.suffix in SOURCE_SUFFIXES or path.suffix == '.egg-link':
            raise RuntimeError(f'development file leaked into runtime package: {path}')
        if path.suffix == '.py':
            relative = path.relative_to(destination / 'install')
            launch_file = (relative.parts[0] == 'share'
                           and any(part in {'launch', 'launch_ROS2'}
                                   for part in relative.parts[1:-1]))
            setup_helper = (len(relative.parts) == 1
                            and path.name.startswith('_local_setup_util_'))
            if path != controller and not launch_file and not setup_helper:
                raise RuntimeError(f'unexpected Python source in runtime package: {path}')

    print(f'Runtime package staged at {destination}; {modules + 1} Python files compiled')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    prepare_runtime(args.workspace, args.destination)


if __name__ == '__main__':
    main()

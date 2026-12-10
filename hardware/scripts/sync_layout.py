"""Copy a committed layout into the Pi workspace without overwriting local edits."""

import hashlib
import json
from pathlib import Path
import shutil
import sys
import tempfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def destination(root, name):
    relative = Path(name)
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError(f'Unsafe source path: {name}')
    path = root / relative
    for parent in (path, *path.parents):
        if parent == root:
            break
        if parent.is_symlink():
            raise ValueError(f'Preserve unexpected symlink: {parent}')
    return path


def sync_layout(source, root):
    source, root = Path(source).resolve(), Path(root).resolve()
    incoming = {}
    for path in source.rglob('*'):
        if path.is_symlink():
            raise ValueError(f'Source symlinks are unsupported: {path}')
        if path.is_file():
            incoming[path.relative_to(source).as_posix()] = digest(path)
    if not incoming:
        raise ValueError('Refusing an empty source layout')

    manifest = root / '.sentinel-layout-manifest.json'
    previous = json.loads(manifest.read_text())['files'] if manifest.exists() else {}

    # Finish conflict detection before changing any file in the workspace.
    for name in previous.keys() | incoming.keys():
        path = destination(root, name)
        if path.exists():
            if not path.is_file():
                raise ValueError(f'Preserve unexpected directory: {path}')
            allowed = {previous.get(name), incoming.get(name)}
            if digest(path) not in allowed:
                raise ValueError(f'Preserve Pi edits before syncing: {path}')
        elif name in previous and name in incoming:
            raise ValueError(f'Preserve Pi deletion before syncing: {path}')

    root.mkdir(parents=True, exist_ok=True)
    for name in incoming:
        path = destination(root, name)
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
        try:
            shutil.copy2(source / name, temporary)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)

    for name in previous.keys() - incoming.keys():
        path = destination(root, name)
        path.unlink(missing_ok=True)
        parent = path.parent
        while parent != root:
            try:
                parent.rmdir()
            except OSError:
                break
            parent = parent.parent

    with tempfile.NamedTemporaryFile(mode='w', dir=root, delete=False) as stream:
        json.dump({'files': incoming}, stream, indent=2)
        stream.write('\n')
        temporary = Path(stream.name)
    temporary.replace(manifest)
    print(f'Synced {len(incoming)} files into {root}; unrelated files preserved.')


if __name__ == '__main__':
    try:
        sync_layout(sys.argv[1], sys.argv[2])
    except (ValueError, OSError) as error:
        raise SystemExit(str(error))

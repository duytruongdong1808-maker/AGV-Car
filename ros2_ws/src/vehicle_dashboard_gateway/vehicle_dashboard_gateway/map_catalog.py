"""Read saved map metadata and resolve catalog entries inside one directory."""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path


def list_saved_maps(directory: str) -> list[dict[str, object]]:
    """List regular YAML maps without following symlinks."""
    root = Path(directory).expanduser().resolve()
    if not root.exists():
        return []
    if not root.is_dir():
        raise NotADirectoryError(str(root))
    maps = []
    with os.scandir(root) as entries:
        for entry in entries:
            if (
                not entry.name.lower().endswith('.yaml')
                or entry.is_symlink()
                or not entry.is_file(follow_symlinks=False)
            ):
                continue
            stat = entry.stat(follow_symlinks=False)
            maps.append({
                'name': entry.name,
                'modifiedAt': datetime.fromtimestamp(
                    stat.st_mtime, tz=timezone.utc,
                ).isoformat(),
                'sizeBytes': stat.st_size,
            })
    return sorted(maps, key=lambda item: (item['name'].casefold(), item['name']))


def resolve_saved_map(directory: str, name: object) -> Path | None:
    """Resolve one catalog name without accepting paths or symbolic links."""
    if (
        not isinstance(name, str)
        or not name
        or len(name) > 255
        or Path(name).name != name
        or name in {'.', '..'}
        or not name.lower().endswith('.yaml')
    ):
        return None
    root = Path(directory).expanduser().resolve()
    candidate = root / name
    try:
        if candidate.is_symlink() or not candidate.is_file():
            return None
        resolved = candidate.resolve(strict=True)
    except (OSError, RuntimeError):
        return None
    return resolved if resolved.parent == root else None

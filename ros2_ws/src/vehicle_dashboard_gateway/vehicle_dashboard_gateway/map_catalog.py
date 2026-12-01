"""Read saved map metadata and resolve catalog entries inside one directory."""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import uuid

import yaml


_MAP_METADATA_VERSION = 4
_LEGACY_MAP_METADATA_VERSION = 1
_PREVIOUS_MAP_METADATA_VERSION = 2
_SAMPLED_GRAPH_METADATA_VERSION = 3
_MAP_FILE_ROLES = ('yaml', 'image', 'posegraph', 'data')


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


def _regular_map_file(root: Path, path: Path, role: str) -> tuple[Path, str]:
    """Resolve a nonempty map artifact without following symlinks."""
    try:
        relative = path.relative_to(root) if path.is_absolute() else path
        if relative.is_absolute() or not relative.parts or any(
            part in {'.', '..'} for part in relative.parts
        ):
            raise ValueError
        candidate = root / relative
        current = root
        for part in relative.parts:
            current = current / part
            if current.is_symlink():
                raise ValueError
        resolved = candidate.resolve(strict=True)
        resolved.relative_to(root)
        if not resolved.is_file() or resolved.stat().st_size == 0:
            raise ValueError
    except (OSError, RuntimeError, ValueError) as error:
        raise ValueError(
            f'{role} must be a nonempty regular file inside the maps directory: {path}'
        ) from error
    return resolved, relative.as_posix()


def _map_bundle_files(root: Path, yaml_path: Path) -> dict[str, dict[str, str]]:
    try:
        with yaml_path.open(encoding='utf-8') as stream:
            content = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read map YAML {yaml_path.name}: {error}') from error
    if not isinstance(content, dict):
        raise ValueError('map YAML must contain an image and map metadata')

    resolution = content.get('resolution')
    origin = content.get('origin')
    free_threshold = content.get('free_thresh')
    occupied_threshold = content.get('occupied_thresh')
    negate = content.get('negate')
    mode = content.get('mode', 'trinary')
    if (
        type(resolution) not in (int, float)
        or not math.isfinite(resolution)
        or resolution <= 0.0
        or not isinstance(origin, list)
        or len(origin) != 3
        or any(type(value) not in (int, float) or not math.isfinite(value) for value in origin)
        or type(free_threshold) not in (int, float)
        or type(occupied_threshold) not in (int, float)
        or not math.isfinite(free_threshold)
        or not math.isfinite(occupied_threshold)
        or not 0.0 <= free_threshold < occupied_threshold <= 1.0
        or type(negate) not in (int, float)
        or negate not in (0, 1)
        or not isinstance(mode, str)
        or mode not in {'trinary', 'scale', 'raw'}
    ):
        raise ValueError('map YAML has invalid resolution, origin, thresholds, negate, or mode')

    image = content.get('image')
    if not isinstance(image, str) or not image.strip():
        raise ValueError('map YAML has no image entry')
    if image.startswith(('package://', 'file://')):
        raise ValueError('map image must be stored inside the maps directory')
    image_path = Path(image).expanduser()
    if not image_path.is_absolute():
        image_path = root / image_path
    base_path = yaml_path.with_suffix('')
    paths = {
        'yaml': yaml_path,
        'image': image_path,
        'posegraph': Path(f'{base_path}.posegraph'),
        'data': Path(f'{base_path}.data'),
    }
    records = {}
    for role in _MAP_FILE_ROLES:
        resolved, relative_name = _regular_map_file(root, paths[role], role)
        digest = hashlib.sha256()
        with resolved.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        records[role] = {
            'name': relative_name,
            'sha256': digest.hexdigest(),
        }
    return records


def _saved_map_metadata(
    root: Path,
    name: object,
    map_id: str,
    graph_node_count: int | None,
    graph_node_anchors: list[dict[str, int | float]] | None,
    graph_edge_anchors: list[dict[str, float]] | None,
) -> dict[str, object]:
    yaml_path = resolve_saved_map(str(root), name)
    if yaml_path is None:
        raise ValueError('map YAML must be a regular file in the maps directory')
    return {
        'version': _MAP_METADATA_VERSION,
        'map_id': map_id,
        'map_name': yaml_path.name,
        'graph_node_count': graph_node_count,
        'graph_node_anchors': graph_node_anchors,
        'graph_edge_anchors': graph_edge_anchors,
        'files': _map_bundle_files(root, yaml_path),
    }


def _validated_graph_node_anchors(
    anchors: object,
    graph_node_count: int | None,
    *,
    allow_partial: bool = False,
) -> list[dict[str, int | float]] | None:
    if anchors is None:
        return None
    if not isinstance(anchors, list) or len(anchors) < 2:
        raise ValueError('graph_node_anchors must contain at least two graph nodes')
    if graph_node_count is None or len(anchors) > graph_node_count or (
        not allow_partial and len(anchors) != graph_node_count
    ):
        raise ValueError('graph_node_anchors must match graph_node_count')
    validated = []
    seen_ids = set()
    for anchor in anchors:
        if not isinstance(anchor, dict):
            raise ValueError('graph_node_anchors entries must be node mappings')
        node_id = anchor.get('id')
        x = anchor.get('x')
        y = anchor.get('y')
        if (
            type(node_id) is not int
            or node_id in seen_ids
            or type(x) not in (int, float)
            or type(y) not in (int, float)
            or not math.isfinite(x)
            or not math.isfinite(y)
        ):
            raise ValueError('graph_node_anchors must contain unique finite node poses')
        seen_ids.add(node_id)
        validated.append({'id': node_id, 'x': float(x), 'y': float(y)})
    return validated


def _validated_graph_edge_anchors(edges: object) -> list[dict[str, float]] | None:
    if edges is None:
        return None
    if not isinstance(edges, list) or not edges:
        raise ValueError('graph_edge_anchors must contain graph edge poses')
    validated = []
    for edge in edges:
        if not isinstance(edge, dict):
            raise ValueError('graph_edge_anchors entries must be edge mappings')
        values = tuple(edge.get(name) for name in ('x1', 'y1', 'x2', 'y2'))
        if any(
            type(value) not in (int, float) or not math.isfinite(value)
            for value in values
        ):
            raise ValueError('graph_edge_anchors must contain finite graph edge poses')
        validated.append(dict(zip(
            ('x1', 'y1', 'x2', 'y2'), map(float, values),
        )))
    return validated


def create_saved_map_metadata(
    directory: str,
    name: object,
    graph_node_count: int | None,
    *,
    graph_node_anchors: object = None,
    graph_edge_anchors: object = None,
) -> dict[str, object]:
    """Write an atomic identity and integrity sidecar for a complete SLAM bundle."""
    if graph_node_count is not None and (
        type(graph_node_count) is not int or graph_node_count < 0
    ):
        raise ValueError('graph_node_count must be a nonnegative integer or None')
    anchors = _validated_graph_node_anchors(
        graph_node_anchors, graph_node_count,
    )
    edge_anchors = _validated_graph_edge_anchors(graph_edge_anchors)
    root = Path(directory).expanduser().resolve()
    if not root.is_dir():
        raise ValueError(f'maps directory does not exist: {root}')
    metadata = _saved_map_metadata(
        root, name, str(uuid.uuid4()), graph_node_count, anchors, edge_anchors,
    )
    metadata_path = root / f"{Path(str(name)).stem}.metadata.json"
    if metadata_path.is_symlink():
        raise ValueError(f'map metadata path cannot be a symbolic link: {metadata_path}')

    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode='w', encoding='utf-8', dir=root,
            prefix=f'.{metadata_path.stem}.', suffix='.tmp', delete=False,
        ) as stream:
            temporary_path = Path(stream.name)
            json.dump(metadata, stream, sort_keys=True, separators=(',', ':'))
            stream.write('\n')
        os.replace(temporary_path, metadata_path)
    except OSError as error:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)
        raise ValueError(f'cannot write map metadata: {error}') from error
    return metadata


def resolve_saved_map_bundle(directory: str, name: object) -> dict[str, object] | None:
    """Return a saved map bundle only when its identity and every file hash match."""
    root = Path(directory).expanduser().resolve()
    yaml_path = resolve_saved_map(str(root), name)
    if yaml_path is None:
        return None
    metadata_path = root / f'{yaml_path.stem}.metadata.json'
    if metadata_path.is_symlink() or not metadata_path.is_file():
        return None
    try:
        metadata = json.loads(metadata_path.read_text(encoding='utf-8'))
        map_id = metadata.get('map_id') if isinstance(metadata, dict) else None
        if (
            not isinstance(map_id, str)
            or str(uuid.UUID(map_id)) != map_id
            or type(metadata.get('version')) is not int
            or metadata.get('version') not in {
                _LEGACY_MAP_METADATA_VERSION, _PREVIOUS_MAP_METADATA_VERSION,
                _SAMPLED_GRAPH_METADATA_VERSION, _MAP_METADATA_VERSION,
            }
        ):
            return None
        if metadata['version'] == _LEGACY_MAP_METADATA_VERSION:
            expected = {
                'version': _LEGACY_MAP_METADATA_VERSION,
                'map_id': map_id,
                'map_name': resolve_saved_map(str(root), name).name,
                'files': _map_bundle_files(
                    root, resolve_saved_map(str(root), name),
                ),
            }
        elif metadata['version'] == _PREVIOUS_MAP_METADATA_VERSION:
            graph_node_count = metadata.get('graph_node_count')
            if graph_node_count is not None and (
                type(graph_node_count) is not int or graph_node_count < 0
            ):
                return None
            yaml_path = resolve_saved_map(str(root), name)
            expected = {
                'version': _PREVIOUS_MAP_METADATA_VERSION,
                'map_id': map_id,
                'map_name': yaml_path.name,
                'graph_node_count': graph_node_count,
                'files': _map_bundle_files(root, yaml_path),
            }
        elif metadata['version'] == _SAMPLED_GRAPH_METADATA_VERSION:
            graph_node_count = metadata.get('graph_node_count')
            if graph_node_count is not None and (
                type(graph_node_count) is not int or graph_node_count < 0
            ):
                return None
            anchors = _validated_graph_node_anchors(
                metadata.get('graph_node_anchors'), graph_node_count,
                allow_partial=True,
            )
            expected = {
                'version': _SAMPLED_GRAPH_METADATA_VERSION,
                'map_id': map_id,
                'map_name': yaml_path.name,
                'graph_node_count': graph_node_count,
                'graph_node_anchors': anchors,
                'files': _map_bundle_files(root, yaml_path),
            }
        else:
            graph_node_count = metadata.get('graph_node_count')
            if graph_node_count is not None and (
                type(graph_node_count) is not int or graph_node_count < 0
            ):
                return None
            anchors = _validated_graph_node_anchors(
                metadata.get('graph_node_anchors'), graph_node_count,
            )
            edge_anchors = _validated_graph_edge_anchors(
                metadata.get('graph_edge_anchors'),
            )
            expected = _saved_map_metadata(
                root, name, map_id, graph_node_count, anchors, edge_anchors,
            )
    except (OSError, RuntimeError, UnicodeError, ValueError, json.JSONDecodeError):
        return None
    return metadata if metadata == expected else None

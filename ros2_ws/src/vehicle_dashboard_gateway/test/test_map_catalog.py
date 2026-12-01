"""Keep dashboard map selection scoped to regular YAML files in its map folder."""

import os

from vehicle_dashboard_gateway.map_catalog import list_saved_maps, resolve_saved_map


def test_catalog_lists_regular_yaml_files_with_metadata(tmp_path):
    (tmp_path / 'Office.yaml').write_text('image: Office.pgm\n', encoding='utf-8')
    (tmp_path / 'ignore.pgm').write_bytes(b'pixels')
    (tmp_path / 'ignore.posegraph').write_bytes(b'pose graph')
    (tmp_path / 'ignore.yml').write_text('image: map.pgm\n', encoding='utf-8')

    maps = list_saved_maps(str(tmp_path))

    assert maps == [{
        'name': 'Office.yaml',
        'modifiedAt': maps[0]['modifiedAt'],
        'sizeBytes': len('image: Office.pgm\n'),
    }]
    assert isinstance(maps[0]['modifiedAt'], str)


def test_catalog_ignores_symlinked_maps_and_rejects_path_traversal(tmp_path):
    maps_dir = tmp_path / 'maps'
    maps_dir.mkdir()
    outside = tmp_path / 'outside.yaml'
    outside.write_text('image: elsewhere.pgm\n', encoding='utf-8')
    (maps_dir / 'safe.yaml').write_text('image: safe.pgm\n', encoding='utf-8')
    (maps_dir / 'linked.yaml').symlink_to(outside)

    assert [entry['name'] for entry in list_saved_maps(str(maps_dir))] == ['safe.yaml']
    assert resolve_saved_map(str(maps_dir), 'safe.yaml') == maps_dir / 'safe.yaml'
    for name in ('../outside.yaml', '/etc/passwd', 'linked.yaml', 'missing.yaml', None):
        assert resolve_saved_map(str(maps_dir), name) is None


def test_missing_maps_directory_is_an_empty_catalog(tmp_path):
    assert list_saved_maps(str(tmp_path / 'not-created')) == []


def test_map_catalog_is_sorted_by_name_not_filesystem_order(tmp_path):
    for name in ('b.yaml', 'A.yaml', 'c.yaml'):
        (tmp_path / name).write_text('map', encoding='utf-8')
    os.utime(tmp_path / 'b.yaml', (2, 2))
    os.utime(tmp_path / 'A.yaml', (1, 1))

    assert [entry['name'] for entry in list_saved_maps(str(tmp_path))] == [
        'A.yaml', 'b.yaml', 'c.yaml',
    ]

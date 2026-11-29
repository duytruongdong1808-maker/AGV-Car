"""Map artifact bundle metadata and integrity checks."""

import ast
from concurrent.futures import Future
import hashlib
import json
from pathlib import Path
import tempfile
import threading
from types import MethodType, SimpleNamespace
import unittest
import uuid

from vehicle_dashboard_gateway import map_catalog


class MapBundleMetadataTests(unittest.TestCase):
    def setUp(self):
        self._temporary_directory = tempfile.TemporaryDirectory()
        self.directory = Path(self._temporary_directory.name)
        self.map_name = 'office.yaml'
        (self.directory / self.map_name).write_text(
            'image: office.pgm\n'
            'mode: trinary\n'
            'resolution: 0.05\n'
            'origin: [1.0, -2.0, 0.0]\n'
            'negate: 0\n'
            'occupied_thresh: 0.65\n'
            'free_thresh: 0.25\n',
            encoding='utf-8',
        )
        (self.directory / 'office.pgm').write_bytes(b'P5\n1 1\n255\n\x7f')
        (self.directory / 'office.posegraph').write_bytes(b'serialized pose graph')
        (self.directory / 'office.data').write_bytes(b'serialized scan data')

    def tearDown(self):
        self._temporary_directory.cleanup()

    def _writer(self):
        writer = getattr(map_catalog, 'create_saved_map_metadata', None)
        self.assertTrue(callable(writer), 'saved map metadata writer is missing')
        return writer

    def _resolver(self):
        resolver = getattr(map_catalog, 'resolve_saved_map_bundle', None)
        self.assertTrue(callable(resolver), 'saved map bundle validator is missing')
        return resolver

    def test_saved_map_gets_identity_and_hashes_for_all_required_files(self):
        metadata = self._writer()(str(self.directory), self.map_name, 3)

        self.assertEqual(
            set(metadata['files']), {'yaml', 'image', 'posegraph', 'data'},
        )
        self.assertEqual(metadata['files']['yaml']['name'], self.map_name)
        self.assertEqual(metadata['graph_node_count'], 3)
        self.assertEqual(metadata['files']['image']['name'], 'office.pgm')
        self.assertEqual(
            metadata['files']['posegraph']['sha256'],
            hashlib.sha256(b'serialized pose graph').hexdigest(),
        )
        self.assertEqual(
            metadata['files']['data']['sha256'],
            hashlib.sha256(b'serialized scan data').hexdigest(),
        )
        self.assertEqual(str(uuid.UUID(metadata['map_id'])), metadata['map_id'])
        manifest = self.directory / 'office.metadata.json'
        self.assertEqual(json.loads(manifest.read_text(encoding='utf-8')), metadata)
        self.assertEqual(
            self._resolver()(str(self.directory), self.map_name), metadata,
        )

    def test_metadata_writer_refuses_a_missing_serialized_data_file(self):
        (self.directory / 'office.data').unlink()

        with self.assertRaisesRegex(ValueError, 'office.data'):
            self._writer()(str(self.directory), self.map_name, 3)

        self.assertFalse((self.directory / 'office.metadata.json').exists())

    def test_bundle_validator_rejects_changed_content_in_any_file(self):
        self._writer()(str(self.directory), self.map_name, 3)
        original = {
            name: (self.directory / name).read_bytes()
            for name in (
                'office.yaml', 'office.pgm', 'office.posegraph', 'office.data',
            )
        }
        mutations = {
            'office.yaml': lambda content: content.replace(b'0.05', b'0.06'),
            'office.pgm': lambda content: content + b'changed image',
            'office.posegraph': lambda content: content + b'changed graph',
            'office.data': lambda content: content + b'changed data',
        }
        for name, mutate in mutations.items():
            with self.subTest(name=name):
                self._writer()(str(self.directory), self.map_name, 3)
                path = self.directory / name
                path.write_bytes(mutate(original[name]))
                self.assertIsNone(
                    self._resolver()(str(self.directory), self.map_name),
                )
                path.write_bytes(original[name])

    def test_invalid_yaml_metadata_is_not_saved_as_a_bundle(self):
        map_path = self.directory / self.map_name
        map_path.write_text(
            map_path.read_text(encoding='utf-8').replace(
                'resolution: 0.05', 'resolution: 0.0',
            ),
            encoding='utf-8',
        )

        with self.assertRaisesRegex(ValueError, 'invalid resolution'):
            self._writer()(str(self.directory), self.map_name, 3)

        self.assertFalse((self.directory / 'office.metadata.json').exists())

    def test_legacy_map_remains_resolvable_for_localization(self):
        self.assertEqual(
            map_catalog.resolve_saved_map(str(self.directory), self.map_name),
            self.directory / self.map_name,
        )
        self.assertIsNone(
            self._resolver()(str(self.directory), self.map_name),
        )

    def test_version_one_bundle_remains_previewable_without_graph_size_proof(self):
        metadata = self._writer()(str(self.directory), self.map_name, 3)
        metadata['version'] = 1
        metadata.pop('graph_node_count')
        metadata.pop('graph_node_anchors')
        metadata.pop('graph_edge_anchors')
        (self.directory / 'office.metadata.json').write_text(
            json.dumps(metadata), encoding='utf-8',
        )

        resolved = self._resolver()(str(self.directory), self.map_name)

        self.assertEqual(resolved, metadata)

    def test_version_two_bundle_remains_previewable_without_graph_anchors(self):
        metadata = self._writer()(str(self.directory), self.map_name, 3)
        metadata['version'] = 2
        metadata.pop('graph_node_anchors')
        metadata.pop('graph_edge_anchors')
        (self.directory / 'office.metadata.json').write_text(
            json.dumps(metadata), encoding='utf-8',
        )

        self.assertEqual(
            self._resolver()(str(self.directory), self.map_name), metadata,
        )

    def test_version_three_bundle_remains_previewable_with_sparse_anchors(self):
        metadata = self._writer()(
            str(self.directory), self.map_name, 2,
            graph_node_anchors=[
                {'id': 2, 'x': 1.0, 'y': -2.0},
                {'id': 5, 'x': 2.0, 'y': -1.0},
            ],
        )
        metadata['version'] = 3
        metadata['graph_node_count'] = 8
        metadata.pop('graph_edge_anchors')
        (self.directory / 'office.metadata.json').write_text(
            json.dumps(metadata), encoding='utf-8',
        )

        self.assertEqual(
            self._resolver()(str(self.directory), self.map_name), metadata,
        )

    def test_new_bundle_records_all_graph_nodes_and_edges(self):
        anchors = [
            {'id': node_id, 'x': float(node_id), 'y': -2.0}
            for node_id in range(8)
        ]
        edges = [
            {
                'x1': float(node_id), 'y1': -2.0,
                'x2': float(node_id + 1), 'y2': -2.0,
            }
            for node_id in range(7)
        ]

        metadata = self._writer()(
            str(self.directory), self.map_name, 8,
            graph_node_anchors=anchors,
            graph_edge_anchors=edges,
        )

        self.assertEqual(metadata['version'], 4)
        self.assertEqual(metadata['graph_node_anchors'], anchors)
        self.assertEqual(metadata['graph_edge_anchors'], edges)
        self.assertEqual(
            self._resolver()(str(self.directory), self.map_name), metadata,
        )

    def test_new_bundle_rejects_duplicate_or_nonfinite_graph_anchors(self):
        anchors = [
            {'id': 2, 'x': 1.0, 'y': -2.0},
            {'id': 2, 'x': float('nan'), 'y': -1.0},
        ]

        with self.assertRaisesRegex(ValueError, 'unique finite node poses'):
            self._writer()(
                str(self.directory), self.map_name, 2,
                graph_node_anchors=anchors,
            )

    def test_new_bundle_rejects_an_incomplete_graph_node_signature(self):
        with self.assertRaisesRegex(ValueError, 'match graph_node_count'):
            self._writer()(
                str(self.directory), self.map_name, 3,
                graph_node_anchors=[
                    {'id': 0, 'x': 1.0, 'y': 2.0},
                    {'id': 1, 'x': 2.0, 'y': 3.0},
                ],
            )

    def test_new_bundle_rejects_nonfinite_graph_edge_anchors(self):
        with self.assertRaisesRegex(ValueError, 'finite graph edge poses'):
            self._writer()(
                str(self.directory), self.map_name, 2,
                graph_node_anchors=[
                    {'id': 0, 'x': 1.0, 'y': 2.0},
                    {'id': 1, 'x': 2.0, 'y': 3.0},
                ],
                graph_edge_anchors=[{
                    'x1': 1.0, 'y1': 2.0,
                    'x2': float('nan'), 'y2': 3.0,
                }],
            )

    def test_metadata_writer_rejects_an_image_outside_the_map_directory(self):
        (self.directory / 'office.pgm').unlink()
        outside_image = self.directory.parent / 'outside.pgm'
        outside_image.write_bytes(b'P5\n1 1\n255\n\x7f')
        (self.directory / self.map_name).write_text(
            (self.directory / self.map_name).read_text(encoding='utf-8').replace(
                'office.pgm', '../outside.pgm',
            ),
            encoding='utf-8',
        )

        with self.assertRaisesRegex(ValueError, 'inside the maps directory'):
            self._writer()(str(self.directory), self.map_name, 3)

        self.assertFalse((self.directory / 'office.metadata.json').exists())

    def test_successful_slam_save_writes_a_verified_bundle_sidecar(self):
        gateway_source = (
            Path(__file__).resolve().parents[1]
            / 'vehicle_dashboard_gateway' / 'gateway.py'
        )
        tree = ast.parse(gateway_source.read_text(encoding='utf-8'))
        gateway_class = next(
            item for item in tree.body
            if isinstance(item, ast.ClassDef) and item.name == 'DashboardGateway'
        )
        callback_methods = [
            item for item in gateway_class.body
            if isinstance(item, ast.FunctionDef)
            and item.name in {
                '_on_map_saved', '_on_map_serialized', '_write_saved_map_metadata',
                '_metadata_graph_node_anchors', '_metadata_graph_edge_anchors',
            }
        ]
        callback_module = ast.Module(
            body=[
                ast.ImportFrom(
                    module='__future__', names=[ast.alias(name='annotations')], level=0,
                ),
                *callback_methods,
            ],
            type_ignores=[],
        )
        serialize_type = SimpleNamespace(
            Request=lambda: SimpleNamespace(filename=''),
            Response=SimpleNamespace(RESULT_SUCCESS=0),
        )
        save_type = SimpleNamespace(
            Response=SimpleNamespace(RESULT_NO_MAP_RECEIEVD=1, RESULT_SUCCESS=0),
        )
        scope = {
            'SerializePoseGraph': serialize_type,
            'SaveMap': save_type,
            'Path': Path,
            'threading': threading,
            'time': SimpleNamespace(monotonic=lambda: 100.0),
            'SLAM_GRAPH_VISUALIZATION_MAX_AGE': 15.0,
            'create_saved_map_metadata': map_catalog.create_saved_map_metadata,
        }
        exec(
            compile(ast.fix_missing_locations(callback_module), str(gateway_source), 'exec'),
            scope,
        )

        serialize_response = Future()
        serialize_requests = []
        client = SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=lambda request: serialize_requests.append(request) or serialize_response,
        )
        gateway = SimpleNamespace(
            _serialize_map_client=client,
            _lock=threading.RLock(),
            _slam_graph_node_count=3,
            _slam_graph_nodes=[
                {'id': 0, 'x': 0.1, 'y': 0.2},
                {'id': 1, 'x': 1.0, 'y': 0.2},
                {'id': 2, 'x': 1.5, 'y': 0.2},
            ],
            _slam_graph_edges=[{
                'x1': 0.1, 'y1': 0.2,
                'x2': 1.0, 'y2': 0.2,
            }, {
                'x1': 1.0, 'y1': 0.2,
                'x2': 1.5, 'y2': 0.2,
            }],
            _slam_graph_updated_at=100.0,
        )
        gateway._on_map_saved = MethodType(scope['_on_map_saved'], gateway)
        gateway._on_map_serialized = MethodType(scope['_on_map_serialized'], gateway)
        gateway._write_saved_map_metadata = MethodType(
            scope['_write_saved_map_metadata'], gateway,
        )
        gateway._metadata_graph_node_anchors = MethodType(
            scope['_metadata_graph_node_anchors'], gateway,
        )
        gateway._metadata_graph_edge_anchors = MethodType(
            scope['_metadata_graph_edge_anchors'], gateway,
        )
        completion = Future()
        saved_response = Future()
        saved_response.set_result(SimpleNamespace(result=0))
        base_path = self.directory / 'office'

        gateway._on_map_saved(saved_response, str(base_path), completion)
        self.assertEqual(serialize_requests[0].filename, str(base_path))
        self.assertFalse(completion.done())
        serialize_response.set_result(SimpleNamespace(result=0))

        self.assertEqual(completion.result(timeout=2), {})
        self.assertIsNotNone(
            map_catalog.resolve_saved_map_bundle(str(self.directory), self.map_name),
        )
        metadata = map_catalog.resolve_saved_map_bundle(
            str(self.directory), self.map_name,
        )
        self.assertEqual(len(metadata['graph_node_anchors']), 3)
        self.assertEqual(len(metadata['graph_edge_anchors']), 2)

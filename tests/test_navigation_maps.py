"""Versioning, raster orientation, imports and safe waypoint placement."""

import hashlib
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))
from robocup_navigation.maps import MapStore

try:
    import yaml  # noqa: F401
    HAS_YAML = True
except ImportError:
    HAS_YAML = False


def grid(data=None, width=3, height=2, origin=None):
    return {"width": width, "height": height, "resolution": 0.5,
            "origin": origin or {"x": -1.0, "y": 2.0, "yaw": 0.0},
            "data": data if data is not None else [0] * (width * height)}


class MapStoreTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.store = MapStore(self.root / "data")

    def tearDown(self):
        self.temporary.cleanup()

    def test_snapshot_y_flip_unknown_values_and_checksum(self):
        # Bottom row is free/occupied/unknown; top row reverses the first two.
        source = grid([0, 100, -1, 100, 0, -1])
        metadata = self.store.save_grid("试验地图", source)
        pgm_path = self.store.map_yaml(metadata["id"]).with_name("map.pgm")
        raw = pgm_path.read_bytes()
        self.assertEqual(raw[-6:], bytes([0, 254, 205, 254, 0, 205]))
        self.assertEqual(hashlib.sha256(raw).hexdigest(), metadata["sha256"])
        saved = self.store.get_grid(metadata["id"])
        self.assertEqual(saved["data"], source["data"])
        self.assertEqual(saved["origin"], source["origin"])
        self.assertEqual(saved["map_id"], metadata["id"])
        self.assertEqual(self.store.waypoints(metadata["id"]), [])

    def test_probability_snapshot_is_explicitly_trinary(self):
        metadata = self.store.save_grid("thresholds", grid([0, 25, 26, 64, 65, 100]))
        self.assertEqual(self.store.get_grid(metadata["id"])["data"], [0, 0, -1, -1, 100, 100])

    def test_same_name_creates_separate_versions_and_no_inherited_points(self):
        first = self.store.save_grid("比赛场地", grid())
        self.store.save_waypoint(first["id"], {"name": "客厅", "x": -0.75, "y": 2.25})
        second = self.store.save_grid("比赛场地", grid())
        self.assertNotEqual(first["id"], second["id"])
        self.assertEqual(len(self.store.list_maps()), 2)
        self.assertEqual(self.store.waypoints(second["id"]), [])
        self.assertEqual(len(self.store.waypoints(first["id"])), 1)

    def test_incomplete_save_is_not_listed_or_left_as_a_map(self):
        with patch("robocup_navigation.maps.os.rename", side_effect=OSError("disk error")):
            with self.assertRaises(OSError):
                self.store.save_grid("failure", grid())
        self.assertEqual(self.store.list_maps(), [])
        self.assertEqual(list(self.store.maps_root.iterdir()), [])

    def test_rotated_origin_transforms_world_coordinates_and_bounds(self):
        # Local cell (0,0) has world centre (9.75, 20.25) at a +90deg origin.
        source = grid([0, 100, -1, 0, 0, 0], origin={"x": 10.0, "y": 20.0, "yaw": math.pi / 2})
        metadata = self.store.save_grid("rotated", source)
        point = self.store.save_waypoint(metadata["id"], {
            "name": "入口", "role": "start", "x": 9.75, "y": 20.25, "yaw": math.pi,
        })
        self.assertEqual(point["frame_id"], "map")
        self.assertEqual(point["map_id"], metadata["id"])
        for x, y in ((9.75, 20.75), (9.75, 21.25), (10.1, 20.25), (9.75, 21.6)):
            with self.subTest(x=x, y=y), self.assertRaises(ValueError):
                self.store.save_waypoint(metadata["id"], {"name": "不安全", "x": x, "y": y})

    def test_edit_keeps_id_and_requires_same_map_existing_id(self):
        first = self.store.save_grid("first", grid())
        second = self.store.save_grid("second", grid())
        point = self.store.save_waypoint(first["id"], {"name": "point", "x": -0.75, "y": 2.25})
        changed = self.store.save_waypoint(first["id"], {
            **point, "name": "renamed", "x": -0.25, "yaw": 1.0,
        })
        self.assertEqual(changed["id"], point["id"])
        self.assertEqual(len(self.store.waypoints(first["id"])), 1)
        with self.assertRaises(KeyError):
            self.store.save_waypoint(second["id"], {**point, "map_id": second["id"]})
        with self.assertRaises(ValueError):
            self.store.save_waypoint(first["id"], {**point, "map_id": second["id"]})
        self.store.delete_waypoint(first["id"], point["id"])
        self.assertEqual(self.store.waypoints(first["id"]), [])
        with self.assertRaises(KeyError):
            self.store.delete_waypoint(first["id"], point["id"])

    def test_path_traversal_and_bad_names_cannot_access_outside_store(self):
        for identifier in ("../outside", "..", "a/b", "a\\b", "C:\\maps", "", "."):
            with self.subTest(identifier=identifier):
                with self.assertRaises(ValueError):
                    self.store.get_map(identifier)
        for name in ("../outside", "", "x" * 81, "bad\nname"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.store.save_grid(name, grid())
        metadata = self.store.save_grid("safe", grid())
        with self.assertRaises(ValueError):
            self.store.delete_waypoint(metadata["id"], "../../escape")

    def test_non_finite_values_and_unknown_space_cannot_be_waypoints(self):
        metadata = self.store.save_grid("safe", grid([-1, 100, 0, 0, 0, 0]))
        point = {"name": "bad", "x": 0.25, "y": 2.25, "yaw": 0.0}
        for field in ("x", "y", "yaw"):
            for value in (float("nan"), float("inf"), "0", True):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    self.store.save_waypoint(metadata["id"], {**point, field: value})
        for x in (-0.75, -0.25):
            with self.assertRaises(ValueError):
                self.store.save_waypoint(metadata["id"], {**point, "x": x})
        self.assertEqual(self.store.waypoints(metadata["id"]), [])

    def test_grid_validation_rejects_bad_shape_and_cells_before_creating_files(self):
        for changes in ({"width": -1}, {"height": True}, {"data": [0]},
                        {"data": [101] * 6}, {"resolution": 0},
                        {"origin": {"x": float("nan")}}, {"frame_id": "odom"}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.store.save_grid("invalid", {**grid(), **changes})
        self.assertEqual(self.store.list_maps(), [])

    def test_modified_image_is_rejected_before_point_placement(self):
        metadata = self.store.save_grid("safe", grid())
        path = self.store.map_yaml(metadata["id"]).with_name("map.pgm")
        raw = bytearray(path.read_bytes())
        raw[-1] = 0
        path.write_bytes(raw)
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.store.get_grid(metadata["id"])

    def test_modified_yaml_cannot_be_loaded_with_old_waypoint_coordinates(self):
        metadata = self.store.save_grid("safe", grid())
        path = self.store.map_yaml(metadata["id"])
        path.write_text(path.read_text(encoding="utf-8").replace("origin:", "renamed_origin:"), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.store.map_yaml(metadata["id"])

    def write_import(self, pgm, extra="", image="source.pgm"):
        directory = self.root / "import"
        directory.mkdir(exist_ok=True)
        (directory / image).write_bytes(pgm)
        path = directory / "source.yaml"
        path.write_text(
            f"image: {image}\nresolution: 0.5\norigin: [1.0, -2.0, 0.0]\n"
            "negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n" + extra,
            encoding="utf-8",
        )
        return path

    @unittest.skipUnless(HAS_YAML, "PyYAML is required only for map import")
    def test_import_ascii_pgm_comments_thresholds_and_relative_image(self):
        path = self.write_import(b"P2\n# comment\n3 2\n255\n0 205 254\n254 # cell\n0 205\n")
        metadata = self.store.import_yaml(path, "导入场地")
        saved = self.store.get_grid(metadata["id"])
        self.assertEqual(saved["data"], [0, 100, -1, 100, -1, 0])
        self.assertEqual(saved["origin"], {"x": 1.0, "y": -2.0, "yaw": 0.0})
        self.assertEqual(metadata["name"], "导入场地")

    @unittest.skipUnless(HAS_YAML, "PyYAML is required only for map import")
    def test_import_16bit_big_endian_negate_and_custom_thresholds(self):
        raster = struct.pack(">6H", 0, 65535, 32768, 65535, 0, 32768)
        path = self.write_import(b"P5\n# 16 bit\n3 2\n65535\n" + raster,
                                 "negate: 1\nfree_thresh: 0.2\noccupied_thresh: 0.8\n")
        metadata = self.store.import_yaml(path)
        self.assertEqual(self.store.get_grid(metadata["id"])["data"], [100, 0, -1, 0, 100, -1])

    @unittest.skipUnless(HAS_YAML, "PyYAML is required only for map import")
    def test_binary_header_parser_preserves_whitespace_and_hash_pixel_bytes(self):
        path = self.write_import(b"P5\r\n# header\r\n3 1\r\n255\r\n" + bytes([10, 32, 35]))
        metadata = self.store.import_yaml(path)
        self.assertEqual(self.store.get_grid(metadata["id"])["data"], [100, 100, 100])

    @unittest.skipUnless(HAS_YAML, "PyYAML is required only for map import")
    def test_import_rejects_png_and_invalid_pgm_without_publishing(self):
        path = self.write_import(b"not a PNG", image="source.png")
        with self.assertRaisesRegex(ValueError, "PNG"):
            self.store.import_yaml(path)
        path = self.write_import(b"P5\n3 2\n255\n\x00")
        with self.assertRaisesRegex(ValueError, "truncated"):
            self.store.import_yaml(path)
        self.assertEqual(self.store.list_maps(), [])


if __name__ == "__main__":
    unittest.main()

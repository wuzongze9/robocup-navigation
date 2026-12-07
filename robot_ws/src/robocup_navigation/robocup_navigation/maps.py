"""Versioned map files and waypoints, with no ROS dependency."""

from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import threading
from uuid import uuid4


_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,95}\Z")
_MAX_CELLS = 25_000_000
_SPACE = b" \t\r\n\v\f"


def _identifier(value, label="identifier"):
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise ValueError(f"Invalid {label}")
    return value


def _name(value):
    if not isinstance(value, str):
        raise ValueError("Name must be text")
    value = value.strip()
    if (not value or len(value) > 80 or value in {".", ".."}
            or any(ord(c) < 32 or c in "/\\" for c in value)):
        raise ValueError("Name must contain 1 to 80 characters without path separators")
    return value


def _finite(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{label} must be a finite number")
    return number


def _dimension(value, label):
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{label} must be a positive integer")
    return value


def _grid(grid):
    if not isinstance(grid, dict):
        raise ValueError("Grid must be an object")
    width = _dimension(grid.get("width"), "width")
    height = _dimension(grid.get("height"), "height")
    if width * height > _MAX_CELLS:
        raise ValueError("Map is too large")
    resolution = _finite(grid.get("resolution"), "resolution")
    if resolution <= 0:
        raise ValueError("Resolution must be positive")
    origin = grid.get("origin")
    if not isinstance(origin, dict):
        raise ValueError("Origin must contain x, y and yaw")
    origin = {key: _finite(origin.get(key, 0.0), f"origin.{key}")
              for key in ("x", "y", "yaw")}
    data = grid.get("data")
    if not isinstance(data, (list, tuple)) or len(data) != width * height:
        raise ValueError("Grid data length must equal width times height")
    if any(isinstance(v, bool) or not isinstance(v, int) or v < -1 or v > 100
           for v in data):
        raise ValueError("Occupancy values must be integers -1 or 0 through 100")
    if grid.get("frame_id", "map") != "map":
        raise ValueError("Saved maps must use the map frame")
    return {"width": width, "height": height, "resolution": resolution,
            "origin": origin, "frame_id": "map", "data": list(data)}


def _token(raw, pos):
    while pos < len(raw):
        if raw[pos] in _SPACE:
            pos += 1
        elif raw[pos] == 35:  # PGM comment through end of line.
            end = raw.find(b"\n", pos)
            pos = len(raw) if end < 0 else end + 1
        else:
            break
    start = pos
    while pos < len(raw) and raw[pos] not in _SPACE and raw[pos] != 35:
        pos += 1
    if pos == start:
        raise ValueError("Incomplete PGM header or pixel data")
    return raw[start:pos], pos


def _read_pgm(path):
    raw = Path(path).read_bytes()
    if len(raw) > _MAX_CELLS * 8 + 1_000_000:
        raise ValueError("PGM file is too large")
    pos = 0
    fields = []
    for _ in range(4):
        value, pos = _token(raw, pos)
        fields.append(value)
    magic = fields[0]
    if magic not in {b"P5", b"P2"}:
        raise ValueError("Only PGM P5 and P2 images are supported")
    try:
        width, height, maximum = (int(v) for v in fields[1:])
    except ValueError as exc:
        raise ValueError("Invalid PGM dimensions or maximum") from exc
    _dimension(width, "width")
    _dimension(height, "height")
    count = width * height
    if count > _MAX_CELLS or not 1 <= maximum <= 65535:
        raise ValueError("Unsupported PGM size or maximum")
    if magic == b"P2":
        pixels = []
        try:
            for _ in range(count):
                value, pos = _token(raw, pos)
                pixels.append(int(value))
        except ValueError as exc:
            raise ValueError("Invalid PGM pixel data") from exc
        # Reject extra sample values, while permitting whitespace/comments.
        try:
            _token(raw, pos)
        except ValueError:
            pass
        else:
            raise ValueError("PGM contains extra pixels")
    else:
        if pos >= len(raw) or raw[pos] not in _SPACE:
            raise ValueError("PGM raster must follow a whitespace separator")
        # Do not strip arbitrary whitespace here: 0x0a, 0x20 and '#' are
        # legitimate first pixel bytes. Treat CRLF as one header line ending.
        pos += 2 if raw[pos:pos + 2] == b"\r\n" else 1
        sample_size = 1 if maximum < 256 else 2
        raster = raw[pos:pos + count * sample_size]
        if len(raster) != count * sample_size:
            raise ValueError("PGM raster is truncated")
        if raw[pos + len(raster):].strip(_SPACE):
            raise ValueError("PGM contains extra pixel data")
        if sample_size == 1:
            pixels = list(raster)
        else:
            pixels = [int.from_bytes(raster[i:i + 2], "big")
                      for i in range(0, len(raster), 2)]
    if any(v < 0 or v > maximum for v in pixels):
        raise ValueError("PGM pixel exceeds its declared maximum")
    return width, height, maximum, pixels


def _occupancy(width, height, maximum, pixels, negate, free, occupied):
    data = []
    # PGM rows run top to bottom; OccupancyGrid rows run bottom to top.
    for y in range(height - 1, -1, -1):
        for pixel in pixels[y * width:(y + 1) * width]:
            probability = pixel / maximum if negate else (maximum - pixel) / maximum
            data.append(100 if probability > occupied else 0 if probability < free else -1)
    return data


def _atomic_json(path, content):
    path = Path(path)
    temporary = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
    try:
        with temporary.open("x", encoding="utf-8", newline="\n") as stream:
            json.dump(content, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


class MapStore:
    def __init__(self, data_dir):
        self.data_dir = Path(data_dir).expanduser().resolve()
        self.maps_root = self.data_dir / "maps"
        self.maps_root.mkdir(parents=True, exist_ok=True)
        self.maps_root = self.maps_root.resolve()
        self._lock = threading.RLock()

    def _directory(self, map_id):
        map_id = _identifier(map_id, "map_id")
        directory = (self.maps_root / map_id).resolve()
        if directory.parent != self.maps_root:
            raise ValueError("Map path escapes the map store")
        return directory

    def get_map(self, map_id):
        with self._lock:
            directory = self._directory(map_id)
            if not directory.is_dir():
                raise KeyError(f"Unknown map: {map_id}")
            try:
                metadata = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as exc:
                raise ValueError("Map metadata is missing or invalid") from exc
            if not isinstance(metadata, dict) or metadata.get("id") != map_id:
                raise ValueError("Map metadata does not match its directory")
            yaml_path = directory / "map.yaml"
            if (not yaml_path.is_file() or hashlib.sha256(yaml_path.read_bytes()).hexdigest()
                    != metadata.get("yaml_sha256")):
                raise ValueError("Map YAML checksum mismatch")
            metadata["map_yaml"] = str(directory / "map.yaml")
            return deepcopy(metadata)

    def list_maps(self):
        with self._lock:
            maps = []
            for directory in self.maps_root.iterdir():
                if not directory.is_dir() or not _ID.fullmatch(directory.name):
                    continue
                try:
                    maps.append(self.get_map(directory.name))
                except (KeyError, ValueError, OSError):
                    continue
            return sorted(maps, key=lambda item: item.get("created_at", ""), reverse=True)

    def save_grid(self, name, grid):
        name = _name(name)
        grid = _grid(grid)
        with self._lock:
            map_id = uuid4().hex
            target = self._directory(map_id)
            pending = self.maps_root / f".pending-{map_id}"
            pending.mkdir()
            try:
                width, height = grid["width"], grid["height"]
                raster = bytearray()
                for y in range(height - 1, -1, -1):
                    for value in grid["data"][y * width:(y + 1) * width]:
                        raster.append(205 if value == -1 else
                                      254 if value <= 25 else 0 if value >= 65 else 205)
                pgm = f"P5\n# RoboCup map snapshot\n{width} {height}\n255\n".encode("ascii") + raster
                (pending / "map.pgm").write_bytes(pgm)
                origin = grid["origin"]
                yaml = (
                    "image: map.pgm\n"
                    f"resolution: {grid['resolution']!r}\n"
                    f"origin: [{origin['x']!r}, {origin['y']!r}, {origin['yaw']!r}]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n"
                )
                (pending / "map.yaml").write_text(yaml, encoding="utf-8", newline="\n")
                metadata = {
                    "id": map_id, "name": name, "width": width, "height": height,
                    "resolution": grid["resolution"], "origin": origin,
                    "created_at": datetime.now(timezone.utc).isoformat(),
                    "sha256": hashlib.sha256(pgm).hexdigest(),
                    "yaml_sha256": hashlib.sha256(yaml.encode("utf-8")).hexdigest(),
                    "map_yaml": str(target / "map.yaml"),
                }
                _atomic_json(pending / "metadata.json", metadata)
                _atomic_json(pending / "waypoints.json", [])
                # A new UUID directory is published only after every component
                # exists; old map versions and their points stay untouched.
                os.rename(pending, target)
                return deepcopy(metadata)
            finally:
                if pending.exists():
                    if pending.resolve().parent != self.maps_root:
                        raise ValueError("Temporary map path escapes the map store")
                    shutil.rmtree(pending)

    def map_yaml(self, map_id):
        self.get_map(map_id)
        return self._directory(map_id) / "map.yaml"

    def get_grid(self, map_id):
        with self._lock:
            metadata = self.get_map(map_id)
            path = self._directory(map_id) / "map.pgm"
            width, height, maximum, pixels = _read_pgm(path)
            if (width, height) != (metadata["width"], metadata["height"]):
                raise ValueError("Map image dimensions disagree with metadata")
            if hashlib.sha256(path.read_bytes()).hexdigest() != metadata["sha256"]:
                raise ValueError("Map image checksum mismatch")
            return {
                "map_id": map_id, "frame_id": "map", "width": width, "height": height,
                "resolution": metadata["resolution"], "origin": metadata["origin"],
                # 205/255 is the conventional unknown gray. A free threshold
                # of .25 would silently reinterpret it as free space.
                "data": _occupancy(width, height, maximum, pixels, False, 0.196, 0.65),
            }

    def waypoints(self, map_id):
        with self._lock:
            self.get_map(map_id)
            path = self._directory(map_id) / "waypoints.json"
            try:
                points = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as exc:
                raise ValueError("Waypoint file is missing or invalid") from exc
            if not isinstance(points, list):
                raise ValueError("Waypoint file must contain a list")
            return deepcopy(points)

    def save_waypoint(self, map_id, point):
        with self._lock:
            if not isinstance(point, dict):
                raise ValueError("Waypoint must be an object")
            grid = self.get_grid(map_id)
            points = self.waypoints(map_id)
            identifier = point.get("id")
            existing_index = None
            if identifier is not None:
                _identifier(identifier, "waypoint id")
                existing_index = next((i for i, p in enumerate(points)
                                       if p.get("id") == identifier), None)
                if existing_index is None:
                    raise KeyError("Waypoint id does not exist in this map")
            else:
                identifier = uuid4().hex
            if point.get("map_id", map_id) != map_id:
                raise ValueError("Waypoint belongs to a different map")
            if point.get("frame_id", "map") != "map":
                raise ValueError("Waypoint must use the map frame")
            role = point.get("role", "goal")
            if not isinstance(role, str) or role not in {"start", "goal", "transit"}:
                raise ValueError("Waypoint role must be start, goal or transit")
            saved = {"id": identifier, "name": _name(point.get("name")), "role": role,
                     "x": _finite(point.get("x"), "x"),
                     "y": _finite(point.get("y"), "y"),
                     "yaw": _finite(point.get("yaw", 0.0), "yaw"),
                     "frame_id": "map", "map_id": map_id}
            origin = grid["origin"]
            dx, dy = saved["x"] - origin["x"], saved["y"] - origin["y"]
            cosine, sine = math.cos(origin["yaw"]), math.sin(origin["yaw"])
            gx = math.floor((cosine * dx + sine * dy) / grid["resolution"])
            gy = math.floor((-sine * dx + cosine * dy) / grid["resolution"])
            if not (0 <= gx < grid["width"] and 0 <= gy < grid["height"]):
                raise ValueError("Waypoint is outside the map")
            if grid["data"][gy * grid["width"] + gx] != 0:
                raise ValueError("Waypoint must be in a known free map cell")
            if existing_index is None:
                points.append(saved)
            else:
                points[existing_index] = saved
            _atomic_json(self._directory(map_id) / "waypoints.json", points)
            return deepcopy(saved)

    def delete_waypoint(self, map_id, identifier):
        with self._lock:
            _identifier(identifier, "waypoint id")
            points = self.waypoints(map_id)
            remaining = [point for point in points if point.get("id") != identifier]
            if len(remaining) == len(points):
                raise KeyError("Waypoint id does not exist in this map")
            _atomic_json(self._directory(map_id) / "waypoints.json", remaining)

    def import_yaml(self, path, name=None):
        try:
            import yaml
        except ImportError as exc:
            raise ValueError("Importing map YAML requires PyYAML") from exc
        path = Path(path).expanduser().resolve()
        if path.stat().st_size > 1_000_000:
            raise ValueError("Map YAML file is too large")
        try:
            config = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
        except (UnicodeError, yaml.YAMLError) as exc:
            raise ValueError("Invalid map YAML") from exc
        if not isinstance(config, dict):
            raise ValueError("Map YAML must contain an object")
        image = config.get("image")
        if not isinstance(image, str) or not image.strip():
            raise ValueError("Map YAML must name its image")
        image_path = (path.parent / image).resolve()
        if image_path.suffix.lower() != ".pgm":
            raise ValueError("Only PGM map images are supported; PNG is not supported")
        if config.get("mode", "trinary") != "trinary":
            raise ValueError("Only trinary map mode is supported")
        negate = config.get("negate", 0)
        if not isinstance(negate, (bool, int)) or negate not in (0, 1):
            raise ValueError("negate must be 0 or 1")
        free = _finite(config.get("free_thresh", 0.196), "free_thresh")
        occupied = _finite(config.get("occupied_thresh", 0.65), "occupied_thresh")
        if not 0 <= free < occupied <= 1:
            raise ValueError("Require 0 <= free_thresh < occupied_thresh <= 1")
        origin = config.get("origin")
        if not isinstance(origin, (list, tuple)) or len(origin) != 3:
            raise ValueError("Map origin must be [x, y, yaw]")
        width, height, maximum, pixels = _read_pgm(image_path)
        grid = {
            "width": width, "height": height,
            "resolution": config.get("resolution"),
            "origin": dict(zip(("x", "y", "yaw"), origin)),
            "data": _occupancy(width, height, maximum, pixels, bool(negate), free, occupied),
        }
        return self.save_grid(name if name is not None else path.stem, grid)

    def rooms(self, map_id):
        with self._lock:
            self.get_map(map_id)
            path = self._directory(map_id) / "rooms.json"
            if not path.exists():
                return []
            from .semantic import validate_rooms
            return validate_rooms(json.loads(path.read_text(encoding="utf-8")))

    def save_rooms(self, map_id, rooms):
        from .semantic import validate_rooms
        rooms = validate_rooms(rooms)
        with self._lock:
            grid = self.get_grid(map_id)
            # Validate map extent in the grid's rotated world coordinates.
            origin = grid["origin"]
            c, s = math.cos(origin["yaw"]), math.sin(origin["yaw"])
            for room in rooms:
                for x, y in room["vertices"]:
                    dx, dy = x-origin["x"], y-origin["y"]
                    u, v = c*dx+s*dy, -s*dx+c*dy
                    if not 0<=u<=grid["width"]*grid["resolution"] or not 0<=v<=grid["height"]*grid["resolution"]:
                        raise ValueError("区域顶点超出当前地图")
            _atomic_json(self._directory(map_id) / "rooms.json", rooms)
        return deepcopy(rooms)

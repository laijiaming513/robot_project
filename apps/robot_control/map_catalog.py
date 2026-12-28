"""Store named maps with stable IDs and keep incomplete saves out of the catalog."""

from base64 import b64encode
from datetime import datetime
import io
import json
import math
from pathlib import Path
import re
from tempfile import TemporaryDirectory
from uuid import uuid4

from PIL import Image
import yaml


# The trinary saver encodes free as 254 and unknown as 205. The
# corresponding occupancies are about .004 and .1961.
PGM_FREE_THRESHOLD = .196
MAP_FILES = ("mapping.yaml", "mapping.pgm", "mapping.posegraph", "mapping.data", "last_pose.json")


def valid_name(name):
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 48 or not name.isprintable():
        raise ValueError("请输入 1–48 个字符的地图名称")
    return name.strip()


def read_map(folder):
    config = yaml.safe_load((folder / "mapping.yaml").read_text(encoding="utf-8"))
    if (not isinstance(config, dict) or config.get("image") != "mapping.pgm"
            or config.get("mode", "trinary") != "trinary"):
        raise ValueError("地图必须是引用 mapping.pgm 的三值栅格地图")
    origin, resolution = config["origin"], config["resolution"]
    if (len(origin) != 3 or not all(math.isfinite(v) for v in origin)
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError("地图分辨率或原点无效")
    with Image.open(folder / "mapping.pgm") as source:
        if source.width * source.height > 4_000_000:
            raise ValueError("地图尺寸超出当前网页的支持范围")
        image = source.convert("L")
    return image, config


def write_grid(folder, grid, yaw):
    info = grid.info
    if not 0 < info.width * info.height <= 4_000_000:
        raise ValueError("底图尺寸无效")
    # ROS stores the bottom map row first; PGM stores the top image row first.
    pixels = bytes(205 if n < 0 or 25 < n < 65 else 0 if n >= 65 else 254 for n in grid.data)
    image = Image.frombytes("L", (info.width, info.height), pixels)
    image.transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(folder / "mapping.pgm")
    origin = info.origin.position
    data = {"image": "mapping.pgm", "mode": "trinary", "resolution": info.resolution,
            "origin": [origin.x, origin.y, yaw], "negate": 0,
            "occupied_thresh": .65, "free_thresh": PGM_FREE_THRESHOLD}
    (folder / "mapping.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def preserve_unknown_cells(folder):
    image, config = read_map(folder)
    colors = image.getcolors(3)
    if (not config.get("negate", 0) and colors and {value for _, value in colors} <= {0, 205, 254}
            and config.get("free_thresh", .25) > PGM_FREE_THRESHOLD):
        config["free_thresh"] = PGM_FREE_THRESHOLD
        (folder / "mapping.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")


def image_payload(image):
    image.thumbnail((260, 170))
    output = io.BytesIO()
    image.save(output, format="PNG")
    return b64encode(output.getvalue()).decode("ascii")


class MapCatalog:
    def __init__(self, root):
        self.root = root
        root.mkdir(parents=True, exist_ok=True)

    def list(self):
        maps = []
        for path in self.root.glob("*/metadata.json"):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                if data["id"] == path.parent.name and (path.parent / "mapping.yaml").is_file():
                    maps.append(data)
            except (OSError, ValueError, KeyError, TypeError):
                continue
        return sorted(maps, key=lambda item: item["created_at"], reverse=True)

    def get(self, map_id):
        if not isinstance(map_id, str) or not re.fullmatch(r"[a-z0-9-]{1,64}", map_id):
            raise ValueError("地图编号无效")
        folder = self.root / map_id
        if folder.is_symlink() or not (folder / "metadata.json").is_file():
            raise ValueError("没有找到该地图")
        data = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
        if data["id"] != map_id:
            raise ValueError("地图编号与文件不一致")
        return folder, data

    def new_version(self, folder, name, map_id=None):
        name = valid_name(name)
        image, config = read_map(folder)
        if not all((folder / f).stat().st_size for f in MAP_FILES[:4]):
            raise ValueError("栅格或位姿图文件不完整")
        last_file = folder / "last_pose.json"
        last = json.loads(last_file.read_text()) if last_file.exists() else None
        if last is not None and (len(last) != 3 or not all(math.isfinite(v) for v in last)):
            raise ValueError("停车位姿无效")
        map_id = map_id or uuid4().hex
        version = 1 + max((item["version"] for item in self.list() if item["name"] == name), default=0)
        data = {"id": map_id, "name": name, "version": version,
                "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                "resolution": config["resolution"], "last_pose": last}
        (folder / "metadata.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        folder.rename(self.root / map_id)
        return data

    def import_map(self, source, name):
        with TemporaryDirectory(prefix=".import-", dir=self.root) as work:
            folder = Path(work)
            for filename in MAP_FILES:
                path = source / filename
                if path.is_file():
                    (folder / filename).write_bytes(path.read_bytes())
            preserve_unknown_cells(folder)
            return self.new_version(folder, name)

    def preview(self, map_id):
        folder, data = self.get(map_id)
        image, _ = read_map(folder)
        return {"map": data, "image": image_payload(image)}

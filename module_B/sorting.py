"""Queue, calibrated robot poses and text sessions for the sorting panel."""
import json
import math
from configparser import ConfigParser, Error as ConfigError
from pathlib import Path
from tempfile import NamedTemporaryFile

from motioncore import OBJECTS, PYRAMID_TOP
from storage import LABELS, SESSION_HEADER, destination, is_session_file


BINS = ("A", "B", "C")
CATEGORIES = (*BINS, "R")
CAPACITY = 4
PICK_POINTS = {"pick", "pick_top", *("pick_" + code for code in BINS)}
POINT_IDS = PICK_POINTS | {"via", "R"}
POINT_IDS.update(f"{code}{n}" for code in BINS for n in range(1, CAPACITY + 1))


SOURCES = {"demo": "Учебная сцена", "common": "Общая точка"}


def slot_list(rows):
    return " ".join(row["category"] + str(row["slot"] or "") for row in rows)


def read_slots(line):
    rows = []
    for token in line.split():
        slot = int(token[1:]) if len(token) > 1 else None
        rows.append({"category": token[0], "slot": slot})
    return rows


def read_text_session(text):
    config = ConfigParser(interpolation=None)
    if not text.startswith(SESSION_HEADER + "\n"):
        raise ValueError("В начале файла сессии ожидается " + SESSION_HEADER)
    try:
        config.read_string(text)
        main = config["Сессия"]
        sources = {label: code for code, label in SOURCES.items()}
        bodies = {label: code for code, label in LABELS.items()}
        counts = {code.upper(): int(value) for code, value in config["Заполнение"].items()}
        points = {}
        for section in config.sections():
            if section in ("Сессия", "Заполнение"):
                continue
            if not section.startswith("Точка "):
                raise ValueError("Неизвестный раздел " + section)
            point = config[section]
            xyz = [float(v) for v in point["XYZ, м"].split()]
            angles = [float(v) for v in point["Rz Ry Rx, рад"].split()]
            pose = {"tcp": vector(xyz, 3) + vector(angles, 3),
                    "joints": [float(v) for v in point["Суставы, рад"].split()]}
            if "Центр детали, м" in point:
                pose["object_center"] = [float(v) for v in point["Центр детали, м"].split()]
            points[section[len("Точка "):]] = pose
        return {
            "version": int(main["Версия"]), "source": sources[main["Подача"]],
            "demo_a": bodies[main["Деталь А"]], "points": points, "counts": counts,
            "queue": read_slots(main["Очередь"]), "completed": read_slots(main["Уложено"]),
        }
    except (ConfigError, KeyError, ValueError) as exc:
        raise ValueError("Проверьте разделы и значения в TXT-файле сессии.") from exc


def vector(values, size):
    if not isinstance(values, (tuple, list)) or len(values) != size:
        raise ValueError(f"В векторе калибровки должно быть значений: {size}.")
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError("Координаты точки должны быть конечными числами.")
    return list(values)


class Sorting:
    def __init__(self, base):
        self.base = Path(base)
        self.queue = []
        self.counts = dict.fromkeys(BINS, 0)
        self.source = "demo"
        self.demo_a = OBJECTS[0]
        self.points = {}
        self.completed = []

    def set_source(self, mode):
        if mode not in ("demo", "common"):
            raise ValueError("Выберите раздельную или общую точку захвата.")
        self.source = mode

    def set_demo_a(self, body):
        if body not in (OBJECTS[0], PYRAMID_TOP):
            raise ValueError("Выберите красный куб или верхний куб пирамиды.")
        self.demo_a = body

    def teach(self, name, tcp, joints, object_center=None):
        if name not in POINT_IDS:
            raise ValueError("Неизвестная точка калибровки.")
        pose = {"tcp": vector(tcp, 6), "joints": vector(joints, 6)}
        if object_center is not None:
            if name not in PICK_POINTS:
                raise ValueError("Центр детали можно записать только в точке захвата.")
            pose["object_center"] = vector(object_center, 3)
        self.points[name] = pose

    def add(self, code):
        if code not in CATEGORIES:
            raise ValueError("Выберите категорию А, Б, В или брак.")
        self.queue.append(code)

    def remove_last(self):
        if self.queue:
            self.queue.pop()

    def clear(self):
        self.queue.clear()

    def empty_bin(self, code):
        if code not in BINS:
            raise ValueError("Выберите тару для замены.")
        self.counts[code] = 0

    def target(self):
        if not self.queue:
            return None
        code = self.queue[0]
        if code == "R":
            return "R"
        if self.counts[code] >= CAPACITY:
            return None
        return f"{code}{self.counts[code] + 1}"

    def complete(self):
        """Commit exactly one confirmed placement. A rejected piece uses no bin."""
        target = self.target()
        if target is None:
            raise ValueError("Для этой укладки нет свободного места или очередь пуста.")
        code = self.queue.pop(0)
        if code in BINS:
            self.counts[code] += 1
        self.completed.append({"category": code, "slot": self.counts.get(code)})
        return target

    def view(self):
        return {"source": self.source, "demo_a": self.demo_a, "points": self.points,
                "counts": self.counts, "queue": self.queue}

    def _path(self, name, *, loading=False):
        if not isinstance(name, str) or not name.strip():
            raise ValueError("Укажите имя файла сессии.")
        name = name.strip()
        suffix = Path(name).suffix.lower()
        if suffix == ".json":
            if loading:
                return destination(name, ".json", self.base)
            name = str(Path(name).with_suffix(".txt"))
        elif suffix == "":
            path = destination(name + ".txt", ".txt", self.base)
            if loading and not path.exists():
                legacy = destination(name + ".json", ".json", self.base)
                if legacy.exists():
                    return legacy
            return path
        elif suffix != ".txt":
            raise ValueError("Для сессии укажите имя без расширения или файл .txt.")
        return destination(name, ".txt", self.base)

    def _planned_queue(self):
        counts = self.counts.copy()
        queue = []
        for code in self.queue:
            slot = None
            if code in BINS and counts[code] < CAPACITY:
                counts[code] += 1
                slot = counts[code]
            queue.append({"category": code, "slot": slot})
        return queue

    def save(self, name):
        path = self._path(name)
        if path.exists() and not is_session_file(path):
            raise ValueError("Этот TXT-файл занят. Выберите другое имя для сессии.")
        lines = [
            SESSION_HEADER, "Версия = 1", "Подача = " + SOURCES[self.source],
            "Деталь А = " + LABELS[self.demo_a], ("Очередь = " + slot_list(self._planned_queue())).rstrip(),
            ("Уложено = " + slot_list(self.completed)).rstrip(), "", "[Заполнение]",
        ]
        lines.extend(f"{code} = {self.counts[code]}" for code in BINS)
        for name, pose in self.points.items():
            lines.extend(("", f"[Точка {name}]", "XYZ, м = " + " ".join(map(str, pose["tcp"][:3])),
                          "Rz Ry Rx, рад = " + " ".join(map(str, pose["tcp"][3:])),
                          "Суставы, рад = " + " ".join(map(str, pose["joints"]))))
            if "object_center" in pose:
                lines.append("Центр детали, м = " + " ".join(map(str, pose["object_center"])))
        with NamedTemporaryFile(dir=path.parent, delete=False) as handle:
            temp = Path(handle.name)
        try:
            temp.write_text("\n".join(lines) + "\n", encoding="utf-8")
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
        return path

    def load(self, name):
        path = self._path(name, loading=True)
        raw = path.read_text(encoding="utf-8")
        session = json.loads(raw) if path.suffix.lower() == ".json" else read_text_session(raw)
        if not isinstance(session, dict) or session.get("version") != 1:
            raise ValueError("Неизвестный формат файла сессии.")
        # Stage the whole load so a bad late field cannot erase a working setup.
        restored = Sorting(self.base)
        try:
            restored.set_source(session["source"])
            restored.set_demo_a(session.get("demo_a", OBJECTS[0]))
            for name, pose in session["points"].items():
                restored.teach(name, pose["tcp"], pose["joints"], pose.get("object_center"))
            counts = session["counts"]
            if not isinstance(counts, dict) or set(counts) != set(BINS):
                raise ValueError("В файле нужны счётчики трёх категорий.")
            if any(type(n) is not int or not 0 <= n <= CAPACITY for n in counts.values()):
                raise ValueError("Заполнение тары должно быть числом от 0 до 4.")
            restored.counts.update(counts)
            for row in session["queue"]:
                restored.add(row["category"])
            if session["queue"] != restored._planned_queue():
                raise ValueError("Номера слотов в очереди не совпадают с заполнением тары.")
            if not isinstance(session["completed"], list):
                raise ValueError("В файле ожидается список подтверждённых укладок.")
            for row in session["completed"]:
                code, slot = row["category"], row["slot"]
                if code == "R" and slot is None:
                    pass
                elif code not in BINS or type(slot) is not int or not 1 <= slot <= CAPACITY:
                    raise ValueError("Некорректная запись о завершённой укладке.")
                restored.completed.append({"category": code, "slot": slot})
        except (AttributeError, KeyError, TypeError, OverflowError) as exc:
            raise ValueError("В файле сессии повреждена очередь или калибровка.") from exc
        self.source, self.points = restored.source, restored.points
        self.demo_a = restored.demo_a
        self.queue, self.counts = restored.queue, restored.counts
        self.completed = restored.completed
        return path

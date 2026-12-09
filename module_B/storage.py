"""Operator's editable destinations and atomic TXT / Excel exports."""
from datetime import datetime
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile
import os

LABELS = {"target_box_red": "Красный куб", "target_box_green": "Зелёный куб",
          "target_sphere": "Шар", "pyr_l2_c0": "Верхний куб пирамиды"}
HEADERS = ("Начало", "Окончание", "Время, с", "Вид фигуры", "Качество", "Ячейка", "Смещение, мм")
SESSION_HEADER = "[Сессия]"


def is_session_file(path):
    try:
        with path.open("r", encoding="utf-8-sig", errors="replace") as file:
            return file.readline(80).strip() == SESSION_HEADER
    except FileNotFoundError:
        return False


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def destination(raw, suffix, base):
    if not raw.strip() or len(raw) > 500:
        raise ValueError("Укажите имя файла.")
    path = (base / raw.strip()).resolve()
    if base.resolve() not in path.parents or path.suffix.lower() != suffix:
        raise ValueError(f"Укажите файл {suffix} внутри папки результатов.")
    if not path.parent.is_dir() or path.is_dir():
        raise ValueError("Проверьте имя файла и существование папки.")
    return path


def write_excel(path, records):
    ns = "http://schemas.openxmlformats.org/spreadsheetml/2006/main"
    root = ET.Element("worksheet", xmlns=ns)
    cols = ET.SubElement(root, "cols")
    for i, width in enumerate((32, 32, 14, 20, 15, 15, 20), 1):
        ET.SubElement(cols, "col", min=str(i), max=str(i), width=str(width), customWidth="1")
    data = ET.SubElement(root, "sheetData")
    for index, values in enumerate([HEADERS, *records], 1):
        row = ET.SubElement(data, "row", r=str(index))
        for i, value in enumerate(values):
            cell = ET.SubElement(row, "c", r=f"{chr(65+i)}{index}")
            if isinstance(value, (int, float)):
                ET.SubElement(cell, "v").text = str(value)
            else:
                cell.set("t", "inlineStr")
                ET.SubElement(ET.SubElement(cell, "is"), "t").text = str(value)
    with ZipFile(path, "w", ZIP_DEFLATED) as book:
        book.writestr("[Content_Types].xml", '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/></Types>')
        rels = "http://schemas.openxmlformats.org/package/2006/relationships"
        doc = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
        book.writestr("_rels/.rels", f'<Relationships xmlns="{rels}"><Relationship Id="rId1" Type="{doc}/officeDocument" Target="xl/workbook.xml"/></Relationships>')
        book.writestr("xl/workbook.xml", f'<workbook xmlns="{ns}" xmlns:r="{doc}"><sheets><sheet name="Переносы" sheetId="1" r:id="rId1"/></sheets></workbook>')
        book.writestr("xl/_rels/workbook.xml.rels", f'<Relationships xmlns="{rels}"><Relationship Id="rId1" Type="{doc}/worksheet" Target="worksheets/sheet1.xml"/></Relationships>')
        book.writestr("xl/worksheets/sheet1.xml", ET.tostring(root, encoding="utf-8", xml_declaration=True))


class Journal:
    def __init__(self, base):
        self.base = base
        base.mkdir(exist_ok=True, parents=True)
        self.events = []
        self.records = []
        self.paths = {}
        self.errors = {}

    def event(self, message):
        self.events.append((timestamp(), message))
        self.sync("log")

    def record(self, row):
        self.records.append(row)
        self.sync("stats")

    def save(self, kind, name):
        suffix = {"log": ".txt", "stats": ".xlsx"}[kind]
        path = destination(name, suffix, self.base)
        self.write(kind, path)
        self.paths[kind] = path
        self.errors.pop(kind, None)

    def sync(self, kind):
        if kind in self.paths:
            try:
                self.write(kind, self.paths[kind])
                self.errors.pop(kind, None)
            except (OSError, ValueError) as exc:
                self.errors[kind] = str(exc)

    def write(self, kind, path):
        if kind == "log" and is_session_file(path):
            raise ValueError("Это файл сессии. Выберите другое имя для журнала.")
        with NamedTemporaryFile(dir=path.parent, delete=False) as f:
            temp = Path(f.name)
        try:
            if kind == "log":
                temp.write_text("".join(f"{t}  {msg}\n" for t, msg in self.events), encoding="utf-8")
            else:
                write_excel(temp, self.records)
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)

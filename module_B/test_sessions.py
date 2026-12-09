"""Verify session exports and compatibility with the first JSON file format."""
import json
import unittest
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory

from motioncore import PYRAMID_TOP
from sorting import Sorting
from storage import Journal


class TestSessions(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.results = Path(temp.name) / "results"
        self.results.mkdir()
        self.sort = Sorting(self.results)
        self.sort.set_source("common")
        self.sort.set_demo_a(PYRAMID_TOP)
        self.sort.teach("pick", [.123456, 0, .28, 0, 0, -3.1], [1, 2, 3, 4, 5, 6],
                        [.12, 0, .22])
        for code in ("B", "R", "B", "A", "R"):
            self.sort.add(code)
        self.sort.complete()
        self.sort.complete()

    def test_txt_round_trip(self):
        self.sort.save("Смена")
        text = (self.results / "Смена.txt").read_text(encoding="utf-8")
        self.assertTrue(text.startswith("[Сессия]"))
        self.assertIn("[Заполнение]", text)
        self.assertIn("[Точка pick]", text)
        self.assertIn("B2", text)
        self.assertIn("A1", text)
        self.assertIn("0.123456", text)
        loaded = Sorting(self.results)
        for name in ("Смена.txt", "Смена"):
            with self.subTest(name=name):
                loaded.load(name)
                self.assertEqual(loaded.view(), self.sort.view())
                self.assertEqual(loaded.completed, self.sort.completed)
                self.assertEqual(loaded.target(), "B2")

    def test_legacy_json_and_extension_precedence(self):
        legacy = {"version": 1, "source": "demo", "points": {}, "completed": [],
                  "counts": {"A": 0, "B": 0, "C": 1},
                  "queue": [{"category": "C", "slot": 2}]}
        legacy_path = self.results / "archive.json"
        original = json.dumps(legacy).encode("utf-8")
        legacy_path.write_bytes(original)
        loaded = Sorting(self.results)
        for name in ("archive", "archive.json"):
            with self.subTest(name=name):
                loaded.load(name)
                self.assertEqual(loaded.target(), "C2")
        self.sort.save("archive.json")
        self.assertTrue((self.results / "archive.txt").is_file())
        self.assertEqual(legacy_path.read_bytes(), original)
        loaded.load("archive")
        self.assertEqual(loaded.view(), self.sort.view())
        loaded.load("archive.json")
        self.assertEqual(loaded.target(), "C2")

    def test_damaged_file_keeps_current_session(self):
        self.sort.save("fault.txt")
        self.sort.clear()
        self.sort.empty_bin("B")
        self.sort.set_source("demo")
        previous = deepcopy((self.sort.view(), self.sort.completed))
        path = self.results / "fault.txt"
        text = path.read_text(encoding="utf-8")
        self.assertIn("0.123456", text)
        path.write_text(text.replace("0.123456", "ошибка"), encoding="utf-8")
        # A corrupt preferred TXT must not silently restore a different old session.
        legacy = {"version": 1, "source": "demo", "points": {}, "completed": [],
                  "counts": {"A": 0, "B": 0, "C": 0}, "queue": []}
        (self.results / "fault.json").write_text(json.dumps(legacy), encoding="utf-8")
        with self.assertRaises(ValueError):
            self.sort.load("fault")
        self.assertEqual((self.sort.view(), self.sort.completed), previous)

    def test_saving_can_update_a_session_but_preserves_a_journal(self):
        self.sort.save("смена.txt")
        self.sort.add("C")
        self.sort.save("смена")
        loaded = Sorting(self.results)
        loaded.load("смена")
        self.assertEqual(loaded.queue, self.sort.queue)
        journal = self.results / "events.txt"
        journal.write_text("Робот на стартовой позиции", encoding="utf-8")
        with self.assertRaises(ValueError):
            self.sort.save("events")
        self.assertEqual(journal.read_text(encoding="utf-8"), "Робот на стартовой позиции")
        session = self.results / "смена.txt"
        original = session.read_bytes()
        with self.assertRaises(ValueError):
            Journal(self.results).save("log", "смена.txt")
        self.assertEqual(session.read_bytes(), original)

    def test_session_must_stay_inside_results(self):
        outside = self.results.parent / "outside.txt"
        outside.write_bytes(b"untouched")
        with self.assertRaises(ValueError):
            self.sort.save("../outside")
        self.assertEqual(outside.read_bytes(), b"untouched")
        with self.assertRaises(ValueError):
            self.sort.load("../outside.txt")


if __name__ == "__main__":
    unittest.main()

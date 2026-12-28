import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import patch_button_topic as p

ORIGINAL = b"\x7fELF\x00\xff rt/button_event\x00 lib rt/button_event\x00\x01\n\x00"


class GatewayFileTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.f = Path(self.dir.name) / "device_gateway"
        self.f.write_bytes(ORIGINAL)
        os.chmod(self.f, 0o755)

    def tearDown(self):
        self.dir.cleanup()

    def test_status(self):
        self.assertEqual(p.status(self.f), "original")
        p.apply(self.f)
        self.assertEqual(p.status(self.f), "patched")
        self.f.write_bytes(b"rt/button_event rt/button_even2")  # 두 이름이 섞여 있으면 모르는 파일이다
        self.assertEqual(p.status(self.f), "unknown")

    def test_apply_then_restore(self):
        self.assertEqual(p.apply(self.f), "applied")
        data = self.f.read_bytes()
        self.assertEqual(len(data), len(ORIGINAL))
        self.assertEqual((data.count(b"rt/button_event"), data.count(b"rt/button_even2")), (0, 2))
        self.assertEqual(self.f.stat().st_mode & 0o777, 0o755)
        self.assertEqual(p.restore(self.f), "restored")
        self.assertEqual(self.f.read_bytes(), ORIGINAL)

    def test_apply_twice_keeps_original_backup(self):
        p.apply(self.f)
        self.assertEqual(p.apply(self.f), "already")
        self.assertEqual(Path(f"{self.f}.bak").read_bytes(), ORIGINAL)

    def test_restore_when_already_original(self):
        self.assertEqual(p.restore(self.f), "already")

    def test_restore_refuses_backup_from_other_firmware(self):
        p.apply(self.f)
        self.f.write_bytes(b"new firmware " + self.f.read_bytes())
        before = self.f.read_bytes()
        with self.assertRaises(SystemExit):
            p.restore(self.f)
        self.assertEqual(self.f.read_bytes(), before)

    def test_unknown_file_is_untouched(self):
        self.f.write_bytes(b"no topic")
        with self.assertRaises(SystemExit):
            p.apply(self.f)
        self.assertEqual(self.f.read_bytes(), b"no topic")
        self.assertFalse(Path(f"{self.f}.bak").exists())


class ConfigTest(unittest.TestCase):
    CFG = "# 설명\nbutton_topic      rt/button_event   # 버튼 신호 이름\nnetwork           127.0.0.1\n"

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.cfg = Path(self.dir.name) / "motion.cfg"
        self.cfg.write_text(self.CFG)

    def tearDown(self):
        self.dir.cleanup()

    def test_changes_only_the_topic_value(self):
        p.set_config_topic(self.cfg, "rt/button_even2")
        self.assertEqual(self.cfg.read_text(), self.CFG.replace("rt/button_event", "rt/button_even2"))
        p.set_config_topic(self.cfg, "rt/button_event")
        self.assertEqual(self.cfg.read_text(), self.CFG)

    def test_refuses_other_names_and_missing_line(self):
        with self.assertRaises(SystemExit):
            p.set_config_topic(self.cfg, "rt/other")
        self.cfg.write_text("network 127.0.0.1\n")
        with self.assertRaises(SystemExit):
            p.set_config_topic(self.cfg, "rt/button_even2")
        self.assertEqual(self.cfg.read_text(), "network 127.0.0.1\n")


if __name__ == "__main__":
    unittest.main()

"""Host-only tests. No device, ROS installation, or network is required."""
import configparser
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("vehicle_dds", ROOT / "android/vehicle_dds.py")
dds = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(dds)


class Packaging(unittest.TestCase):
    def test_profile(self):
        config = configparser.ConfigParser()
        config.read_string(dds.profile("192.0.2.1", 0, "192.0.2.2"))
        self.assertEqual(config.getint("ros", "domain"), 0)
        xml = ET.fromstring(json.loads(config.get("ros", "xml")))
        self.assertEqual(xml.find(".//NetworkInterface").get("address"), "192.0.2.1")
        self.assertEqual(xml.find(".//Peer").get("address"), "192.0.2.2")
        self.assertNotIn("<Peer", dds.profile("192.0.2.1", 0))

    def test_cloud_modes(self):
        config = configparser.ConfigParser()
        config.read_string(dds.profile("192.0.2.1", 0, partial=True))
        self.assertTrue(config.getboolean("ros", "partial_map"))
        self.assertFalse(config.getboolean("ros", "pointcloud_map"))
        self.assertEqual(config.getfloat("ros", "partial_map_radius"), 120)
        for radius in (0, 501, float("nan")):
            with self.assertRaises(ValueError):
                dds.profile("192.0.2.1", 0, partial=True, radius=radius)
        with self.assertRaises(ValueError):
            dds.profile("192.0.2.1", 0, partial=True, full=True)

    def test_invalid_configuration(self):
        for args in (("not an IP", 0), ("192.0.2.1", -1), ("192.0.2.1", 233),
                     ("192.0.2.1", 0, "192.0.2.1"), ("224.0.0.1", 0)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                dds.profile(*args)

    def test_descriptor_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            addon = Path(directory)
            def generate():
                subprocess.run(["cmake", f"-DGODOT_ADDON_DIR={addon}", "-P",
                                ROOT / "godot_rviz2/configure_extension.cmake"], check=True)
                return (addon / "godot_rviz2.gdextension").read_text()

            desktop = generate()
            self.assertIn("linux.x86_64", desktop)
            self.assertIn("linux.arm64", desktop)
            self.assertNotIn("android.", desktop)
            manifest = addon / "android/extension.inc"
            manifest.parent.mkdir()
            manifest.write_text('android.arm64 = "res://test.so"\n')
            self.assertIn(manifest.read_text(), generate())
            manifest.unlink()
            self.assertEqual(desktop, generate())


if __name__ == "__main__":
    unittest.main()

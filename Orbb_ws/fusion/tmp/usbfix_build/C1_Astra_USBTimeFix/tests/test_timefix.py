"""Unit tests that do not need ROS, USB devices, or write access to the project."""
import os
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import driver as d
import monitor as m


def sample(scan, paired, state="RIG_UNSET", age=38):
    return {"counts": {"scan": scan, "paired": paired},
            "stamp_age_p50_ms": {"scan": 50.4, "depth": .6, "rgb": age},
            "signed_nearest_ms": [10.5, -3.1],
            "last_rx_ms": {"scan": 40, "depth": 12, "rgb": 9},
            "simulated": False, "result": state}


class Driver(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(redirect_stdout(StringIO()))
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name).resolve()
        self.p = self.base / "underlay"
        self.xml = self.p / "share/usb_cam/package.xml"
        self.xml.parent.mkdir(parents=True)
        self.xml.write_bytes((d.BUNDLE / "package.xml").read_bytes())
        self.h = self.p / "include/usb_cam/utils.hpp"
        self.h.parent.mkdir(parents=True)
        self.raw = (d.BUNDLE / "include/usb_cam/utils.hpp").read_bytes()
        self.h.write_bytes(self.raw)
        (self.p / "lib").mkdir()
        (self.p / d.LIB).write_bytes(b"library fixture")

    def test_bundle(self):
        d.verify_bundle()

    def test_match(self):
        self.assertEqual(d.profiles(self.p)[:2], ("MATCH", "0.8.1"))

    def test_ament_include_subdirectory(self):
        q = self.h.parent / "usb_cam" / self.h.name
        q.parent.mkdir()
        self.h.rename(q)
        self.assertEqual(d.profiles(self.p)[0], "MATCH")

    def test_version_mismatch(self):
        self.xml.write_bytes(self.xml.read_bytes().replace(b"0.8.1", b"0.9.0"))
        self.assertEqual(d.profiles(self.p)[0], "UNKNOWN")

    def test_local_changes_are_not_overwritten(self):
        self.h.write_bytes(self.raw + b"// third-party changes\n")
        self.assertEqual(d.profiles(self.p)[0], "UNKNOWN")

    def test_skip_fixed_before_build(self):
        self.h.write_bytes(self.raw.replace(d.BAD, d.GOOD))
        with patch.object(d, "selected", return_value=self.p), patch.object(
                d, "processes", return_value=[]), patch.object(d, "deps") as dep:
            with self.assertRaisesRegex(d.Blocked, "FIXED"):
                d.build()
            dep.assert_not_called()

    def test_no_header(self):
        (self.h.parent / "other.hpp").write_bytes(self.raw)
        self.h.write_bytes(b"")
        with self.assertRaises(d.Blocked):
            d.profiles(self.p)

    def test_patch_only_the_copy(self):
        ws = self.base / "ws"
        new = d.patch_copy(ws)
        self.assertEqual(new.read_bytes(), self.raw.replace(d.BAD, d.GOOD))
        self.assertEqual(d.sha(new.read_bytes()), d.NEW_HASH)
        self.assertEqual(self.h.read_bytes(), self.raw)
        d.verify_bundle()
        with self.assertRaises(d.Blocked):
            d.patch_copy(ws)

    def test_changed_bundle(self):
        new = d.patch_copy(self.base / "pkg")
        target = new.parents[2]
        (target.parent / "usb_cam-0.8.1-sha256.json").write_bytes(
            (d.BUNDLE.parent / "usb_cam-0.8.1-sha256.json").read_bytes())
        with patch.object(d, "BUNDLE", target):
            with self.assertRaises(d.Blocked):
                d.verify_bundle()

    def test_runtime_resolution(self):
        pid = self.base / "101"
        pid.mkdir()
        lines = ["0000-1000 r-xp 0010 00:42 13 " + str(self.p / f) for f in (d.NODE, d.LIB, d.LIB)]
        (pid / "maps").write_text("\n".join(lines))
        self.assertEqual(d.mapped(pid), (self.p / d.LIB).resolve())
        with patch.object(d, "processes", return_value=[(pid, d.CAM)]):
            d.check_running(self.p, True)
            with self.assertRaises(d.Blocked):
                d.check_running(self.base / "alternate", True)

    def test_duplicates(self):
        with patch.object(d, "processes", return_value=[(self.p, d.CAM)] * 2):
            with self.assertRaises(d.Blocked):
                d.check_running(self.p)
            with self.assertRaises(d.Blocked):
                d.no_conflict()
        with patch.object(d, "processes", return_value=[(self.p, "tracker")]):
            with self.assertRaises(d.Blocked):
                d.no_conflict(tracker=True)

    def test_no_running_driver(self):
        with patch.object(d, "processes", return_value=[]):
            with self.assertRaises(d.Blocked):
                d.check_running(self.p, True)

    def test_activation_integrity(self):
        ws = self.base / "ws-1"
        p = ws / "install/usb_cam"
        for item in (d.LIB, d.NODE, d.EXEC):
            dest = p / item
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(b"installed instance")
        (ws / "install/local_setup.bash").write_bytes(b"")
        with patch.object(d, "WORK", self.base), patch.object(d, "INDEX", self.base / "active.json"):
            d.record(ws, self.p)
            self.assertEqual(d.current(), (ws, str(self.p)))
            (p / d.LIB).write_bytes(b"changed")
            with self.assertRaises(d.Blocked):
                d.current()

    def test_rollback_rejects_inherited_patch(self):
        with patch.object(d, "processes", return_value=[]), patch.dict(
                os.environ, {"LD_LIBRARY_PATH": str(d.WORK / "foo")}):
            with self.assertRaises(d.Blocked):
                d.main("original")

    def test_original_without_build(self):
        with patch.object(d, "processes", return_value=[]), patch.dict(os.environ, {}, clear=True):
            d.main("original")

    def test_unsupported_build_rejects_before_copy(self):
        self.h.write_bytes(self.raw + b"// custom build\n")
        with patch.object(d, "selected", return_value=self.p), patch.object(
                d, "processes", return_value=[]), patch.object(d, "patch_copy") as apply:
            with self.assertRaisesRegex(d.Blocked, "UNKNOWN"):
                d.build()
            apply.assert_not_called()

    def test_failed_build_keeps_last_activation(self):
        tmp = self.base / "work"
        tmp.mkdir()
        marker = tmp / "active.json"
        marker.write_bytes(b"previous version")
        for name, value in (("WORK", tmp), ("INDEX", marker)):
            self.stack.enter_context(patch.object(d, name, value))
        for name, result in (("selected", self.p), ("processes", []), ("deps", None),
                             ("capture", "--allow-overriding"), ("run", None)):
            self.stack.enter_context(patch.object(d, name, return_value=result))
        with patch.object(d, "test_install", side_effect=d.Blocked("self-test failed")):
            with self.assertRaisesRegex(d.Blocked, "self-test failed"):
                d.build()
        self.assertEqual(marker.read_bytes(), b"previous version")
        self.assertEqual(self.h.read_bytes(), self.raw)

    def test_proc_names(self):
        pid = self.base / "74"
        pid.mkdir()
        (pid / "cmdline").write_bytes(b"/opt/ros/humble/lib/usb_cam/usb_cam_node_exe\0--ros-args\0")
        with patch.object(os, "getuid", return_value=pid.stat().st_uid, create=True):
            self.assertEqual(d.processes(self.base), [(pid, d.CAM)])
            (pid / "cmdline").write_bytes(b"/usr/bin/python3\0/home/scurry/install/lib/c1_astra_yolo/tracker\0")
            self.assertEqual(d.processes(self.base), [(pid, "tracker")])


class Monitor(unittest.TestCase):
    def test_log_629ms(self):
        rows = [sample(981+i*10, 0, "OUT_OF_SYNC", 629.0) for i in range(5)]
        self.assertEqual(m.assess(rows)[0], 1)
        self.assertIn("629.0", m.line(rows[-1]))

    def test_use_recent_increments(self):
        rows = [sample(1021+i*10, i*10) for i in range(5)]
        code, msg = m.assess(rows)
        self.assertEqual(code, 0)
        self.assertIn("40", msg)
        self.assertIn("外参", msg)

    def test_not_authorising_range(self):
        rows = [sample(i*10, i*9, "RGB_NO_INFO") for i in range(4)]
        self.assertIn("标定", m.assess(rows)[1])

    def test_reject_mixed_versions(self):
        with self.assertRaises(ValueError):
            m.check({"counts": {}})

    def test_reject_simulated(self):
        row = sample(21, 20)
        row["simulated"] = True
        with self.assertRaises(ValueError):
            m.check(row)

    def test_reset(self):
        self.assertEqual(m.assess([sample(646, 0), sample(14, 0), sample(646, 0)])[0], 2)

    def test_stale(self):
        rows = [sample(i*10, i*10) for i in range(4)]
        rows[-1]["last_rx_ms"]["rgb"] = 8400
        self.assertEqual(m.assess(rows)[0], 2)

    def test_no_recent_growth(self):
        rows = [sample(110, 100), sample(120, 100), sample(130, 100)]
        self.assertEqual(m.assess(rows)[0], 1)


if __name__ == "__main__":
    unittest.main()

"""Exercise the production PowerShell writer via offline byte-stream replay.

No test opens a serial port. Temporary outputs stay under build/_agent_artifacts.
"""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "Tools/serial_logger.ps1"
SHELL = Path(os.environ.get("SystemRoot", "C:/Windows")) / "System32/WindowsPowerShell/v1.0/powershell.exe"


@unittest.skipUnless(os.name == "nt", "Windows PowerShell logger")
class SerialLoggerTest(unittest.TestCase):
    def setUp(self):
        base = (ROOT / "build/_agent_artifacts").resolve()
        base.mkdir(parents=True, exist_ok=True)
        self.temporary = tempfile.TemporaryDirectory(prefix="serial_test_", dir=base)
        self.folder = Path(self.temporary.name).resolve()
        # Verify absolute cleanup target before TemporaryDirectory's recursive cleanup.
        self.assertTrue(self.folder.is_relative_to(base))
        self.processes = []

    def tearDown(self):
        for p in self.processes:
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=5)
            if p.stdout:
                p.stdout.close()
        self.temporary.cleanup()

    def command(self, *args):
        return [str(SHELL), "-NoLogo", "-NoProfile", "-ExecutionPolicy", "Bypass",
                "-File", str(SCRIPT), "-Port", "COM88", "-OutputDirectory", str(self.folder), *args]

    def start(self, data, delay=0, chunk=4096, source=None):
        source = source or self.folder / "input.bin"
        source.write_bytes(data)
        p = subprocess.Popen(self.command("-InputFile", str(source), "-ReplayDelayMs", str(delay),
                                         "-ReplayChunkBytes", str(chunk)),
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.processes.append(p)
        return p

    def status(self):
        return json.loads((self.folder / "latest.json").read_text(encoding="utf-8-sig"))

    def wait_recording(self, p):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                status = self.status()
                if status["state"] == "recording" and Path(status["raw_log"]).stat().st_size:
                    return status
            except (FileNotFoundError, PermissionError, json.JSONDecodeError):
                pass
            if p.poll() is not None:
                self.fail(p.stdout.read().decode(errors="replace"))
            time.sleep(0.03)
        self.fail("logger did not start")

    def finish(self, p, code=0):
        output = p.communicate(timeout=15)[0]
        self.assertEqual(p.returncode, code, output.decode(errors="replace"))
        return output

    def test_preserves_all_bytes_and_partial_lines(self):
        data = b"half\x00\xff\r\nSC2 standby2g ms=3000\r\n" + "中文".encode() + b"\nlast-without-newline"
        p = self.start(data, chunk=1)
        self.finish(p)
        status = self.status()
        self.assertEqual(status["state"], "completed")
        self.assertEqual(Path(status["raw_log"]).read_bytes(), data)
        self.assertEqual(status["bytes_received"], len(data))
        self.assertTrue(status["receive_only"])

    def test_file_grows_while_running_and_stop_keeps_partial_bytes(self):
        data = bytes(range(256)) * 4096
        p = self.start(data, delay=30, chunk=256)
        status = self.wait_recording(p)
        raw = Path(status["raw_log"])
        first_size = raw.stat().st_size
        time.sleep(0.2)
        second_size = raw.stat().st_size
        self.assertGreater(second_size, first_size)
        self.assertIsNone(p.poll())
        stopped = subprocess.run(self.command("-Stop"), capture_output=True, timeout=10)
        self.assertEqual(stopped.returncode, 0)
        self.finish(p)
        result = raw.read_bytes()
        self.assertTrue(result)
        self.assertLess(len(result), len(data))
        self.assertEqual(result, data[:len(result)])
        self.assertEqual(self.status()["state"], "stopped")
        self.assertEqual(self.status()["bytes_received"], len(result))
        self.assertFalse((self.folder / "stop_COM88.signal").exists())

    def test_duplicate_start_does_not_replace_active_index(self):
        p = self.start(b"abcdef" * 100000, delay=50, chunk=512)
        status = self.wait_recording(p)
        duplicate = self.start(b"duplicate", source=self.folder / "other.bin")
        self.finish(duplicate, 2)
        self.assertEqual(self.status()["raw_log"], status["raw_log"])
        (self.folder / "stop_COM88.signal").write_text("stop")
        self.finish(p)

    def test_next_session_keeps_previous_log_and_discards_stale_stop(self):
        (self.folder / "stop_COM88.signal").write_text("stale")
        first = self.start(b"first session\r\n")
        self.finish(first)
        original = Path(self.status()["raw_log"])
        second = self.start(b"second session\r\n")
        self.finish(second)
        latest = Path(self.status()["raw_log"])
        self.assertNotEqual(original, latest)
        self.assertEqual(original.read_bytes(), b"first session\r\n")
        self.assertEqual(latest.read_bytes(), b"second session\r\n")

    def test_source_failure_is_visible_and_mutex_is_released(self):
        bad = subprocess.Popen(self.command("-InputFile", str(self.folder / "missing.bin")),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.processes.append(bad)
        self.finish(bad, 1)
        self.assertEqual(self.status()["state"], "error")
        self.assertTrue(self.status()["last_error"])
        good = self.start(b"recovered")
        self.finish(good)
        self.assertEqual(self.status()["state"], "completed")


if __name__ == "__main__":
    unittest.main()

# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Exercise the Pi launcher without a board. Set ONAIR_SERVER to also test a built server."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

LAUNCHER = Path(__file__).resolve().parents[2] / "packaging/pi-image/onair-image-start"
SERVER = os.environ.get("ONAIR_SERVER")
PASSWORD = "test password with spaces"


class PasswordHandoff(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.pending = self.root / "app-password.pending"
        self.pending.write_text(PASSWORD)
        self.pending.chmod(0o600)

    def test_launcher(self):
        script = LAUNCHER.read_text().replace("/var/lib/onair", '"$PWD"').replace(
            'exec /usr/bin/onair-server "$@"', """printf '%s\\n' "$@"; env""")
        def launch():
            return subprocess.check_output(["sh", "-c", script], cwd=self.root, text=True).splitlines()
        args = launch()
        self.assertIn("--consume-app-password", args)
        self.assertNotIn(PASSWORD, "\n".join(args))
        self.assertEqual(self.pending.read_text(), PASSWORD)
        self.pending.unlink()
        self.assertNotIn("--consume-app-password", launch())

    @unittest.skipUnless(SERVER, "set ONAIR_SERVER to a built onair-server")
    def test_consumption(self):
        config = self.root / "server.conf"
        def run():
            return subprocess.run([SERVER, "--config", str(config), "--consume-app-password", "--mcp-stdio"],
                                  input="", capture_output=True, text=True, timeout=30)
        self.pending.write_text("x" * 129)
        self.assertEqual(run().returncode, 2)
        self.assertTrue(self.pending.exists())
        self.pending.write_text(PASSWORD)
        config.mkdir()
        self.assertNotEqual(run().returncode, 0)
        self.assertTrue(self.pending.exists())
        config.rmdir()
        result = run()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.pending.exists())
        self.assertRegex(config.read_text(), r"(?m)^app_password_hash=.+")
        self.assertNotIn(PASSWORD, config.read_text() + result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()

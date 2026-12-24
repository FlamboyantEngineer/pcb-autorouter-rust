"""Exercise the cold delegate and synthetic routing jobs in an isolated checkout."""
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
import tempfile
import unittest


SCRIPTS = Path(__file__).resolve().parent
VIEWER = SCRIPTS.parents[1] / "pcb-viewer-rust" / "scripts"


class RoutingBuild(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="autorouter-build-")
        self.addCleanup(temporary.cleanup)
        self.base = Path(temporary.name).resolve()
        self.root = self.base / "pcb-autorouter-rust"
        self.viewer = self.base / "pcb-viewer-rust" / "scripts"
        (self.root / "scripts").mkdir(parents=True)
        self.viewer.mkdir(parents=True)
        subprocess.run(["git", "init", "-q"], cwd=self.root, check=True, timeout=15)
        self.launcher = self.root / "scripts/clean-build.py"
        shutil.copyfile(SCRIPTS / self.launcher.name, self.launcher)
        self.runner = self.viewer / self.launcher.name
        source = VIEWER / self.runner.name
        self.assertEqual(source.resolve(strict=True), source)
        shutil.copyfile(source, self.runner)
        self.api = runpy.run_path(str(self.runner))
        (self.root / "Cargo.toml").write_text(
            '[package]\nname="fixture"\nversion="0.1.0"\nedition="2024"\n')
        (self.root / "Cargo.lock").write_text(
            'version = 4\n[[package]]\nname="fixture"\nversion="0.1.0"\n')
        (self.root / "src").mkdir()
        (self.root / "src/lib.rs").write_text("pub fn route() {}\n")

    def launch(self, *args):
        return subprocess.run(
            [sys.executable, "-B", self.launcher, *args], cwd=self.root,
            env={**os.environ, "CARGO_NET_OFFLINE": "true", "CARGO_BUILD_JOBS": "1"},
            text=True, capture_output=True, timeout=90)

    def test_cold_batches_lock_this_checkout_only(self):
        board = self.root / "reference.route"
        board.write_bytes(b"reference")
        stale = self.root / "target/debug/stale.rlib"
        stages = ("check", "--locked", ":::", "check", "--locked")
        for _ in range(2):
            stale.parent.mkdir(parents=True, exist_ok=True)
            stale.write_bytes(b"generated")
            preview = self.launch("--preview", *stages)
            self.assertEqual(preview.returncode, 0, preview.stderr)
            self.assertTrue(stale.is_file())
            with self.api["workspace_lease"](self.root, False):
                self.assertNotEqual(self.launch(*stages).returncode, 0)
            with self.api["exclusive"](stale):
                self.assertNotEqual(self.launch("--preview", *stages).returncode, 0)
            self.assertTrue(stale.is_file())
            build = self.launch(*stages)
            self.assertEqual(build.returncode, 0, build.stderr)
            self.assertEqual(build.stdout.count("Preflight "), 1)
            self.assertEqual(build.stdout.count("cargo check"), 2)
            self.assertFalse(stale.exists())
            self.assertFalse((self.viewer.parent / "target").exists())
        failure = self.launch("check", "-p", "absent")
        self.assertNotEqual(failure.returncode, 0)
        self.assertFalse((self.root / self.api["ACTIVE"]).exists())
        self.assertEqual(board.read_bytes(), b"reference")

    def test_rejects_overrides_and_redirected_sibling(self):
        for flag in ("--target-dir=../outside", "--target=../custom", "--config=override"):
            self.assertNotEqual(self.launch("check", flag).returncode, 0)
        self.assertFalse((self.base / "outside").exists())
        actual = self.base / "untrusted"
        self.viewer.rename(actual)
        (actual / self.runner.name).write_text("raise SystemExit('ran untrusted code')\n")
        if os.name == "nt":
            subprocess.run([
                "powershell.exe", "-NoProfile", "-Command",
                "New-Item -ItemType Junction -Path $env:LINK -Target $env:DEST | Out-Null",
            ], check=True, timeout=20, env={**os.environ, "LINK": str(self.viewer),
                                            "DEST": str(actual)})
            self.addCleanup(self.viewer.rmdir)
        else:
            self.viewer.symlink_to(actual, target_is_directory=True)
        result = self.launch("--preview")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("redirected", result.stderr)
        self.assertNotIn("ran untrusted code", result.stderr)

    @unittest.skipUnless((VIEWER / "pcb_test_scratch.py").is_file(), "older standalone viewer")
    def test_only_idle_owned_spool_files_are_recovered(self):
        helper = VIEWER / "pcb_test_scratch.py"
        self.assertEqual(helper.resolve(strict=True), helper)
        scratch = runpy.run_path(str(helper))

        def session():
            return scratch["test_fixtures"](self.root, {}, self.api)

        def write_job(env):
            folder = Path(env["PCB_TEST_TMPDIR"])
            job = folder / "job-1-0"
            job.mkdir()
            for name in ("request.json", "result.json", "result.json.part"):
                (job / name).write_bytes(b"{}")
            return folder, job

        with self.api["workspace_lease"](self.root, False):
            for failure in (RuntimeError, KeyboardInterrupt):
                with self.assertRaises(failure), session() as env:
                    folder, _ = write_job(env)
                    raise failure()
                self.assertFalse(folder.exists())
            with session() as env:
                kept, job = write_job(env)
                report = job / "bench.csv"
                report.write_bytes(b"history")
            with session() as env:
                busy, job = write_job(env)
                for locked in (busy / ".lease", job / "request.json"):
                    with self.api["exclusive"](locked):
                        scratch["discard"](self.api, busy)
                        self.assertTrue((job / "request.json").is_file())
            self.assertFalse(busy.exists())
            self.assertTrue(kept.exists())
            self.assertEqual(report.read_bytes(), b"history")


if __name__ == "__main__":
    unittest.main(verbosity=2)

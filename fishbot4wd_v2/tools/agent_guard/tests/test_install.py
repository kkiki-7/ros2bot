"""Installer checks with in-memory files only; no sudo, Docker or real targets."""

import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import stat
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

sys.dont_write_bytecode = True
SOURCE = Path(__file__).resolve().parents[1] / "install_guard.py"


def load_installer():
    spec = importlib.util.spec_from_file_location("fishbot_guard_installer_under_test", str(SOURCE))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    if os.name == "nt":
        with mock.patch.dict(sys.modules, {"fcntl": mock.Mock(), "pwd": mock.Mock()}):
            spec.loader.exec_module(module)
    else:
        spec.loader.exec_module(module)
    return module


I = load_installer()


def metadata(**changes):
    values = dict(st_mode=stat.S_IFREG | 0o600, st_nlink=1, st_uid=0, st_size=3,
                  st_dev=1, st_ino=2, st_mtime_ns=3, st_ctime_ns=4)
    values.update(changes)
    return SimpleNamespace(**values)


class RegularReaderTests(unittest.TestCase):
    def call(self, before=None, after=None, current=None, data=b"abc", **kwargs):
        before = before or metadata()
        after = after or before
        current = current or after
        constants = {"O_NOFOLLOW": 0x20000, "O_NONBLOCK": 0x800, "O_CLOEXEC": 0x80000}
        with mock.patch.multiple(I.os, create=True, **constants), \
                mock.patch.object(I.os, "open", return_value=77) as opened, \
                mock.patch.object(I.os, "fstat", side_effect=[before, after]), \
                mock.patch.object(I.os, "read", side_effect=[data, b""]) as read, \
                mock.patch.object(I.os, "lstat", return_value=current), \
                mock.patch.object(I.os, "close") as close:
            try:
                return I.read_regular(Path("/isolated/fixture"), **kwargs), opened, read
            finally:
                close.assert_called_once_with(77)

    def test_bounded_read_accepts_only_one_stable_generation(self):
        data, opened, read = self.call(uid=0, mode=0o600)
        self.assertEqual(data, b"abc")
        self.assertTrue(opened.call_args[0][1] & 0x20000)
        self.assertTrue(opened.call_args[0][1] & 0x800)
        self.assertLessEqual(read.call_args_list[0][0][1], 65536)

    def test_symlink_hardlink_fifo_owner_mode_and_size_rejected(self):
        cases = [dict(st_mode=stat.S_IFLNK | 0o777), dict(st_mode=stat.S_IFIFO | 0o600),
                 dict(st_nlink=2), dict(st_uid=1000), dict(st_mode=stat.S_IFREG | 0o644),
                 dict(st_size=300000)]
        for change in cases:
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                self.call(before=metadata(**change), uid=0, mode=0o600)

    def test_changed_generation_or_path_rejected(self):
        for kwargs in ({"after": metadata(st_ino=99)}, {"after": metadata(st_mtime_ns=99)},
                       {"after": metadata(st_ctime_ns=99)}, {"current": metadata(st_ino=99)}):
            with self.subTest(kwargs=kwargs), self.assertRaises(RuntimeError):
                self.call(**kwargs)

    def test_data_over_limit_rejected_even_when_stat_understates_size(self):
        with self.assertRaises(RuntimeError):
            self.call(before=metadata(st_size=1), data=b"12345", limit=4)


class PackageTests(unittest.TestCase):
    def test_sudoers_installed_name_and_no_argument_rule_are_fixed(self):
        self.assertEqual(str(I.TARGETS[-1][1]).replace("\\", "/"), "/etc/sudoers.d/fishbot-agent-evidence")
        self.assertEqual(I.RULE, b'kiki ALL=(root) NOPASSWD: /usr/local/sbin/fishbot-agent-evidence ""\n')

    def package(self):
        contents = {"evidence.py": b"value = 1\n", "launcher.py": b"value = 2\n",
                    "install_guard.py": b"value = 3\n", "fishbot-agent-evidence": b"#!/bin/sh\n",
                    "start_agent.sh": b"#!/bin/bash\n", "fishbot-agent-evidence.sudoers": I.RULE}
        manifest = {"schema_version": 1, "sha256": {name: I.digest(data) for name, data in contents.items()}}
        return contents, manifest

    def load(self, contents, manifest):
        def read(path):
            return json.dumps(manifest).encode() if path.name == "MANIFEST.json" else contents[path.name]
        with mock.patch.object(I, "read_regular", side_effect=read):
            return I.load_package(Path("/in-memory/package"))

    def test_manifest_is_exact_and_each_source_checksum_is_checked(self):
        contents, manifest = self.package()
        self.assertEqual(self.load(contents, manifest), (contents, manifest))
        contents["launcher.py"] = b"tampered = 1\n"
        with self.assertRaises(RuntimeError):
            self.load(contents, manifest)

    def test_extra_missing_and_wrong_schema_manifest_rejected(self):
        for mutate in (lambda m: m["sha256"].update(extra="0" * 64),
                       lambda m: m["sha256"].pop("evidence.py"),
                       lambda m: m.update(schema_version=2)):
            with self.subTest(mutate=mutate):
                contents, manifest = self.package()
                mutate(manifest)
                with self.assertRaises(RuntimeError):
                    self.load(contents, manifest)

    def test_wrong_sudo_target_crlf_and_invalid_python_rejected(self):
        for name, data in (("fishbot-agent-evidence.sudoers", b"kiki ALL=(root) NOPASSWD: ALL\n"),
                           ("start_agent.sh", b"#!/bin/bash\r\n"),
                           ("evidence.py", b"not valid python :\n")):
            with self.subTest(name=name):
                contents, manifest = self.package()
                contents[name] = data
                manifest["sha256"][name] = I.digest(data)
                with self.assertRaises((RuntimeError, SyntaxError)):
                    self.load(contents, manifest)


class InstallTransactionTests(unittest.TestCase):
    """Exercise transaction order and failure recovery without privileged I/O."""

    def setUp(self):
        self.old, self.original = b"reviewed-current\n", b"stage0-original\n"
        self.contents, self.manifest = PackageTests().package()
        self.files = {str(I.LIVE): self.old, str(I.ORIGINAL_BACKUP): self.original}
        self.events = []
        self.patches = []
        self.begin("BASELINE", I.digest(self.old))
        self.begin("ORIGINAL", I.digest(self.original))
        self.begin("load_package", mock.Mock(return_value=(self.contents, self.manifest)))
        self.begin("trusted_directory", mock.Mock())
        self.begin("ensure_directory", mock.Mock())
        self.begin("read_regular", mock.Mock(side_effect=self.read))
        self.begin("write_exclusive", mock.Mock(side_effect=self.write))
        self.begin("replace_live", mock.Mock(side_effect=self.replace))
        self.begin("run_checked", mock.Mock(side_effect=self.validate))
        self.patches.append(mock.patch.object(I.pwd, "getpwnam", return_value=SimpleNamespace(pw_uid=1000, pw_gid=1000)))
        self.patches.append(mock.patch.object(I.os.path, "lexists", side_effect=lambda path: str(path) in self.files))
        self.patches.append(mock.patch.object(I.os, "link", side_effect=self.link))
        self.patches.append(mock.patch.object(I.tempfile, "TemporaryDirectory", side_effect=self.temporary_directory))
        self.patches.append(mock.patch.object(Path, "mkdir", autospec=True, side_effect=lambda path, **kwargs: self.events.append(("mkdir", str(path)))))
        self.patches.append(mock.patch.object(Path, "unlink", autospec=True, side_effect=self.unlink))
        self.patches.append(mock.patch.object(Path, "lstat", autospec=True, return_value=metadata(st_uid=1000, st_mode=stat.S_IFDIR | 0o700)))
        self.patches.append(mock.patch.object(sys, "stdout", io.StringIO()))
        self.patches.append(mock.patch.object(sys, "stderr", io.StringIO()))
        for patch in self.patches:
            patch.start()
        self.addCleanup(self.stop)

    def begin(self, name, value):
        self.patches.append(mock.patch.object(I, name, value))

    def stop(self):
        for patch in reversed(self.patches):
            patch.stop()

    def read(self, path, *args, **kwargs):
        return self.files[str(path)]

    def write(self, path, data, *args, **kwargs):
        self.assertNotIn(str(path), self.files)
        self.files[str(path)] = data
        self.events.append(("write", str(path)))

    def replace(self, data):
        self.files[str(I.LIVE)] = data
        self.events.append(("replace", str(I.LIVE)))

    def link(self, source, destination, **kwargs):
        self.assertNotIn(str(destination), self.files)
        self.files[str(destination)] = self.files[str(source)]
        self.events.append(("publish", str(destination)))

    def unlink(self, path, **kwargs):
        self.files.pop(str(path))
        self.events.append(("unlink", str(path)))

    def validate(self, argv):
        self.events.append(("validate", tuple(argv)))

    def temporary_directory(self, **kwargs):
        context = mock.MagicMock()
        context.__enter__.return_value = str(Path(kwargs["dir"]) / ".isolated-stage")
        return context

    def test_install_validates_rule_then_publishes_and_replaces_launcher_last(self):
        I.install()
        self.assertEqual(self.files[str(I.ORIGINAL_BACKUP)], self.original)
        self.assertEqual(self.files[str(I.LIVE)], self.contents["start_agent.sh"])
        self.assertEqual(self.files[str(I.STATE / "pre-integration-start_agent.sh")], self.old)
        for name, path, _mode in I.TARGETS:
            self.assertEqual(self.files[str(path)], self.contents[name])
        commands = [event[1] for event in self.events if event[0] == "validate"]
        self.assertEqual(commands, [("/usr/sbin/visudo", "-c"),
                                   ("/bin/bash", "-n", str(I.STATE / "start_agent.sh")),
                                   ("/bin/sh", "-n", str(I.STATE / "fishbot-agent-evidence")),
                                   ("/usr/sbin/visudo", "-cf", str(I.STATE / "fishbot-agent-evidence.sudoers")),
                                   ("/usr/sbin/visudo", "-c")])
        replace_index = self.events.index(("replace", str(I.LIVE)))
        self.assertTrue(all(index < replace_index for index, event in enumerate(self.events) if event[0] == "publish"))

    def test_install_rejects_unreviewed_live_sha_before_creating_state(self):
        self.files[str(I.LIVE)] = b"unexpected\n"
        with self.assertRaises(RuntimeError):
            I.install()
        self.assertFalse(any(event[0] in ("mkdir", "publish", "replace") for event in self.events))

    def test_existing_destination_is_never_overwritten(self):
        destination = str(I.TARGETS[0][1])
        self.files[destination] = b"preexisting"
        with self.assertRaises(RuntimeError):
            I.install()
        self.assertEqual(self.files[destination], b"preexisting")
        self.assertFalse(any(event[0] == "publish" for event in self.events))

    def test_original_backup_mismatch_refuses_all_writes(self):
        self.files[str(I.ORIGINAL_BACKUP)] = b"wrong historical backup"
        with self.assertRaises(RuntimeError):
            I.install()
        self.assertFalse(any(event[0] in ("mkdir", "write", "publish", "replace") for event in self.events))

    def test_invalid_sudoers_stops_before_publishing(self):
        def fail_rule(argv):
            self.validate(argv)
            if "-cf" in argv:
                raise RuntimeError("native sudoers rejected")
        I.run_checked.side_effect = fail_rule
        with self.assertRaises(RuntimeError):
            I.install()
        self.assertFalse(any(event[0] in ("publish", "replace") for event in self.events))
        self.assertEqual(self.files[str(I.LIVE)], self.old)

    def test_failed_final_validation_revokes_rule_and_removes_only_new_targets(self):
        def fail_final(argv):
            self.validate(argv)
            if argv == ["/usr/sbin/visudo", "-c"] and str(I.TARGETS[-1][1]) in self.files:
                raise RuntimeError("final sudoers rejected")
        I.run_checked.side_effect = fail_final
        with self.assertRaises(RuntimeError):
            I.install()
        removed = [event[1] for event in self.events if event[0] == "unlink" and event[1] in {str(path) for _name, path, _mode in I.TARGETS}]
        self.assertEqual(removed[0], str(I.TARGETS[-1][1]))
        for _name, path, _mode in I.TARGETS:
            self.assertNotIn(str(path), self.files)
        self.assertEqual(self.files[str(I.LIVE)], self.old)
        self.assertEqual(self.files[str(I.ORIGINAL_BACKUP)], self.original)

    def test_failure_after_replacing_live_revokes_privilege_before_restoring_backup(self):
        def replace_then_fail(data):
            self.replace(data)
            if data == self.contents["start_agent.sh"]:
                raise RuntimeError("failure after atomic replace")
        I.replace_live.side_effect = replace_then_fail
        with self.assertRaises(RuntimeError):
            I.install()
        replaced = [index for index, event in enumerate(self.events) if event == ("replace", str(I.LIVE))]
        self.assertEqual(len(replaced), 2)
        revoked = self.events.index(("unlink", str(I.TARGETS[-1][1])))
        self.assertLess(replaced[0], revoked)
        self.assertLess(revoked, replaced[1])
        self.assertEqual(self.files[str(I.LIVE)], self.old)

    def test_interrupt_immediately_after_rule_publication_still_revokes_it(self):
        def publish_then_interrupt(source, destination, **kwargs):
            self.link(source, destination, **kwargs)
            if destination == I.TARGETS[-1][1]:
                raise KeyboardInterrupt()
        I.os.link.side_effect = publish_then_interrupt
        with self.assertRaises(KeyboardInterrupt):
            I.install()
        for _name, path, _mode in I.TARGETS:
            self.assertNotIn(str(path), self.files)
        self.assertEqual(self.files[str(I.LIVE)], self.old)

    def test_cleanup_refuses_to_remove_a_replaced_inode(self):
        path = I.TARGETS[0][1]
        self.files[str(path)] = b"different administrator's replacement"
        with self.assertRaises(RuntimeError):
            I.unpublish({path: (999, 999)}, path)
        self.assertIn(str(path), self.files)
        self.assertFalse(any(event[0] == "unlink" for event in self.events))

    def test_rollback_revokes_rule_before_restoring_launcher_and_removing_helpers(self):
        I.install()
        self.events.clear()
        I.rollback()
        mutations = [event for event in self.events if event[0] in ("unlink", "replace")]
        self.assertEqual(mutations[0], ("unlink", str(I.TARGETS[-1][1])))
        self.assertEqual(mutations[1], ("replace", str(I.LIVE)))
        self.assertEqual(self.files[str(I.LIVE)], self.old)
        self.assertEqual(self.files[str(I.ORIGINAL_BACKUP)], self.original)
        self.assertIn(str(I.STATE / "pre-integration-start_agent.sh"), self.files)

    def test_rollback_rejects_modified_live_or_target_before_revoking_anything(self):
        I.install()
        pristine = dict(self.files)
        for changed in (str(I.LIVE), str(I.TARGETS[0][1])):
            with self.subTest(changed=changed):
                self.files = dict(pristine)
                self.files[changed] = b"unexpected change"
                self.events.clear()
                with self.assertRaises(RuntimeError):
                    I.rollback()
                self.assertFalse(any(event[0] in ("unlink", "replace") for event in self.events))


class EntryTests(unittest.TestCase):
    def test_nonroot_and_extra_args_cannot_start_install_or_rollback(self):
        for uid, args, expected in ((1000, [], 77), (0, ["--unknown"], 64), (0, ["--rollback", "extra"], 64)):
            with self.subTest(uid=uid, args=args), mock.patch.object(I.os, "geteuid", return_value=uid, create=True), \
                    mock.patch.object(I, "install") as install, mock.patch.object(I, "rollback") as rollback, \
                    mock.patch.object(sys, "stderr", io.StringIO()):
                self.assertEqual(I.main(args), expected)
                install.assert_not_called()
                rollback.assert_not_called()


if __name__ == "__main__":
    unittest.main()

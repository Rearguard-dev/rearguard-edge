"""Read-only operator CLI integration checks using isolated local fixtures.

Usage: python3 edge/tests/operator_cli_test.py /path/to/rearguard
No robot, home directory, daemon, pairing credential or network is used.
"""
from contextlib import closing
import errno
import hashlib
import json
import os
import pty
import re
import select
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest

CLI = Path(sys.argv.pop(1)).resolve()


class OperatorCliTests(unittest.TestCase):
    def test_terminal_outputs_use_only_the_bronze_palette(self):
        events = [{"component": "observer", "action": "sample", "status": status,
                   "wall_ns": self.now, "detail": {"message": status}}
                  for status in ["success", "failure"]]
        (self.state / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\n")
        for plain in [False, True]:
            for args in [("help",), ("events",), ("investigate", "missing")]:
                with self.subTest(command=args, plain=plain):
                    env = {**self.env, "TERM": "xterm-256color"}
                    if not plain:
                        env.pop("NO_COLOR", None)
                    master, slave = pty.openpty()
                    process = subprocess.Popen([str(CLI), *args], env=env,
                                               stdin=subprocess.DEVNULL, stdout=slave, stderr=slave)
                    os.close(slave)
                    output = b""
                    deadline = time.monotonic() + 10
                    try:
                        while True:
                            remaining = deadline - time.monotonic()
                            if remaining <= 0:
                                self.fail("terminal capture timed out")
                            if not select.select([master], [], [], remaining)[0]:
                                continue
                            try:
                                chunk = os.read(master, 65536)
                            except OSError as error:
                                if error.errno == errno.EIO:
                                    break
                                raise
                            if not chunk:
                                break
                            output += chunk
                        returncode = process.wait(timeout=5)
                    finally:
                        if process.poll() is None:
                            process.kill()
                            process.wait()
                        os.close(master)
                    self.assertEqual(returncode, 1 if args[0] == "investigate" else 0)
                    text = output.decode()
                    styles = set(re.findall(r"\x1b\[([0-9;:]*)m", text))
                    if plain:
                        self.assertNotIn("\x1b", text)
                    else:
                        self.assertIn("38;2;185;130;77", styles)
                        self.assertLessEqual(styles, {"0", "1", "2", "38;2;185;130;77"})
                    if args[0] == "events":
                        self.assertIn("✓ SUCCESS", text)
                        self.assertIn("✗ FAILURE", text)
                    if args[0] == "investigate":
                        self.assertIn("✗ ERROR", text)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="rearguard-operator-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.state = self.root / "state"
        self.service = self.state / "service"
        self.service.mkdir(parents=True)
        self.home = self.root / "home"
        self.home.mkdir()
        self.now = time.time_ns()
        self.store = self.service / "profiles" / "robot-a"
        self.env = {**os.environ, "HOME": str(self.home),
                    "XDG_CONFIG_HOME": str(self.home / "config"),
                    "XDG_STATE_HOME": str(self.home / "state"),
                    "REARGUARD_STATE_DIR": str(self.state),
                    "NO_COLOR": "1", "TERM": "dumb"}
        self.profile = {
            "schema_version": 1, "profile_id": "profile-a", "revision": 7,
            "binding_hash": "binding-a", "binding": {"robot": "bound-arm"},
            "critic_context": {"embodiment": {"class_id": "context-arm"}},
            "critic_runtime_status": "ready_shadow", "proposition_modes": {"grasp": "online"},
            "propositions": {"grasp": {"id": "grasp", "description": "Grasp retention lost",
                "detector_status": "ready_shadow", "recovery": {"bundle_id": "bundle-a", "content_hash": "hash-a"}}},
            "bundles": {"bundle-a": {"id": "bundle-a", "failure_id": "failure-a",
                "status": "approved", "content_hash": "hash-a"}},
            "failures": {"failure-a": {"id": "failure-a", "candidate_id": "candidate-a",
                "description": "Object slipped", "guidance": "Retreat to checkpoint", "accepted_by": "operator"}},
            "jobs": {}, "deployments": {}, "incident_requests": {}, "candidates": {},
        }
        self.save_profile()
        self.assign()

    def write_json(self, path, value):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value))

    def save_profile(self, path=None, value=None):
        path = self.store if path is None else path
        path.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path / "workflow.sqlite3")) as connection, connection:
            connection.execute("CREATE TABLE IF NOT EXISTS profile(id INTEGER PRIMARY KEY, body TEXT NOT NULL)")
            connection.execute("INSERT OR REPLACE INTO profile VALUES(1, ?)",
                               (json.dumps(self.profile if value is None else value),))
        return path

    def assign(self, **changes):
        config = {"robot_id": "robot-a", "profile_id": "profile-a", "embodiment": "assigned-arm"}
        config.update(changes)
        self.write_json(self.service / "config.json", config)
        self.write_json(self.service / "status.json", {"state": "stopped", "config": config,
            "store": str(self.store), "updated_wall_ns": self.now})

    def candidate(self, identifier="candidate-a", window_id="window-a", mode="shadow",
                  source="trained_critic", when=None, clock="ros_sim", session="session-a"):
        when = self.now - 30_000_000_000 if when is None else when
        window = {"id": window_id, "clock": clock, "mark_ns": 50_000_000_000,
                  "start_ns": 40_000_000_000, "end_ns": 55_000_000_000,
                  "status": "ready", "trigger": "critic_candidate", "label": "Grasp failure",
                  "coverage": {"/joint_states": {"valid_count": 20}},
                  "capture_context": {"profile_id": self.profile["profile_id"],
                                      "captured_edge_wall_ns": str(when)}}
        return {"id": identifier, "session_id": session, "window": window,
                "execution_mode": mode, "status": "pending_review",
                "detection": {"source": source, "evidence_class": "grasp",
                              "proposition_id": "grasp", "confidence": 0.99,
                              "execution_mode": mode},
                "evidence": {"sha256": "mcap-a", "kind": "evidence_mcap", "size": 100}}

    def call(self, *args, ok=True):
        result = subprocess.run([str(CLI), *args], env=self.env, text=True,
                                capture_output=True, timeout=10)
        self.assertEqual(result.returncode == 0, ok,
                         f"{args}: exit {result.returncode}\n{result.stdout}\n{result.stderr}")
        return result

    def json_call(self, *args, ok=True):
        result = self.call(*args, "--json", ok=ok)
        self.assertEqual(result.stderr, "", result.stderr)
        return json.loads(result.stdout)

    def tree(self):
        return {str(p.relative_to(self.root)): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in self.root.rglob("*") if p.is_file()}

    def test_selected_profile_embodiment_and_recovery(self):
        result = self.json_call("profile")
        self.assertEqual(result["profile_id"], "profile-a")
        self.assertEqual(result["embodiment"], "context-arm")
        self.assertFalse(result["monitoring"])
        proposition = result["propositions"][0]
        self.assertEqual(proposition["configured_mode"], "online")
        self.assertEqual(proposition["recovery"]["action"], "Retreat to checkpoint")
        self.assertEqual(proposition["recovery"]["status"], "approved")

    def test_config_robot_selects_store_without_saved_status_store(self):
        (self.service / "status.json").unlink()
        self.assertEqual(self.json_call("profile")["profile_id"], "profile-a")

    def test_explicit_store_does_not_select_another_profiles_embodiment(self):
        other = json.loads(json.dumps(self.profile))
        other.update({"profile_id": "profile-b", "critic_context": None, "binding": {"robot": "other-arm"}})
        path = self.save_profile(self.root / "other-store", other)
        result = self.json_call("profile", "--store", str(path))
        self.assertEqual(result["profile_id"], "profile-b")
        self.assertEqual(result["selection"], "explicit_store")
        self.assertEqual(result["embodiment"], "other-arm")

    def test_missing_assignment_does_not_guess_between_saved_profiles(self):
        (self.service / "status.json").unlink()
        (self.service / "config.json").unlink()
        self.save_profile(self.service / "profiles" / "robot-b", {**self.profile, "profile_id": "profile-b"})
        self.assertIsNone(self.json_call("profile")["profile_id"])
        self.assertIn("No profile", self.call("profile").stdout)

    def test_assignment_profile_mismatch_fails(self):
        self.assign(profile_id="different-profile")
        result = self.json_call("profile", ok=False)
        self.assertIn("differs", result["error"])

    def test_frozen_detection_mode_is_not_current_configuration(self):
        self.profile["candidates"] = {"candidate-a": self.candidate(mode="shadow")}
        self.save_profile()
        result = self.json_call("profile")
        self.assertEqual(result["propositions"][0]["configured_mode"], "online")
        self.assertEqual(result["last_hour"]["shadow_detected"], 1)
        self.assertEqual(result["last_hour"]["online_detected"], 0)
        history = self.json_call("history")
        self.assertEqual(history["incidents"][0]["mode"], "shadow")

    def test_request_candidate_and_journal_are_one_incident(self):
        candidate = self.candidate()
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.profile["incident_requests"] = {"window-a": {"id": "window-a", "status": "ready",
            "window": candidate["window"], "candidate_id": candidate["id"]}}
        window = {**candidate["window"], "detection": candidate["detection"]}
        event = {"component": "observer", "action": "candidate_marked", "wall_ns": self.now,
                 "detail": {"window": window}}
        (self.state / "events.jsonl").write_text(json.dumps(event) + "\n")
        self.save_profile()
        result = self.json_call("history")
        self.assertEqual(result["total"], 1)
        self.assertEqual(result["incidents"][0]["id"], candidate["id"])
        self.assertEqual(self.json_call("profile")["last_hour"]["incidents"], 1)

    def test_journal_collecting_detection_and_foreign_profile(self):
        window = self.candidate()["window"]
        window["status"] = "collecting"
        window["detection"] = self.candidate()["detection"]
        other = json.loads(json.dumps(window))
        other["id"] = "foreign-window"
        other["capture_context"]["profile_id"] = "foreign-profile"
        events = [{"component": "observer", "action": "candidate_marked", "detail": {"window": w}}
                  for w in [window, other]]
        (self.state / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events) + "\nmalformed record\n")
        result = self.json_call("history")
        self.assertEqual(result["total"], 1)
        self.assertEqual(result["incidents"][0]["status"], "collecting")

    def test_counts_are_not_limited_to_first_hundred(self):
        self.profile["candidates"] = {f"candidate-{i}": self.candidate(f"candidate-{i}", f"window-{i}")
                                      for i in range(123)}
        self.save_profile()
        self.assertEqual(self.json_call("profile")["last_hour"]["incidents"], 123)
        page = self.json_call("history", "--limit", "10")
        self.assertEqual(page["total"], 123)
        self.assertEqual(len(page["incidents"]), 10)

    def test_profile_never_opens_the_unbounded_device_journal(self):
        candidate = self.candidate()
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.save_profile()
        # Opening this FIFO for reading would block with no writer. A summary
        # must use snapshots, regardless of the device journal's size/type.
        os.mkfifo(self.state / "events.jsonl")
        result = self.json_call("profile")
        self.assertEqual(result["last_hour"]["incidents"], 1)

    def test_profile_counts_saved_pending_windows_and_deduplicates_candidates(self):
        candidate = self.candidate()
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.save_profile()
        pending = self.candidate(identifier="pending", window_id="pending-window", mode="online")
        windows = []
        for value in [candidate, pending]:
            windows.append({**value["window"], "status": "collecting",
                            "detection": value["detection"]})
        foreign = json.loads(json.dumps(windows[1]))
        foreign["id"] = "foreign"
        foreign["capture_context"]["profile_id"] = "another-profile"
        session = self.service / "sessions" / "active"
        self.write_json(session / "state.json", {"windows": [*windows, foreign]})
        status = json.loads((self.service / "status.json").read_text())
        self.write_json(self.service / "status.json", {**status, "session": str(session)})
        counts = self.json_call("profile")["last_hour"]
        self.assertEqual(counts["incidents"], 2)
        self.assertEqual(counts["shadow_detected"], 1)
        self.assertEqual(counts["online_detected"], 1)

    def test_profile_is_independent_of_backend_configuration(self):
        self.env.update({"REARGUARD_BACKEND_URL": "https://127.0.0.1:1",
                         "HTTPS_PROXY": "http://127.0.0.1:1"})
        self.assertEqual(self.json_call("profile")["profile_id"], "profile-a")

    def test_unknown_simulation_future_and_old_times(self):
        unknown = self.candidate("unknown", "unknown-window")
        unknown["window"].pop("capture_context")
        unknown["window"]["mark_ns"] = self.now  # ROS time cannot establish wall time.
        future = self.candidate("future", "future-window", when=self.now + 600_000_000_000)
        old = self.candidate("old", "old-window", when=self.now - 7200_000_000_000)
        self.profile["candidates"] = {c["id"]: c for c in [unknown, future, old]}
        self.save_profile()
        counts = self.json_call("profile")["last_hour"]
        self.assertEqual(counts["incidents"], 0)
        self.assertEqual(counts["excluded_unknown_time"], 2)
        rows = self.json_call("history", "--hours", "0")["incidents"]
        self.assertEqual(len(rows), 3)
        self.assertEqual(next(r for r in rows if r["id"] == "unknown")["wall_ns"], 0)
        self.assertIn("time unavailable", self.call("history", "--hours", "0").stdout)

    def test_missing_frozen_mode_is_unknown_instead_of_current_mode(self):
        candidate = self.candidate()
        candidate.pop("execution_mode")
        candidate["detection"].pop("execution_mode")
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.save_profile()
        counts = self.json_call("profile")["last_hour"]
        self.assertEqual(counts["unknown_detection_mode"], 1)
        self.assertEqual(counts["online_detected"], 0)
        self.assertEqual(counts["shadow_detected"], 0)

    def test_click_mark_wall_time_takes_precedence_over_late_capture(self):
        candidate = self.candidate(when=self.now - 30_000_000_000)
        candidate["window"]["trigger_timing"] = {"edge_trigger_wall_ns": str(self.now - 7200_000_000_000)}
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.save_profile()
        self.assertEqual(self.json_call("profile")["last_hour"]["incidents"], 0)

    def test_stale_running_status_does_not_claim_active_monitoring(self):
        (self.service / "service.pid").write_text(str(os.getpid()))
        for updated in [self.now - 60_000_000_000, self.now + 600_000_000_000]:
            status = json.loads((self.service / "status.json").read_text())
            status.update({"state": "running", "updated_wall_ns": updated})
            self.write_json(self.service / "status.json", status)
            self.assertFalse(self.json_call("profile")["monitoring"])

    def test_operator_and_test_injections_are_not_detector_statistics(self):
        candidates = [self.candidate("auto", "auto-window", mode="online"),
                      self.candidate("human", "human-window", source="operator_mark"),
                      self.candidate("test", "test-window", source="test_injection")]
        self.profile["candidates"] = {c["id"]: c for c in candidates}
        self.save_profile()
        counts = self.json_call("profile")["last_hour"]
        self.assertEqual(counts["incidents"], 2)
        self.assertEqual(counts["online_detected"], 1)
        self.assertEqual(counts["shadow_detected"], 0)
        self.assertEqual(counts["reported_or_other"], 1)
        self.assertEqual(counts["excluded_test_injections"], 1)

    def test_inspection_is_read_only(self):
        candidate = self.candidate()
        candidate["failure_id"] = "failure-a"
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.save_profile()
        (self.state / "events.jsonl").write_text('{}\n')
        before = self.tree()
        for args in [("profile",), ("history",), ("investigate", "candidate-a"), ("status",)]:
            self.json_call(*args)
        self.assertEqual(before, self.tree())
        with closing(sqlite3.connect(self.store / "workflow.sqlite3")) as conn, conn:
            self.assertEqual(conn.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall(), [("profile",)])

    def test_investigation_accepts_candidate_window_and_failure_ids(self):
        candidate = self.candidate()
        candidate["failure_id"] = "failure-a"
        self.profile["candidates"] = {candidate["id"]: candidate}
        self.profile["jobs"] = {"job-a": {"id": "job-a", "failure_id": "failure-a", "status": "awaiting_recipe_validation"}}
        self.save_profile()
        for identifier in ["candidate-a", "window-a", "failure-a"]:
            result = self.json_call("investigate", identifier)
            self.assertEqual(result["failure"]["guidance"], "Retreat to checkpoint")
            self.assertIn("job-a", result["jobs"])
            self.assertIn("bundle-a", result["bundles"])
        self.assertIn("not found", self.json_call("investigate", "missing", ok=False)["error"])

    def test_control_characters_escape_and_long_labels_remain_accessible(self):
        description = "A" * 220 + "\x1b[2J\nInjected heading\tend"
        self.profile["propositions"]["grasp"]["description"] = description
        self.save_profile()
        plain = self.call("profile").stdout
        self.assertNotIn("\x1b", plain)
        self.assertNotIn("\t", plain)
        self.assertIn("\\x1b", plain)
        self.assertIn("\\x0a", plain)
        self.assertIn("Injected heading", plain)
        self.assertEqual(self.json_call("profile")["propositions"][0]["description"], description)

    def test_corrupt_config_is_an_error(self):
        (self.service / "config.json").write_text("not JSON")
        self.assertIn("cannot read", self.json_call("profile", ok=False)["error"])

    def test_corrupt_status_is_an_error(self):
        (self.service / "status.json").write_text("not JSON")
        self.json_call("profile", ok=False)
        self.json_call("status", ok=False)

    def test_corrupt_database_and_missing_snapshot_fail(self):
        db = self.store / "workflow.sqlite3"
        db.write_text("not SQLite")
        self.json_call("profile", ok=False)
        db.unlink()
        with closing(sqlite3.connect(db)) as conn, conn:
            conn.execute("CREATE TABLE profile(id INTEGER PRIMARY KEY, body TEXT)")
        self.json_call("profile", ok=False)

    def test_invalid_snapshot_schema_is_an_error(self):
        self.save_profile(value={"unrelated": True})
        self.json_call("profile", "--store", str(self.store), ok=False)

    def test_snapshot_schema_version_requires_integer_one(self):
        for version in ["1", True, 1.0, None, 2]:
            with self.subTest(schema_version=version):
                self.save_profile(value={**self.profile, "schema_version": version})
                result = self.json_call("profile", "--store", str(self.store), ok=False)
                self.assertFalse(result["ok"])
                self.assertIn("schema", result["error"])
                self.assertNotIn("last_hour", result)

    def test_invalid_snapshot_collections_do_not_become_empty_history_or_counts(self):
        for collection in ["propositions", "proposition_modes", "candidates", "incident_requests",
                           "failures", "bundles", "jobs", "deployments"]:
            for invalid in [[], None, "invalid"]:
                with self.subTest(collection=collection, shape=invalid):
                    self.save_profile(value={**self.profile, collection: invalid})
                    for command in ["profile", "history"]:
                        result = self.json_call(command, "--store", str(self.store), ok=False)
                        self.assertFalse(result["ok"])
                        self.assertIn(collection, result["error"])
                        self.assertNotIn("last_hour", result)
                        self.assertNotIn("total", result)

    def test_nonobject_saved_roots_do_not_become_missing_profile(self):
        for filename in ["config.json", "status.json"]:
            for invalid in [[], None, "invalid"]:
                with self.subTest(file=filename, shape=invalid):
                    self.assign()
                    self.write_json(self.service / filename, invalid)
                    for command in ["profile", "history"]:
                        result = self.json_call(command, ok=False)
                        self.assertFalse(result["ok"])
                        self.assertIn("cannot read", result["error"])
                        self.assertNotIn("profile_id", result)
                    if filename == "status.json":
                        self.assertFalse(self.json_call("status", ok=False)["ok"])

    def test_invalid_arguments_are_nonzero_and_json_is_clean(self):
        for args in [("profile", "--unknown"), ("profile", "--json", "--json"),
                     ("profile", "--store"), ("history", "--limit", "0"),
                     ("history", "--limit", "3x"), ("history", "--hours", "-1"),
                     ("history", "--hours", "87601"), ("history", "--hours", "1", "--hours", "2"),
                     ("investigate",), ("investigate", "a", "b")]:
            result = self.call(args[0], "--json", *args[1:], ok=False)
            self.assertEqual(result.stderr, "")
            self.assertFalse(json.loads(result.stdout)["ok"])

    def test_modes_default_shadow_when_map_present_and_legacy_online_when_absent(self):
        self.profile["proposition_modes"] = {}
        self.save_profile()
        self.assertEqual(self.json_call("profile")["propositions"][0]["configured_mode"], "shadow")
        self.profile.pop("proposition_modes")
        self.save_profile()
        self.assertEqual(self.json_call("profile")["propositions"][0]["configured_mode"], "online")


if __name__ == "__main__":
    unittest.main()

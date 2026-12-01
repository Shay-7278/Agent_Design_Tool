"""Offline tests: python -m unittest surface_editor.test_ai -v (from gui/)."""
import copy
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import numpy as np

from .operations import apply_operations, local_frame
from .providers import Provider, ProviderConfig, Reply, ToolCall
from .agent import run_agent, system_prompt, SYSTEM, RULES_PATH, TOOLS
from .session import DesignSession, clone_model, surface_hash, run_analysis, lean_summary, holds_summary
from .model import NurbsModel
from . import refit
from . import wall_view

ROOT = Path(__file__).resolve().parents[2]


def plane(n=6):
    x, z = np.meshgrid(np.linspace(0, 1000, n), np.linspace(0, 1000, 6), indexing="ij")
    return np.stack([x, np.zeros_like(x), z], axis=-1)


class OperationsTests(unittest.TestCase):
    def setUp(self):
        self.cps = plane()
        self.origin, self.frame = local_frame(self.cps)

    def apply(self, *operations):
        return apply_operations(self.cps, list(operations), self.origin, self.frame)

    def test_translation_and_scale(self):
        q = self.apply({"kind": "translate", "vector": [10, 20, 30]})
        np.testing.assert_allclose(q, self.cps + [10, 20, 30])
        q = self.apply({"kind": "scale", "factors": [2, 1, .5]})
        np.testing.assert_allclose(np.ptp(q, axis=(0, 1)), [2000, 0, 500])

    def test_local_frame_rotated_wall(self):
        angle = .7
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        p = self.cps @ rotation.T
        origin, frame = local_frame(p)
        q = apply_operations(p, [{"kind": "translate", "vector": [0, 100, 0]}], origin, frame)
        np.testing.assert_allclose(q-p, np.broadcast_to(frame[:, 1]*100, q.shape), atol=1e-10)

    def test_pull_boundary_and_strength(self):
        q = self.apply({"kind": "pull", "center_uv": [.5, .5], "radius_uv": .2,
                        "vector": [0, 100, 0], "keep_boundary": True})
        np.testing.assert_array_equal(q[0], self.cps[0])
        np.testing.assert_array_equal(q[:, -1], self.cps[:, -1])
        self.assertGreater(q[2, 2, 1], q[1, 1, 1])

    def test_twist_and_taper(self):
        q = self.apply({"kind": "twist", "axis": "height", "angle_degrees": 90})
        np.testing.assert_allclose(q[:, 0], self.cps[:, 0], atol=1e-10)
        self.assertAlmostEqual(np.ptp(q[:, -1, 0]), 0)
        self.assertAlmostEqual(np.ptp(q[:, -1, 1]), 1000)
        q = self.apply({"kind": "taper", "axis": "height", "factor": .5})
        self.assertAlmostEqual(np.ptp(q[:, -1, 0]), 500)

    def test_bend_flatten_smooth(self):
        q = self.apply({"kind": "bend", "axis": "width", "amount_mm": 200})
        self.assertGreater(q[2, 2, 1], 100)
        np.testing.assert_allclose(q[[0, -1], :, 1], 0)
        q = apply_operations(q, [{"kind": "flatten", "axis": "depth"}], self.origin, self.frame)
        self.assertLess(np.ptp(q[..., 1]), 1e-8)
        q = self.apply({"kind": "set_points", "points": [{"i": 2, "j": 2, "position": [400, 300, 400]}]},
                       {"kind": "smooth", "strength": .5, "iterations": 1})
        self.assertAlmostEqual(q[2, 2, 1], 150)

    def test_wave_limit_follows_its_own_direction(self):
        wave = {"kind": "wave", "axis": "width", "amount_mm": 100, "cycles": 3}
        with self.assertRaisesRegex(ValueError, "too detailed"):
            self.apply(wave)
        fine = plane(15)
        origin, frame = local_frame(fine)
        q = apply_operations(fine, [wave], origin, frame)
        self.assertGreater(np.abs(q[..., 1]).max(), 50)

    def test_wave_fade_height_affects_base_only(self):
        q = self.apply({"kind": "wave", "axis": "width", "amount_mm": 100, "cycles": 1, "fade_height": .3})
        self.assertGreater(np.abs(q[:, 0, 1]).max(), 50)
        np.testing.assert_allclose(q[:, 2:], self.cps[:, 2:], atol=1e-9)
        with self.assertRaises(ValueError):
            self.apply({"kind": "wave", "axis": "height", "amount_mm": 100, "cycles": 1, "fade_height": .3})
        with self.assertRaisesRegex(ValueError, "keep_boundary"):
            self.apply({"kind": "wave", "axis": "width", "amount_mm": 100, "cycles": 1, "fade_height": .3,
                        "keep_boundary": True})

    def test_batch_failure_leaves_original_untouched(self):
        original = self.cps.copy()
        with self.assertRaises(ValueError):
            self.apply({"kind": "translate", "vector": [1, 2, 3]}, {"kind": "scale", "factors": [0, 1, 1]})
        np.testing.assert_array_equal(self.cps, original)

    def test_reject_invalid_arguments(self):
        bad = [{"kind": "exec", "code": "print(1)"},
               {"kind": "translate", "vector": [0, float("nan"), 0]},
               {"kind": "translate", "vector": [0, True, 0]},
               {"kind": "pull", "center_uv": [2, .5], "radius_uv": .1, "vector": [0, 1, 0]},
               {"kind": "wave", "axis": "width", "amount_mm": 100, "cycles": 8},
               {"kind": "set_points", "points": [{"i": -1, "j": 0, "position": [0, 0, 0]}]},
               {"kind": "flatten", "axis": "width"},
               {"kind": "translate", "vector": [0, 1, 0], "unexpected": 1}]
        for op in bad:
            with self.subTest(op=op), self.assertRaises(ValueError):
                self.apply(op)


class FakeEditor:
    def __init__(self):
        self.model = NurbsModel.load(ROOT / "Reference Surface_1.3dm")
        self.cps = self.model.control_points()
        self.undo_stack = []
        self._wall_result_path = None
        self.solver = "rbe"
        self.mortar_t = 10.0

    def apply_control_points(self, p):
        self.undo_stack.append(self.cps.copy())
        self.cps = p.copy()
        self.model.set_control_points(self.cps)
        self.on_surface_changed()

    def undo(self):
        entry = self.undo_stack.pop()
        if isinstance(entry, np.ndarray):
            self.cps = entry
            self.model.set_control_points(self.cps)
        else:
            self.model.restore(entry)
            self.cps = self.model.control_points()
        self.on_surface_changed()

    def show_wall(self, path):
        self._wall_result_path = path


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.editor = FakeEditor()
        self.session = DesignSession(self.editor, ROOT / "results")

    def edit(self, revision=0):
        return self.session.execute("edit_surface", {"expected_revision": revision,
            "operations": [{"kind": "translate", "vector": [0, 25, 0]}]})

    def test_edit_revision_undo(self):
        before = self.editor.cps.copy()
        self.edit()
        self.assertEqual(self.session.revision, 1)
        self.session.execute("undo_edit", {"expected_revision": 1})
        np.testing.assert_allclose(self.editor.cps, before)
        self.assertEqual(self.session.revision, 2)

    def test_base_height_is_levelled_other_axes_free(self):
        self.assertEqual(self.session.state()["base_edge"], "j=0")
        before = self.editor.cps.copy()
        # a tilt of the base is applied with the base heights set back to one level
        r = self.session.execute("edit_surface", {"expected_revision": 0,
            "operations": [{"kind": "rotate", "axis": "depth", "angle_degrees": 5}]})
        self.assertEqual(self.session.revision, 1)
        self.assertGreater(r["base_levelled_mm"], 10)
        self.assertIn("not applied", r["base_note"])
        base = self.editor.cps[:, 0]
        self.assertLess(np.ptp(base[:, 2]), 1e-9)
        # the level follows the edit's mean height shift (a rotation about the centre lifts the
        # base corners a little), not the tilt
        self.assertLess(abs(base[:, 2].mean() - before[:, 0, 2].mean()), 5.0)
        self.assertGreater(np.abs(base[:, 0] - before[:, 0, 0]).max(), 1.0)   # width move kept
        # raising the whole wall still works and needs no levelling
        level = base[:, 2].mean()
        r = self.session.execute("edit_surface", {"expected_revision": 1,
            "operations": [{"kind": "translate", "vector": [0, 0, 100]}]})
        self.assertNotIn("base_levelled_mm", r)
        self.assertAlmostEqual(self.editor.cps[:, 0, 2].mean(), level + 100, places=6)

    def test_weak_surface_response_asks_for_refining(self):
        # a 2-cycle base wave on the coarse reference grid moves the surface far less than the cage
        n, m = self.editor.cps.shape[:2]
        r = self.session.execute("edit_surface", {"expected_revision": 0,
            "operations": [{"kind": "wave", "axis": "width", "amount_mm": 40, "cycles": 2,
                            "fade_height": 0.3}]})
        self.assertGreater(r["cage_moved_mm"], 30)
        self.assertLess(r["surface_moved_mm"]["base"], 0.5 * r["cage_moved_mm"])
        hint = r["refine_hint"]
        self.assertEqual(hint["grid"], [n, m])
        self.assertEqual(hint["suggested"], [min(20, 2 * n - 1), min(20, 2 * m - 1)])
        self.assertIn("rebuild_surface mode='refine'", hint["todo"])
        # a rigid move: the surface follows the cage exactly, no hint
        r = self.session.execute("edit_surface", {"expected_revision": 1,
            "operations": [{"kind": "translate", "vector": [0, 50, 0]}]})
        self.assertNotIn("refine_hint", r)
        self.assertAlmostEqual(r["follow"], 1.0, places=2)
        self.assertAlmostEqual(r["surface_moved_mm"]["max"], 50.0, places=0)

    def test_base_undulation_moves_the_base_in_depth(self):
        before = self.editor.cps.copy()
        r = self.session.execute("edit_surface", {"expected_revision": 0,
            "operations": [{"kind": "wave", "axis": "width", "amount_mm": 40, "cycles": 1,
                            "fade_height": 0.4}]})
        self.assertNotIn("base_levelled_mm", r)
        base = self.editor.cps[:, 0]
        self.assertGreater(np.abs(base[:, 1] - before[:, 0, 1]).max(), 25)    # depth moved
        np.testing.assert_allclose(base[:, 2], before[:, 0, 2])               # height kept

    def test_insert_knots_keeps_shape(self):
        model = self.editor.model
        before = model.evaluate(80, 20)
        model.insert_knots(0, 1)
        self.assertEqual(model.shape, (9, 6))
        model.insert_knots(1, 2)
        self.assertEqual(model.shape, (9, 12))
        self.assertLess(np.abs(model.evaluate(80, 20) - before).max(), 1e-6)
        self.assertLess(np.ptp(model.control_points()[:, 0, 2]), 1e-9)
        for direction, per_span in ((2, 1), (0, 0), (0, 5), (0, 1.0)):
            with self.subTest(direction=direction, per_span=per_span), self.assertRaises(ValueError):
                model.insert_knots(direction, per_span)

    def test_add_control_points_tool_removed(self):
        # the GUI refines the grid only through Rebuild grid (rebuild_surface)
        self.assertNotIn("add_control_points", {t["name"] for t in TOOLS})
        with self.assertRaisesRegex(ValueError, "Unknown tool"):
            self.session.execute("add_control_points", {"expected_revision": 0, "direction": "width", "per_span": 3})
        self.assertEqual(self.editor.cps.shape, (6, 6, 3))

    def test_manual_change_rejects_stale_ai(self):
        self.editor.apply_control_points(self.editor.cps + [0, 1, 0])
        with self.assertRaisesRegex(ValueError, "Surface changed"):
            self.edit(0)
        self.assertEqual(len(self.editor.undo_stack), 1)

    def test_snapshot_and_analysis_freshness(self):
        snapshot, params, meta = self.session.prepare_analysis("fast")
        fingerprint = surface_hash(snapshot)
        self.edit()
        self.assertEqual(fingerprint, surface_hash(snapshot))
        self.session.result = {"design_context": meta, "use_cra": False, "l1_pass": False}
        self.assertEqual(self.session.analysis_status(), "outdated")
        self.assertIsNone(self.session.summary()["equilibrium_pass"])
        self.editor.undo()
        self.assertEqual(self.session.analysis_status(), "current")
        self.editor.solver = "cra_penalty"
        self.assertEqual(self.session.analysis_status(), "outdated")

    def test_mortar_reaches_analysis_and_staleness(self):
        self.editor.mortar_t = 6.0
        snapshot, params, meta = self.session.prepare_analysis("fast")
        self.assertEqual(params["mortar_t"], 6.0)
        self.assertEqual(meta["mortar_t"], 6.0)
        self.session.result = {"design_context": meta, "params": params}
        self.assertEqual(self.session.analysis_status(), "current")
        self.editor.mortar_t = 12.0
        self.assertEqual(self.session.analysis_status(), "outdated")

    def test_old_results_unknown(self):
        self.session.result = {"ok": True}
        self.assertEqual(self.session.analysis_status(), "unknown surface version")

    def test_fast_pass_not_labelled_structural_fail(self):
        label = wall_view.result_summary({"use_cra": False, "ok": False, "l0_pass": True, "bricks": []}, "result.json")
        self.assertIn("GEOMETRY PASS", label)
        self.assertIn("equilibrium not checked", label)
        self.assertNotIn("FAIL", label)

    def test_bad_tool_or_revision_types(self):
        for name, args in [("save", {}), ("get_surface_state", {"secret": 1}), ("undo_edit", {"expected_revision": False})]:
            with self.assertRaises(ValueError):
                self.session.execute(name, args)

    def test_analysis_running_and_metadata(self):
        snapshot, params, meta = self.session.prepare_analysis("fast")
        with self.assertRaises(ValueError):
            self.session.prepare_analysis("full")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "result.json"
            path.write_text(json.dumps({"ok": False, "bricks": [], "l0_pass": True, "use_cra": False}))
            with patch.object(refit, "build_job", return_value={}) as build, patch.object(refit, "run_solver", return_value=(path, 1.5)):
                result_path, seconds = run_analysis(snapshot, params, meta, d)
                build.assert_called_once_with(snapshot, params, use_cra=False)
                self.assertEqual(json.loads(result_path.read_text())["design_context"], meta)
                self.session.finish_analysis(result_path)
                self.assertEqual(self.session.analysis_status(), "current")
                self.assertIsNone(self.session.running)


class ProviderTests(unittest.TestCase):
    def test_native_tool_roundtrips(self):
        fixtures = {
            "OpenAI": {"output": [{"type": "reasoning", "id": "r", "encrypted_content": "opaque"}, {"type": "function_call", "call_id": "c", "name": "get_surface_state", "arguments": "{}"}]},
            "Anthropic": {"content": [{"type": "tool_use", "id": "c", "name": "get_surface_state", "input": {}}]},
            "Gemini": {"candidates": [{"content": {"role": "model", "parts": [{"thoughtSignature": "opaque", "functionCall": {"id": "c", "name": "get_surface_state", "args": {}}}]}}]},
            "OpenAI-compatible": {"choices": [{"message": {"role": "assistant", "tool_calls": [{"id": "c", "type": "function", "function": {"name": "get_surface_state", "arguments": "{}"}}]}}]},
        }
        for name, response in fixtures.items():
            with self.subTest(provider=name):
                requests = []
                def transport(url, headers, body):
                    requests.append(copy.deepcopy(body))
                    return copy.deepcopy(response)
                p = Provider(ProviderConfig(name, "test-model", "test-key"), transport)
                p.start([{"role": "user", "content": "inspect"}])
                reply = p.request("system", TOOLS)
                self.assertEqual(reply.calls[0].name, "get_surface_state")
                p.accept(reply, [{"revision": 3}])
                p.request("system", TOOLS)
                encoded = json.dumps(requests[-1])
                self.assertIn('"revision"', encoded.replace('\\"', '"'))
                if name in ("OpenAI", "Gemini"):
                    self.assertIn("opaque", encoded)

    def test_endpoint_and_model_validation(self):
        for model, url in [("", "https://example.com"), ("m", "http://example.com"), ("m", "https://user:pass@example.com")]:
            with self.assertRaises(ValueError):
                Provider(ProviderConfig("OpenAI", model, "key", url))

    def test_repr_does_not_expose_key(self):
        self.assertNotIn("super-secret", repr(ProviderConfig("OpenAI", "m", "super-secret")))

    def test_incomplete_response_never_dispatches(self):
        p = Provider(ProviderConfig("OpenAI", "m", "k"), lambda *args: {"status": "incomplete", "output": []})
        with self.assertRaises(RuntimeError):
            p.request("s", TOOLS)


class AgentTests(unittest.TestCase):
    def test_loop_executes_tools_then_answers(self):
        class Fake:
            def start(self, history): self.history = history
            def request(self, system, tools):
                if not hasattr(self, "done"):
                    return Reply("", [ToolCall("1", "get_surface_state", {})], [])
                return Reply("Inspected revision 4", [], [])
            def accept(self, reply, results): self.done = results
        provider = Fake()
        events = []
        answer, audit = run_agent(provider, [], "inspect", lambda n, a: {"revision": 4}, threading.Event(), events.append)
        self.assertEqual(answer, "Inspected revision 4")
        self.assertEqual(provider.done, [{"revision": 4}])
        self.assertEqual(audit, events)

    def test_cancel_before_request(self):
        class Fake:
            def start(self, history): pass
            def request(self, *args): raise AssertionError("must not request")
        event = threading.Event()
        event.set()
        answer, audit = run_agent(Fake(), [], "edit", None, event, None)
        self.assertIn("Stopped", answer)
        self.assertEqual(audit, [])


class DesignRulesTests(unittest.TestCase):
    def test_rules_file_is_in_the_system_prompt(self):
        prompt = system_prompt()
        self.assertTrue(prompt.startswith(SYSTEM))
        self.assertIn("Buildability rules (one robot arm)", prompt)
        self.assertTrue(RULES_PATH.is_file())

    def test_edited_rules_apply_without_reload_and_missing_file_falls_back(self):
        with tempfile.TemporaryDirectory() as tmp:
            rules = Path(tmp) / "rules.md"
            rules.write_text("RULE A", encoding="utf-8")
            self.assertTrue(system_prompt(rules).endswith("RULE A"))
            rules.write_text("RULE B", encoding="utf-8")
            self.assertTrue(system_prompt(rules).endswith("RULE B"))
            self.assertEqual(system_prompt(Path(tmp) / "missing.md"), SYSTEM)

    def test_agent_sends_the_rules(self):
        class Fake:
            def start(self, history): pass
            def request(self, system, tools):
                self.system = system
                return Reply("ok", [], [])
        provider = Fake()
        run_agent(provider, [], "hi", None, threading.Event(), None)
        self.assertIn("Buildability rules", provider.system)

    def test_lean_summary_accumulates_and_finds_runs(self):
        lean = [0, 10, -30, -40, -50, 3, 20, 25, -2]
        out = lean_summary(lean)
        per = out["lean_per_course"]
        self.assertEqual([c["accumulated_mm"] for c in per], [0, 10, -20, -60, -110, -107, -87, -62, -64])
        self.assertAlmostEqual(per[0]["height_fraction"], 0.5 / 9, places=3)
        runs = out["same_direction_runs"]
        self.assertEqual(runs[0], {"courses": [2, 4], "total_mm": -120, "height_fraction": [0.278, 0.5]})
        self.assertEqual(runs[1]["courses"], [6, 7])
        self.assertEqual(len(runs), 2)            # course 1 alone and course 5 (< 5 mm) are no runs
        self.assertNotIn("surface_lean_mm", per[1])
        surf = lean_summary(lean, [0, 40, -90, -80, -60, 5, 30, 50, -2])["lean_per_course"]
        self.assertEqual(surf[2]["surface_lean_mm"], -90)
        self.assertEqual(surf[2]["lean_mm"], -30)         # runs and sums stay on the built lean
        self.assertEqual(lean_summary(None), {})

    def test_holds_summary(self):
        result = {"bricks": [{"course": 19, "index": 7}, {"course": 5, "index": 1}],
                  "stages": {"max_arms": 2, "holds": [{"brick": [19, 7], "from": 22, "to": None},
                                                      {"brick": [5, 1], "from": 16, "to": 17},
                                                      {"brick": [5, 1], "from": 20, "to": None}]}}
        self.assertEqual(holds_summary(result), {"max_arms": 2, "bricks": [
            {"brick": "5/1", "stages": "16-17, 20-end"}, {"brick": "19/7", "stages": "22-end"}]})
        self.assertIsNone(holds_summary({"bricks": []}))


class SolverIOTests(unittest.TestCase):
    def test_stale_result_not_reused(self):
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "gui_refit_result.json").write_text('{"ok": true, "bricks": []}')
            result = type("Process", (), {"returncode": 1, "stdout": "", "stderr": ""})()
            with patch.object(refit.subprocess, "run", return_value=result), self.assertRaises(RuntimeError):
                refit.run_solver({}, d)

    def test_failed_check_is_valid_result_and_names_unique(self):
        paths = []
        def solver(cmd, **kwargs):
            p = Path(cmd[4])
            paths.append(p)
            p.write_text('{"ok": false, "bricks": []}')
            return type("Process", (), {"returncode": 1, "stdout": "", "stderr": ""})()
        with tempfile.TemporaryDirectory() as d, patch.object(refit.subprocess, "run", side_effect=solver):
            refit.run_solver({}, d)
            refit.run_solver({}, d)
        self.assertNotEqual(paths[0], paths[1])


class AiSettingsTests(unittest.TestCase):
    """Remembered chat settings: key in the credential store, the rest in a
    profile file; a fake keyring and a temporary APPDATA keep the real
    Windows Credential Manager untouched."""

    def setUp(self):
        from . import ai_settings
        self.s = ai_settings
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        env = patch.dict("os.environ", {"APPDATA": self.tmp.name})
        env.start()
        self.addCleanup(env.stop)
        store = {}

        class FakeKeyring:
            @staticmethod
            def get_password(service, user): return store.get((service, user))
            @staticmethod
            def set_password(service, user, key): store[(service, user)] = key
            @staticmethod
            def delete_password(service, user): del store[(service, user)]
        self.store = store
        kr = patch.object(ai_settings, "_keyring", lambda: FakeKeyring)
        kr.start()
        self.addCleanup(kr.stop)

    def test_remember_and_forget(self):
        self.assertEqual(self.s.load(), {"provider": None, "providers": {}})
        self.s.remember("Anthropic", "claude-opus-5-5", "https://api.anthropic.com")
        self.assertTrue(self.s.set_key("Anthropic", "sk-test"))
        self.assertEqual(self.s.get_key("Anthropic"), "sk-test")
        data = self.s.load()
        self.assertEqual(data["provider"], "Anthropic")
        self.assertEqual(data["providers"]["Anthropic"]["model"], "claude-opus-5-5")
        # the key never lands in the settings file, which sits outside the repo
        text = self.s.settings_path().read_text(encoding="utf-8")
        self.assertNotIn("sk-test", text)
        self.assertTrue(str(self.s.settings_path()).startswith(self.tmp.name))
        self.s.forget("Anthropic")
        self.assertEqual(self.s.get_key("Anthropic"), "")
        self.assertNotIn("Anthropic", self.s.load()["providers"])

    def test_no_key_store_fails_soft(self):
        with patch.object(self.s, "_keyring", lambda: None):
            self.assertFalse(self.s.key_store_available())
            self.assertFalse(self.s.set_key("OpenAI", "sk"))
            self.assertEqual(self.s.get_key("OpenAI"), "")
            self.s.forget("OpenAI")
        self.s.settings_path().parent.mkdir(parents=True, exist_ok=True)
        self.s.settings_path().write_text("not json", encoding="utf-8")
        self.assertEqual(self.s.load(), {"provider": None, "providers": {}})


if __name__ == "__main__":
    unittest.main()

"""What gets copied onto the robot has to be a checked list, not a memory exercise.

The Isaac line's NUC trial hand-copied its pipeline and the ONNX into the container and had to remember
every import; a missing file is a wasted trip.  ``deployment/bundle.txt`` names the twin line's control
loop, its adaptor, the bridge and everything they import, and ``scripts/check_deploy_bundle.py`` walks
the imports to prove the list is closed.
"""

from __future__ import annotations

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from check_deploy_bundle import MANIFEST, closure, external_weights, main, read_manifest   # noqa: E402


def test_the_committed_bundle_is_closed_under_its_own_imports(capsys):
    """Adding an import to a bundled module without declaring it fails here, not on the robot."""

    assert main([]) == 0
    out = capsys.readouterr().out
    assert "closed: every local import and every external ONNX weight file is accounted for" in out


def test_the_bundle_names_the_loop_the_adaptor_and_the_actor():
    entries = set(read_manifest(MANIFEST))
    for required in ("deployment/autoaim_loop.py", "deployment/njust_frame.py",
                     "deployment/pnp_bridge.py", "deployment/safety.py",
                     "configs/deployment.yaml", "exports/actor.onnx", "exports/actor.json"):
        assert required in entries, required
    # the closure pulls in what these import, and the checker verifies they exist
    assert {"common/measurement_model.py", "common/observations/builder.py",
            "ballistic/solver.py"} <= closure(read_manifest(MANIFEST))


def test_a_missing_import_is_reported_instead_of_silently_shipped(tmp_path, capsys):
    """A manifest that forgets what the adaptor imports must fail, and say what to add."""

    manifest = tmp_path / "bundle.txt"
    manifest.write_text("deployment/njust_frame.py\n", encoding="utf8")
    assert main(["--manifest", str(manifest)]) == 1
    out = capsys.readouterr().out
    assert "NOT DECLARED" in out and "common/measurement_model.py" in out


def test_a_nonexistent_entry_is_reported(tmp_path, capsys):
    manifest = tmp_path / "bundle.txt"
    manifest.write_text("deployment/not_a_file.py\nexports/actor.onnx\n", encoding="utf8")
    assert main(["--manifest", str(manifest)]) == 1
    assert "MISSING FILE" in capsys.readouterr().out

def test_the_external_weights_the_graph_names_travel_with_it():
    """goal §26: the delivered graph is a renamed export, so copying the graph alone gives a model that will
    not load.  ``exports/actor.onnx`` names ``actor_v47_warmfire_s5.onnx.data`` *inside* the file; no amount
    of guessing from the file names finds that, so the manifest has to carry it and the checker reads the
    location back out of the graph.
    """

    entries = set(read_manifest(MANIFEST))
    for entry in entries:
        if not entry.endswith(".onnx"):
            continue
        for name in external_weights(ROOT / entry):
            assert (Path(entry).parent / name).as_posix() in entries, (entry, name)


def test_a_manifest_that_forgets_the_external_weights_fails(tmp_path, capsys):
    """The failure that motivated the check: a copy of the listed files that loads everywhere except the robot."""

    manifest = tmp_path / "bundle.txt"
    manifest.write_text("exports/actor.onnx\n", encoding="utf8")
    assert main(["--manifest", str(manifest)]) == 1
    out = capsys.readouterr().out
    assert "NOT DECLARED (external data of exports/actor.onnx)" in out
    assert "exports/actor_v47_warmfire_s5.onnx.data" in out

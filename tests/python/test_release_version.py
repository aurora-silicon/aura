# SPDX-License-Identifier: MIT
"""The label the release workflow builds a ref under, run from the workflow itself.

A tag names its release. v<VERSION> is the release and is labelled VERSION. In a maintenance
release v<VERSION>.<n>, Stage 1 keeps VERSION, because the distributions' Stage 2 updaters parse
the Stage 1 version as <x.y.z>b<N> with an optional -g<commit>: it is labelled VERSION-g<commit>,
as a source build of that commit is. Its Stage 2 is labelled VERSION.<n>, as the distributions
build it. Any other tag is refused. A branch build is dev-<commit>.
"""
from pathlib import Path
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
WORKFLOW = REPO / ".github/workflows/release.yml"
SHA = "3ff77894567239362a116e7fcbb214c55dccf5a4"


def select_step():
    text = WORKFLOW.read_text()
    start = text.index("- name: Select build version")
    end = text.index("- name:", start + 1)
    step = text[start:end]
    run = step[step.index("run: |") + len("run: |"):]
    lines = [line for line in run.splitlines() if line.strip()]
    indent = min(len(line) - len(line.lstrip()) for line in lines)
    return "\n".join(line[indent:] for line in run.splitlines() if line.strip()) + "\n"


def label(tmp_path, ref_type, ref_name, version="1.0.0b14", name="AURA_VERSION_TAG"):
    (tmp_path / "VERSION").write_text(version + "\n")
    env_file = tmp_path / "github_env"
    env_file.write_text("")
    result = subprocess.run(
        ["bash", "-e", "-c", select_step()], cwd=tmp_path, capture_output=True, text=True,
        env={"PATH": "/usr/bin:/bin", "REF_TYPE": ref_type, "REF_NAME": ref_name,
             "SOURCE_SHA": SHA, "GITHUB_ENV": str(env_file)})
    if result.returncode:
        return None
    found = re.findall(rf"^{name}=(.*)$", env_file.read_text(), re.M)
    assert len(found) == 1
    return found[0]


# The Stage 1 version pattern of the distributions' Stage 2 updaters (supports_trial() in
# fedora-aurora packages/update-m1n1/bootchain.py; alarm-aurora and nixos-aurora carry the same
# function). A tag build whose label it does not match fully would turn off their aura-try trials.
UPDATER_PATTERN = r"(?:aura[- v]?)?v?(\d+)\.(\d+)\.(\d+)(?:b(\d+))?(?:-(?:[0-9]+-)?g[0-9a-f]+)?(?:-dirty)?"


def test_tag_labels_parse_in_the_stage2_updaters(tmp_path):
    for name in ("v1.0.0b14", "v1.0.0b14.1", "v1.0.0b14.12"):
        assert re.fullmatch(UPDATER_PATTERN, label(tmp_path, "tag", name)), name


def test_release_tag_is_labelled_version(tmp_path):
    assert label(tmp_path, "tag", "v1.0.0b14") == "1.0.0b14"


def stage2_label(tmp_path, ref_type, ref_name, version="1.0.0b14"):
    return label(tmp_path, ref_type, ref_name, version, name="AURA_STAGE2_VERSION_TAG")


def test_maintenance_tag_keeps_the_parsed_label(tmp_path):
    assert label(tmp_path, "tag", "v1.0.0b14.1") == "1.0.0b14-g3ff77894"
    assert label(tmp_path, "tag", "v1.0.0b14.12") == "1.0.0b14-g3ff77894"


# aura_release() in the distributions' update-aura/update-m1n1 bootchain.py orders Stage 2
# versions: 1.0.0b13 < 1.0.0b13-<n>-g... < 1.0.0b13.1. They build a maintenance release's Stage 2
# as VERSION.<n>; a release image labelled VERSION-g<commit> would sort below it and be held
# as a downgrade.
STAGE2_PATTERN = r"(\d+)\.(\d+)\.(\d+)b(\d+)(?:\.(\d+))?"


def test_maintenance_tag_labels_stage2_with_its_point_release(tmp_path):
    assert stage2_label(tmp_path, "tag", "v1.0.0b14.1") == "1.0.0b14.1"
    assert stage2_label(tmp_path, "tag", "v1.0.0b14.12") == "1.0.0b14.12"
    for name in ("v1.0.0b14.1", "v1.0.0b14.12"):
        assert re.fullmatch(STAGE2_PATTERN, stage2_label(tmp_path, "tag", name)), name


def test_release_and_branch_builds_label_both_stages_alike(tmp_path):
    assert stage2_label(tmp_path, "tag", "v1.0.0b14") == "1.0.0b14"
    assert stage2_label(tmp_path, "branch", "main") == "dev-3ff778945672"
    assert stage2_label(tmp_path, "tag", "v1.0.0b14.x") is None


def test_each_stage_is_built_and_packaged_under_its_own_label():
    text = WORKFLOW.read_text()
    start = text.index("- name: Build and package both stages")
    step = text[start:text.index("- uses:", start)]
    assert 'if [ "$stage" = stage2 ]; then esp=1 label=$AURA_STAGE2_VERSION_TAG; fi' in step
    assert 'AURA_VERSION_TAG="$label" make ' in step
    assert '--version "$label"' in step


def test_other_tags_are_refused(tmp_path):
    for name in ("v1.0.0b15", "1.0.0b14", "v1.0.0b14.", "v1.0.0b14.x", "v1.0.0b14.1.2",
                 "v1.0.0b14-1", "aura-v1.0.0b14", "v1.0.0b1"):
        assert label(tmp_path, "tag", name) is None, name


def test_branch_build_is_a_dev_label(tmp_path):
    assert label(tmp_path, "branch", "main") == "dev-3ff778945672"


def test_only_v_tags_trigger_and_a_tag_can_be_rebuilt():
    text = WORKFLOW.read_text()
    assert "aura-v" not in text
    # A manual run can rebuild an existing tag's sources under that tag's label.
    assert re.search(r"workflow_dispatch:\s*\n\s*inputs:\s*\n\s*tag:", text)


def _run_version_sh(repo, env=None):
    merged = {"PATH": "/usr/bin:/bin:/opt/homebrew/bin"}
    if env:
        merged.update(env)
    result = subprocess.run(
        ["sh", str(repo / "version.sh")], cwd=repo, capture_output=True, text=True, check=True,
        env=merged)
    match = re.fullmatch(r'#define BUILD_TAG "([^"]+)"\n', result.stdout)
    assert match, result.stdout
    return match.group(1)


def test_version_sh_includes_commit_count_after_release_tag(tmp_path):
    """Post-tag git builds carry <VERSION>-<count>-g<commit> so Stage 2 downgrade checks can order them."""
    repo = tmp_path / "aura"
    repo.mkdir()
    (repo / "version.sh").write_text((REPO / "version.sh").read_text())
    (repo / "VERSION").write_text("1.0.0b18\n")
    git_env = {
        "PATH": "/usr/bin:/bin:/opt/homebrew/bin",
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.invalid",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.invalid",
    }

    def git(*args):
        subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True, env=git_env)

    git("init", "-q")
    git("add", "VERSION", "version.sh")
    git("commit", "-q", "-m", "release")
    git("tag", "-a", "v1.0.0b18", "-m", "v1.0.0b18")
    assert _run_version_sh(repo) == "1.0.0b18"

    for i in (1, 2):
        (repo / "note.txt").write_text(f"commit {i}\n")
        git("add", "note.txt")
        git("commit", "-q", "-m", f"change {i}")
    sha = subprocess.check_output(["git", "rev-parse", "--short=8", "HEAD"], cwd=repo, text=True).strip()
    tag = _run_version_sh(repo)
    assert tag == f"1.0.0b18-2-g{sha}"
    assert re.fullmatch(UPDATER_PATTERN, tag)

    (repo / "note.txt").write_text("dirty\n")
    dirty_tag = _run_version_sh(repo)
    assert dirty_tag == f"1.0.0b18-2-g{sha}-dirty"
    assert re.fullmatch(UPDATER_PATTERN, dirty_tag)

    # Without an ancestor v<VERSION> tag (e.g. VERSION bumped before tagging), omit the count.
    (repo / "VERSION").write_text("1.0.0b19\n")
    git("add", "VERSION", "note.txt")
    git("commit", "-q", "-m", "bump version")
    sha2 = subprocess.check_output(["git", "rev-parse", "--short=8", "HEAD"], cwd=repo, text=True).strip()
    untagged = _run_version_sh(repo)
    assert untagged == f"1.0.0b19-g{sha2}"
    assert re.fullmatch(UPDATER_PATTERN, untagged)

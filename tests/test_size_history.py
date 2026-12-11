"""Regression tests for checkout restoration in size_history.py.

AP_FLAKE8_CLEAN
"""

import subprocess

from pathlib import Path

import pytest


@pytest.mark.parametrize("detached", [False, True])
@pytest.mark.parametrize("failure", [FileNotFoundError, KeyboardInterrupt])
def test_restores_checkout_when_build_is_interrupted(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
    detached: bool, failure: type[BaseException],
) -> None:
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "Tools" / "scripts"))
    from size_history import SizeHistory

    def git(*args: str) -> str:
        return subprocess.check_output(["git", *args], cwd=tmp_path, text=True).strip()

    git("init", "-b", "original")
    for subject in ("Old", "Current"):
        git("-c", "user.name=Test", "-c", "user.email=test@example.invalid",
            "-c", "commit.gpgsign=false", "commit", "--allow-empty", "-m", subject)
    original_head = git("rev-parse", "HEAD")
    old_head = git("rev-parse", "HEAD^")
    git("branch", "history", old_head)
    if detached:
        git("checkout", "--detach", original_head)

    history = SizeHistory(branch="history", num_commits=1, board="MatekF405-Wing",
                          vehicle="plane", jobs=None, save_html_to=None)

    def run_git(args: list[str], show_output: bool = True) -> str:
        return git(*args)

    def interrupt_build(commit_hash: str) -> None:
        git("checkout", "--detach", commit_hash)
        assert git("rev-parse", "HEAD") == old_head
        raise failure("interrupted build")

    monkeypatch.setattr(history, "run_git", run_git)
    monkeypatch.setattr(history, "build_commit", interrupt_build)
    with pytest.raises(failure, match="interrupted build"):
        history.run()

    assert git("branch", "--show-current") == ("" if detached else "original")
    assert git("rev-parse", "HEAD") == original_head

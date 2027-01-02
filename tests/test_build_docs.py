"""Tests for scripts/build_docs.py, the strict docs build."""

import importlib.util
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "build_docs.py"
spec = importlib.util.spec_from_file_location("build_docs", SCRIPT)
build_docs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(build_docs)

CONFIG = """
docs_dir: docs
markdown_extensions:
  - pymdownx.superfences:
      custom_fences:
        - format: !!python/name:pymdownx.superfences.fence_code_format
nav:
  - Home: index.md
  - Guides:
      - guides/index.md
      - Scan: guides/scan.md
  - Source: https://github.com/ericbarefoot/laguna
"""


@pytest.fixture
def site(tmp_path):
    """A docs tree whose pages and nav agree."""
    (tmp_path / "mkdocs.yml").write_text(CONFIG)
    (tmp_path / "docs" / "guides").mkdir(parents=True)
    for page in ("index.md", "guides/index.md", "guides/scan.md"):
        (tmp_path / "docs" / page).write_text("# Page\n")
    return tmp_path


def test_matching_nav_has_no_problems(site):
    assert build_docs.nav_problems(site) == []


def test_page_missing_from_nav(site):
    (site / "docs" / "guides" / "orphan.md").write_text("# Orphan\n")
    assert build_docs.nav_problems(site) == ["guides/orphan.md: not in the nav in mkdocs.yml"]


def test_nav_entry_without_a_file(site):
    (site / "docs" / "guides" / "scan.md").unlink()
    assert build_docs.nav_problems(site) == [
        "guides/scan.md: in the nav in mkdocs.yml, but the file does not exist"
    ]


def test_docstring_problems_picks_only_griffe_lines():
    output = "Build started\ngriffe: src/a.py:1: Parameter 'x' does not appear\nNo issues found\n"
    assert build_docs.docstring_problems(output) == [
        "griffe: src/a.py:1: Parameter 'x' does not appear"
    ]


@pytest.mark.parametrize(
    ("returncode", "output", "expected"),
    [
        (0, "No issues found\n", 0),
        (1, "1 issue found\n", 1),
        (0, "griffe: src/a.py:1: bad docstring\n", 1),
    ],
)
def test_main_exit_code(site, monkeypatch, returncode, output, expected):
    monkeypatch.setattr(build_docs, "build", lambda root: (returncode, output))
    assert build_docs.main(site) == expected


def test_main_fails_on_a_nav_problem(site, monkeypatch):
    (site / "docs" / "orphan.md").write_text("# Orphan\n")
    monkeypatch.setattr(build_docs, "build", lambda root: (0, ""))
    assert build_docs.main(site) == 1

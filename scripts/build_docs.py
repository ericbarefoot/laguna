#!/usr/bin/env python3
"""Build the docs site with Zensical and fail on anything that needs fixing.

`zensical build --strict` fails on broken links, anchors, images and API
cross-references. As of Zensical 0.1.9 it passes three faults that this script
also treats as failures:

- a page under `docs/` that is missing from `nav:` in `mkdocs.yml`
- a `nav:` entry that points to a file that does not exist
- a docstring problem reported by griffe, which Zensical prints but ignores

Zensical tracks nav validation at https://github.com/zensical/zensical/issues/833.

Usage:
    python scripts/build_docs.py
"""

import re
import subprocess
import sys
from collections.abc import Iterator
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent

EXTERNAL_RE = re.compile(r"^([a-z][a-z0-9+.-]*:|//|#)", re.IGNORECASE)


class _ConfigLoader(yaml.SafeLoader):
    """Safe YAML loader that ignores the `!!python/name:` tags in `mkdocs.yml`."""


_ConfigLoader.add_multi_constructor(
    "tag:yaml.org,2002:python/", lambda loader, suffix, node: suffix
)


def nav_targets(nav: list | dict | str | None) -> Iterator[str]:
    """Yield every link target in a `nav:` tree, in order.

    Args:
        nav: The `nav:` value, or any part of it.
    """
    if isinstance(nav, str):
        yield nav
    elif isinstance(nav, dict):
        for value in nav.values():
            yield from nav_targets(value)
    elif nav:
        for item in nav:
            yield from nav_targets(item)


def nav_problems(root: Path) -> list[str]:
    """Compare `nav:` in `mkdocs.yml` with the pages on disk.

    Args:
        root: Directory that holds `mkdocs.yml`.

    Returns:
        One message per problem, empty when the nav and the pages agree.
    """
    config = yaml.load((root / "mkdocs.yml").read_text(encoding="utf-8"), _ConfigLoader)
    docs = root / config.get("docs_dir", "docs")
    pages = {path.relative_to(docs).as_posix() for path in docs.rglob("*.md")}
    targets = {t for t in nav_targets(config.get("nav")) if not EXTERNAL_RE.match(t)}
    missing_files = sorted(t for t in targets if not (docs / t).is_file())
    return [f"{page}: not in the nav in mkdocs.yml" for page in sorted(pages - targets)] + [
        f"{target}: in the nav in mkdocs.yml, but the file does not exist"
        for target in missing_files
    ]


def docstring_problems(output: str) -> list[str]:
    """Pick the griffe docstring warnings out of the output of a Zensical build.

    Args:
        output: Everything the build printed.
    """
    return [line.strip() for line in output.splitlines() if line.startswith("griffe: ")]


def build(root: Path) -> tuple[int, str]:
    """Run a strict Zensical build, echoing its output.

    Args:
        root: Directory that holds `mkdocs.yml`.

    Returns:
        The exit code and everything the build printed.
    """
    # Without --clean, a cached page is not rebuilt and its griffe warnings are lost.
    result = subprocess.run(
        [sys.executable, "-m", "zensical", "build", "--clean", "--strict"],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    print(result.stdout, end="")
    return result.returncode, result.stdout


def main(root: Path = REPO_ROOT) -> int:
    """Build the site and report every problem.

    Args:
        root: Directory that holds `mkdocs.yml`.

    Returns:
        0 if the build passed with no problems, 1 otherwise.
    """
    returncode, output = build(root)
    problems = nav_problems(root) + docstring_problems(output)
    if problems:
        print(f"\n{len(problems)} problem(s) that Zensical does not fail on:", file=sys.stderr)
        for problem in problems:
            print(f"  {problem}", file=sys.stderr)
    return 1 if returncode or problems else 0


if __name__ == "__main__":
    sys.exit(main())

.PHONY: docs-serve docs-build docs-install

docs-install:
	pip install -e ".[docs]"

docs-serve:
	zensical serve

docs-build:
	python scripts/build_docs.py

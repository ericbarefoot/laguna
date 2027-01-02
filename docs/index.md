# laguna

Control software for flume experiments. `FlumeLab` runs the gantry, weir,
gauge, pump and valves, cameras, rangefinders and laser scanner on one clock, one
scheduler and one event log.

!!! warning "Before anything moves"
    Read the [manual](manual/index.md) before you command motion on the real rig.

| Section | Use it to |
|---|---|
| [Getting started](getting-started/index.md) | Install laguna, rehearse an experiment without hardware, and run a first one. |
| [Tutorials](tutorials/index.md) | Learn laguna by working through complete examples in order. |
| [Guides](guides/index.md) | Short, task-focused instructions for one job at a time. |
| [Manual](manual/index.md) | Operate the apparatus: safety first, then each subsystem. |
| [Cheatsheets](cheatsheets/index.md) | One-page lookups to keep open at the rig. |
| [API reference](reference/index.md) | Look up a class, method or parameter. |
| [Changelog](CHANGELOG.md) | See what changed between versions. |

!!! note "These docs are being rewritten"
    Sections marked as placeholders have no content yet. The previous docs are on the
    [`archive/docs-pre-rework`](https://github.com/ericbarefoot/laguna/tree/archive/docs-pre-rework/docs) branch.
    They are kept for reference and are not maintained.

## Work on this site

```bash
make docs-install   # install Zensical and mkdocstrings
make docs-serve     # live preview at http://127.0.0.1:8000
make docs-build     # strict build into site/
```

Every page needs a line in the `nav:` section of `mkdocs.yml`. The strict build fails on
a page that has none. [Zensical](https://zensical.org) builds the site and reads `mkdocs.yml`.

# Installation

## What you need

- **Python 3.14 or newer.** Check with `python3.14 --version`. An older Python is refused at install time.
- **Git**, to fetch the code.

No hardware, drivers or vendor software are needed to rehearse.

## Install

```bash
git clone https://github.com/ericbarefoot/laguna.git
cd laguna
python3.14 -m venv .venv
source .venv/bin/activate
pip install -e ".[viz]"
```

`-e` keeps the installed package linked to your clone, so `git pull` updates it.

If you use conda, `conda env create -f environment.yml` and then `conda activate flumelab` does the same job with more extras. That route has not been tested for this page.

## Check it

```bash
python -c "from laguna import FlumeLab; FlumeLab(simulate=True); print('Laguna is ready')"
```

You should see a few log lines, a `SIMULATION MODE` warning, and `Laguna is ready`. It also leaves an `experiment_events_simulated.csv` file and a `runs/` folder wherever you ran it. Both are safe to delete.

## Optional extras

Put the names you want in the brackets, for example `pip install -e ".[viz,scanner]"`.

| Extra | Add it when you want to |
|---|---|
| `viz` | Plot scans and survey plans |
| `scanner` | Save scans as LAS or LAZ point clouds. The `npz` format works without it |
| `dslr` | Control Canon DSLRs. Linux only |
| `postprocess` | Turn saved scans into elevation models. Linux and macOS only, and it also needs LAStools |
| `storage` | Copy data to Amazon S3 |
| `dev` | Run the tests |
| `docs` | Build this documentation |

On a real rig, the Gocator also needs the vendor's SDK, which `scripts/build_gosdk.sh` builds. Rehearsal does not.

Next: [Quick start](quickstart.md).

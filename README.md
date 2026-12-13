# LDraw3Snap

A shim on top of [`ldraw3` (pyldraw3)][pyldraw3] that allows programmatic model
building using an intuitive snap together paradigm.

[pyldraw3]: https://hbmartin.github.io/pyldraw3/

## Install

1. Clone this repo
1. Clone the [LDCad shadow library][shadow] somewhere 


**NOTES:** 

1. I've hard coded paths in `core.py` that need to be adjusted to the local
   install. 
1. I _think_ you don't need to generate the ldraw library (`ldraw generate
   --yes`) because we use the shadow library for data related stuff.


[shadow]: https://github.com/RolandMelkert/LDCadShadowLibrary


## Generate the piece metadata


Download the LDraw parts library via `pyldraw3`

```bash
uv run ldraw download --yes
```

Generate the base ldraw-stubs/ package using pyldraw3's stub generator:

```bash
uv run ldraw stubs --out ldraw-stubs
```


Create the top-level `__init__.pyi` required by uv_build so it recognizes
ldraw-stubs as a PEP 561 stub package:

```bash
touch ldraw-stubs/__init__.pyi
```

Add hole/pin info as annotations to the docstrings so Neovim K hover shows axle,
hole, coordinates, and +Z vectors):

```bash
uv run scripts/add_port_annotations_to_stubs.py
```

Indicate that there is typing information
```bash
touch ldraw-stubs/py.typed
```

## Play with example

```bash
uvx watchfiles "uv run example.py" --filter python .
```

Open the `*.mpd` file in [LDView] and then edit `example.py` to see changes in
real-time.

[LDView]: https://tcobbs.github.io/ldview/


## Use from another project

Create another project with a `pyproject.toml` file like:

```
[project]

...

dependencies = [
    "ldraw3snap",
]


[tool.uv.sources]
ldraw3snap = { path = "/home/kghose/code/ldraw3snap", editable = true }

[tool.basedpyright]
venvPath = "."
venv = ".venv"
reportMissingModuleSource = "none"
```



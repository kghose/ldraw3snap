# LDraw3Snap

Build LEGO models in Python using an intuitive snap-together paradigm.

I wrote this to build LEGO Technic MOCs. I love the command line/text mode
aesthetic and often prefer it to a GUI interface.


## Design/Credits

This uses the excellent [pyldraw3 library][pyldraw3] for most of the heavy
lifting and [LDCad's shadow library][shadow] for determining the snap points
where pieces go together.

[pyldraw3]: https://hbmartin.github.io/pyldraw3/
[shadow]: https://github.com/RolandMelkert/LDCadShadowLibrary

## Install

Clone this repo with recursive enabled so that the [LDCad shadow
library][shadow] is also pulled in as a submodule.

```bash
git clone --recurse-submodules ...
```

### Generate the piece metadata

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


Setup a trigger to rebuild when the model files change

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


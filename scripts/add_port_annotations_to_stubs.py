import importlib
import re
from pathlib import Path

from ldraw3snap.core import SHADOW_LIB_PATH, _part_filename, format_port_table
from ldraw3snap.snap_parser import SnapLibrary

STUBS_ROOT = Path(__file__).resolve().parent.parent / "ldraw-stubs"
snap_lib = SnapLibrary.from_ldraw_session(Path(SHADOW_LIB_PATH).expanduser())

# Matches lines like: TechnicAxle10 = '3737' or _TechnicAxle16 = '69732' or TechnicAxle10: Part = '3737'
PART_VAR_RE = re.compile(
    r"^([A-Za-z_][A-Za-z0-9_]*)(?:\s*:\s*[^=]+)?\s*=\s*['\"]([^'\"]+)['\"]\s*$"
)


def add_port_annotations_to_pyi_file(pyi_path: Path) -> int:
    rel = pyi_path.relative_to(STUBS_ROOT).with_suffix("")
    mod_name = "ldraw." + ".".join(rel.parts)
    try:
        runtime_mod = importlib.import_module(mod_name)
    except Exception as exc:
        print(f"Skipping {mod_name}: {exc}")
        return 0

    lines = pyi_path.read_text().splitlines()
    out_lines: list[str] = []
    i = 0
    classes_updated = 0

    while i < len(lines):
        line = lines[i]
        match = PART_VAR_RE.match(line)
        if not match:
            out_lines.append(line)
            i += 1
            continue

        _, part_id = match.groups()
        dat_name = part_id if part_id.endswith(".dat") else f"{part_id}.dat"
        out_lines.append(line)

        # Skip existing attribute docstring if script is re-run
        if i + 1 < len(lines) and lines[i + 1].startswith('"""'):
            i += 2
            while i < len(lines) and '"""' not in lines[i]:
                i += 1
            i += 1
        else:
            i += 1

        try:
            snaps = snap_lib.get_snaps(dat_name)
            port_table = format_port_table(snaps)
            out_lines.append('"""')
            out_lines.append(f"LDraw: {dat_name}")
            out_lines.append(port_table)
            out_lines.append('"""')
            classes_updated += 1
        except Exception:
            pass

    pyi_path.write_text("\n".join(out_lines) + "\n")
    return classes_updated

def main():
    parts_dir = STUBS_ROOT / "library" / "parts"
    classes_updated = 0
    for pyi_file in sorted(parts_dir.rglob("*.pyi")):
        if pyi_file.name == "__init__.pyi":
            continue
        classes_updated += add_port_annotations_to_pyi_file(pyi_file)
    print(f"Annotated {classes_updated} classes in ldraw-stubs with LDCad port info.")

if __name__ == "__main__":
    main()


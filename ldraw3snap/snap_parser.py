import re
from dataclasses import dataclass
from enum import Enum, auto
from pathlib import Path

import numpy as np

ATTR_RE = re.compile(r"\[(\w+)=([^\]]+)\]")


class _Sentinel(Enum):
    UNSET = auto()


_UNSET = _Sentinel.UNSET


def _default_ldraw_dir() -> Path | None:
    """Resolve the configured LDraw library directory without loading the catalog."""
    from ldraw import LDrawSession

    path = Path(LDrawSession().paths.ldraw_path)
    return path if path.is_dir() else None


@dataclass(frozen=True)
class SnapPoint:
    kind: str  # "hole", "axle_hole", "pin", "axle", "stud", "anti_stud", "clip"
    gender: str  # "M" or "F"
    local_transform: np.ndarray



class SnapLibrary:
    def __init__(
        self,
        shadow_dir: Path,
        ldraw_dir: Path | None | _Sentinel = _UNSET,
    ):
        self.shadow_dir: Path = Path(shadow_dir)
        if ldraw_dir is _UNSET:
            self.ldraw_dir: Path | None = _default_ldraw_dir()
        else:
            self.ldraw_dir = Path(ldraw_dir) if ldraw_dir is not None else None
        self._cache: dict[str, list[SnapPoint]] = {}

    @classmethod
    def from_ldraw_session(cls, shadow_dir: Path) -> SnapLibrary:
        """Create a SnapLibrary backed by an LDrawSession (slow; for stub generation)."""
        from ldraw import LDrawSession

        ldraw_dir = Path(LDrawSession().load().library_root)
        return cls(shadow_dir=shadow_dir, ldraw_dir=ldraw_dir)

    def _find_file(self, rel: str, root: Path | None = None) -> Path | None:
        base = root or self.shadow_dir
        rel = rel.replace("\\", "/").lower()
        for sub in ("parts", "p", "parts/s", "p/48", ""):
            candidate = base / sub / rel
            if candidate.is_file():
                return candidate
        return None

    def _parse_attrs(self, line: str) -> dict[str, str]:
        return {k.lower(): v.strip() for k, v in ATTR_RE.findall(line)}

    def _make_mat(self, pos_str: str | None, ori_str: str | None) -> np.ndarray:
        T = np.eye(4)
        if pos_str:
            T[:3, 3] = [float(v) for v in pos_str.split()]
        if ori_str:
            vals = [float(v) for v in ori_str.split()]
            T[:3, :3] = np.array(vals).reshape(3, 3)
        return T

    def _expand_grid(self, base: np.ndarray, grid_str: str | None) -> list[np.ndarray]:
        if not grid_str:
            return [base]
        tokens = grid_str.split()
        # Parse "C x C z stepX stepZ" or "x z stepX stepZ"
        axes = []
        idx = 0
        for _ in range(2):
            centered = False
            if tokens[idx].upper() == "C":
                centered = True
                idx += 1
            count = int(tokens[idx])
            idx += 1
            axes.append((centered, count))
        step_x, step_z = float(tokens[idx]), float(tokens[idx + 1])

        xs = [
            (i - (axes[0][1] - 1) / 2.0 if axes[0][0] else float(i)) * step_x
            for i in range(axes[0][1])
        ]
        zs = [
            (j - (axes[1][1] - 1) / 2.0 if axes[1][0] else float(j)) * step_z
            for j in range(axes[1][1])
        ]

        transforms = []
        for x in xs:
            for z in zs:
                offset = np.eye(4)
                offset[:3, 3] = [x, 0.0, z]
                transforms.append(base @ offset)
        return transforms

    def _classify_cyl(self, gender: str, secs: str) -> str:
        is_axle = "A" in secs.upper().split()
        if gender == "F":
            return "axle_hole" if is_axle else "hole"
        return "axle" if is_axle else "pin"

    def get_snaps(self, part_filename: str) -> list[SnapPoint]:
        key = part_filename.replace("\\", "/").lower()
        if key in self._cache:
            return self._cache[key]

        snaps: list[SnapPoint] = []
        self._cache[key] = snaps

        # Rotate -90 deg around X so LDCad's +Y cylinder axis aligns with our Port's +Z axis
        y_to_z = np.array(
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, -1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

        # 1. Read direct LDCad shadow snap annotations if present for this file
        shadow_file = self._find_file(key, self.shadow_dir)
        has_snap_clear = False
        if shadow_file:
            for raw in shadow_file.read_text(errors="ignore").splitlines():
                line = raw.strip()
                if not line.startswith("0 !LDCAD SNAP_"):
                    continue
                attrs = self._parse_attrs(line)

                if line.startswith("0 !LDCAD SNAP_CLEAR"):
                    snaps.clear()
                    has_snap_clear = True

                elif line.startswith("0 !LDCAD SNAP_INCL") and "ref" in attrs:
                    base = self._make_mat(attrs.get("pos"), attrs.get("ori"))
                    for T in self._expand_grid(base, attrs.get("grid")):
                        for child in self.get_snaps(attrs["ref"]):
                            snaps.append(
                                SnapPoint(
                                    kind=child.kind,
                                    gender=child.gender,
                                    local_transform=T @ child.local_transform,
                                )
                            )

                elif line.startswith("0 !LDCAD SNAP_CYL"):
                    gender = attrs.get("gender", "M").upper()
                    secs = attrs.get("secs", "")
                    kind = self._classify_cyl(gender, secs)
                    base = self._make_mat(attrs.get("pos"), attrs.get("ori"))
                    for T in self._expand_grid(base, attrs.get("grid")):
                        snaps.append(
                            SnapPoint(
                                kind=kind,
                                gender=gender,
                                local_transform=T @ y_to_z,
                            )
                        )

        # 2. Inherit snaps from official LDraw sub-parts (e.g., 2853c.dat -> s\2853s01.dat)
        # unless the shadow file explicitly cleared inherited snaps with SNAP_CLEAR
        if self.ldraw_dir and not has_snap_clear:
            ldraw_file = self._find_file(key, self.ldraw_dir)
            if ldraw_file:
                for raw in ldraw_file.read_text(errors="ignore").splitlines():
                    parts = raw.strip().split()
                    if len(parts) >= 15 and parts[0] == "1":
                        x, y, z = map(float, parts[2:5])
                        r = list(map(float, parts[5:14]))
                        sub_name = " ".join(parts[14:])
                        T = np.eye(4)
                        T[:3, :3] = np.array(r).reshape(3, 3)
                        T[:3, 3] = [x, y, z]
                        for child in self.get_snaps(sub_name):
                            snaps.append(
                                SnapPoint(
                                    kind=child.kind,
                                    gender=child.gender,
                                    local_transform=T @ child.local_transform,
                                )
                            )

        self._cache[key] = snaps
        return snaps

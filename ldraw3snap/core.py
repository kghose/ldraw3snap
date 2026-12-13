"""."""


from __future__ import annotations

import math
import os
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable

import numpy as np
from ldraw import Matrix, Model, Piece, Vector
from ldraw.colour import Colour

from .snap_parser import SnapLibrary, SnapPoint

STUDS = 20.0
ColorType = Colour | int

# Hardcoded path because I'm the only user ...
SHADOW_LIB_PATH = "~/code/LDCadShadowLibrary"


@dataclass(frozen=True)
class V3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __add__(self, other: V3) -> V3:
        return V3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: V3) -> V3:
        return V3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar: float) -> V3:
        return V3(self.x * scalar, self.y * scalar, self.z * scalar)

    def to_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


ZERO = V3()


def rot_matrix(rot: V3 = ZERO) -> np.ndarray:
    ax, ay, az = map(math.radians, rot.to_tuple())
    Rx = np.array(
        [[1, 0, 0], [0, math.cos(ax), -math.sin(ax)], [0, math.sin(ax), math.cos(ax)]]
    )
    Ry = np.array(
        [[math.cos(ay), 0, math.sin(ay)], [0, 1, 0], [-math.sin(ay), 0, math.cos(ay)]]
    )
    Rz = np.array(
        [[math.cos(az), -math.sin(az), 0], [math.sin(az), math.cos(az), 0], [0, 0, 1]]
    )
    return Rz @ Ry @ Rx


def make_transform(pos: V3 = ZERO, rot: V3 = ZERO) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rot_matrix(rot)
    T[:3, 3] = pos.to_tuple()
    return T


@dataclass
class Port:
    """A 3D connection frame where +Z is the insertion/forward axis and +Y is down."""

    transform: np.ndarray

    def offset(self, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO) -> Port:
        total = studs * STUDS + ldu
        return Port(self.transform @ make_transform(total, rot))

    def flip(self) -> Port:
        return self.offset(rot=V3(0, 180, 0))


def _fmt_vec(vec: np.ndarray, decimals: int = 2) -> str:
    rounded = np.round(vec, decimals)
    # Convert -0.0 to 0.0 and format as clean Python floats
    clean = [0.0 if v == 0 else float(v) for v in rounded]
    return f"({', '.join(f'{v:g}' for v in clean)})"

def format_port_table(snaps: list[SnapPoint], world: np.ndarray | None = None) -> str:
    """Formats sorted snap ports into a human-readable table for .describe() and .pyi stubs."""
    base = world if world is not None else np.eye(4)
    by_kind: dict[str, list[Port]] = {}
    for s in snaps:
        by_kind.setdefault(s.kind, []).append(Port(base @ s.local_transform))

    lines: list[str] = []
    for kind, port_list in sorted(by_kind.items()):
        port_list.sort(key=lambda p: tuple(np.round(p.transform[:3, 3], 2)))
        for idx, p in enumerate(port_list):
            pos = p.transform[:3, 3]
            z_dir = p.transform[:3, 2]
            lines.append(
                f"- `{kind}[{idx}]`: studs=`{_fmt_vec(pos / STUDS)}` "
                f"ldu=`{_fmt_vec(pos, 1)}` +Z=`{_fmt_vec(z_dir)}`"
            )
    return "\n".join(lines) if lines else "No LDCad snaps found"



@dataclass
class PlacedPart:
    """A placed LDraw part together with its world transform and parsed LDCad snap ports."""

    world: Port
    snaps: list[SnapPoint]

    def ports(self, kind: str | None = None) -> list[Port]:
        items = [s for s in self.snaps if kind is None or s.kind == kind]
        world_ports = [Port(self.world.transform @ s.local_transform) for s in items]
        world_ports.sort(key=lambda p: tuple(np.round(p.transform[:3, 3], 2)))
        return world_ports

    @property
    def holes(self) -> list[Port]:
        """All pin and axle holes on the part, sorted spatially."""
        return self.ports("hole") + self.ports("axle_hole")

    @property
    def axle_holes(self) -> list[Port]:
        return self.ports("axle_hole")

    @property
    def axles(self) -> list[Port]:
        return self.ports("axle")

    @property
    def pins(self) -> list[Port]:
        return self.ports("pin")

    def describe(self) -> str:
        return format_port_table(self.snaps, self.world.transform)


@dataclass(frozen=True)
class SnapSelector:
    """Deferred selector resolving a snap port on a PlacedPart, supporting chained offsets."""

    kind: str
    index: int = 0
    _use_holes_group: bool = False
    _ops: tuple[tuple[V3, V3, V3], ...] = ()

    def offset(
        self, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
    ) -> SnapSelector:
        return replace(self, _ops=(*self._ops, (studs, ldu, rot)))

    def flip(self) -> SnapSelector:
        return self.offset(rot=V3(0, 180, 0))

    def __call__(self, part: PlacedPart) -> Port:
        candidates = part.holes if self._use_holes_group else part.ports(self.kind)
        try:
            port = candidates[self.index]
        except IndexError as exc:
            label = "holes" if self._use_holes_group else self.kind
            raise IndexError(
                f"Port {label}[{self.index}] out of range; "
                f"part has {len(candidates)} '{label}' port(s)."
            ) from exc
        for studs, ldu, rot in self._ops:
            port = port.offset(studs=studs, ldu=ldu, rot=rot)
        return port


def _make_selector(
    kind: str,
    index: int = 0,
    *,
    use_holes_group: bool = False,
    studs: V3 = ZERO,
    ldu: V3 = ZERO,
    rot: V3 = ZERO,
) -> SnapSelector:
    ops = ((studs, ldu, rot),) if (studs != ZERO or ldu != ZERO or rot != ZERO) else ()
    return SnapSelector(
        kind=kind, index=index, _use_holes_group=use_holes_group, _ops=ops
    )


def Hole(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.holes[index]` (pin or axle holes) for `by=`."""
    return _make_selector(
        "hole", index, use_holes_group=True, studs=studs, ldu=ldu, rot=rot
    )


def AxleHole(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.axle_holes[index]` for `by=`."""
    return _make_selector("axle_hole", index, studs=studs, ldu=ldu, rot=rot)


def Axle(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.axles[index]` for `by=`."""
    return _make_selector("axle", index, studs=studs, ldu=ldu, rot=rot)


def Pin(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.pins[index]` for `by=`."""
    return _make_selector("pin", index, studs=studs, ldu=ldu, rot=rot)


def Stud(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.ports('stud')[index]` for `by=`."""
    return _make_selector("stud", index, studs=studs, ldu=ldu, rot=rot)


def AntiStud(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.ports('anti_stud')[index]` for `by=`."""
    return _make_selector("anti_stud", index, studs=studs, ldu=ldu, rot=rot)


def Clip(
    index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.ports('clip')[index]` for `by=`."""
    return _make_selector("clip", index, studs=studs, ldu=ldu, rot=rot)


def Snap(
    kind: str, index: int = 0, *, studs: V3 = ZERO, ldu: V3 = ZERO, rot: V3 = ZERO
) -> SnapSelector:
    """Selects `part.ports(kind)[index]` for any LDCad snap kind."""
    return _make_selector(kind, index, studs=studs, ldu=ldu, rot=rot)


PartBy = SnapSelector | Callable[[PlacedPart], Port]
ModuleBy = str | Callable[["Module"], Port]


def _resolve_world_port(
    at: Port | None,
    local_port: Port | None,
    studs: V3 = ZERO,
    ldu: V3 = ZERO,
    rot: V3 = ZERO,
) -> Port:
    target = Port(at.transform if at else np.eye(4)).offset(
        studs=studs, ldu=ldu, rot=rot
    )
    if local_port is None:
        return target
    # Solve: world @ local_port = target  =>  world = target @ inv(local_port)
    return Port(target.transform @ np.linalg.inv(local_port.transform))


def _transform_to_ldraw(mat: np.ndarray) -> tuple[Vector, Matrix]:
    pos = Vector(*mat[:3, 3].tolist())
    rot = Matrix(mat[:3, :3].tolist())
    return pos, rot


def _format_ref_line(mat: np.ndarray, filename: str, color: int = 16) -> str:
    x, y, z = mat[:3, 3]
    r = mat[:3, :3].flatten()
    coords = f"{x:g} {y:g} {z:g}"
    rot_str = " ".join(f"{val:g}" for val in r)
    return f"1 {color} {coords} {rot_str} {filename}"


@dataclass
class PlacedModule:
    """An instance of a Module placed into a parent Build/Module with resolved world ports."""

    module: Module
    world: Port
    ports: dict[str, Port]

    def __getitem__(self, port_name: str) -> Port:
        return self.ports[port_name]


@dataclass
class _PieceRecord:
    """Internal representation of a placed piece before LDraw serialization."""

    part: object
    color: ColorType
    transform: np.ndarray

    def to_ldraw_piece(self, parent_transform: np.ndarray | None = None) -> Piece:
        mat = (
            parent_transform @ self.transform
            if parent_transform is not None
            else self.transform
        )
        pos, rot = _transform_to_ldraw(mat)
        return Piece.place(self.part, colour=self.color, position=pos, matrix=rot)


@dataclass
class _SubmoduleRecord:
    """Internal representation of a mounted sub-module."""

    module: Module
    transform: np.ndarray


def _part_filename(part) -> str:
    """Extracts the .dat filename from a pyldraw3 Part class or instance."""
    if isinstance(part, str):
        return part if part.endswith(".dat") else f"{part}.dat"

    for attr in ("name", "part_name", "filename"):
        val = getattr(part, attr, None)
        if isinstance(val, str):
            return val if val.endswith(".dat") else f"{val}.dat"
    raise ValueError(f"Cannot determine LDraw .dat filename for {part!r}")


@dataclass
class Build:
    """Base assembly container supporting parts, sub-modules, and LDraw export."""

    name: str
    snap_lib: SnapLibrary | None = None
    _items: list[_PieceRecord | _SubmoduleRecord | str] = field(default_factory=list)

    @classmethod
    def with_default_snaps(
        cls,
        name: str,
        shadow_dir: str | Path = SHADOW_LIB_PATH,
        ldraw_dir: str | Path | None = None,
    ) -> Build:
        shadow_root = Path(shadow_dir).expanduser()
        ldraw_root = Path(ldraw_dir).expanduser() if ldraw_dir is not None else None
        return cls(name=name, snap_lib=SnapLibrary(shadow_root, ldraw_dir=ldraw_root))

    def child_module(self, name: str) -> Module:
        """Creates a new Module sharing this Build's SnapLibrary."""
        return Module(name=name, snap_lib=self.snap_lib)

    def _resolve_part_placement(
        self,
        part,
        color: ColorType,
        at: Port | None,
        by: PartBy | None,
        studs: V3,
        ldu: V3,
        rot: V3,
        *,
        require_snaps: bool,
    ) -> tuple[Port, list[SnapPoint]]:
        snaps: list[SnapPoint] = []
        if require_snaps or by is not None:
            if self.snap_lib is None:
                raise RuntimeError(
                    "Build has no SnapLibrary configured; use Build.with_default_snaps()."
                )
            snaps = self.snap_lib.get_snaps(_part_filename(part))

        local_selected: Port | None = None
        if by is not None:
            if isinstance(by, str):
                raise TypeError(
                    "String port names are only supported for modules; "
                    "use Hole(i), Axle(i), Pin(i), etc. for parts."
                )
            local_selected = by(PlacedPart(world=Port(np.eye(4)), snaps=snaps))

        world_port = _resolve_world_port(at, local_selected, studs, ldu, rot)
        self._items.append(
            _PieceRecord(part=part, color=color, transform=world_port.transform)
        )
        return world_port, snaps

    def place(
        self,
        part,
        color: ColorType,
        at: Port | None = None,
        by: PartBy | None = None,
        studs: V3 = ZERO,
        ldu: V3 = ZERO,
        rot: V3 = ZERO,
    ) -> Port:
        """Places `part` and returns its world `Port` (resolving snaps only when `by` is given)."""
        world_port, _ = self._resolve_part_placement(
            part, color, at, by, studs, ldu, rot, require_snaps=False
        )
        return world_port

    def place_part(
        self,
        part,
        color: ColorType,
        at: Port | None = None,
        by: PartBy | None = None,
        studs: V3 = ZERO,
        ldu: V3 = ZERO,
        rot: V3 = ZERO,
    ) -> PlacedPart:
        """
        Places `part` and returns a `PlacedPart` with resolved LDCad snap ports.
        If `by` is provided (e.g., `by=Hole(0)` or `by=Axle(0).offset(...)`), solves the
        part's world transform so the chosen port lands on `at` (plus any `studs`/`ldu`/`rot`).
        """
        world_port, snaps = self._resolve_part_placement(
            part, color, at, by, studs, ldu, rot, require_snaps=True
        )
        return PlacedPart(world=world_port, snaps=snaps)

    def place_module(
        self,
        module: Module,
        at: Port | None = None,
        by: ModuleBy | None = None,
        studs: V3 = ZERO,
        ldu: V3 = ZERO,
        rot: V3 = ZERO,
    ) -> PlacedModule:
        """
        Mounts a `Module` into this Build/Module.
        If `by` is specified (e.g., `by="mount_left"`), aligns that exposed module port
        onto `at` (plus any `studs`/`ldu`/`rot`).
        """
        local_selected: Port | None = None
        if by is not None:
            if isinstance(by, str):
                if by not in module.ports:
                    raise KeyError(
                        f"Port '{by}' not found in module '{module.name}'. "
                        f"Available: {list(module.ports.keys())}"
                    )
                local_selected = module.ports[by]
            elif isinstance(by, SnapSelector):
                raise TypeError(
                    "Snap selectors like Axle(0)/Hole(0) apply to parts; "
                    "pass an exposed port name string for modules."
                )
            else:
                local_selected = by(module)

        world_port = _resolve_world_port(at, local_selected, studs, ldu, rot)

        self._items.append(
            _SubmoduleRecord(module=module, transform=world_port.transform)
        )

        resolved_ports = {
            name: Port(world_port.transform @ local_port.transform)
            for name, local_port in module.ports.items()
        }
        return PlacedModule(module=module, world=world_port, ports=resolved_ports)

    def add_meta(self, line: str):
        self._items.append(line)

    def _flatten_pieces(
        self, parent_transform: np.ndarray | None = None
    ) -> list[Piece]:
        pieces = [rec.to_ldraw_piece(parent_transform) for rec in self._records]
        for sub in self._submodules:
            sub_mat = (
                parent_transform @ sub.transform
                if parent_transform is not None
                else sub.transform
            )
            pieces.extend(sub.module._flatten_pieces(sub_mat))
        return pieces

    def _flatten_lines(self, parent_transform: np.ndarray | None = None) -> list[str]:
        lines: list[str] = []
        for item in self._items:
            if isinstance(item, _PieceRecord):
                lines.append(str(item.to_ldraw_piece(parent_transform)))
            elif isinstance(item, _SubmoduleRecord):
                sub_mat = (
                    parent_transform @ item.transform
                    if parent_transform is not None
                    else item.transform
                )
                lines.extend(item.module._flatten_lines(sub_mat))
            else:
                lines.append(item)
        return lines

    def save_ldr(self, path: str):
        """Exports a single flat .ldr file preserving exact meta-command ordering."""
        header = [f"0 {self.name}", f"0 Name: {Path(path).name}"]
        body = self._flatten_lines()
        tmp = Path(f"{path}.tmp")
        with open(tmp, "w") as f:
            f.write("\n".join(header + body) + "\n")
        os.replace(tmp, path)

    def save_mpd(self, path: str):
        """Exports a Multi-Part Document (.mpd) preserving modules and meta ordering."""
        visited: dict[str, Module] = {}

        def collect_modules(mod: Build):
            for item in mod._items:
                if isinstance(item, _SubmoduleRecord):
                    if item.module.name not in visited:
                        visited[item.module.name] = item.module
                        collect_modules(item.module)

        collect_modules(self)
        lines: list[str] = []

        def serialize_model(m: Build, filename: str):
            lines.append(f"0 FILE {filename}")
            lines.append(f"0 {m.name}")
            for item in m._items:
                if isinstance(item, _PieceRecord):
                    lines.append(str(item.to_ldraw_piece()))
                elif isinstance(item, _SubmoduleRecord):
                    sub_filename = f"{item.module.name}.ldr"
                    lines.append(
                        _format_ref_line(item.transform, sub_filename, color=16)
                    )
                else:
                    lines.append(item)
            lines.append("0 NOFILE")

        serialize_model(self, f"{self.name}.ldr")
        for mod_name, mod in visited.items():
            lines.append("")
            serialize_model(mod, f"{mod_name}.ldr")

        tmp = Path(f"{path}.tmp")
        with open(tmp, "w") as f:
            f.write("\n".join(lines) + "\n")
        os.replace(tmp, path)


@dataclass
class Module(Build):
    """A reusable sub-assembly with named external connection ports."""

    ports: dict[str, Port] = field(default_factory=dict)

    def expose(self, name: str, port: Port) -> Port:
        """Registers a Port on this module so parent assemblies can connect to it."""
        self.ports[name] = port
        return port

    def __getitem__(self, port_name: str) -> Port:
        return self.ports[port_name]

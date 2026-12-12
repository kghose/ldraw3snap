from ldraw.colour import Colour
from ldraw.library.parts import technic

from ldraw3snap.core import V3, Build, ColorType, Port


class Frame5x7:
    """Wraps a flat 5x7 frame (64179) and exposes hole Ports along its short (5-stud) side."""

    def __init__(self, build: Build, color: ColorType, at: Port):
        # Place frame lying flat (XZ plane); hole centerline is at Y = +10 LDU
        self.root = build.place(technic.TechnicBeam7X5WithOpenCenter5X3, color, at=at)

    def short_side_hole(self, index: int = 2) -> Port:
        """
        Returns a Port at one of the 5 holes along the short side (index 0..4, default 2 = center),
        pointing along the Z axis through the frame.
        """
        x_studs = index - 2  # -2, -1, 0, +1, +2 studs from center
        return self.root.offset(studs=V3(x_studs, 0, -3), ldu=V3(0, 10, 0))


class Axle:
    """Wraps a Technic axle of `length` studs, exposing `.start`, `.at(stud)`, and `.end`."""

    def __init__(self, build: Build, part_cls, length: int, color: ColorType, at: Port):
        self.length = length
        # Most LDraw axles are centered at origin along Z (or Y); shift by length/2 studs so `at` is the start tip
        self.start = build.place(
            part_cls, color, at=at, studs=V3(0, 0, length / 2), rot=V3(0, 90, 0)
        )

    def at(self, stud: float) -> Port:
        return self.start.offset(rot=V3(0, -90, 0)).offset(
            studs=V3(0, 0, stud - self.length / 2)
        )

    @property
    def end(self) -> Port:
        return self.at(self.length)


def u_joint(
    build: Build,
    attach_to: Port,
    rot: float = 0,
    bend: float = 0,
    color: ColorType = 71,
) -> Port:
    """
    Attaches a 3L U-joint at `attach_to`.
    Positive `bend` pitches the output downward (+Y in LDraw).
    """
    col_code = color.code if isinstance(color, Colour) else color
    build.add_meta(f"0 !LPUB PLI BEGIN SUB 61903.dat {col_code}")
    build.add_meta("0 !LPUB PART BEGIN IGN")

    pivot = attach_to.offset(rot=V3(0, 0, rot)).offset(studs=V3(0, 0, 1.5))
    
    # 1. Input yoke rotated along the axle axis (Z); pivot is 1 stud (20 LDU) forward
    build.place(
        technic.TechnicUniversalJoint3LEnd, 
        color, 
        at=pivot, rot=V3(0,180,0),
    )

    # 2. Center cross-pin at pivot
    build.place(technic.TechnicUniversalJoint3LCentre, 
                color, 
                at=pivot,
                rot=V3(bend, 0, 0))

    # 3. Output yoke bent downward (+bend around X axis) and flipped 180° around Y to face outward
    bent_axis = pivot.offset(rot=V3(bend, 0, 0))
    build.place(
        technic.TechnicUniversalJoint3LEnd,
        color,
        at=bent_axis,
        rot=V3(0, 0, 90),
    )

    build.add_meta("0 !LPUB PART END")
    build.add_meta("0 !LPUB PLI END")

    # Return the output socket port (facing outward along the bent axis)
    return bent_axis.offset(studs=V3(0, 0, 1.5))

import ldraw.library.colours as col
import ldraw.library.parts.technic as technic
import ldraw3snap.technic_lib as lib
from ldraw3snap.core import V3, Axle, AxleHole, Hole, Pin, Build, Port, make_transform

MODEL_NAME = "differential"


def make_differential(parent: Build):
    m = parent.child_module("differential")
    frame = m.place_part(
        technic.TechnicBeam7X5WithOpenCenter5X3,
        col.Light_Bluish_Grey,
    )
    ax_l = m.place_part(
        technic.TechnicAxle3,
        color=col.Black,
        at=frame.hole(2, 0, 0),
        by=Axle(),
    )
    ax_r = m.place_part(
        technic.TechnicAxle3,
        color=col.Black,
        at=frame.hole(-2, 0, 0),
        by=Axle(),
    )
    ax_dr = m.place_part(
        technic.TechnicAxle3,
        color=col.Black,
        at=frame.hole(0, 0, -3).offset(studs=V3(0, 0, 0)),
        by=Axle(),
    )
    diff = m.place_part(
        technic.TechnicDifferentialWithOneGear28ToothBevel,
        color=col.Dark_Grey,
        at=ax_l.axle().offset(studs=V3(0, 0, -2)),
        rot=V3(0, 0, 165),
    )
    g1 = m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=ax_l.axle().offset(studs=V3(0, 0, -1)),
        by=AxleHole(),
    )
    g2 = m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=ax_r.axle().flip().offset(studs=V3(0, 0, -1)),
        by=AxleHole(),
    )
    g3 = m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=diff.pin(),
        by=AxleHole(),
    )
    g_dr = m.place_part(
        technic.TechnicGear20ToothDoubleBevel,
        color=col.Tan,
        at=ax_dr.axle().flip().offset(studs=V3(0, 0, 1)),
        by=AxleHole(),
    )

    m.expose("right", ax_r.axle())
    m.expose("left", ax_l.axle())
    return m


def make_drive_ujoint(parent: Build):
    m = parent.child_module("drive ujoint")
    axle1 = m.place_part(
        technic.TechnicAxle3,
        color=col.Black,
    )
    j1 = lib.u_joint(
        m,
        attach_to=axle1.axle().offset(studs=V3(0, 0, 0.5)),
        rot=90,
        bend=30,
        color=col.Light_Bluish_Grey,
    )
    axle2 = m.place_part(
        technic.TechnicAxle5,
        color=col.Black,
        at=j1,
        by=Axle().offset(studs=V3(0, 0, -1.5)),
    )
    j2 = lib.u_joint(
        m,
        attach_to=axle2.axle().offset(studs=V3(0, 0, 1.5)),
        rot=0,
        bend=-30,
        color=col.Light_Bluish_Grey,
    )

    m.expose("input", axle1.axle())
    m.expose("output", j2)
    return m


model = Build.with_default_snaps(MODEL_NAME)
origin = Port(make_transform())


differential_mod = make_differential(model)
diff_front = model.place_module(
        differential_mod,
)


frame = model.place_part(
    technic.TechnicBeam7X5WithOpenCenter5X3,
    col.Light_Bluish_Grey,
    at=origin.offset(studs=V3(0, 0, 10)),
    rot=V3(0, 0, 0),
)

drv_mod = make_drive_ujoint(model)
drv_1 = model.place_module(
    drv_mod,
    at=frame.hole(2, 0, 0),
    by="input",
    studs=V3(0, 0, 0),
)
drv_2 = model.place_module(
    drv_mod,
    at=frame.hole(-2, 0, 0).flip(),
    by="input",
    rot=V3(0, 0, 180),
    studs=V3(0, 0, 0),
)


model.save_mpd(f"{MODEL_NAME}.mpd")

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
    ax_in = m.place_part(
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
    m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=ax_l.axle().offset(studs=V3(0, 0, -1)),
        by=AxleHole(),
    )
    m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=ax_r.axle().flip().offset(studs=V3(0, 0, -1)),
        by=AxleHole(),
    )
    m.place_part(
        technic.TechnicGear12ToothBevel,
        color=col.Tan,
        at=diff.pin(),
        by=AxleHole(),
    )
    m.place_part(
        technic.TechnicGear20ToothDoubleBevel,
        color=col.Tan,
        at=ax_in.axle().flip().offset(studs=V3(0, 0, 1)),
        by=AxleHole(),
    )

    m.expose("r-axle", ax_r.axle())
    m.expose("l-axle", ax_l.axle().flip())
    m.expose("input-axle", ax_in.axle())
    return m

def make_double_ujoint(parent: Build):
    m = parent.child_module("double ujoint")
    axle = m.place_part(
        technic.TechnicAxle5,
        color=col.Black,
    )
    j1 = lib.u_joint(
        m,
        attach_to=axle.axle().flip().offset(studs=V3(0, 0, 1.5)),
        rot=0,
        bend=30,
        color=col.Light_Bluish_Grey,
    )
    j2 = lib.u_joint(
        m,
        attach_to=axle.axle().offset(studs=V3(0, 0, 1.5)),
        rot=0,
        bend=-30,
        color=col.Light_Bluish_Grey,
    )

    m.expose("input", j1)
    m.expose("output", j2)
    return m


model = Build.with_default_snaps(MODEL_NAME)
origin = Port(make_transform())


differential_mod = make_differential(model)
diff_front = model.place_module(
    differential_mod,
)

dbl_ujoint_mod = make_double_ujoint(model)
drv_l = model.place_module(
    dbl_ujoint_mod,
    at=diff_front.ports["r-axle"],
    by="input",
    studs=V3(0, 0, -0.5),
    rot=V3(0,0,90),
)
drv_r = model.place_module(
    dbl_ujoint_mod,
    at=diff_front.ports["l-axle"],
    by="input",
    studs=V3(0, 0, -0.5),
    rot=V3(0, 0, -90),
)


model.save_mpd(f"{MODEL_NAME}.mpd")

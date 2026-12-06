"""Independently reload and verify the generated files in FreeCAD."""

from math import hypot, isclose, sqrt, tan
from pathlib import Path
from xml.etree import ElementTree as ET

import FreeCAD as App
import Import
import Mesh
import Part


DIRECTORY = Path(__file__).resolve().parent
SDF = DIRECTORY.parents[1] / "sim/models/uav_5inch_k230/model.sdf"
STEM = "uav_5inch_k230_assembly"
GROUPS = (
    "01_Frame_QAV250", "02_Propulsion_2207_5040",
    "03_Printable_Bambu_A1", "04_Electronics_and_Battery",
)
PRINTS = (
    "prop_guard_5in_full", "landing_leg_bracket",
    "landing_tpu_foot", "sensor_tray_k230_mtf02p_laser",
)
MM_TOLERANCE = 0.002


def close(actual, expected):
    if not isclose(actual, expected, abs_tol=MM_TOLERANCE):
        raise ValueError(f"Measured {actual:.7g} mm, expected {expected:.7g} mm")


def vector_close(actual, expected):
    for coordinate, reference in zip(actual, expected):
        close(coordinate, reference)


def bounds(shape):
    return shape.optimalBoundingBox(False)


def size(box):
    return box.XLength, box.YLength, box.ZLength


def extents(box):
    return box.XMin, box.XMax, box.YMin, box.YMax, box.ZMin, box.ZMax


def fmt(values, digits=3):
    return " × ".join(f"{value:.{digits}f}" for value in values)


def shape_of(doc, label):
    objects = [obj for obj in doc.getObjectsByLabel(label) if hasattr(obj, "Shape")]
    if len(objects) != 1:
        raise RuntimeError(f"{doc.Label} contains {len(objects)} shapes named {label}")
    return objects[0].Shape


def leaves(node):
    for child in node.Group:
        if not child.Visibility:
            continue
        if hasattr(child, "Group"):
            yield from leaves(child)
        elif hasattr(child, "Shape"):
            yield child


def verify_solids(shapes):
    solids = [solid for shape in shapes for solid in shape.Solids]
    if not solids:
        raise RuntimeError("No solids found on reload")
    invalid = [solid for solid in solids if not solid.isValid() or solid.Volume <= 0]
    if invalid:
        raise RuntimeError(f"{len(invalid)} invalid or nonpositive solids")
    return len(solids), min(solid.Volume for solid in solids)


def solid_envelope(doc, label, expected):
    shape = shape_of(doc, label)
    measured = size(bounds(shape))
    vector_close(measured, expected)
    return measured


def check_dimensions(doc):
    hubs = [bounds(shape_of(doc, f"Motor_Base_{i}")).Center for i in range(1, 5)]
    wheelbase = [(hubs[i] - hubs[i + 1]).Length for i in (0, 2)]
    vector_close(wheelbase, (250, 250))
    k230 = solid_envelope(doc, "Lushan_Pi_K230_PCB_70x45x1p6", (70, 45, 1.6))
    gc2093 = solid_envelope(doc, "GC2093_PCB_25x24", (25, 24, 1.2))
    mtf = solid_envelope(doc, "MTF02P_PCB_21p6x16", (21.6, 16, 1.2))
    flow_bezel = shape_of(doc, "Flow_Optical_Bezel")
    close(bounds(Part.makeCompound([shape_of(doc, "MTF02P_PCB_21p6x16"), flow_bezel])).ZLength, 6.5)
    aio_pcb = shape_of(doc, "AIO_PCB_36x36_25p5_Mounts").copy()
    aio_pcb.rotate(App.Vector(), App.Vector(0, 0, 1), 45)
    vector_close(size(bounds(aio_pcb)), (36, 36, 1.6))
    aio_parts = [shape_of(doc, label) for label in ("AIO_Grommet_1", "AIO_USB_C")]
    close(bounds(Part.makeCompound(aio_parts)).ZLength, 8)
    mtf_center = bounds(shape_of(doc, "MTF02P_PCB_21p6x16")).Center
    vector_close((mtf_center.x, mtf_center.y), (-16.5, -23))
    laser = bounds(Part.makeCompound([shape_of(doc, "Laser_Brass_Barrel"),
                                     shape_of(doc, "Laser_Focus_Ring_D12")]))
    vector_close(size(laser), (12, 12, 32))
    vector_close((laser.Center.x, laser.Center.y), (-20, 0))
    feet = [bounds(shape_of(doc, f"Landing_TPU_Foot_{i}")).ZMin for i in range(1, 5)]
    vector_close(feet, (-153,) * 4)
    cell_pack = solid_envelope(doc, "LiPo_Pack_105x34x31", (105, 34, 31))
    solid_envelope(doc, "QAV250_Lower_Plate_3mm", (202.776695, 202.776695, 3))
    close(bounds(shape_of(doc, "QAV250_Upper_Plate_1p5mm")).ZLength, 1.5)
    for i in range(1, 7):
        close(bounds(shape_of(doc, f"M3_Standoff_{i}")).ZLength, 35)

    print(f"  Opposite motor centers {fmt(wheelbase[:1])} and {fmt(wheelbase[1:])} mm")
    print(f"  K230 PCB {fmt(k230)} mm, GC2093 PCB {fmt(gc2093)} mm")
    print(f"  MTF-02P PCB {fmt(mtf)} mm, center ({mtf_center.x:.3f}, {mtf_center.y:.3f}) mm")
    print(f"  Laser diameter {laser.XLength:.3f} mm, length {laser.ZLength:.3f} mm, "
          f"axis ({laser.Center.x:.3f}, {laser.Center.y:.3f}) mm")
    print(f"  All {len(feet)} foot bottoms at Z = {feet[0]:.3f} mm, LiPo {fmt(cell_pack)} mm")
    print("  H743 AIO 36.000 × 36.000 mm PCB and 8.000 mm populated height")


def check_frame_editability(doc):
    sheet = doc.Dimensions
    lower = doc.getObjectsByLabel("QAV250_Lower_Plate_3mm")[0]
    drill = doc.getObjectsByLabel("Motor M3 01")[0]
    old_center = drill.Shape.CenterOfMass
    try:
        sheet.set("B2", "3.2 mm")
        sheet.set("B4", "15.5 mm")
        doc.recompute()
        close(bounds(lower.Shape).ZLength, 3.2)
        close((drill.Shape.CenterOfMass - old_center).Length, sqrt(2) * 0.25)
        if not lower.Shape.isValid():
            raise RuntimeError("Lower plate became invalid after a spreadsheet edit")
    finally:
        sheet.set("B2", "3 mm")
        sheet.set("B4", "16 mm")
        doc.recompute()
    print("  Native spreadsheet edit rebuilt the lower plate and repositioned motor drills")


def check_leg_frustums(doc):
    model = ET.parse(SDF).getroot().find("model")
    base = model.find("link[@name='base_link']")
    flow_link = model.find("link[@name='flow_link']")
    k_sensor = base.find("sensor[@name='k230_camera']")
    flow_sensor = flow_link.find("sensor[@name='flow_camera']")
    feet_floor = -153
    landing = [
        Part.makeCompound([shape_of(doc, f"{part}_{i}") for part in (
            "Landing_Leg_Bracket", "Landing_Carbon_Rod_8mm",
            "Landing_Lower_Collar", "Landing_TPU_Foot")])
        for i in range(1, 5)
    ]

    def point(element):
        return App.Vector(*(float(value) * 1000 for value in element.findtext("pose").split()[:3]))

    flow_at_simulator = point(flow_link) + point(flow_sensor)
    flow_board = base.find("visual[@name='mtf02p_exposed_pcb']")
    flow_board_cad = bounds(shape_of(doc, "MTF02P_PCB_21p6x16")).Center
    flow_at_cad = flow_at_simulator + (flow_board_cad - point(flow_board))

    def check(label, origin, sensor):
        camera = sensor.find("camera")
        slope_x = tan(float(camera.findtext("horizontal_fov")) / 2)
        slope_y = slope_x * float(camera.findtext("image/height")) / float(camera.findtext("image/width"))
        height = origin.z - feet_floor
        radius = height * hypot(slope_x, slope_y)
        cone = Part.makeCone(radius, 0, height, App.Vector(origin.x, origin.y, feet_floor))
        clearances = [leg.distToShape(cone)[0] for leg in landing]
        if min(clearances) <= MM_TOLERANCE:
            raise RuntimeError(f"Landing parts breach the conservative {label} cone")
        print(f"  {label} minimum landing-part clearance {min(clearances):.3f} mm")

    check("K230 80°", point(k_sensor), k_sensor)
    check("MTF-02P 42° at CAD placement", flow_at_cad, flow_sensor)
    check("MTF-02P 42° at SDF placement", flow_at_simulator, flow_sensor)


def check_fit(doc):
    def check(a, b, name):
        if a.BoundBox.intersect(b.BoundBox) and a.common(b).Volume > 0.005:
            raise RuntimeError(f"Mechanical interference at {name}")

    for i in range(1, 5):
        motor = doc.getObjectsByLabel(f"Motor_2207_1950KV_{i}")[0]
        bell = next(obj.Shape for obj in motor.Group if obj.Label.startswith("Vented_Bell"))
        motor_base = shape_of(doc, f"Motor_Base_{i}")
        guard = shape_of(doc, f"Prop_Guard_5in_Full_{i}")
        hand = "CCW" if i <= 2 else "CW"
        prop = shape_of(doc, f"Prop_5040_5inch_{hand}_{i}")
        hub = bounds(motor_base).Center
        swept = Part.makeCylinder(63.5, 10, App.Vector(hub.x, hub.y, 15.5))
        check(swept, guard, f"propeller sweep and guard {i}")
        check(prop, bell, f"propeller and motor bell {i}")
        check(motor_base, guard, f"motor and guard flange {i}")
        check(shape_of(doc, f"Landing_Carbon_Rod_8mm_{i}"),
              shape_of(doc, f"Landing_Leg_Bracket_{i}"), f"landing rod and bracket {i}")
    tray = shape_of(doc, "Sensor_Tray_K230_GC2093_MTF02P_Laser")
    for component in ("Lushan_Pi_K230_PCB_70x45x1p6", "GC2093_PCB_25x24",
                      "Curved_CSI_22pin_FPC_Ribbon", "MTF02P_PCB_21p6x16", "Laser_Brass_Barrel"):
        check(tray, shape_of(doc, component), component)
    print("  Propulsion stacks, landing rod sockets and major tray interfaces clear")


def verify_prints():
    print("Bambu Lab A1 print files")
    for name in PRINTS:
        directory = DIRECTORY / "printable_bambu_a1"
        step = Part.read(str(directory / f"{name}.step"))
        mesh = Mesh.Mesh(str(directory / f"{name}.stl"))
        step_solids, _ = verify_solids([step])
        if step_solids != 1 or mesh.CountFacets <= 0 or not mesh.isSolid() or mesh.hasNonManifolds():
            raise RuntimeError(f"{name} must contain one solid and a watertight manifold mesh")
        if mesh.hasSelfIntersections():
            raise RuntimeError(f"{name} mesh self-intersects")
        step_box = bounds(step)
        mesh_box = mesh.BoundBox
        close(step_box.ZMin, 0)
        close(mesh_box.ZMin, 0)
        if max(*size(step_box), *size(mesh_box)) > 256:
            raise RuntimeError(f"{name} exceeds the A1 256 mm build volume")
        print(f"  {name} has {mesh.CountFacets:,} facets, watertight manifold, "
              f"STL {fmt(size(mesh_box))} mm, STEP {fmt(size(step_box))} mm, Zmin {mesh_box.ZMin:.3f}")
    ring_diameter = 146
    if (256 - ring_diameter) * sqrt(2) <= ring_diameter:
        raise RuntimeError("Two full guards do not fit diagonally")
    print(f"  Two guard envelopes fit diagonally with "
          f"{(256 - ring_diameter) * sqrt(2) - ring_diameter:.3f} mm maximum gap")


def main():
    native_path = DIRECTORY / f"{STEM}.FCStd"
    step_path = DIRECTORY / f"{STEM}.step"
    native = App.openDocument(str(native_path))
    step_doc = App.newDocument("Reloaded_STEP")
    try:
        root = native.UAV_Assembly
        if tuple(group.Label for group in root.Group) != GROUPS:
            raise RuntimeError("The native assembly hierarchy is incomplete")
        components = list(leaves(root))
        if len({item.Name for item in components}) != len(components):
            raise RuntimeError("The native assembly contains duplicate instances")
        if any("Invalid" in obj.State for obj in native.Objects):
            raise RuntimeError("An FCStd document object reports an invalid load state")
        native_shapes = [obj.Shape for obj in components]
        native_bounds = bounds(Part.makeCompound(native_shapes))
        native_count, native_min = verify_solids(native_shapes)
        print(f"FreeCAD {'.'.join(App.Version()[:3])}")
        print(f"FCStd reloaded with {len(components)} components and {native_count} valid solids "
              f"(minimum volume {native_min:.6f} mm³)")
        print(f"  Overall {fmt(size(native_bounds))} mm, XYZ min/max {extents(native_bounds)}")
        check_dimensions(native)
        check_leg_frustums(native)
        check_fit(native)
        check_frame_editability(native)
        if App.GuiUp:
            import FreeCADGui as Gui

            colors = {tuple(item.ViewObject.ShapeColor) for item in components}
            if len(colors) < 12:
                raise RuntimeError("Native view-provider colors did not survive reopening")
            view = Gui.getDocument(native.Name).activeView()
            view.viewAxonometric()
            view.fitAll()
            print(f"  Native GUI reopened, fit the view, and restored {len(colors)} colors")

        step = Part.read(str(step_path))
        Import.insert(str(step_path), step_doc.Name)
        step_count, step_min = verify_solids([step])
        if step_count != native_count:
            raise RuntimeError(f"STEP contains {step_count} solids, expected {native_count}")
        if any(not step_doc.getObjectsByLabel(label) for label in GROUPS):
            raise RuntimeError("The STEP named hierarchy did not survive import")
        if any("Invalid" in obj.State for obj in step_doc.Objects):
            raise RuntimeError("A STEP document object reports an invalid load state")
        data = step_path.read_text()
        if "AUTOMOTIVE_DESIGN" not in data or data.count("COLOUR_RGB(") < 12:
            raise RuntimeError("The assembly STEP is missing the AP214 schema or colors")
        step_bounds = bounds(step)
        vector_close(extents(step_bounds), extents(native_bounds))
        print(f"AP214 STEP reloaded with {step_count} valid solids "
              f"(minimum volume {step_min:.6f} mm³)")
        print(f"  Overall {fmt(size(step_bounds))} mm, XYZ min/max {extents(step_bounds)}")
        check_dimensions(step_doc)
        verify_prints()
        print("VERIFICATION PASSED")
    finally:
        App.closeDocument(step_doc.Name)
        App.closeDocument(native.Name)


if __name__ == "__main__":
    main()

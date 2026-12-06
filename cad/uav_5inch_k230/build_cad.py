"""Build the competition quad in FreeCAD 26.3 with dimensions in millimeters.

Run from FreeCAD's GUI Python console or with build_cad.FCMacro. The SDF is
read-only. Manufacturing dimensions that the SDF does not specify are below.
"""

from math import atan, cos, degrees, pi, radians, sin, sqrt, tau
from pathlib import Path
from xml.etree import ElementTree as ET

import FreeCAD as App
import FreeCADGui as Gui
import ImportGui
import MeshPart
import Part


OUTPUT = Path(__file__).resolve().parent
SDF = OUTPUT.parents[1] / "sim/models/uav_5inch_k230/model.sdf"
STEM = "uav_5inch_k230_assembly"

LOWER_THICKNESS = 3.0
UPPER_THICKNESS = 1.5
MOTOR_PATTERN = 16.0
FC_PATTERN = 25.5
FC_ALTERNATE_PATTERN = 30.5
M3_CLEARANCE = 3.2
M25_CLEARANCE = 2.7
PROP_RADIUS = 63.5
GUARD_CLEARANCE = 6.0
GUARD_WALL = 3.0
GUARD_RIB = 0.5
LANDING_ROD_DIAMETER = 8.0
LANDING_SOCKET_DIAMETER = 8.5
TRAY_WALL = 3.2
LASER_BORE = 12.2
FLOW_BOARD_XY = (-16.5, -23.0)
PRINT_BED = 256
STANDOFF_LENGTH = 35.0

CARBON = (0.105, 0.119, 0.135)
PCB = (0.067, 0.085, 0.095)
BLACK = (0.108, 0.133, 0.165)
GUNMETAL = (0.33, 0.385, 0.43)
STEEL = (0.70, 0.75, 0.78)
COPPER = (0.84, 0.40, 0.20)
RED = (0.76, 0.145, 0.105)
GOLD = (0.78, 0.60, 0.28)
YELLOW = (0.99, 0.71, 0.13)
ORANGE = (0.89, 0.37, 0.16)
INDIGO = (0.23, 0.35, 0.46)
GLASS = (0.16, 0.32, 0.38)
WHITE = (0.88, 0.87, 0.80)

V = App.Vector
ORIGIN = V()
X = V(1, 0, 0)
Y = V(0, 1, 0)
Z = V(0, 0, 1)


class Simulation:
    def __init__(self):
        model = ET.parse(SDF).getroot().find("model")
        self.base = model.find("link[@name='base_link']")
        self.links = {link.get("name"): link for link in model.findall("link")}
        self.directions = {
            plugin.findtext("linkName"): plugin.findtext("turningDirection")
            for plugin in model.findall("plugin")
            if plugin.find("turningDirection") is not None
        }

    @staticmethod
    def placement(element):
        coordinates = [float(value) for value in element.findtext("pose", "0 0 0 0 0 0").split()]
        x, y, z, roll, pitch, yaw = coordinates
        rotation = App.Rotation(Z, degrees(yaw)) * App.Rotation(Y, degrees(pitch))
        rotation = rotation * App.Rotation(X, degrees(roll))
        return App.Placement(V(x * 1000, y * 1000, z * 1000), rotation)

    def visual(self, name, parent=None):
        link = self.base if parent is None else self.links[parent]
        return self.placement(link.find(f"visual[@name='{name}']"))

    def rotor(self, index):
        return self.placement(self.links[f"rotor_{index}"])


def face(points):
    return Part.Face(Part.makePolygon([*points, points[0]]))


def plate(points, bottom, height):
    return face([V(x, y, bottom) for x, y in points]).extrude(Z * height)


def box(width, depth, height, x=0, y=0, z=0):
    """Make an XYZ-centered box."""
    return Part.makeBox(width, depth, height, V(x - width / 2, y - depth / 2, z - height / 2))


def cyl(radius, height, x=0, y=0, z=0, axis=Z):
    return Part.makeCylinder(radius, height, V(x, y, z), axis)


def ring(outer, inner, height, z=0, x=0, y=0):
    return cyl(outer, height, x, y, z).cut(cyl(inner, height + 2, x, y, z - 1))


def rounded_face(width, depth, radius, x=0, y=0, z=0):
    left, right = x - width / 2, x + width / 2
    near, far = y - depth / 2, y + depth / 2
    corners = [(right - radius, far - radius), (left + radius, far - radius),
               (left + radius, near + radius), (right - radius, near + radius)]
    arcs = [
        Part.makeCircle(radius, V(cx, cy, z), Z, angle, angle + 90)
        for (cx, cy), angle in zip(corners, (0, 90, 180, 270))
    ]
    edges = []
    for index, arc in enumerate(arcs):
        edges.extend((arc, Part.makeLine(arc.Vertexes[-1].Point,
                                         arcs[(index + 1) % 4].Vertexes[0].Point)))
    return Part.Face(Part.Wire(edges))


def rounded(width, depth, height, radius, x=0, y=0, z=0):
    return rounded_face(width, depth, radius, x, y, z - height / 2).extrude(Z * height)


def lathe(profile, angle=360, start=0):
    section = face([V(radius, 0, z) for radius, z in profile])
    solid = section.revolve(ORIGIN, Z, angle)
    if start:
        solid.rotate(ORIGIN, Z, start)
    return solid


def hex_prism(radius, height, z=0):
    return plate([(radius * cos(i * tau / 6), radius * sin(i * tau / 6))
                  for i in range(6)], z, height)


def fuse(shapes):
    first, *others = shapes
    return first.multiFuse(others).removeSplitter() if others else first


def transform(shape, placement):
    result = shape.copy()
    result.Placement = placement.multiply(result.Placement)
    return result


def placed(shape, x=0, y=0, z=0, yaw=0):
    return transform(shape, App.Placement(V(x, y, z), App.Rotation(Z, yaw)))


def offset(pose, x=0, y=0, z=0):
    return App.Placement(pose.Base + V(x, y, z), pose.Rotation)


def rotate_xy(x, y, angle_degrees):
    angle = radians(angle_degrees)
    return x * cos(angle) - y * sin(angle), x * sin(angle) + y * cos(angle)


def square_pattern(spacing, yaw=0):
    return [rotate_xy(sx * spacing / 2, sy * spacing / 2, yaw)
            for sx in (-1, 1) for sy in (-1, 1)]


def drilled(shape, centers, radius, z_min, z_max):
    tools = [cyl(radius, z_max - z_min, x, y, z_min) for x, y in centers]
    return shape.cut(Part.makeCompound(tools)).removeSplitter()


def group(parent, label):
    doc = parent.Document
    result = doc.addObject("App::DocumentObjectGroup", "Components")
    result.Label = label
    parent.addObject(result)
    return result


def style(obj, color):
    view = obj.ViewObject
    view.ShapeColor = color
    view.LineColor = tuple(channel * 0.43 for channel in color)
    view.DisplayMode = "Flat Lines"
    view.LineWidth = 1.0


def feature(parent, label, shape, color, placement=None):
    obj = parent.Document.addObject("Part::Feature", label)
    obj.Label = label
    obj.Shape = shape if placement is None else transform(shape, placement)
    parent.addObject(obj)
    style(obj, color)
    return obj


def parameters(doc):
    sheet = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    sheet.Label = "Editable frame dimensions (mm)"
    sheet.set("A1", "Dimension")
    sheet.set("B1", "mm")
    sheet.setColumnWidth("A", 235)
    sheet.setStyle("A1:B1", "bold", "add")
    for row, (alias, label, value) in enumerate((
        ("LowerThickness", "Lower carbon plate thickness", LOWER_THICKNESS),
        ("UpperThickness", "Upper carbon plate thickness", UPPER_THICKNESS),
        ("MotorPattern", "Motor mount square pitch", MOTOR_PATTERN),
        ("FCPattern", "Rotated FC mount square pitch", FC_PATTERN),
        ("AlternateFCPattern", "Alternate FC mount square pitch", FC_ALTERNATE_PATTERN),
        ("M3Clearance", "M3 clearance diameter", M3_CLEARANCE),
    ), 2):
        sheet.set(f"A{row}", label)
        sheet.set(f"B{row}", f"{value} mm")
        sheet.setAlias(f"B{row}", alias)
    return sheet


def editable_deck(parent, label, profile, alias, cutouts, editable_holes):
    """Use native extrusion, cylinders and boolean features to save the frame history."""
    doc = parent.Document
    history = group(parent, f"{label}_Features")
    profile_obj = feature(history, "Deck_Outline", profile, CARBON)
    stock = doc.addObject("Part::Extrusion", "DeckStock")
    stock.Label = "Carbon blank"
    stock.Base = profile_obj
    stock.DirMode = "Custom"
    stock.Dir = Z
    stock.setExpression("LengthFwd", f"Dimensions.{alias}")
    stock.Solid = True
    history.addObject(stock)
    z = profile.BoundBox.ZMin - 12
    tooling = feature(history, "Slot_and_Fixed_Hole_Tools", Part.makeCompound(cutouts), STEEL)
    tools = [tooling]
    for name, centers, pattern_alias, pitch in editable_holes:
        for index, (x, y, ox, oy) in enumerate(centers, 1):
            tool = doc.addObject("Part::Cylinder", "Drill")
            tool.Label = f"{name} {index:02d}"
            tool.Height = 40
            tool.Placement.Base = V(x, y, z)
            tool.setExpression("Radius", "Dimensions.M3Clearance / 2")
            if pattern_alias:
                for axis, coordinate, origin in (("x", x, ox), ("y", y, oy)):
                    coeff = (coordinate - origin) / pitch
                    tool.setExpression(
                        f"Placement.Base.{axis}",
                        f"{origin:.12g} mm + ({coeff:.15g} * Dimensions.{pattern_alias})",
                    )
            history.addObject(tool)
            tools.append(tool)
    compound = doc.addObject("Part::Compound", "DeckCutters")
    compound.Label = "Deck machining tools"
    compound.Links = tools
    history.addObject(compound)
    result = doc.addObject("Part::Cut", label)
    result.Label = label
    result.Base = stock
    result.Tool = compound
    result.Refine = True
    parent.addObject(result)
    style(result, CARBON)
    for item in history.Group:
        item.Visibility = False
    history.Visibility = False
    return result


def lower_outline(motor, bottom):
    quadrant = [(97, 23), (89, 32), (70, 34)]
    tail = [(33, 36), (25, 34)]
    center = V(motor, motor, bottom)
    arc = Part.makeCircle(13, center, Z, -43, 155)
    base = [*[V(x, y, bottom) for x, y in quadrant],
            arc.Vertexes[0].Point, arc.valueAt((arc.FirstParameter + arc.LastParameter) / 2),
            arc.Vertexes[-1].Point, *[V(x, y, bottom) for x, y in tail]]
    edges = []
    previous = None
    for sx, sy, reverse in ((1, 1, False), (-1, 1, True), (-1, -1, False), (1, -1, True)):
        points = [V(sx * p.x, sy * p.y, p.z) for p in (base[::-1] if reverse else base)]
        if previous is not None:
            edges.append(Part.makeLine(previous, points[0]))
        edges.extend((Part.makeLine(points[0], points[1]),
                      Part.makeLine(points[1], points[2]),
                      Part.makeLine(points[2], points[3]),
                      Part.Arc(*points[3:6]).toShape(),
                      Part.makeLine(points[5], points[6]),
                      Part.makeLine(points[6], points[7])))
        previous = points[-1]
    edges.append(Part.makeLine(previous, base[0]))
    return Part.Face(Part.Wire(edges))


def make_frame(root, sim):
    frame = group(root, "01_Frame_QAV250")
    motor_centers = [sim.rotor(i).Base for i in range(4)]
    # Clear the corners of the 45-degree AIO without changing the PCB.
    standoff_poses = [offset(sim.visual(f"deck_standoff_{i}"), x=6.0 if i >= 4 else 0)
                      for i in range(6)]
    standoffs = [pose.Base for pose in standoff_poses]
    deck_mounts = [(p.x, p.y, p.x, p.y) for p in standoffs]
    motor_mounts = [(p.x + x, p.y + y, p.x, p.y) for p in motor_centers
                    for x, y in square_pattern(MOTOR_PATTERN)]
    lower_z = sim.visual("lower_carbon_deck").Base.z
    lower = lower_outline(abs(motor_centers[0].x), lower_z - LOWER_THICKNESS / 2)
    lower_cutouts = [rounded(18, 5, 45, 2.1, x, y, lower_z)
                     for x in (-56, 56) for y in (-19, 19)]
    lower_cutouts.extend(rounded(6, 4.8, 45, 1, x, y, lower_z)
                         for x, y in ((-15, -26), (-11, 25), (28, 24)))
    lower_cutouts.extend(cyl(3.6, 45, p.x, p.y, lower_z - 12) for p in motor_centers)
    lower_cutouts.extend(cyl(M25_CLEARANCE / 2, 45, p.x, p.y, lower_z - 12)
                         for p in (sim.visual(f"k230_damper_{i}").Base for i in range(4)))
    fc_yaw = degrees(-0.7853981634)
    editable_deck(frame, "QAV250_Lower_Plate_3mm", lower, "LowerThickness", lower_cutouts, [
        ("Deck M3", deck_mounts, None, 1),
        ("Motor M3", motor_mounts, "MotorPattern", MOTOR_PATTERN),
        ("FC rotated M3", [(x, y, 0, 0) for x, y in square_pattern(FC_PATTERN, fc_yaw)],
         "FCPattern", FC_PATTERN),
        ("Alternate FC M3", [(x, y, 0, 0) for x, y in square_pattern(FC_ALTERNATE_PATTERN)],
         "AlternateFCPattern", FC_ALTERNATE_PATTERN),
    ])

    upper_z = sim.visual("upper_carbon_deck").Base.z
    upper = [(96, 19), (87, 30), (64, 34), (31, 32), (18, 27),
             (-18, 27), (-35, 33), (-84, 33), (-97, 21)]
    outline = [*upper, *((x, -y) for x, y in reversed(upper))]
    profile = face([V(x, y, upper_z - UPPER_THICKNESS / 2) for x, y in outline])
    slots = [rounded(14, 3.1, 40, 0.85, x, y, upper_z)
             for x in (-32, 28) for y in (-19, 19)]
    slots.extend((rounded(21, 18, 40, 4, 73, 0, upper_z),
                  rounded(16, 8, 40, 2, -51, 0, upper_z)))
    editable_deck(frame, "QAV250_Upper_Plate_1p5mm", profile, "UpperThickness", slots,
                  [("Deck M3", deck_mounts, None, 1)])

    ears = group(frame, "QAV250_Front_Camera_Plates")
    cheek = plate([(-22, -14), (-8, -15), (12, -15), (21, -8), (21, 8),
                   (13, 15), (-9, 15), (-22, 11)], -0.9, 1.8)
    cheek = cheek.cut(rounded(20, 13, 4, 3.5, -4)).cut(cyl(1.55, 4, 14, 0, -2))
    for side in ("left", "right"):
        feature(ears, f"Camera_Cheek_{side.title()}", cheek, CARBON,
                sim.visual(f"front_camera_cheek_{side}"))

    hardware = group(frame, "Anodized_Hex_Standoffs_x6")
    # The 33 mm shoulder span is fixed by the deck faces. The extra 2 mm
    # of the specified 35 mm part forms locating pilots in the deck bores.
    shoulder_height = (upper_z - UPPER_THICKNESS / 2) - (lower_z + LOWER_THICKNESS / 2)
    pilot = (STANDOFF_LENGTH - shoulder_height) / 2
    standoff = fuse([hex_prism(3.25, shoulder_height, -shoulder_height / 2),
                    cyl(1.56, pilot + 0.10, z=-STANDOFF_LENGTH / 2),
                    cyl(1.56, pilot + 0.10, z=shoulder_height / 2 - 0.10)])
    standoff = standoff.cut(cyl(1.25, STANDOFF_LENGTH + 2, z=-STANDOFF_LENGTH / 2 - 1))
    bolt = hex_prism(2.8, 1.5, -0.75).cut(hex_prism(1.05, 0.8, 0.15))
    for i in range(6):
        bolt_pose = offset(sim.visual(f"deck_bolt_{i}"), x=6.0 if i >= 4 else 0, z=0.10)
        feature(hardware, f"M3_Standoff_{i + 1}", standoff, RED, standoff_poses[i])
        feature(hardware, f"M3_Upper_Bolt_{i + 1}", bolt, STEEL, bolt_pose)


def propeller(hand):
    stations = [
        (4.0, 6.0, 0.4, 1.1), (8, 8.6, 0.2, 1.0), (13, 10.9, 0, 1.3),
        (20, 13.6, -0.2, 1.55), (28, 15.4, 0.3, 1.42), (35, 15.6, 1.15, 1.28),
        (43, 14.6, 2.1, 1.1), (50, 12.2, 2.8, 0.94), (56, 9.1, 2.9, 0.79),
        (60.5, 6.4, 2.2, 0.60), (62.4, 4.1, 1.5, 0.42),
        (63.3, 1.6, 0.4, 0.27), (PROP_RADIUS, 0.12, 0, 0.11),
    ]
    widths = []
    for radius, chord, sweep, thickness in stations:
        pitch = atan(101.6 / (tau * max(radius, 15)))
        # Compact root twist leaves clearance over the motor bell.
        twist = sin(pitch) * min(1, 0.33 + max(0, radius - 8) / 10)
        section = []
        for sample in range(24):
            theta = tau * sample / 24
            u = (1 + cos(theta)) / 2
            y = hand * (sweep + (u - 0.5) * chord * cos(pitch))
            z = ((u - 0.5) * chord * twist + 2.8 * u * (1 - u)
                 + thickness * sin(theta) * (1.14 - 0.62 * u))
            section.append(V(radius, y, z))
        curve = Part.BSplineCurve()
        curve.interpolate(Points=section, PeriodicFlag=True)
        widths.append(Part.Wire(curve.toShape()))
    blade = Part.makeLoft(widths, True, False, False, 5)
    blades = [placed(blade, yaw=degrees(0.23 * hand) + angle) for angle in (0, 180)]
    hub = lathe([(0, -1.55), (5.7, -1.55), (6.45, -0.6), (6.45, 1.2),
                 (5.95, 2.0), (4.45, 2.8), (0, 2.8)])
    bell_clearance = cyl(13.35, 6.46, z=-8)
    return fuse([hub, *blades]).cut(bell_clearance).cut(cyl(2.53, 8, z=-4)).removeSplitter()


def make_propulsion(root, sim):
    propulsion = group(root, "02_Propulsion_2207_5040")
    stator = lathe([(3.6, 1.50), (12.9, 1.50), (13.3, 2), (13.3, 4.5),
                    (12.7, 5.1), (10.6, 6.7), (10.6, 7.15), (3.6, 7.15)])
    stator = drilled(stator, square_pattern(MOTOR_PATTERN), M3_CLEARANCE / 2, 0, 9)
    winds = lathe([(7.3, -2.6), (9.8, -2.6), (10.6, -1.8), (10.6, 1.8),
                   (9.8, 2.6), (7.3, 2.6)])
    winding_lobes = [cyl(0.60, 3.6, 10.65 * cos(tau * i / 18),
                         10.65 * sin(tau * i / 18), -1.8) for i in range(18)]
    winds = fuse([winds, *winding_lobes])
    bell = lathe([(11.35, -4.15), (11.9, -4.15), (12.5, -3.55),
                  (12.5, -2.8), (12.0, -2.35), (12.02, -0.45), (12.55, -0.05),
                  (12.55, 2.25), (11.62, 3.45), (2.51, 3.45), (2.51, 2.25),
                  (11.35, 2.25)])
    vents = [placed(rounded(3.1, 2.1, 3.2, 0.64, 8.1, 0, 3.30), yaw=45 * i)
             for i in range(8)]
    bell = bell.cut(Part.makeCompound(vents)).removeSplitter()
    shaft = lathe([(0, -8.0), (2.5, -8.0), (2.5, 2.25), (2.25, 2.6), (0, 2.6)])
    nut = fuse([cyl(4.65, 1.1, z=-1.2), hex_prism(4.35, 2.65, -0.15)])
    nut = nut.cut(fuse([cyl(2.53, 5, z=-2), cyl(3.22, 0.72, z=1.8)]))
    insert = ring(3.21, 2.50, 0.65, 1.85)
    props = {"ccw": propeller(1), "cw": propeller(-1)}

    for i in range(4):
        rotor = sim.rotor(i)
        rotor_name = f"rotor_{i}"
        motor = group(propulsion, f"Motor_2207_1950KV_{i + 1}")
        feature(motor, f"Motor_Base_{i + 1}", stator, GUNMETAL, placed_at_xy(rotor.Base))
        feature(motor, "Copper_Winding_Band", winds, COPPER, sim.visual(f"motor_windings_{i}"))
        for label, shape, color, visual in (
            ("Vented_Bell", bell, GUNMETAL, "motor_bell"),
            ("M5_Shaft", shaft, STEEL, "m5_prop_shaft"),
            ("M5_Flanged_Locknut", nut, STEEL, "retaining_nut"),
            ("Nylon_Insert", insert, BLACK, "retaining_nut_nylon_insert"),
        ):
            feature(motor, label, shape, color, rotor.multiply(sim.visual(visual, rotor_name)))
        direction = sim.directions[rotor_name]
        feature(propulsion, f"Prop_5040_5inch_{direction.upper()}_{i + 1}", props[direction],
                (0.37, 0.42, 0.47), rotor)


def placed_at_xy(point):
    return App.Placement(V(point.x, point.y, 0), App.Rotation())


def guard_shape():
    # Z is in the arm coordinate system. The ring and spokes share a flat
    # first layer, and the lower openings close through 45-degree roofs.
    inner = PROP_RADIUS + GUARD_CLEARANCE
    outer = inner + GUARD_WALL
    bottom = -1.5
    rim = lathe([(inner, bottom), (outer, bottom), (outer, 23.5),
                 (outer - 0.2, 26.0), (outer - 0.7, 26.5),
                 (inner + 0.45, 26.5), (inner, 26.05)])
    openings = []
    for i in range(18):
        y_z = [(-6.7, bottom - 1), (6.7, bottom - 1), (6.7, 7.2),
               (0, 13.9), (-6.7, 7.2)]
        arch = face([V(inner - 1.5, y, z) for y, z in y_z])
        openings.append(placed(arch.extrude(X * (GUARD_WALL + 4)), yaw=20 * i + 10))
    rim = rim.cut(Part.makeCompound(openings)).removeSplitter()
    ribs = [
        lathe([(outer - 0.20, bottom), (outer + 0.16, bottom),
               (outer + GUARD_RIB, 1.0), (outer + GUARD_RIB, 22.2),
               (outer - 0.20, 24)], 2.1, 20 * i + 2.25)
        for i in range(18)
    ]
    flange = cyl(14, 3, z=bottom)
    spoke_path = [(10, -4.2), (17, -5), (40, -5.0), (60, -7.0), (inner + 1.0, -7.0),
                  (inner + 1.35, -2.1), (62, -2.4), (45, 0.7), (26, 4.3),
                  (15, 4.4), (10, 3)]
    spoke = plate(spoke_path, bottom, 4.6)
    spoke_angles = (0, 120, 240)
    spokes = [placed(spoke, yaw=angle) for angle in spoke_angles]
    body = fuse([rim, flange, *spokes, *ribs])
    body = body.cut(cyl(13.55, 4, z=1.5))
    return drilled(body, [(0, 0)], 3.6, -3, 5).cut(
        Part.makeCompound([cyl(M3_CLEARANCE / 2, 8, x, y, -3)
                           for x, y in square_pattern(MOTOR_PATTERN, 45)])
    ).removeSplitter()


def landing_parts(sim):
    mount_pose = sim.visual("landing_leg_arm_mount_0")
    rod_pose = sim.visual("landing_leg_0")
    foot_pose = sim.visual("rubber_foot_0")
    axis = rod_pose.Rotation.multVec(Z)
    mount_axis = mount_pose.Rotation.inverted().multVec(axis)
    local_rod = mount_pose.inverse().multVec(rod_pose.Base)
    rotor_center = mount_pose.inverse().multVec(sim.rotor(0).Base)
    yaw = degrees(pi / 4)
    pattern = [(rotor_center.x + x, rotor_center.y + y)
               for x, y in square_pattern(MOTOR_PATTERN, yaw)]

    flange = rounded(30, 28, 6, 3.1, 4.7, 0, 0)
    socket_bottom = local_rod + mount_axis * 40
    socket = Part.makeCylinder(6.5, 29.5, socket_bottom, mount_axis)
    cheek_outline = [(-9.4, 0), (12.4, 0), (9.4, -8), (6.9, -21),
                     (4, -29), (-2, -28), (-5.0, -18)]
    cheeks = [face([V(x, y - 1.35, z) for x, z in cheek_outline]).extrude(Y * 2.7)
              for y in (-4.5, 4.5)]
    leg_body = fuse([flange, socket, *cheeks])
    bore = Part.makeCylinder(LANDING_SOCKET_DIAMETER / 2, 34.2,
                             socket_bottom - mount_axis * 5, mount_axis)
    leg_body = leg_body.cut(bore)
    # Captive M3 nut pocket and radial clamp screw, clear of the motor flange.
    clamp_center = socket_bottom + mount_axis * 10
    clamp = cyl(1.65, 17, clamp_center.x, -8.5, clamp_center.z, Y)
    nut_pocket = transform(
        hex_prism(3.15, 2.45),
        App.Placement(V(clamp_center.x, 6.5, clamp_center.z), App.Rotation(Z, -Y)),
    )
    bracket = drilled(leg_body.cut(clamp).cut(nut_pocket), pattern, M3_CLEARANCE / 2, -6, 5)

    foot = lathe([(0, -4), (8.5, -4), (9.65, -3.25), (10, -2.35), (10, -1.5),
                  (9.35, -1.12), (9.60, -0.5), (9.12, 0.25), (8.2, 0.80),
                  (7.46, 1.48), (6.54, 2.85), (5.50, 3.75), (4.95, 4), (0, 4)])
    rod_at_bottom = rod_pose.multVec(V(0, 0, -74.7))
    foot_bore = foot_pose.inverse().multVec(rod_at_bottom)
    # All four footprints share this rotationally symmetric blank and bore.
    axis_local = mount_axis
    offset = mount_pose.Rotation.inverted().multVec(foot_bore)
    foot = foot.cut(Part.makeCylinder(LANDING_SOCKET_DIAMETER / 2, 9,
                                      offset - axis_local * 0.4, axis_local)).removeSplitter()
    rod = lathe([(0, -74.7), (3.5, -74.7), (4, -74.2), (4, 66.4), (3.6, 67), (0, 67)])
    ferrule = lathe([(4.1, -68.5), (4.7, -68.5), (5.3, -62.5),
                     (5.3, -59.3), (4.65, -58.3), (4.1, -58.3)])
    return bracket, rod, foot, ferrule


def tray_shape(sim):
    top_z = sim.visual("lower_carbon_deck").Base.z - LOWER_THICKNESS / 2
    cross_z = top_z - TRAY_WALL / 2
    camera = sim.visual("gc2093_pcb").Base
    gc_mount = [(camera.x + x, camera.y + y) for x in (-10, 10) for y in (-9.5, 9.5)]
    k_mount = [sim.visual(f"k230_damper_{i}").Base for i in range(4)]
    k_board_top = sim.visual("k230_pcb").Base.z + 0.8
    flow_x, flow_y = FLOW_BOARD_XY
    flow_top = sim.visual("mtf02p_exposed_pcb").Base.z + 0.6
    flow_mount = [(flow_x + dx, flow_y + 5.9) for dx in (-8.6, 8.6)]
    laser = sim.visual("laser_pointer_case").Base
    camera_top = camera.z + 0.6

    rails = [rounded(97, 6, TRAY_WALL, 2.1, 21.5, y, cross_z) for y in (-18, 18)]
    rails.extend((rounded(7.8, 42, TRAY_WALL, 2.1, -20, 0, cross_z),
                  rounded(7.8, 42, TRAY_WALL, 2.1, 65.5, 0, cross_z)))
    boss_height = top_z - k_board_top
    boss = lathe([(0, 0), (2.65, 0), (2.65, 3.5), (3.75, boss_height - 1),
                 (3.75, boss_height), (0, boss_height)])
    collars = [placed(boss, p.x, p.y, k_board_top) for p in k_mount]
    flow_bosses = [cyl(2.9, top_z - flow_top, x, y, flow_top) for x, y in flow_mount]
    ribs = []
    for x, y in gc_mount:
        sign = -1 if y < 0 else 1
        if x < camera.x:
            # Near-side posts run between the flow board and the K230 edge.
            brace_top = top_z - TRAY_WALL + 0.25
            brace_end = -13.0
            brace_outline = [(sign * 18, brace_top), (sign * 15, brace_top),
                             (y - 2.2 * sign, brace_end), (y + 2.2 * sign, brace_end),
                             (sign * 21, brace_top)]
            ribs.append(face([V(x - 2.2, yi, z) for yi, z in brace_outline])
                        .extrude(X * 4.4))
            ribs.append(cyl(2.55, brace_end - camera_top + 0.2, x, y, camera_top))
        else:
            # The far side passes outboard of the K230 until below the header.
            rail_y = sign * 28.5
            rails.append(rounded(8, 18, TRAY_WALL, 2.1, x, sign * 23, cross_z))
            brace_outline = [(rail_y + sign * 3, top_z), (rail_y - sign * 2.25, top_z),
                             (rail_y - sign * 2.25, -23), (y - sign * 2.2, camera_top),
                             (y + sign * 2.9, camera_top), (rail_y + sign * 3, -26.8)]
            ribs.append(face([V(x - 2.6, yi, z) for yi, z in brace_outline]).extrude(X * 5.2))
            ribs.append(cyl(2.6, 2.5, x, y, camera_top))
    collar_height = 7
    collar = cyl(8.65, collar_height, laser.x, laser.y, top_z - collar_height)
    ears = [rounded(5, 4, 6.1, 0.75, laser.x - 8.1, y, top_z - 3.05)
            for y in (-2.7, 2.7)]
    tray = fuse([*rails, *collars, *flow_bosses, *ribs, collar, *ears])
    holes = [cyl(M25_CLEARANCE / 2, 30, p.x, p.y, top_z - 26) for p in k_mount]
    holes.extend(cyl(1.1, 34, x, y, top_z - 32) for x, y in gc_mount)
    holes.extend(cyl(1.1, 30, x, y, top_z - 25) for x, y in flow_mount)
    holes.extend((cyl(LASER_BORE / 2, 9, laser.x, laser.y, top_z - 8),
                  box(5.1, 1.25, 9, laser.x - 8.05, laser.y, top_z - 3.5),
                  cyl(1.10, 11, laser.x - 8.65, -5.5, top_z - 3.05, Y)))
    return tray.cut(Part.makeCompound(holes)).removeSplitter()


def make_prints(root, sim):
    prints = group(root, "03_Printable_Bambu_A1")
    guard = guard_shape()
    bracket, rod, foot, ferrule = landing_parts(sim)
    for i in range(4):
        guard_pose = sim.visual(f"prop_guard_{i}")
        guard_pose.Base = V(guard_pose.Base.x, guard_pose.Base.y, 0)
        feature(prints, f"Prop_Guard_5in_Full_{i + 1}", guard,
                ORANGE if sim.rotor(i).Base.x > 0 else INDIGO, guard_pose)
        assembly = group(prints, f"Landing_Leg_Assembly_{i + 1}")
        mount_pose = sim.visual(f"landing_leg_arm_mount_{i}")
        feature(assembly, f"Landing_Leg_Bracket_{i + 1}", bracket, INDIGO, mount_pose)
        leg_pose = sim.visual(f"landing_leg_{i}")
        feature(assembly, f"Landing_Carbon_Rod_8mm_{i + 1}", rod, CARBON, leg_pose)
        feature(assembly, f"Landing_Lower_Collar_{i + 1}", ferrule, INDIGO, leg_pose)
        foot_pose = sim.visual(f"rubber_foot_{i}")
        foot_pose.Rotation = mount_pose.Rotation
        feature(assembly, f"Landing_TPU_Foot_{i + 1}", foot, BLACK, foot_pose)
    tray = tray_shape(sim)
    feature(prints, "Sensor_Tray_K230_GC2093_MTF02P_Laser", tray, INDIGO)

    inverted = App.Placement(ORIGIN, App.Rotation(X, 180))
    return {
        "prop_guard_5in_full": guard,
        "landing_leg_bracket": transform(bracket, inverted),
        "landing_tpu_foot": foot,
        "sensor_tray_k230_mtf02p_laser": transform(tray, inverted),
    }


def shell_usb(width, height, depth, radius):
    shell = rounded(width, height, depth, radius)
    opening = rounded(width - 0.66, height - 0.66, depth, radius - 0.28, z=0.55)
    return shell.cut(opening)


def socket(width, depth, height):
    block = rounded(width, depth, height, 0.4)
    return block.cut(rounded(width - 0.9, depth - 0.65, height, 0.25, z=0.45))


def from_visual(parent, sim, name, visual, shape, color):
    return feature(parent, name, shape, color, sim.visual(visual))


def make_power(electronics, sim):
    battery = group(electronics, "Battery_4S_2200mAh_LiPo")
    blank = box(105, 34, 31)
    pack = blank.makeChamfer(1.3, blank.Edges)
    from_visual(battery, sim, "LiPo_Pack_105x34x31", "battery_4s", pack, (0.17, 0.26, 0.37))
    for i in range(2):
        xf = sim.visual(f"battery_strap_{i}_top").Base.x
        belt = box(12, 38, 35.8, xf, 0, 48)
        belt = belt.cut(box(13, 35.4, 32.9, xf, 0, 47.9))
        feature(battery, f"Woven_Battery_Strap_{i + 1}", belt, BLACK)
        buckle = rounded(12.2, 9.8, 1.7, 1.05).cut(rounded(8.8, 5.2, 3, 0.65))
        pose = offset(sim.visual(f"battery_buckle_{i}"), z=0.35)
        feature(battery, f"Strap_Buckle_{i + 1}", buckle, STEEL, pose)
    xt60 = rounded(16, 15, 9, 2.25)
    cavities = [cyl(2.45, 4.8, -8.4, dy, 0, X) for dy in (-3.6, 3.6)]
    # Route the plug past the LoRa shield on the other side of the rear deck.
    xt_pose = offset(sim.visual("xt60_connector"), y=-10, z=0.45)
    feature(battery, "XT60_Yellow_Shell", xt60.cut(Part.makeCompound(cavities)), YELLOW, xt_pose)
    xt_center = xt_pose.Base
    for i, side in enumerate((-1, 1), 1):
        contact = ring(1.75, 1.2, 3.3)
        contact.rotate(ORIGIN, Y, 90)
        feature(battery, f"XT60_Contact_{i}", contact, GOLD,
                placed_at(V(xt_center.x - 7.8, xt_center.y + side * 3.6, xt_center.z)))
    ubec = group(electronics, "UBEC_5V_3A")
    ubec_pose = offset(sim.visual("ubec_5v_3a"), x=3.5)
    sleeve_pose = offset(sim.visual("ubec_end_sleeve"), x=3.5)
    sleeve = rounded(1.15, 13.1, 7.35, 0.35)
    sleeve_local = transform(sleeve, ubec_pose.inverse().multiply(sleeve_pose))
    feature(ubec, "Shielded_Buck_Regulator",
            rounded(29, 14, 8, 1.15).cut(sleeve_local), GUNMETAL, ubec_pose)
    feature(ubec, "Insulated_End_Sleeve", sleeve, BLACK, sleeve_pose)


def placed_at(point):
    return App.Placement(point, App.Rotation())


def make_aio(electronics, sim):
    aio = group(electronics, "FC_MicoAir743v2_AIO")
    pose = sim.visual("controller_board")
    mounts = square_pattern(FC_PATTERN)
    board = drilled(rounded(36, 36, 1.6, 1.35), mounts, 1.55, -3, 3)
    feature(aio, "AIO_PCB_36x36_25p5_Mounts", board, PCB, pose)
    grommet = lathe([(1.05, -4.1), (2.65, -4.1), (2.86, -3.6),
                     (2.45, -2.6), (2.45, -0.82), (1.54, -0.82),
                     (1.54, 0.80), (2.6, 0.8), (2.6, 1.38), (1.05, 1.38)])
    for i, (x, y) in enumerate(mounts, 1):
        feature(aio, f"AIO_Grommet_{i}", placed(grommet, x, y), BLACK, pose)
        pillar = hex_prism(2.42, 7.4, -11.5).cut(cyl(1.05, 9, z=-12))
        feature(aio, f"AIO_Isolation_Post_{i}", placed(pillar, x, y), STEEL, pose)
    from_visual(aio, sim, "STM32_H743", "aio_stm32h743",
                rounded(9.8, 9.8, 1.8, 0.65), BLACK)
    escs = [rounded(3.5, 4.1, 2.1, 0.33, sign * 9.75, y, 1.85)
            for sign in (-1, 1) for y in (-6.9, -2.3, 2.3, 6.9)]
    feature(aio, "Four_ESC_MOSFET_Banks", Part.makeCompound(escs), GUNMETAL, pose)
    gold_pads = [rounded(1.1, 1.65, 0.16, 0.25, side * 17.3, y, 0.88)
                 for side in (-1, 1) for y in (-10.25, -6.2, -2.15, 2.15, 6.2, 10.25)]
    feature(aio, "Motor_and_Power_Pads", Part.makeCompound(gold_pads), GOLD, pose)
    usb_pose = sim.visual("aio_usb_c")
    usb_pose = offset(usb_pose, x=0.86 / sqrt(2), y=-0.86 / sqrt(2))
    usb_pose.Rotation = App.Rotation(Z, 45) * App.Rotation(X, -90)
    feature(aio, "AIO_USB_C", shell_usb(8.9, 2.9, 6.4, 1.29), STEEL, usb_pose)
    feature(aio, "AIO_USB_C_Tongue", box(6.8, 0.64, 5.9, z=0.30), BLACK, usb_pose)
    feature(aio, "Peripheral_Connector", placed(socket(6.6, 2.4, 2.8), 9.45, 16.75, 2.2),
            WHITE, pose)
    uart_pose = offset(sim.visual("aio_uart_sockets"), x=-0.15 / sqrt(2), y=0.15 / sqrt(2))
    feature(aio, "UART_Connector", socket(3.5, 7.65, 2.8), WHITE, uart_pose)
    sd_shell = box(12, 13.9, 1.58).cut(box(10.95, 13.5, 0.88, 0, -0.4))
    feature(aio, "AIO_microSD_Slot", placed(sd_shell, -1, 11.75, 1.65, 90), STEEL, pose)
    from_visual(aio, sim, "470uF_Low_ESR_Capacitor", "input_capacitor_470uf",
                lathe([(0, -8), (4.6, -8), (5, -7.5), (5, 7.5), (4.6, 8), (0, 8)]), BLACK)
    from_visual(aio, sim, "Capacitor_End_Cap", "input_capacitor_end",
                cyl(4.6, 0.3, z=-0.15), STEEL)


def fpc_solid():
    sections = []
    for x, y, z, angle, tilt, width in (
        (39.5, 12.3, -16.6, 0, 0, 5.75), (39.5, 14.3, -20.7, 0.10, 0.08, 4.0),
        (35.7, 17.7, -24.0, 0.68, 0.10, 3.0), (30, 18.2, -24.4, 1.22, 0.14, 3.0),
        (22, 16.5, -24.4, 1.60, 0.08, 3.0), (12, 14.3, -25.0, 2.00, 0.01, 3.0),
        (6.7, 13.0, -26.7, 2.55, 0, 3.8), (5, 11, -28.95, pi, 0, 5.75),
    ):
        points = [V(x + u * cos(angle), y + u * sin(angle), z + u * tilt + t)
                  for u, t in ((-width, -0.11), (width, -0.11), (width, 0.11), (-width, 0.11))]
        sections.append(Part.makePolygon([*points, points[0]]))
    return Part.makeLoft(sections, True, False, False, 5)


def make_optics(electronics, sim):
    vision = group(electronics, "Board_LushanPi_K230")
    k_pose = sim.visual("k230_pcb")
    k_mounts = [(x, y) for x in (-29.5, 29.5) for y in (-18, 18)]
    k_board = drilled(rounded(70, 45, 1.6, 1.35), k_mounts, 1.25, -2, 2)
    feature(vision, "Lushan_Pi_K230_PCB_70x45x1p6", k_board, PCB, k_pose)
    headers = rounded(50.8, 5.08, 2.1, 0.45, 0, 17.4, 1.85)
    feature(vision, "GPIO_Header_2x20_Housing", headers, BLACK, k_pose)
    pins = [box(0.64, 0.64, 3.9, (i - 9.5) * 2.54, y, 4.85)
            for i in range(20) for y in (16.13, 18.67)]
    feature(vision, "GPIO_40_Gold_Pins_2p54mm", Part.makeCompound(pins), GOLD, k_pose)
    mount_rings = [ring(2.05, 1.25, 0.05, 0.8, x, y) for x, y in k_mounts]
    feature(vision, "K230_Plated_Mounting_Eyes", Part.makeCompound(mount_rings), GOLD, k_pose)
    base = rounded(22, 22, 1.2, 0.55, z=0.6)
    fins = [rounded(0.95, 22, 3.85, 0.30, x, 0, 3.075) for x in range(-10, 11, 2)]
    from_visual(vision, sim, "Finned_Aluminum_Heatsink_11_Fins", "k230_heatsink",
                fuse([base, *fins]), BLACK)
    other_ics = [rounded(w, d, h, 0.5, x, y, 0.8 + h / 2)
                 for x, y, w, d, h in ((-9.5, -0.6, 10, 14, 0.84),
                                       (-23.7, -8, 5.5, 5.5, 1.7),
                                       (-20, 10.6, 3.9, 3.9, 1.16),
                                       (23, 4.4, 10, 10, 1.06))]
    feature(vision, "LPDDR4_and_Peripheral_ICs", Part.makeCompound(other_ics), GUNMETAL, k_pose)
    from_visual(vision, sim, "K230_USB_C_Port", "k230_usb_connector",
                shell_usb(8.9, 3.15, 6.4, 1.48), STEEL)
    from_visual(vision, sim, "K230_USB_C_Tongue", "k230_usb_connector",
                box(6.8, 0.62, 5.9, z=0.30), BLACK)
    host = box(13.2, 6, 12.8).cut(box(12, 4.95, 12.7, z=0.7))
    from_visual(vision, sim, "K230_USB_A_Host", "k230_usb_host", host, STEEL)
    from_visual(vision, sim, "K230_USB_A_Tongue", "k230_usb_host_tongue",
                box(11.5, 11.7, 1.05, y=-0.4), WHITE)
    audio = ring(2.4, 1.76, 4.8, -3.85)
    from_visual(vision, sim, "K230_3p5mm_Audio_Jack", "k230_aux_earphone_barrel", audio, GUNMETAL)
    tf_slot = rounded(12, 13.9, 1.58, 0.55).cut(box(11, 12.3, 0.92, 0, 1.3))
    tf_pose = offset(sim.visual("k230_tf_slot"), y=-2.9, z=0.06)
    feature(vision, "K230_TF_Card_Slot", tf_slot, STEEL, tf_pose)
    card_pose = offset(sim.visual("k230_tf_card"), y=-2.9, z=0.06)
    feature(vision, "TF_Card", rounded(8.42, 10.8, 0.75, 0.35), BLACK, card_pose)
    for label, x, y, count in (("Power", -10, -19.75, 4),
                                ("UART", -33.0, -1.4, 4),
                                ("Peripheral", 29.8, 13.0, 5)):
        feature(vision, f"GH1p25_{label}_Socket", placed(socket(1.25 * count + 1.2, 3.4, 2.3),
                                                        x, y, 1.95), WHITE, k_pose)
    csi = socket(12.5, 2.6, 1.42)
    feature(vision, "CSI_22pin_FPC_Connector", placed(csi, 3.5, -12.3, 1.88), WHITE, k_pose)

    optics = group(electronics, "Camera_GC2093_Module")
    pattern = [(x, y) for x in (-10, 10) for y in (-9.5, 9.5)]
    board = drilled(rounded(25, 24, 1.2, 1.35), pattern, 1.0, -2, 2)
    from_visual(optics, sim, "GC2093_PCB_25x24", "gc2093_pcb", board, PCB)
    lens_housing = rounded(15, 15, 3.4, 0.9, z=-0.05).cut(cyl(6.15, 4.4, z=-2.25))
    from_visual(optics, sim, "M12_Camera_Housing", "k230_camera_housing", lens_housing, BLACK)
    lens = lathe([(4.52, -5.7), (6.23, -5.7), (7.58, -4.45), (7.58, -2.5),
                  (6.12, -2.0), (6.12, 5.15), (4.52, 5.15)])
    lens = lens.cut(cyl(4.66, 1.6, z=-5.8))
    from_visual(optics, sim, "M12_Focus_Lens_Barrel", "k230_lens_ring", lens, GUNMETAL)
    from_visual(optics, sim, "GC2093_Optical_Glass", "k230_lens",
                lathe([(0, -0.62), (4.1, -0.49), (4.65, -0.1), (4.65, 0.56), (0, 0.56)]), GLASS)
    from_visual(optics, sim, "GC2093_FPC_Receptacle", "gc2093_fpc_receptacle",
                rounded(12.5, 2.6, 1.42, 0.38), BLACK)
    feature(optics, "Curved_CSI_22pin_FPC_Ribbon", fpc_solid(), WHITE)


def make_flow_and_laser(electronics, sim):
    flow = group(electronics, "Sensor_MTF02P_Flow_ToF")
    sim_board = sim.visual("mtf02p_exposed_pcb")
    delta = V(FLOW_BOARD_XY[0] - sim_board.Base.x, FLOW_BOARD_XY[1] - sim_board.Base.y, 0)

    def flow_feature(label, visual, shape, color):
        pose = sim.visual(visual)
        pose.Base = pose.Base + delta
        return feature(flow, label, shape, color, pose)

    board = drilled(rounded(21.6, 16, 1.2, 0.8), [(-8.6, -5.9), (8.6, -5.9)], 1.0, -2, 2)
    flow_feature("MTF02P_PCB_21p6x16", "mtf02p_exposed_pcb", board, PCB)
    bezel = lathe([(2.10, -0.79), (3.22, -0.79), (3.74, -0.28),
                   (3.74, 3.34), (3.22, 4.51), (2.10, 4.51)])
    flow_feature("Flow_Optical_Bezel", "flow_recessed_bezel", bezel, BLACK)
    flow_feature("Flow_Lens_Glass", "flow_window", cyl(2.10, 0.70, z=-0.25), GLASS)
    tof = rounded(3.6, 6.55, 1.5, 0.38).cut(
        Part.makeCompound([cyl(0.91, 2, 0, y, -1.1) for y in (-1.32, 1.32)]))
    flow_feature("ToF_Transmitter_Receiver", "mtf02p_tof_package", tof, GUNMETAL)
    glass = Part.makeCompound([cyl(0.89, 0.28, 0, y, -0.12) for y in (-1.32, 1.32)])
    flow_feature("ToF_IR_Windows", "tof_window", glass, GLASS)
    plug = socket(6.5, 3.55, 2.3)
    plug.rotate(ORIGIN, X, 180)
    flow_feature("MTF02P_GH1p25_4pin", "mtf02p_gh125_4p", plug, WHITE)
    flow_feature("MTF02P_Controller", "mtf02p_controller",
                 rounded(3.55, 3.55, 0.75, 0.3, z=-0.015), BLACK)

    laser = group(electronics, "Laser_5V_Red_Dot")
    case = lathe([(3.5, -13), (5.75, -13), (6.0, -12.65),
                  (6.0, 12.45), (5.65, 13), (3.5, 13)])
    from_visual(laser, sim, "Laser_Brass_Barrel", "laser_pointer_case", case, GOLD)
    focus = lathe([(2.2, -3), (5.50, -3), (6.0, -2.5), (6.0, -0.15),
                   (5.80, 0.05), (5.48, 0.05), (5.48, 3), (2.2, 3)])
    from_visual(laser, sim, "Laser_Focus_Ring_D12", "laser_focus_lock_ring", focus, GUNMETAL)
    from_visual(laser, sim, "Laser_Optical_Aperture", "laser_aperture",
                cyl(2.18, 0.5, z=-0.25), (0.62, 0.08, 0.07))


def make_radio_and_led(electronics, sim):
    radio = group(electronics, "LoRa_E22_400T22S_and_Antenna")
    from_visual(radio, sim, "E22_26x16_RF_PCB", "e22_433mhz_pcb",
                rounded(26, 16, 1.35, 0.6), (0.11, 0.28, 0.24))
    shield_pose = offset(sim.visual("e22_rf_shield"), z=0.075)
    feature(radio, "E22_26x16_EMI_Shield", rounded(26, 16, 2.5, 0.85), STEEL, shield_pose)
    sma_pose = offset(sim.visual("e22_antenna_connector"), z=1)
    sma = hex_prism(3.4, 5.25, -4).cut(cyl(1.2, 7, z=-5))
    feature(radio, "SMA_Hex_Bulkhead", sma, GOLD, sma_pose)
    antenna_pose = offset(sim.visual("e22_stub_antenna"), z=1)
    antenna = lathe([(0, -18), (2.6, -18), (3.4, -17.0), (3.4, -11.0),
                     (3.0, -10.0), (2.7, 16.3), (2.1, 18), (0, 18)])
    sma_local = transform(hex_prism(3.4, 5.25, -4), antenna_pose.inverse().multiply(sma_pose))
    feature(radio, "433MHz_Stub_Antenna", antenna.cut(sma_local), BLACK, antenna_pose)

    receiver = group(electronics, "Receiver_FlySky_iA6B")
    receiver_pose = sim.visual("fs_ia6b_receiver")
    port_pose = sim.visual("fs_ia6b_port_frame")
    port = transform(box(1.8, 24.8, 8.9), receiver_pose.inverse().multiply(port_pose))
    feature(receiver, "FlySky_iA6B_Housing", rounded(47, 26.2, 15, 2.8).cut(port),
            BLACK, receiver_pose)
    from_visual(receiver, sim, "FlySky_Port_Bezel", "fs_ia6b_port_frame",
                box(1.8, 24.8, 8.9).cut(box(3, 21, 6.7)), GUNMETAL)
    pins = [box(2.2, 0.58, 0.58, 0, (column - 3.5) * 2.72, row * 2.54)
            for column in range(8) for row in (-1, 0, 1)]
    from_visual(receiver, sim, "FlySky_Signal_Header", "fs_ia6b_pin_bank",
                Part.makeCompound(pins), GOLD)

    led = group(electronics, "Landing_LED_Module")
    from_visual(led, sim, "LED_Mount_Housing", "landing_led_mount",
                rounded(18, 28, 6, 3.0), BLACK)
    from_visual(led, sim, "Landing_LED_Diffuser", "landing_indicator_led",
                rounded(8.7, 20.7, 2.5, 1.5), (0.86, 0.91, 0.61))


def make_electronics(root, sim):
    electronics = group(root, "04_Electronics_and_Battery")
    make_power(electronics, sim)
    make_aio(electronics, sim)
    make_optics(electronics, sim)
    make_flow_and_laser(electronics, sim)
    make_radio_and_led(electronics, sim)


def export_prints(shapes):
    directory = OUTPUT / "printable_bambu_a1"
    directory.mkdir(exist_ok=True)
    for name, shape in shapes.items():
        flat = placed(shape, z=-shape.optimalBoundingBox(False).ZMin)
        if not flat.isValid() or len(flat.Solids) != 1 or flat.Volume <= 0:
            raise RuntimeError(f"{name} is not a single valid printable solid")
        bounds = flat.optimalBoundingBox(False)
        if max(bounds.XLength, bounds.YLength, bounds.ZLength) > PRINT_BED:
            raise RuntimeError(f"{name} exceeds the A1 build volume")
        flat.exportStep(str(directory / f"{name}.step"))
        mesh = MeshPart.meshFromShape(Shape=flat, LinearDeflection=0.045,
                                      AngularDeflection=0.10, Relative=False)
        if not mesh.isSolid() or mesh.CountFacets <= 0:
            raise RuntimeError(f"{name} did not tessellate to a watertight mesh")
        mesh.write(str(directory / f"{name}.stl"))


def assembly_leaves(node):
    if hasattr(node, "Group"):
        for child in node.Group:
            if child.Visibility:
                yield from assembly_leaves(child)
    elif hasattr(node, "Shape"):
        yield node


def export_assembly(root, destination):
    # Export the visible structural hierarchy without native construction
    # features. ImportGui transfers the view-provider colors to AP214.
    export_doc = App.newDocument("STEP_Export")
    try:
        export_root = export_doc.addObject("App::DocumentObjectGroup", "UAV")
        export_root.Label = root.Label

        def copy_groups(source, target):
            for child in source.Group:
                if not child.Visibility:
                    continue
                if hasattr(child, "Group"):
                    copy_groups(child, group(target, child.Label))
                elif hasattr(child, "Shape"):
                    feature(target, child.Label, child.Shape, child.ViewObject.ShapeColor[:3])

        copy_groups(root, export_root)
        export_doc.recompute()
        ImportGui.export([export_root], str(destination))
    finally:
        App.closeDocument(export_doc.Name)


def main():
    if not App.GuiUp:
        raise RuntimeError("Run the generator in the FreeCAD GUI to write both color formats")
    sim = Simulation()
    doc = App.newDocument("UAV_5inch_K230")
    doc.Label = "uav_5inch_k230 | 250 mm competition quad"
    backup_count = App.ParamGet("User parameter:BaseApp/Preferences/Document")
    previous_backup_count = backup_count.GetInt("CountBackupFiles", 1)
    try:
        backup_count.SetInt("CountBackupFiles", 0)
        parameters(doc)
        root = doc.addObject("App::DocumentObjectGroup", "UAV_Assembly")
        root.Label = "uav_5inch_k230"
        make_frame(root, sim)
        make_propulsion(root, sim)
        prints = make_prints(root, sim)
        make_electronics(root, sim)
        doc.recompute()
        leaves = list(assembly_leaves(root))
        for obj in leaves:
            if obj.Shape.isNull() or not obj.Shape.isValid() or not obj.Shape.Solids:
                raise RuntimeError(f"Invalid assembly feature {obj.Label}")
            if any(solid.Volume <= 0 for solid in obj.Shape.Solids):
                raise RuntimeError(f"Nonpositive assembly volume in {obj.Label}")
        Gui.activeDocument().activeView().viewAxonometric()
        Gui.activeDocument().activeView().fitAll()
        doc.saveAs(str(OUTPUT / f"{STEM}.FCStd"))
        export_assembly(root, OUTPUT / f"{STEM}.step")
        export_prints(prints)
        print(f"Built {len(leaves)} colored B-Rep components in {OUTPUT}")
        return doc
    finally:
        backup_count.SetInt("CountBackupFiles", previous_backup_count)


if __name__ == "__main__":
    main()

"""User V4 concept rebuilt as a low LDS02RR box/lid and one H-shaped fork.

Only three printed bodies: Box_Base, Box_Lid, LiDAR_Fork. Rebuild after parameter
edits. No Fusion execution by the author; runtime checks deliberately fail on
bad imported geometry, interference, scan occlusion or inadequate sections.
"""

import math
import os

import adsk.core
import adsk.fusion

from . import params, util


def _p(name, value, measure, unit="mm"):
    return ("UNVERIFIED_"+name,value,unit,"UNVERIFIED",measure)


PARAMS = [
    _p("Lidar_Axis_X",75,"Option A turret axis; measure robot placement"),
    _p("Lidar_Axis_Y",0,"Measure turret lateral position"),
    _p("Lidar_Axis_Z",0,"Minimum base-top Z; zero selects lowest safe computed position"),
    _p("Lidar_Yaw_Deg",180,"Model yaw only; configure measured LDS02RR zero angle in driver/TF","deg"),
    _p("Lidar_Scan_Plane_Local_Z",6,"Measure optical scan height above supplied STEP base top"),
    _p("Lidar_Scan_Clearance",15,"Minimum scan height above HUB_CENTER_TOP; measure installed robot"),
    _p("Lidar_Underside_Clearance",5,"Sensor clearance to original robot; intended mounting seats excepted"),
    _p("Lidar_Mount_Clearance",3,"Fork clearance to robot/service keepouts; minimum 3"),
    _p("Lidar_Mount_First_Row",9,"Existing front lattice row index; measure actual Beam X",""),
    _p("Lidar_Mount_Last_Row",11,"Existing front lattice row index; measure actual Beam X",""),
    _p("Lidar_Mount_Column_Pitches",2,"Absolute Y in lattice column pitches; measure physical hole",""),
    _p("Lidar_Mount_Tab_Top_Local_Z",-10,"Supplied STEP bore top; measure physical tab bearing plane"),
    _p("Lidar_Mount_Seat_Local_Z",-21.1,"Supplied base envelope bottom; measure pad underside before printing"),
    _p("Lidar_Mount_Seat_Diameter",10,"Measure contact diameter for integral sensor bosses"),
    _p("Lidar_Mount_M3_Clearance",3.4,"Measure FDM M3 clearance fit"),
    _p("Lidar_Mount_M3_Pilot",2.5,"Measure pilot for tapped lid screw bosses"),
    _p("Lidar_Mount_M3_Head_D",5.5,"Measure actual M3 screw head"),
    _p("Lidar_Mount_M3_Head_H",2,"Measure actual M3 head height"),
    _p("Lidar_Mount_Nut_AF",5.5,"Measure M3 nut across flats"),
    _p("Lidar_Mount_Nut_H",2.4,"Measure M3 nut height"),
    _p("Lidar_Mount_Washer_D",8,"Measure washer OD covering chassis slots"),
    _p("Lidar_Mount_Sensor_Washer_D",6,"Measure small-OD M3 sensor washer; 8 mm OD hits fourth pad housing shoulder"),
    _p("Lidar_Mount_Washer_H",0.6,"Measure washer thickness"),
    _p("Lidar_Chassis_Screw_Length",12,"Stock M3x12 under-head length; check projected tips below chassis nuts"),
    _p("Lidar_Fork_Box_Screw_Length",10,"Stock M3x10 under-head length; tips remain in box clearance bores"),
    _p("Lidar_Sensor_Screw_Length",35,"Stock M3x35; printed fork reliefs clear the 2 mm floor projection"),
    _p("Lidar_Lid_Screw_Length",8,"Stock M3x8; pilot depth remains independently parameterized"),
    _p("Lidar_Wire_Ceiling_Local_Z",-8.8,"Added wiring/plugs near sensor must remain below complete turret band"),
    _p("Lidar_Box_Clearance",1.6,"Measure shell/rotating-part clearance; minimum 1.5"),
    _p("Lidar_Box_Robot_Clearance",1.5,"Rear relieved shell clearance to hub body; fork retains 3 mm"),
    _p("Lidar_Box_Rear_Housing_Local_Bottom",-15.8,"Supplied STL/STEP wide rear flange bottom; measure physical housing"),
    _p("Lidar_Box_Rear_Flange_R",38,"Supplied STL rear projection reaches R38 at native -15.8; measure physical housing"),
    _p("Lidar_Box_Wall",2.4,"Measure FDM enclosure/divider wall; minimum 2.4"),
    _p("Lidar_Box_Floor",5.2,"Floor with 2.6-deep nut traps and >=2.4 mm retaining roofs"),
    _p("Lidar_Box_Lid",4.8,"Lid with recessed heads and >=2.4 mm remaining bearing thickness"),
    _p("Lidar_Box_Turret_Gap",1.5,"Lid top clearance BELOW native turret bottom -7.3; minimum 1.5"),
    _p("Lidar_Box_Main_Opening_R",39.6,"STEP static base radius 38 plus clearance; measure lower housing"),
    _p("Lidar_Box_Motor_Opening_R",18.15,"STEP motor base radius 16.55 plus clearance; includes pulley"),
    _p("Lidar_Box_Pad_Outer_R",7.15,"STEP outer mounting-pad radius; measure actual pads"),
    _p("Lidar_Box_Nut_Trap_AF",5.7,"Measure M3 hex trap fit; target 5.7 AF"),
    _p("Lidar_Box_Nut_Trap_Depth",2.6,"Measure M3 trap depth; insert nuts before fork attachment"),
    _p("Lidar_Box_Lid_Boss_D",11,"Measure lid screw boss diameter; retain >=2.4 mm around recessed head"),
    _p("Lidar_Box_Lid_Recess_Clearance",0.2,"Measure head radial/axial recess fit"),
    _p("Lidar_Box_Lid_Engagement",6,"Measure lid screw engagement in tapped bosses"),
    _p("Lidar_Box_Rear_Lid_X",40,"Measure rear lid bolt row X and housing clearance"),
    _p("Lidar_Box_Rear_Lid_Y_Neg",-43.5,"Measure rear/right lid bolt centre"),
    _p("Lidar_Box_Rear_Lid_Y_Pos",48,"Measure rear/left lid bolt centre"),
    _p("Lidar_Box_Front_Lid_X",174.2,"Measure front lid bolt row outside TB6612 envelope"),
    _p("Lidar_Box_Front_Lid_Y_Neg",-39,"Measure front/right lid bolt centre"),
    _p("Lidar_Box_Front_Lid_Y_Pos",47,"Measure front/left lid bolt centre"),
    _p("Lidar_Box_Port_W",8,"Measure cable neck/strain relief width; lay leads in with lid removed"),
    _p("Lidar_Box_Port_H",4,"Measure rear wire exit height; not a connector-through-hole claim"),
    _p("Lidar_Box_Grove_Y",-18,"Measure rear-facing Grove lead exit Y"),
    _p("Lidar_Box_Power_Y",16,"Measure rear-facing external VM/VCC lead exit Y"),
    _p("Lidar_Box_Vent_W",8,"Measure side ventilation width; 45-degree peaked roof"),
    _p("Lidar_Box_Vent_H",2,"Vent straight side height below its 45-degree roof"),
    _p("Lidar_Box_Vent_Pitch",12,"Measure side vent pitch; style inspired by V4"),
    _p("Lidar_Box_Vent_First_X",92,"Measure side vent row first centre"),
    _p("Lidar_Box_Vent_Floor_Gap",2,"Measure vent bottom clearance above inner floor"),
    _p("Lidar_Box_Bay_Vent_X",154.5,"Local 8 mm peaked vent in +Y wall directly ventilates TB6612 compartment"),
    _p("Lidar_Box_Access_X_1",72,"Preserve successful box's existing tool windows independently of V4 chassis pattern"),
    _p("Lidar_Box_Access_X_2",88,"Preserve successful box's existing tool windows independently of V4 chassis pattern"),
    _p("Lidar_Box_Access_Y",32,"Existing box tool-window Y; these are not the new chassis bolt centres"),
    _p("Lidar_Fork_Thickness",5,"Stiffened H fork flange per print review; minimum 3 mm"),
    _p("Lidar_Fork_Rise",0,"Minimum integral riser height; auto-height follows box placement"),
    _p("Lidar_Fork_Rail_Width",16,"Measure H fork rail width; >=10 mm box overlap"),
    _p("Lidar_Fork_Cross_Width",10,"Measure H crossbar width; minimum 3 mm"),
    _p("Lidar_Fork_Rear_Margin",10,"Measure rail length behind first chassis slot"),
    _p("Lidar_Fork_Overlap",14,"Box attachment pad overlap length; minimum 10 mm"),
    _p("Lidar_Fork_Box_Bolt_X_1",105,"Measure first fork-to-box M3 bolt row"),
    _p("Lidar_Fork_Box_Bolt_X_2",131,"Measure second fork-to-box M3 bolt row"),
    _p("Lidar_Fork_Box_Bolt_Y",32,"Preserve the successful box-to-fork captive-nut pattern"),
    _p("Lidar_Fork_Slot_Length",12,"Overall M3 chassis slot length along X; V4 adjustable-slot style"),
    _p("Lidar_Fork_Access_Gap",0.4,"Measure tool/head access around slots through box floor"),
    _p("Lidar_Fork_Tip_Clearance",0.5,"Axial clearance under projected stock sensor screw tips"),
    _p("Lidar_V4_Front_Hole_X",88,"V4 y=61.454 maps to robot X=88; three holes run rearward at 16 mm pitch"),
    _p("Lidar_V4_Hole_Pitch",16,"USER_V4 measured three-hole pitch; retain even if unverified lattice disagrees"),
    _p("Lidar_V4_Rail_Spacing",96,"USER_V4 measured chassis hole-line separation"),
    _p("Lidar_V4_Hole_D",3.6,"USER_V4 chassis through-hole diameter"),
    _p("Lidar_V4_Counterbore_D",6,"User-specified top counterbore diameter; STL itself has a tapered mouth"),
    _p("Lidar_V4_Counterbore_Depth",2,"Measure top head recess; retain >=3 mm fork below recess"),
    _p("Lidar_V4_Rail_Width",24,"USER_V4 measured chassis-side rail width"),
    _p("Lidar_V4_Foot_Length",61.5,"USER_V4 chassis-side rail length, native Y 53.454..114.954"),
    _p("Lidar_V4_Adjust_Length",24,"User-required adjustment slot long dimension, transverse to fork"),
    _p("Lidar_V4_Adjust_Width",5,"User-required adjustment slot width"),
    _p("Lidar_V4_Adjust_X",40,"V4 slot region moved 3 mm forward to clear hub posts"),
    _p("Lidar_V4_Adjust_Pad_Width",30,"Widened slot eyes retain 3 mm around 24 mm slots"),
    _p("Lidar_V4_Cross_X",46,"Routed H crossbar ahead of hub standoffs and cable descents"),
    _p("Lidar_V4_Rear_Stop_X",25.5,"Shorten V4 rear arms before existing cable descents"),
    _p("Lidar_V4_Rear_Rail_Y",16,"Route shortened rear arms inside hub post lines; original far rail lines were +/-32"),
    _p("Lidar_V4_Rear_Rail_Width",16,"Short routed rear arm width; leaves hub-post clearance"),
    _p("Lidar_V4_Rear_Slot_X",36,"Relocated far-end adjustment slot centre on shortened arms"),
    _p("Lidar_V4_Rear_Slot_Length",14.1714,"V4 paired 3.6 bores spaced 10.5714, joined into an adjustment slot"),
    _p("Lidar_V4_Rear_Slot_Width",3.6,"Preserve V4 far-end bore width"),
    _p("Lidar_V4_Post_Relief_D",12,"Local clearance around actual 6 mm hub mounting posts"),
    _p("TB6612_Board_L",25,"Common breakout size, measure your board"),
    _p("TB6612_Board_W",21,"Common breakout size, measure your board"),
    _p("TB6612_Board_H",4,"Common breakout height excluding headers; measure your board"),
    _p("TB6612_PCB_Thickness",1.6,"Measure PCB thickness"),
    _p("TB6612_Header_H",8,"Measure header height above PCB top"),
    _p("TB6612_Header_W",2.5,"Measure header strip width"),
    _p("TB6612_IC_L",6,"Measure central IC envelope length"),
    _p("TB6612_IC_W",6,"Measure central IC envelope width"),
    _p("TB6612_Screw_Head_D",4.5,"Measure chosen M2.5 screw head"),
    _p("TB6612_Screw_Head_H",1.7,"Measure chosen M2.5 screw head height"),
    _p("TB6612_Screw_Length",4,"Stock M2.5x4; 2.4 mm pilot engagement and 0.6 mm bottom allowance"),
    _p("TB6612_Board_X",154.5,"Measure internal front/left compartment centre X"),
    _p("TB6612_Board_Y",36.5,"Measure internal compartment centre Y"),
    _p("TB6612_Board_Clearance",2.5,"Measure compartment clearance around board"),
    _p("TB6612_Standoff_H",3,"Measure PCB underside clearance"),
    _p("TB6612_Standoff_D",7,"Measure board boss diameter; retain >=2.4 mm around pilot"),
    _p("TB6612_Board_Hole_Pitch",18,"Assumed two mounting holes; verify breakout has this pattern"),
    _p("TB6612_Board_Hole_D",2.8,"Measure assumed M2.5 PCB clearance holes"),
    _p("TB6612_Board_Pilot",2,"Measure pilot in printed board bosses"),
    _p("TB6612_Bay_Rear_X",138,"Measure compartment divider X; clear sensor housing webs"),
    _p("TB6612_Bay_Inner_Y",21.5,"Measure divider Y; clear hanging motor"),
    _p("Lidar_Check_Ray_Step",0.5,"Radial point-containment sample spacing; <=0.5 mm"),
    _p("Lidar_Check_Window_Margin",1.3,"Measure optical window; sample inside native turret -7.3..18.5"),
    _p("Lidar_Check_Mesh_Tolerance",0.05,"Mesh surface tolerance for print-area report, mm"),
]


def _bounds(body):
    bb = body.boundingBox
    return (tuple(getattr(bb.minPoint, k) * 10 for k in "xyz"),
            tuple(getattr(bb.maxPoint, k) * 10 for k in "xyz"))


def _overlap(a, b, margin=0):
    return all(min(a[1][i], b[1][i] + margin) >
               max(a[0][i], b[0][i] - margin) + 1e-5 for i in range(3))


def _in_radius(bb, x, y, radius=300):
    # Nearest point of XY rectangle, not its centre: includes large cable bboxes.
    dx = max(bb[0][0] - x, 0, x - bb[1][0])
    dy = max(bb[0][1] - y, 0, y - bb[1][1])
    return dx * dx + dy * dy <= radius * radius


def _xy_overlap(a, b):
    return all(min(a[1][i], b[1][i]) > max(a[0][i], b[0][i]) + 1e-6 for i in (0, 1))


def _rotate_xy(x, y, yaw):
    return (x*math.cos(yaw)-y*math.sin(yaw), x*math.sin(yaw)+y*math.cos(yaw))


def _rotated_bounds(bb, yaw, x=0, y=0):
    corners = [_rotate_xy(px,py,yaw) for px in (bb[0][0],bb[1][0])
               for py in (bb[0][1],bb[1][1])]
    return ((x+min(p[0] for p in corners),y+min(p[1] for p in corners),bb[0][2]),
            (x+max(p[0] for p in corners),y+max(p[1] for p in corners),bb[1][2]))


def _placement(prior, keepouts, native_parts, yaw, ax, ay, hub_z, v):
    """Lowest Z satisfying per-part footprint clearance and the hub scan target.

    Service keepouts outside the rotated footprint do not lift the sensor.
    Different native bottoms matter: the forward motor hangs beyond the web,
    whereas the low PCB connector still overhangs a real part of the web.
    """
    local_scan = v["UNVERIFIED_Lidar_Scan_Plane_Local_Z"]
    az = max(v["UNVERIFIED_Lidar_Axis_Z"], hub_z+v["UNVERIFIED_Lidar_Scan_Clearance"]-local_scan)
    in_scan = [(name,bb) for name,bb,_ in prior if _in_radius(bb,ax,ay)]
    high_name,high_bb = max(in_scan,key=lambda p:p[1][1][2])
    az = max(az,high_bb[1][2]+v["UNVERIFIED_Lidar_Mount_Clearance"]-local_scan)
    underneath = [(name,bb) for name,bb,_ in prior]
    underneath += [("keepout/"+name,bb) for name,bb in keepouts.items()]
    limiting = "hub scan clearance"
    for part_name,part in native_parts:
        footprint = _rotated_bounds(part,yaw,ax,ay)
        for name,bb in underneath:
            if _xy_overlap(footprint,bb):
                needed = bb[1][2]+v["UNVERIFIED_Lidar_Underside_Clearance"]-part[0][2]
                if needed > az:
                    az,limiting = needed,part_name+" above "+name
    return az,limiting,high_name,high_bb[1][2]


def _records(ctx, excluded=()):
    out = []
    for name, occ in ctx.occ.items():
        if name in excluded:
            continue
        for body in occ.component.bRepBodies:
            if body.isSolid:
                out.append((name + "/" + body.name, _bounds(body),
                            body.createForAssemblyContext(occ)))
    return out


def _finish(body, name, color=(55, 112, 135)):
    body.name = name
    util.tag(body, "status", "PRELIMINARY")
    util.color(body, color, "LiDAR_%d_%d_%d" % color)
    return body


def _bores(bodies):
    """Concave vertical cylindrical faces, expressed in native model mm."""
    out = []
    for body in bodies:
        for face in body.faces:
            cyl = adsk.core.Cylinder.cast(face.geometry)
            if cyl and face.isParamReversed and abs(cyl.axis.z) > 0.99999:
                p = cyl.origin
                out.append((p.x * 10, p.y * 10, cyl.radius * 10, _bounds(face)))
    return out


def _import_sensor(occ, tab_top):
    # ImportManager belongs to Application, not Design (checked in shipped stubs).
    manager = util.app().importManager
    path = os.path.join(os.path.dirname(os.path.dirname(__file__)), "LDS02RR_LiDAR.step")
    options = manager.createSTEPImportOptions(path)
    options.isViewFit = False
    if not manager.importToTarget(options, occ.component):
        raise RuntimeError("lidar_mount: STEP import failed: " + path)
    comp = occ.component
    # A STEP translator may insert a product wrapper. Flatten only imported
    # bodies, preserving placement; no assembly occurrence transform is changed.
    descendants = list(comp.allOccurrences)
    for child in descendants:
        for body in list(child.bRepBodies):
            if body.moveToComponent(occ) is None:
                raise RuntimeError("lidar_mount: could not flatten imported STEP body")
    for i in range(comp.occurrences.count - 1, -1, -1):
        comp.occurrences.item(i).deleteMe()
    bodies = list(comp.bRepBodies)
    if not bodies:
        raise RuntimeError("lidar_mount: STEP imported no BRep bodies")
    lo = tuple(min(_bounds(b)[0][i] for b in bodies) for i in range(3))
    hi = tuple(max(_bounds(b)[1][i] for b in bodies) for i in range(3))
    if not (-72 < lo[0] < -67 and 35 < hi[0] < 40 and -37 < lo[2] < -34 and 18 < hi[2] < 20):
        raise ValueError("lidar_mount: unexpected STEP units/frame/envelope; inspect before mounting")
    tabs = []
    for x, y, r, bb in _bores(bodies):
        if 1 < r < 3 and math.hypot(x, y) > 35 and abs(bb[1][2] - tab_top) < 0.1:
            if not any(math.hypot(x - p[0], y - p[1]) < 0.05 for p in tabs):
                tabs.append((x, y, bb[0][2], bb[1][2], r))
    if len(tabs) != 4:
        raise ValueError("lidar_mount: expected four outer tab bores; found %d. Inspect imported faces." % len(tabs))
    tabs.sort(key=lambda p: (p[0], p[1]))
    part_names = {
        "body1": "Rotating_Turret", "body2": "Turret_Centre_Cap",
        "body3": "Base_Housing_And_Mounting_Pads", "body4": "Motor_Axis_Cap",
        "body5": "Motor_Can", "body6": "Underside_PCB",
        "body7": "Lower_Connector", "body8": "Upper_Connector",
    }
    for i, body in enumerate(bodies, 1):
        imported_name = body.name
        suffix = part_names.get(imported_name.lower().replace(" ", ""),
                                "Imported_Part_%02d_%s" % (i, imported_name))
        body.name = "LDS02RR_" + suffix
        util.tag(body, "status", "MODEL_DERIVED")
        util.tag(body, "source", "Supplied LDS02RR_LiDAR.step; physical dimensions unverified")
        util.tag(body, "imported_name", imported_name)
    return bodies, (lo, hi), tabs


def _mount_holes(ctx, m):
    """Preserve the user's 96 x (16+16) V4 pattern; audit actual model bores."""
    v = ctx.v
    front = v["UNVERIFIED_Lidar_V4_Front_Hole_X"]
    pitch = v["UNVERIFIED_Lidar_V4_Hole_Pitch"]
    half = v["UNVERIFIED_Lidar_V4_Rail_Spacing"]/2
    holes = [(front-i*pitch,sign*half) for sign in (-1,1) for i in range(3)]
    bores = _bores(list(ctx.occ["Beam_X_Main_Plate"].component.bRepBodies))
    missing = []
    for x,y in holes:
        if not any(math.hypot(b[0]-x,b[1]-y)<.05 and
                   abs(b[3][1][2]-params.plate_top_z(v))<.05 and
                   abs(2*b[2]-v["UNVERIFIED_Hole_Grid_Diameter"])<.05 for b in bores):
            missing.append((x,y))
    ctx.note("V4 chassis pattern preserved: %s; modeled lattice matches %d/6. "
             "16 mm along X uses alternate odd 8 mm rows; Y=+/-48 uses the 16 mm column pitch. "
             "Physical chassis remains UNVERIFIED. Missing modeled holes: %s" %
             (repr(holes),6-len(missing),repr(missing)))
    if missing:
        ctx.note("V4 is the user's field-tested pattern. It was not changed to fit the unverified lattice; "
                 "resolve any chassis solid interference by measuring/updating the lattice model.")
    return holes


def _nut(comp, x, y, z, m, name):
    sk = util.sketch(comp, name=name + "_hex")
    r = m("Nut_AF") / math.sqrt(3)
    util.polyline(sk, [(x + r * math.cos(i * math.pi / 3),
                        y + r * math.sin(i * math.pi / 3), 0) for i in range(6)])
    util.circle(sk, (x, y, 0), 1.5)  # M3 nominal, selected hardware, not OhStem fact.
    body = util.extrude(comp, util.outer_profile(sk), m("Nut_H"), start=z).bodies.item(0)
    return _finish(body, name, (165, 170, 175))


def _washer(comp, x, y, z, m, name, diameter=None):
    sk = util.sketch(comp, name=name + "_ring")
    util.circle(sk, (x, y, 0), (m("Washer_D") if diameter is None else diameter) / 2)
    util.circle(sk, (x, y, 0), m("M3_Clearance") / 2)
    body = util.extrude(comp, util.outer_profile(sk), m("Washer_H"), start=z).bodies.item(0)
    return _finish(body, name, (165, 170, 175))


def _screw(comp, x, y, tip, bearing, m, name, diameter=3, head_d=None, head_h=None):
    if tip >= bearing:
        raise ValueError("lidar_mount: screw tip must be below head bearing face")
    body = util.cylinder(comp, (x, y, tip), (x, y, bearing), diameter / 2).bodies.item(0)
    head_d = m("M3_Head_D") if head_d is None else head_d
    head_h = m("M3_Head_H") if head_h is None else head_h
    util.cylinder(comp, (x, y, bearing), (x, y, bearing + head_h),
                  head_d / 2, op="join", participants=[body])
    return _finish(body, name, (165, 170, 175))


def _check_robot_interference(ctx, new_occurrences, prior):
    """AABB broad phase, exact Fusion BRep interference against existing parts.

    This avoids rejecting a relieved enclosure or curved cable by its large bbox.
    Coincident bearing faces are allowed; solid overlap is not.
    """
    count = 0
    for occ in new_occurrences:
        for body in occ.component.bRepBodies:
            proxy = body.createForAssemblyContext(occ)
            bb = _bounds(body)
            for name, old_bb, old_body in prior:
                if not _overlap(bb, old_bb):
                    continue
                inp = ctx.design.createInterferenceInput(util.collection([proxy, old_body]))
                inp.areCoincidentFacesIncluded = False
                results = ctx.design.analyzeInterference(inp)
                if results is None:
                    raise RuntimeError("lidar_mount: Fusion interference analysis failed")
                count += 1
                if results.count:
                    raise ValueError("lidar_mount: %s/%s intersects %s" %
                                     (occ.component.name, body.name, name))
    return count


def _xz(comp, points, y0, y1, body, op="cut"):
    sk = util.sketch(comp,"XZ",name="Box_Profile_"+op)
    util.polyline(sk,[(x,0,z) for x,z in points])
    ny = util.sketch_normal(sk).y
    return util.extrude(comp,sk.profiles.item(0),(y1-y0)*ny,start=y0*ny,
                        op=op,participants=[body])


def _hex_cut(comp,x,y,z,depth,af,body):
    sk = util.sketch(comp,name="M3_Hex_Trap_5_7_AF")
    r = af/math.sqrt(3)
    util.polyline(sk,[(x+r*math.cos(i*math.pi/3),y+r*math.sin(i*math.pi/3),0)
                      for i in range(6)])
    util.extrude(comp,sk.profiles.item(0),depth,start=z,op="cut",participants=[body])


def _slot_cut(comp,x,y,z,height,length,width,body):
    if length <= width:
        raise ValueError("lidar_mount: overall slot length must exceed its width")
    sk = util.sketch(comp,name="Adjustable_M3_Slot")
    d = (length-width)/2
    util.slot(sk,(x-d,y,0),(x+d,y,0),width)
    util.extrude(comp,sk.profiles.item(0),height,start=z,op="cut",participants=[body])


def _up_screw(comp,x,y,head_top,tip,m,name):
    body = util.cylinder(comp,(x,y,head_top),(x,y,tip),1.5).bodies.item(0)
    util.cylinder(comp,(x,y,head_top-m("M3_Head_H")),(x,y,head_top),m("M3_Head_D")/2,
                  op="join",participants=[body])
    return _finish(body,name,(165,170,175))


def _tangent_quad(a,b):
    """External tangent bridge between two relief circles (x,y,r), in mm."""
    dx,dy = b[0]-a[0],b[1]-a[1]
    d = math.hypot(dx,dy)
    if d <= abs(a[2]-b[2])+1e-8:
        return None
    ux,uy = dx/d,dy/d
    k = (a[2]-b[2])/d
    s = math.sqrt(max(0,1-k*k))
    normals = [(ux*k-sign*uy*s,uy*k+sign*ux*s) for sign in (-1,1)]
    pa = [(a[0]+a[2]*nx,a[1]+a[2]*ny) for nx,ny in normals]
    pb = [(b[0]+b[2]*nx,b[1]+b[2]*ny) for nx,ny in normals]
    return [pa[0],pb[0],pb[1],pa[1]]


def _plan(ctx,native_bb,tabs,native_parts,yaw,prior,m,b,f,t):
    v = ctx.v
    ax,ay = v["UNVERIFIED_Lidar_Axis_X"],v["UNVERIFIED_Lidar_Axis_Y"]
    sensor_bb = _rotated_bounds(native_bb,yaw,ax,ay)
    world_tabs = []
    for x,y,low,high,r in tabs:
        rx,ry = _rotate_xy(x,y,yaw)
        world_tabs.append((ax+rx,ay+ry,low,high,r))
    gap,wall = b("Clearance"),b("Wall")
    inner_x = min(sensor_bb[0][0]-gap,min(p[0]-b("Pad_Outer_R")-gap for p in world_tabs))
    outer_x = inner_x-wall
    xmin_y = min(sensor_bb[0][1]-gap-wall,min(p[1]-b("Pad_Outer_R")-gap-wall for p in world_tabs))
    xmax_y = max(sensor_bb[1][1]+gap+wall,max(p[1]+b("Pad_Outer_R")+gap+wall for p in world_tabs),
                 t("Board_Y")+t("Board_W")/2+t("Board_Clearance")+wall)
    front = max(sensor_bb[1][0]+gap+wall,
                t("Board_X")+t("Board_L")/2+t("Board_Clearance")+wall)
    hub = ctx.keepouts["HUB_BODY"]
    # A 45-degree relieved rear wall fits the fixed X=75 option without a
    # straight rectangular rear wall intersecting the hub. Its inner slope is
    # offset by wall*sqrt(2), preserving actual NORMAL wall thickness.
    guard_x = hub[1][0]+b("Robot_Clearance")
    ramp_z = hub[1][2]+b("Robot_Clearance")
    hood = outer_x < guard_x
    az,limiting,_,_ = _placement(prior,ctx.keepouts,native_parts,yaw,ax,ay,
                                ctx.anchors["HUB_CENTER_TOP"]["p"][2],v)
    floor_local = native_bb[0][2]-gap-b("Floor")
    fork_bottom = params.plate_top_z(v)
    structural = fork_bottom+f("Thickness")+f("Rise")-floor_local
    if structural > az:
        az,limiting = structural,"fork flange + enclosure floor + connector clearance"
    if hood:
        # The R38 rear flange reaches native -15.8, below the tab top -10.
        # Clearance from the 45-degree inner wall is measured
        # along its NORMAL: x_world + z_world >= plane + sqrt(2)*gap.
        rear_flange_x = ax-b("Rear_Flange_R")
        hood_min = max(ramp_z+guard_x+math.sqrt(2)*(wall+gap)-rear_flange_x-b("Rear_Housing_Local_Bottom"),
                       ramp_z+guard_x-outer_x+7.3+b("Turret_Gap")+b("Lid"))
        if hood_min > az:
            az,limiting = hood_min,"45-degree rear hood with normal-thickness wall"
    # Use local FACE envelopes for existing cables: a curved harness's whole
    # bbox must not turn its remote high connector into a front obstruction.
    floor_xy = ((max(outer_x,guard_x) if hood else outer_x,xmin_y,0),(front,xmax_y,0))
    for name,bb,body in prior:
        if not _xy_overlap(floor_xy,bb):
            continue
        for face in body.faces:
            fb = _bounds(face)
            if _xy_overlap(floor_xy,fb):
                needed = fb[1][2]+b("Robot_Clearance")-floor_local
                if needed > az:
                    az,limiting = needed,"enclosure floor above "+name
    floor_z = az+floor_local
    top_z = az-7.3-b("Turret_Gap")  # supplied turret bottom is native -7.3
    return dict(ax=ax,ay=ay,az=az,tabs=world_tabs,sensor=sensor_bb,
                outer_x=outer_x,inner_x=inner_x,front=front,y0=xmin_y,y1=xmax_y,
                guard_x=guard_x,ramp_z=ramp_z,hood=hood,floor=floor_z,
                inner_floor=floor_z+b("Floor"),lid_top=top_z,rim=top_z-b("Lid"),
                seat=az+m("Seat_Local_Z"),scan=az+v["UNVERIFIED_Lidar_Scan_Plane_Local_Z"],
                fork_bottom=fork_bottom,limiting=limiting)


def _body_records(occ):
    return [(occ.component.name+"/"+body.name,_bounds(body),body.createForAssemblyContext(occ))
            for body in occ.component.bRepBodies if body.isSolid]


def _build_fork(ctx,occ,fast,holes,p,m,b,f):
    comp = occ.component
    v4 = lambda key:ctx.v["UNVERIFIED_Lidar_V4_"+key]
    yy,width = v4("Rail_Spacing")/2,v4("Rail_Width")
    front_foot = v4("Front_Hole_X")+8  # V4 first hole is 8 mm from rail end.
    rear_foot = front_foot-v4("Foot_Length")
    by = f("Box_Bolt_Y")
    bolts = [(x,sign*by) for x in (f("Box_Bolt_X_1"),f("Box_Bolt_X_2")) for sign in (-1,1)]
    front = max(x for x,y in bolts)+f("Overlap")/2
    z0,z1 = p["fork_bottom"],p["fork_bottom"]+f("Thickness")
    # At Y beyond the hole lines the wide V4 rail crosses above the front
    # motors. A 1 mm underside rebate retains 4 mm of the 5 mm flange and
    # gives the modeled motor the full 3 mm clearance, without lifting the box.
    motor_keys = [key for key in ctx.keepouts if key.startswith("MOTOR_")]
    edge = min(min(abs(bb[0][1]),abs(bb[1][1])) for key,bb in ctx.keepouts.items() if key in motor_keys)
    transition = edge-ctx.v["UNVERIFIED_Lidar_Mount_Clearance"]
    rebate_z = max(z0,max(ctx.keepouts[key][1][2] for key in motor_keys)+ctx.v["UNVERIFIED_Lidar_Mount_Clearance"])
    body = None

    def piece(a,c):
        nonlocal body
        for key,bb in ctx.keepouts.items():
            if _overlap((a,c),bb,ctx.v["UNVERIFIED_Lidar_Mount_Clearance"]):
                raise ValueError("lidar_mount: V4 fork piece violates keepout "+key)
        feat = util.box(comp,a,c,op="join" if body else "new",participants=[body] if body else None)
        if body is None:
            body = feat.bodies.item(0)

    def plate(xa,xb,ya,yb):
        cuts = sorted(set([ya,yb]+[q for q in (-transition,transition) if ya<q<yb]))
        for low,high in zip(cuts,cuts[1:]):
            bottom = rebate_z if abs((low+high)/2)>transition else z0
            if z1-bottom < 3-1e-6:
                raise ValueError("lidar_mount: wide V4 motor relief leaves less than 3 mm flange")
            piece((xa,low,bottom),(xb,high,z1))

    # Start with a crossbar so every rail, slot eye and routed arm joins one body.
    cross = v4("Cross_X")
    pad_half = v4("Adjust_Pad_Width")/2
    plate(cross-f("Cross_Width")/2,cross+f("Cross_Width")/2,-yy-pad_half,yy+pad_half)
    for sign in (-1,1):
        y = sign*yy
        plate(rear_foot,front_foot,y-width/2,y+width/2)
        eye_half = (v4("Adjust_Width")+6)/2  # 3 mm ligaments on both X sides.
        plate(v4("Adjust_X")-eye_half,v4("Adjust_X")+eye_half,y-pad_half,y+pad_half)
        # Front doglegs preserve the successful box's +/-32 captive-nut rows.
        ya,yb = sorted((sign*(by-f("Rail_Width")/2),sign*(yy+width/2)))
        plate(v4("Front_Hole_X"),f("Box_Bolt_X_1")+f("Overlap")/2,ya,yb)
        sy = sign*by
        plate(front_foot,front,sy-f("Rail_Width")/2,sy+f("Rail_Width")/2)
        # Full V4 rear arms intersect the -50 hub mounts and cable descents.
        # Shortened arms run inside the +/-30 post lines and stop at X=25.5.
        ry = sign*v4("Rear_Rail_Y")
        plate(v4("Rear_Stop_X"),cross+f("Cross_Width")/2,
              ry-v4("Rear_Rail_Width")/2,ry+v4("Rear_Rail_Width")/2)
    for x,y in bolts:
        if p["floor"] > z1+1e-6:
            piece((x-f("Overlap")/2,y-f("Rail_Width")/2,z1),
                  (x+f("Overlap")/2,y+f("Rail_Width")/2,p["floor"]))
        util.cylinder(comp,(x,y,z0),(x,y,p["floor"]),m("M3_Clearance")/2,op="cut",participants=[body])
        bearing = z0-m("Washer_H")
        _washer(fast.component,x,y,bearing,m,"Fork_Box_Washer_%s_%s" % (x,y))
        tip = bearing+ctx.v["UNVERIFIED_Lidar_Fork_Box_Screw_Length"]
        if not p["floor"]+m("Nut_H") <= tip < p["inner_floor"]:
            raise ValueError("lidar_mount: stock fork-box screw does not fit captive-nut stack")
        _up_screw(fast.component,x,y,bearing,tip,m,"Fork_Box_M3x10_%s_%s" % (x,y))
        _nut(fast.component,x,y,p["floor"],m,"Fork_Box_Nut_%s_%s" % (x,y))
    for i,(x,y) in enumerate(holes,1):
        util.cylinder(comp,(x,y,z0),(x,y,z1),v4("Hole_D")/2,op="cut",participants=[body])
        bearing = z1-v4("Counterbore_Depth")
        if v4("Counterbore_Depth") < m("M3_Head_H") or bearing-z0 < 3-1e-6:
            raise ValueError("lidar_mount: V4 counterbore must seat head and retain 3 mm flange")
        util.cylinder(comp,(x,y,bearing),(x,y,z1),v4("Counterbore_D")/2,op="cut",participants=[body])
        tip = bearing-ctx.v["UNVERIFIED_Lidar_Chassis_Screw_Length"]
        if tip > params.plate_bottom_z(ctx.v)-m("Nut_H"):
            raise ValueError("lidar_mount: stock chassis screw does not fully engage nut")
        _screw(fast.component,x,y,tip,bearing,m,"V4_Chassis_M3x12_%d" % i)
        _nut(fast.component,x,y,params.plate_bottom_z(ctx.v)-m("Nut_H"),m,"V4_Chassis_Nut_%d" % i)
        ctx.anchor("LIDAR_MOUNT_HOLE_%d" % i,(x,y,z0),(0,0,-1),
                   "USER_V4 six-hole chassis pattern: 3.6 through / 6 top counterbore")
    for sign in (-1,1):
        sk = util.sketch(comp,name="V4_24x5_Adjustment_Slot")
        d = (v4("Adjust_Length")-v4("Adjust_Width"))/2
        y = sign*yy
        util.slot(sk,(v4("Adjust_X"),y-d,0),(v4("Adjust_X"),y+d,0),v4("Adjust_Width"))
        util.extrude(comp,sk.profiles.item(0),f("Thickness"),start=z0,op="cut",participants=[body])
        _slot_cut(comp,v4("Rear_Slot_X"),sign*v4("Rear_Rail_Y"),z0,f("Thickness"),
                  v4("Rear_Slot_Length"),v4("Rear_Slot_Width"),body)
    # Relieve the near hub posts; this does not move any V4 mounting hole.
    for key in ("HUB_HOLE_3","HUB_HOLE_4"):
        x,y,_ = ctx.anchors[key]["p"]
        util.cylinder(comp,(x,y,z0),(x,y,z1),v4("Post_Relief_D")/2,op="cut",participants=[body])
    # Stock M3x35 sensor screws extend 2 mm below the box floor. Where those
    # tips pass over a rail, a blind printed pocket retains >=3 mm underneath.
    for x,y,_,tab_top,_ in p["tabs"]:
        tip = p["az"]+tab_top+m("Washer_H")-ctx.v["UNVERIFIED_Lidar_Sensor_Screw_Length"]
        state = body.pointContainment(util.P3(x,y,z1-.01))
        if state == adsk.fusion.PointContainment.UnknownPointContainment:
            raise RuntimeError("lidar_mount: unknown fork containment while checking stock sensor screw tip")
        if state in (adsk.fusion.PointContainment.PointInsidePointContainment,adsk.fusion.PointContainment.PointOnPointContainment) and tip<z1:
            bottom = tip-f("Tip_Clearance")
            if bottom-z0 < 3:
                raise ValueError("lidar_mount: sensor stock screw projection needs shortening or a thicker fork")
            util.cylinder(comp,(x,y,bottom),(x,y,z1),m("M3_Clearance")/2,op="cut",participants=[body])
    _finish(body,"LiDAR_Fork",(205,106,35))
    util.tag(body,"box_overlap_mm",min(f("Rail_Width"),f("Overlap")))
    ctx.note("V4 rear route: original far arms to X~-72.8 would cross hub standoffs/cables. "
             "Rear tips shortened to X=%.3f, lines routed at Y=+/-%.3f; far slots %.4fx%.3f at X=%.3f. "
             "24x5 eye slots at X=%.3f, Y=+/-48; motor underside relief %.3f mm. "
             "The six 96x(16+16) chassis hole centres are unchanged." %
             (v4("Rear_Stop_X"),v4("Rear_Rail_Y"),v4("Rear_Slot_Length"),v4("Rear_Slot_Width"),
              v4("Rear_Slot_X"),v4("Adjust_X"),rebate_z-z0))
    return body,bolts


def _build_enclosure(ctx,occ,board,fast,holes,box_bolts,p,m,b,f,t,yaw):
    comp = occ.component
    base = util.box(comp,(p["outer_x"],p["y0"],p["floor"]),
                    (p["front"],p["y1"],p["rim"])).bodies.item(0)
    wall = b("Wall")
    if p["hood"]:
        x,g,z = p["outer_x"],p["guard_x"],p["ramp_z"]
        if p["floor"] < z+g-x:
            boundary = max(x,min(g,g-(p["floor"]-z)))
            outer_cut = [(x,p["floor"]),(boundary,p["floor"])]
            if z > p["floor"]:
                outer_cut.append((g,z))
            outer_cut.append((x,z+g-x))
            _xz(comp,outer_cut,p["y0"],p["y1"],base)
        lower = g+wall
        start = z+(math.sqrt(2)-1)*wall
        end = z+g+math.sqrt(2)*wall-p["inner_x"]
        top = max(p["rim"],end)+1
        rear_floor = max(p["inner_x"],min(lower,g+math.sqrt(2)*wall-(p["inner_floor"]-z)))
        cavity = [(rear_floor,p["inner_floor"]),(p["front"]-wall,p["inner_floor"]),
                  (p["front"]-wall,top),(p["inner_x"],top)]
        if p["inner_floor"] < end:
            cavity.append((p["inner_x"],end))
        if p["inner_floor"] < start:
            cavity.append((lower,start))
        _xz(comp,cavity,p["y0"]+wall,p["y1"]-wall,base)
    else:
        util.box(comp,(p["inner_x"],p["y0"]+wall,p["inner_floor"]),
                 (p["front"]-wall,p["y1"]-wall,p["rim"]),op="cut",participants=[base])
    lid = util.box(comp,(p["outer_x"],p["y0"],p["rim"]),
                   (p["front"],p["y1"],p["lid_top"])).bodies.item(0)
    # Four corner ear/boss positions are outside the sensor and board. All
    # bosses start on the same flat base bed face; lid ears share its flat bed.
    lid_holes = [(b("Rear_Lid_X"),b("Rear_Lid_Y_Neg")),(b("Rear_Lid_X"),b("Rear_Lid_Y_Pos")),
                 (b("Front_Lid_X"),b("Front_Lid_Y_Neg")),(b("Front_Lid_X"),b("Front_Lid_Y_Pos"))]
    for i,(x,y) in enumerate(lid_holes,1):
        for target,z0,z1 in ((base,p["floor"],p["rim"]),(lid,p["rim"],p["lid_top"])):
            util.cylinder(comp,(x,y,z0),(x,y,z1),b("Lid_Boss_D")/2,op="join",participants=[target])
        util.cylinder(comp,(x,y,p["rim"]-b("Lid_Engagement")),(x,y,p["rim"]),m("M3_Pilot")/2,
                      op="cut",participants=[base])
        util.cylinder(comp,(x,y,p["rim"]),(x,y,p["lid_top"]),m("M3_Clearance")/2,
                      op="cut",participants=[lid])
        bearing = p["lid_top"]-m("M3_Head_H")-b("Lid_Recess_Clearance")
        util.cylinder(comp,(x,y,bearing),(x,y,p["lid_top"]),
                      m("M3_Head_D")/2+b("Lid_Recess_Clearance"),op="cut",participants=[lid])
        tip = bearing-ctx.v["UNVERIFIED_Lidar_Lid_Screw_Length"]
        if tip < p["rim"]-b("Lid_Engagement")-1e-6 or tip >= p["rim"]:
            raise ValueError("lidar_mount: stock lid screw bottoms in pilot or has no engagement")
        _screw(fast.component,x,y,tip,bearing,m,"Recessed_Lid_M3x8_%d" % i)
    # Sequential circular cuts form one connected keyhole/relief opening;
    # overlapping loops in one sketch would produce ambiguous profiles.
    motor_x,motor_y = _rotate_xy(-53.1,0,yaw)
    openings = [(p["ax"],p["ay"],b("Main_Opening_R")),
                (p["ax"]+motor_x,p["ay"]+motor_y,b("Motor_Opening_R"))]
    openings += [(x,y,b("Pad_Outer_R")+b("Clearance")) for x,y,_,_,_ in p["tabs"]]
    for x,y,r in openings:
        util.cylinder(comp,(x,y,p["rim"]),(x,y,p["lid_top"]),r,op="cut",participants=[lid])
    # The supplied housing has tangent webs BETWEEN its circular lobes. A
    # union of circles alone collides with those webs (confirmed in STL slices).
    # Bridge the turret to every lobe and the motor to its two adjacent pads.
    links = [(openings[0],other) for other in openings[1:]]
    links += [(openings[1],openings[i+2]) for i,tab in enumerate(p["tabs"])
              if (tab[0]-p["ax"])*math.cos(yaw)+(tab[1]-p["ay"])*math.sin(yaw) < 0]
    for first,second in links:
        quad = _tangent_quad(first,second)
        if quad:
            sk = util.sketch(comp,name="Housing_Web_Tangent_Relief")
            util.polyline(sk,[(x,y,0) for x,y in quad])
            util.extrude(comp,sk.profiles.item(0),b("Lid"),start=p["rim"],op="cut",participants=[lid])
    for i,(x,y,_,tab_top,r) in enumerate(p["tabs"],1):
        util.cylinder(comp,(x,y,p["inner_floor"]),(x,y,p["seat"]),m("Seat_Diameter")/2,
                      op="join",participants=[base])
        util.cylinder(comp,(x,y,p["floor"]),(x,y,p["seat"]),m("M3_Clearance")/2,
                      op="cut",participants=[base])
        _hex_cut(comp,x,y,p["floor"],b("Nut_Trap_Depth"),b("Nut_Trap_AF"),base)
        _nut(fast.component,x,y,p["floor"],m,"Sensor_Trapped_Nut_%d" % i)
        bearing = p["az"]+tab_top
        if m("Sensor_Washer_D") <= 2*r or m("Sensor_Washer_D") < m("M3_Head_D"):
            raise ValueError("lidar_mount: sensor washer must bridge the bore and support its screw head")
        _washer(fast.component,x,y,bearing,m,"Sensor_Washer_%d" % i,diameter=m("Sensor_Washer_D"))
        tip = bearing+m("Washer_H")-ctx.v["UNVERIFIED_Lidar_Sensor_Screw_Length"]
        if tip > p["floor"]+1e-6:
            raise ValueError("lidar_mount: selected sensor screw does not fully engage trapped nut")
        _screw(fast.component,x,y,tip,bearing+m("Washer_H"),m,"Sensor_M3x35_%d" % i)
        ctx.anchor("LIDAR_TAB_HOLE_%d" % i,(x,y,bearing),(0,0,1),"Probed STEP bore; integral box boss")
    for x,y in box_bolts:
        util.cylinder(comp,(x,y,p["floor"]),(x,y,p["inner_floor"]),m("M3_Clearance")/2,
                      op="cut",participants=[base])
        _hex_cut(comp,x,y,p["floor"],b("Nut_Trap_Depth"),b("Nut_Trap_AF"),base)
    # Open tool windows through the floor permit tuning the chassis slots and
    # contain their protruding heads/washers without raising the enclosure.
    access_width = m("Washer_D")+2*f("Access_Gap")
    access_length = f("Slot_Length")+access_width-m("M3_Clearance")
    for x,y in holes:
        _slot_cut(comp,x,y,p["floor"],b("Floor"),access_length,access_width,base)
    # Enclosed TB6612 bay: two divider walls, no extra printable part.
    bx,by = t("Bay_Rear_X"),t("Bay_Inner_Y")
    util.box(comp,(bx,by,p["inner_floor"]),(bx+wall,p["y1"]-wall,p["rim"]),
             op="join",participants=[base])
    util.box(comp,(bx,by,p["inner_floor"]),(p["front"]-wall,by+wall,p["rim"]),
             op="join",participants=[base])
    _board_in_bay(ctx,base,comp,board,fast,p,m,b,t)
    # Motor/control wiring passes INTERNALLY through a peaked divider port.
    x,z,w,h = t("Board_X"),p["inner_floor"]+b("Port_H"),b("Port_W"),b("Port_H")
    _xz(comp,[(x-w/2,z),(x+w/2,z),(x+w/2,z+h),(x,z+h+w/2),(x-w/2,z+h)],
        t("Bay_Inner_Y"),t("Bay_Inner_Y")+wall,base)
    # Six side vents with 45-degree roofs avoid a long horizontal bridge.
    for sign in (-1,1):
        ya,yb = ((p["y0"],p["y0"]+wall) if sign < 0 else (p["y1"]-wall,p["y1"]))
        for i in range(3):
            x = b("Vent_First_X")+i*b("Vent_Pitch")
            z,w,h = p["inner_floor"]+b("Vent_Floor_Gap"),b("Vent_W"),b("Vent_H")
            _xz(comp,[(x-w/2,z),(x+w/2,z),(x+w/2,z+h),(x,z+h+w/2),(x-w/2,z+h)],ya,yb,base)
    # Local TB-bay vent requested by the print reviewer. Other successful box
    # and lid geometry, including the four legacy tool windows, stays unchanged.
    x = b("Bay_Vent_X")
    z,w,h = p["inner_floor"]+b("Vent_Floor_Gap"),b("Vent_W"),b("Vent_H")
    _xz(comp,[(x-w/2,z),(x+w/2,z),(x+w/2,z+h),(x,z+h+w/2),(x-w/2,z+h)],
        p["y1"]-wall,p["y1"],base)
    # Lay the external wires into rear-facing open-top notches before fitting
    # the lid; connectors do not have to pass through these neck-sized exits.
    z0 = p["rim"]-b("Port_H")
    for name,y in (("GROVE_IN",b("Grove_Y")),("VM_VCC_IN",b("Power_Y"))):
        util.box(comp,(p["outer_x"],y-b("Port_W")/2,z0),
                 (max(p["guard_x"],p["outer_x"])+2*wall,y+b("Port_W")/2,p["rim"]),
                 op="cut",participants=[base])
        z = (z0+p["rim"])/2
        x = max(p["outer_x"],p["guard_x"]-max(0,z-p["ramp_z"])) if p["hood"] else p["outer_x"]
        ctx.anchor("TB6612_"+name,(x,y,z),(-1,0,0),
                   "Rear-facing wire neck; D5/D6 Grove and separate power; route above hub and below laser")
    _finish(base,"Box_Base")
    _finish(lid,"Box_Lid",(95,150,170))
    return base,lid,access_length,access_width


def _board_in_bay(ctx,base,comp,occ,fast,p,m,b,t):
    x,y = t("Board_X"),t("Board_Y")
    z = p["inner_floor"]+t("Standoff_H")
    pcb = util.box(occ.component,(x-t("Board_L")/2,y-t("Board_W")/2,z),
                   (x+t("Board_L")/2,y+t("Board_W")/2,z+t("PCB_Thickness"))).bodies.item(0)
    # One deliberately simplified connected envelope for PCB, IC and headers.
    util.box(occ.component,(x-t("IC_L")/2,y-t("IC_W")/2,z+t("PCB_Thickness")),
             (x+t("IC_L")/2,y+t("IC_W")/2,z+t("Board_H")),
             op="join",participants=[pcb])
    for sign in (-1,1):
        hy = y+sign*(t("Board_W")/2-t("Header_W")/2)
        util.box(occ.component,(x-t("Board_L")/2,hy-t("Header_W")/2,z+t("PCB_Thickness")),
                 (x+t("Board_L")/2,hy+t("Header_W")/2,z+t("PCB_Thickness")+t("Header_H")),
                 op="join",participants=[pcb])
        hx = x+sign*t("Board_Hole_Pitch")/2
        util.cylinder(comp,(hx,y,p["inner_floor"]),(hx,y,z),t("Standoff_D")/2,
                      op="join",participants=[base])
        util.cylinder(comp,(hx,y,p["inner_floor"]),(hx,y,z),t("Board_Pilot")/2,
                      op="cut",participants=[base])
        util.cylinder(occ.component,(hx,y,z),(hx,y,z+t("PCB_Thickness")),t("Board_Hole_D")/2,
                      op="cut",participants=[pcb])
        bearing = z+t("PCB_Thickness")
        tip = bearing-t("Screw_Length")
        if tip < p["inner_floor"] or tip >= z:
            raise ValueError("lidar_mount: stock TB screw bottoms or has no standoff engagement")
        _screw(fast.component,hx,y,tip,bearing,m,
               "TB6612_M2_5x4_%s" % sign,diameter=2.5,
               head_d=t("Screw_Head_D"),head_h=t("Screw_Head_H"))
    _finish(pcb,"TB6612_PCB_And_Header_Envelope",(35,115,65))


def _ray_check(records,ax,ay,az,v):
    """1080 angular rays, 0.5 mm radial samples, actual root-context BRep tests.

    AABB culling is only a broad phase. Unknown containment is a failure, not
    a clearance result. The separate printed-Z bound certifies continuous
    360-degree exposure of the printed parts, beyond this finite sampling.
    """
    margin = v["UNVERIFIED_Lidar_Check_Window_Margin"]
    low,high = -7.3+margin,18.5-margin
    heights = [az+low,az+(low+high)/2,az+high]
    step = v["UNVERIFIED_Lidar_Check_Ray_Step"]
    if not (0 < step <= .5 and low < high):
        raise ValueError("lidar_mount: invalid scan sampling settings")
    result = []
    pc = adsk.fusion.PointContainment
    calls = 0
    for z in heights:
        candidates = [(name,bb,body) for name,bb,body in records
                      if bb[0][2]-1e-6 <= z <= bb[1][2]+1e-6 and _in_radius(bb,ax,ay)]
        blocked = []
        for degree in range(360):
            dx,dy = math.cos(math.radians(degree+.5)),math.sin(math.radians(degree+.5))
            hit = None
            for name,bb,body in candidates:
                # Intersect the ray with the body's XY bbox before sampling.
                enter,leave = 34.9,300.0
                for origin,direction,a,c in ((ax,dx,bb[0][0],bb[1][0]),(ay,dy,bb[0][1],bb[1][1])):
                    if abs(direction) < 1e-10:
                        if not a <= origin <= c:
                            leave = -1
                    else:
                        ta,tb = sorted(((a-origin)/direction,(c-origin)/direction))
                        enter,leave = max(enter,ta),min(leave,tb)
                if enter > leave:
                    continue
                n = max(1,math.ceil((leave-enter)/step))
                for i in range(n+1):
                    radius = enter+(leave-enter)*i/n
                    state = body.pointContainment(util.P3(ax+dx*radius,ay+dy*radius,z))
                    calls += 1
                    if state == pc.UnknownPointContainment:
                        raise RuntimeError("lidar_mount: unknown ray point containment for "+name)
                    if state in (pc.PointInsidePointContainment,pc.PointOnPointContainment):
                        hit = name
                        break
                if hit:
                    break
            if hit:
                blocked.append((degree,hit))
        result.append(dict(z_mm=z,blocked_directions=len(blocked),rays=360,candidates=len(candidates)))
        if blocked:
            raise ValueError("lidar_mount: %d/360 rays blocked at Z %.3f; first %s" %
                             (len(blocked),z,repr(blocked[0])))
    return result,calls


def _triangle_metrics(triangles,up=(0,0,1),bed_tolerance=.05):
    """Same >45-degree downward-area definition as V4 stlstat, in print mm."""
    bed = min(sum(p[i]*up[i] for i in range(3)) for tri in triangles for p in tri)
    total,flat,down = 0.,0.,0.
    patches,owners = [],{}
    parent = []

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a,b,c in triangles:
        u = [b[i]-a[i] for i in range(3)]
        w = [c[i]-a[i] for i in range(3)]
        normal = (u[1]*w[2]-u[2]*w[1],u[2]*w[0]-u[0]*w[2],u[0]*w[1]-u[1]*w[0])
        length = math.sqrt(sum(x*x for x in normal))
        if length < 1e-10:
            continue
        area = length/2
        total += area
        nz = sum(normal[i]*up[i] for i in range(3))/length
        if nz < -math.sqrt(.5)-1e-7:
            if max(sum(p[i]*up[i] for i in range(3)) for p in (a,b,c))-bed < bed_tolerance:
                flat += area
            else:
                down += area
                index = len(patches)
                patches.append((a,b,c))
                parent.append(index)
                for point in (a,b,c):
                    key = tuple(round(x,4) for x in point)
                    if key in owners:
                        parent[find(index)] = find(owners[key])
                    else:
                        owners[key] = index
    # All three specified print orientations use world +Z. Connected downward
    # roof patches are measured independently, not merged across separate traps.
    groups = {}
    for i,tri in enumerate(patches):
        groups.setdefault(find(i),[]).extend(tri)
    spans = []
    for points in groups.values():
        spans.append(min(max(p[i] for p in points)-min(p[i] for p in points) for i in (0,1)))
    return dict(surface_mm2=total,bed_mm2=flat,downward_over_45_mm2=down,
                downward_patch_count=len(groups),max_downward_patch_short_span_mm=max(spans,default=0),
                print_up=list(up),bed_level_mm=bed)


def _print_metrics(body,tolerance):
    calc = body.meshManager.createMeshCalculator()
    calc.surfaceTolerance = util.cm(tolerance)
    mesh = calc.calculate()
    if mesh is None:
        raise RuntimeError("lidar_mount: print-analysis meshing failed for "+body.name)
    points = [(p.x*10,p.y*10,p.z*10) for p in mesh.nodeCoordinates]
    indices = mesh.nodeIndices
    triangles = [tuple(points[indices[k+i]] for i in range(3)) for k in range(0,len(indices),3)]
    result = _triangle_metrics(triangles)
    if result["bed_mm2"] < 50:
        raise ValueError("lidar_mount: no adequate flat bed face on "+body.name)
    if result["max_downward_patch_short_span_mm"] > 10+tolerance:
        raise ValueError("lidar_mount: a connected downward roof exceeds 10 mm span on "+body.name)
    util.tag(body,"print_analysis",repr(result))
    return result


def _internal_checks(ctx,occurrences):
    records = [r for occ in occurrences for r in _body_records(occ)]
    pairs = 0
    for i,(name,bb,body) in enumerate(records):
        for other,ob,obody in records[i+1:]:
            if not _overlap(bb,ob):
                continue
            inp = ctx.design.createInterferenceInput(util.collection([body,obody]))
            inp.areCoincidentFacesIncluded = False
            result = ctx.design.analyzeInterference(inp)
            if result is None:
                raise RuntimeError("lidar_mount: internal interference analysis failed")
            pairs += 1
            if result.count:
                raise ValueError("lidar_mount: internal overlap %s / %s" % (name,other))
    return pairs


def build(ctx):
    v = ctx.v
    m = lambda key:v["UNVERIFIED_Lidar_Mount_"+key]
    b = lambda key:v["UNVERIFIED_Lidar_Box_"+key]
    f = lambda key:v["UNVERIFIED_Lidar_Fork_"+key]
    t = lambda key:v["UNVERIFIED_TB6612_"+key]
    for name in ("HUB_CENTER_TOP","PLATE_TOP_CENTER"):
        if name not in ctx.anchors:
            raise RuntimeError("lidar_mount: missing "+name)
    for name in ("HUB_BODY","USBC_ACCESS","PWR_ACCESS","GROVE_ACCESS","BATTERY"):
        if name not in ctx.keepouts:
            raise RuntimeError("lidar_mount: missing "+name)
    if min(b("Clearance"),b("Robot_Clearance"),b("Turret_Gap")) < 1.5 or b("Wall") < 2.4:
        raise ValueError("lidar_mount: clearance >=1.5 and wall >=2.4 mm required")
    if b("Floor")-b("Nut_Trap_Depth") < 2.4 or b("Lid")-m("M3_Head_H")-b("Lid_Recess_Clearance") < 2.4:
        raise ValueError("lidar_mount: nut-trap roof/lid head bearing must retain >=2.4 mm")
    if min(f("Thickness"),f("Cross_Width")) < 3 or min(f("Rail_Width"),f("Overlap")) < 10:
        raise ValueError("lidar_mount: fork flange >=3 and bolted overlap >=10 mm required")
    if b("Nut_Trap_AF") < m("Nut_AF") or b("Nut_Trap_Depth") < m("Nut_H"):
        raise ValueError("lidar_mount: actual M3 nuts do not fit traps")
    if (b("Lid_Boss_D") < m("M3_Head_D")+2*b("Lid_Recess_Clearance")+2*b("Wall") or
        m("Seat_Diameter") < m("M3_Clearance")+2*b("Wall") or
        t("Standoff_D") < t("Board_Pilot")+2*b("Wall")):
        raise ValueError("lidar_mount: printed screw bosses must retain >=2.4 mm radial walls")
    if (b("Main_Opening_R")+1e-6 < max(34.85,38)+b("Clearance") or
        b("Motor_Opening_R")+1e-6 < 16.55+b("Clearance")):
        raise ValueError("lidar_mount: lid must clear the supplied static base and rotating envelope")
    if v["UNVERIFIED_Lidar_Scan_Clearance"] < 15 or v["UNVERIFIED_Lidar_Mount_Clearance"] < 3:
        raise ValueError("lidar_mount: scan/hub and fork service margins may not be reduced")
    if m("M3_Clearance") <= 3 or not 0 < m("M3_Pilot") < 3 or f("Rise") < 0:
        raise ValueError("lidar_mount: invalid selected M3 fits or fork rise")
    holes = _mount_holes(ctx,m)
    prior = _records(ctx)
    root = ctx.add(None,"07_LiDAR_Mount")
    sensor = ctx.add(root,"LDS02RR_LiDAR")
    enclosure = ctx.add(root,"LiDAR_Box")
    fork = ctx.add(root,"LiDAR_Fork")
    board = ctx.add(root,"TB6612_Board")
    fast = ctx.add(root,"Mount_Fasteners")
    bodies,native_bb,tabs = _import_sensor(sensor,m("Tab_Top_Local_Z"))
    native_parts = [(body.name,_bounds(body)) for body in bodies]
    yaw = v["UNVERIFIED_Lidar_Yaw_Deg"]  # angle params read back in radians
    if math.cos(yaw) > -.95:
        raise ValueError("lidar_mount: this option A enclosure requires approximately 180-degree model yaw")
    p = _plan(ctx,native_bb,tabs,native_parts,yaw,prior,m,b,f,t)
    if not 0 < p["ax"] <= v["Chassis_Length"]/2:
        raise ValueError("lidar_mount: axis must stay in front half of robot")
    moves = sensor.component.features.moveFeatures
    ri = moves.createInput2(util.collection(bodies))
    # defineAsRotate rejects both the component Z axis and a sketch line on the
    # imported bodies ("Invalid entity"), so the yaw is a free-move rotation
    # about the native turret axis (still a parametric Move feature; changing
    # UNVERIFIED_Lidar_Yaw_Deg takes effect on rebuild).
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(yaw,adsk.core.Vector3D.create(0,0,1),adsk.core.Point3D.create(0,0,0))
    if not ri.defineAsFreeMove(rot):
        raise RuntimeError("lidar_mount: yaw Move definition failed")
    rotation = moves.add(ri)
    rotation.name = "LDS02RR_Parametric_Turret_Yaw"
    mi = moves.createInput2(util.collection(list(sensor.component.bRepBodies)))
    expr = "UNVERIFIED_Lidar_Axis_Z + %.9f mm" % (p["az"]-v["UNVERIFIED_Lidar_Axis_Z"])
    if not mi.defineAsTranslateXYZ(util.vin("UNVERIFIED_Lidar_Axis_X"),util.vin("UNVERIFIED_Lidar_Axis_Y"),util.vin(expr),True):
        raise RuntimeError("lidar_mount: translation Move definition failed")
    translation = moves.add(mi)
    translation.name = "LDS02RR_Parametric_XYZ_Placement"
    if not (rotation.isParametric and translation.isParametric):
        raise RuntimeError("lidar_mount: sensor Moves must be parametric")
    fork_body,box_bolts = _build_fork(ctx,fork,fast,holes,p,m,b,f)
    # Preserve the box's successful tool-window geometry independently of the
    # six-hole V4 chassis interface; those former 2x2 windows are access only.
    box_access = [(x,sign*b("Access_Y")) for x in (b("Access_X_1"),b("Access_X_2")) for sign in (-1,1)]
    base,lid,access_l,access_w = _build_enclosure(ctx,enclosure,board,fast,box_access,box_bolts,p,m,b,f,t,yaw)
    if enclosure.component.bRepBodies.count != 2 or fork.component.bRepBodies.count != 1:
        raise RuntimeError("lidar_mount: enclosure must have two connected bodies; fork exactly one")
    printed = [base,lid,fork_body]
    cutoff = p["az"]-7.3-b("Turret_Gap")
    for body in printed:
        if _bounds(body)[1][2] > cutoff+1e-5:
            raise ValueError("lidar_mount: printed surface enters exposed-turret clearance: "+body.name)
    ctx.anchor("LIDAR_SCAN_CENTER",(p["ax"],p["ay"],p["scan"]),(1,0,0),
               "laser axes = robot axes; model yaw is separate; calibrate UNVERIFIED zero angle in driver/TF")
    util.joint_origin(enclosure,(p["ax"],p["ay"],p["scan"]),"laser")
    mx,my = _rotate_xy(-52.85,0,yaw)
    ctx.anchor("LIDAR_MOTOR_LEAD",(p["ax"]+mx,p["ay"]+my,p["az"]-33.3),(0,0,-1),
               "UNVERIFIED internal motor lead reference; remains inside box through divider port")
    wire_ceiling = min(p["scan"]-v["UNVERIFIED_Lidar_Mount_Clearance"],p["az"]+v["UNVERIFIED_Lidar_Wire_Ceiling_Local_Z"])
    ctx.anchor("LIDAR_WIRE_CEILING",(p["ax"],p["ay"],wire_ceiling),(0,0,-1),
               "Entire added wire/plug envelope must remain below this level")
    for occ in (sensor,enclosure,fork,board,fast):
        util.rigid(occ,ctx.occ["Beam_X_Main_Plate"],"Rigid_"+occ.component.name+"_To_Beam_X")
        for sk in occ.component.sketches:
            sk.isLightBulbOn = False
    exact = _check_robot_interference(ctx,(sensor,enclosure,fork,board,fast),prior)
    # Tapped-pilot screw material is intentionally excluded from internal tests.
    # Sensor-to-fastener interference IS checked because those bores are clearance fits.
    internal = _internal_checks(ctx,(enclosure,fork,board))
    sensor_pairs = _check_robot_interference(ctx,(sensor,),
        _body_records(enclosure)+_body_records(fork)+_body_records(board)+_body_records(fast))
    records = _records(ctx,excluded=("LDS02RR_LiDAR",))
    relevant = [r for r in records if _in_radius(r[1],p["ax"],p["ay"])]
    worst = max(relevant,key=lambda r:r[1][1][2])
    if worst[1][1][2] >= p["scan"]:
        raise ValueError("lidar_mount: scan plane blocked by "+worst[0])
    ray_result,ray_calls = _ray_check(records,p["ax"],p["ay"],p["az"],v)
    metrics = {body.name:_print_metrics(body,v["UNVERIFIED_Lidar_Check_Mesh_Tolerance"]) for body in printed}
    # Only designed horizontal roofs are the M3 hex-trap retaining roofs.
    # Rear hood and ventilation roofs are 45 degrees; all other holes are vertical.
    bridge_span = b("Nut_Trap_AF")/math.cos(math.pi/6)
    if bridge_span > 10 or b("Port_W") > 10:
        raise ValueError("lidar_mount: unsupported nut/exit roof span exceeds 10 mm")
    ctx.keepout("LIDAR_SENSOR",(p["sensor"][0][0],p["sensor"][0][1],p["az"]+native_bb[0][2]),
                (p["sensor"][1][0],p["sensor"][1][1],p["az"]+native_bb[1][2]))
    ctx.keepout("LIDAR_PRINTED_BOX",*_bounds(base))
    ctx.keepout("LIDAR_PRINTED_LID",*_bounds(lid))
    # Do not register the entire H bbox as a solid keepout over its open centre.
    ctx.note("User V4 concept: exactly three printed bodies, Box_Base/Box_Lid/LiDAR_Fork. "
             "All printed surfaces <= native -8.8 at defaults; all 1080 sampled rays clear. "
             "Fork overlap %.3f mm; six V4 3.6/6 counterbored chassis holes; "
             "two 24x5 adjustment eyes and two shortened-arm slots; four M3 box bolts with %.3f AF traps." %
             (min(f("Rail_Width"),f("Overlap")),b("Nut_Trap_AF")))
    summary = dict(scan_ground_mm=p["scan"],scan_above_hub_mm=p["scan"]-ctx.anchors["HUB_CENTER_TOP"]["p"][2],
                   base_top_z_mm=p["az"],printed_ceiling_mm=cutoff,box_floor_mm=p["floor"],
                   worst_non_lidar=worst[0],worst_z_mm=worst[1][1][2],scan_margin_mm=p["scan"]-worst[1][1][2],
                   exact_robot_pairs=exact,exact_internal_pairs=internal,exact_sensor_pairs=sensor_pairs,
                   ray_checks=ray_result,point_containment_calls=ray_calls,print_metrics=metrics,
                   known_bridge_span_mm=bridge_span,limiting_height=p["limiting"],
                   sensor_front_overhang_mm=max(0,p["sensor"][1][0]-v["Chassis_Length"]/2),
                   enclosure_front_overhang_mm=max(0,_bounds(base)[1][0]-v["Chassis_Length"]/2),
                   chassis_holes_xy=holes,box_bolts_xy=box_bolts,access_window_mm=(access_l,access_w))
    ctx.note("LiDAR enclosure calculated/checked results: "+repr(summary))
    ctx.note("Box rear hood uses 1.5 mm HUB_BODY clearance; fork retains all named service keepouts +3 mm. "
             "The conservative PWR_ACCESS envelope may include the hood: integrator must inspect real plug/hand access. "
             "D5/GPIO8 -> TB6612 PWMA, LiDAR TX -> D6/GPIO9; Grove red insulated, external power/common ground. "
             "Motor lead stays internal; regulator and USB bank are external. Rebuild after parameter edits.")
    util.tag(root.component,"checked_results",repr(summary))
    _write_report(summary)


def _write_report(summary):
    path = os.path.join(os.path.dirname(os.path.dirname(__file__)),"docs","module_lidar_mount.md")
    marker = "<!-- FUSION_BUILD_RESULTS -->"
    with open(path,encoding="utf-8") as stream:
        authored = stream.read().split(marker)[0].rstrip()
    with open(path,"w",encoding="utf-8") as stream:
        stream.write(authored+"\n\n"+marker+"\n\nFusion build results (modeled geometry):\n\n")
        stream.write("```text\n"+repr(summary)+"\n```\n")



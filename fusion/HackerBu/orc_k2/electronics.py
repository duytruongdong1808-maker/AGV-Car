"""Image-derived ORC K2 electronics; all mechanical dimensions are preliminary.

Device right maps to +X, device top (motor row) to +Y. USB faces -Y.
This robot-relative rotation is UNVERIFIED, independent of the intrinsic layout.
Rebuild after editing User Parameters; no hidden placement corrections are made.
"""

import math

from . import params, util


def _parameter(suffix, value, measure):
    return ("UNVERIFIED_Elec_" + suffix, value, "mm", "UNVERIFIED",
            "Preliminary; measure " + measure)


PARAMS = [
    _parameter("Case_Radius", 3, "case corner radius"),
    _parameter("Case_Base_Height", 9, "peripheral case deck height"),
    _parameter("Lid_Inset_X", 17, "raised lid inset from each X edge"),
    _parameter("Lid_Inset_Front", 16, "raised lid inset from motor edge"),
    _parameter("Lid_Inset_Rear", 3, "raised lid inset from USB edge"),
    _parameter("Graphic_Thickness", 0.05, "printed lid graphic film thickness (cosmetic approximation)"),
    _parameter("Wall", 1, "socket housing wall thickness"),
    _parameter("Hole_Diameter", 3.4, "hub M3 clearance holes; M3 mounting is assumed"),
    _parameter("Standoff_Diameter", 6, "spacer outside diameter"),
    _parameter("Screw_Diameter", 3, "hub screw thread diameter (assumed M3)"),
    _parameter("Screw_Head_Diameter", 5.5, "hub screw head diameter"),
    _parameter("Screw_Head_Height", 2, "hub screw head height"),
    _parameter("Nut_Height", 2.4, "underplate nut thickness"),
    _parameter("Motor_Row_Inset", 8, "motor row inset from +Y case edge"),
    _parameter("Motor_Row_Gap", 1, "gap between neighbouring top-row housings"),
    _parameter("Motor_Width", 5.5, "XH-labelled 2-pin housing width; pitch naming conflicts with JST XH"),
    _parameter("Encoder_Width", 13, "PH 6-pin housing width; STANDARD PH pitch is 2.0 mm"),
    _parameter("Socket_Depth", 5, "motor/encoder housing depth"),
    _parameter("Socket_Height", 5, "motor/encoder housing height"),
    _parameter("Servo_Width", 2.5, "servo header width"),
    _parameter("Servo_Depth", 7.5, "3-pin servo header length"),
    _parameter("Grove_Inset", 8, "Grove row inset from -X edge"),
    _parameter("Grove_Start_Y", 22, "first Grove centre relative to hub centre"),
    _parameter("Grove_Row_Pitch", 6.5, "Grove housing centre pitch"),
    _parameter("Grove_Width", 9.5, "HY2.0 four-pin housing envelope; STANDARD nominal pin pitch 2 mm"),
    _parameter("Grove_Depth", 5, "HY2.0 housing depth"),
    _parameter("Power_Inset", 8, "T/XH row inset from +X edge"),
    _parameter("Power_Start_Y", 16, "T power socket centre Y"),
    _parameter("Power_Row_Pitch", 10, "T to XH power socket centre spacing"),
    _parameter("T_Width", 10, "T power socket width"),
    _parameter("T_Depth", 6, "T power socket depth"),
    _parameter("USB_Width", 8.9, "USB-C shell width; STANDARD approximate receptacle envelope"),
    _parameter("USB_Height", 3.2, "USB-C shell height; STANDARD approximate receptacle envelope"),
    _parameter("USB_Depth", 6, "USB-C receptacle depth"),
    _parameter("Side_Port_Z", 6, "USB/barrel mouth height above case underside"),
    _parameter("DC_Offset_X", 19, "DC5521 jack centre X relative to hub"),
    _parameter("DC_Outer_Diameter", 8, "DC jack external housing diameter; STANDARD 5521 mating bore 5.5/2.1 mm"),
    _parameter("DC_Depth", 9, "DC jack housing depth"),
    _parameter("Button_Diameter", 5, "BOOT/RESET cap diameter"),
    _parameter("Button_Height", 2, "button cap height above deck"),
    _parameter("Button_Clearance", 0.2, "RESET cap radial clearance inside sidewall recess"),
    _parameter("Boot_Y", -17, "BOOT centre Y relative to hub"),
    _parameter("Reset_X", -14, "RESET centre X relative to hub"),
    _parameter("Access_Length", 35, "plug withdrawal clearance, minimum 35 mm for USB"),
    _parameter("Access_Height", 20, "hand/plug access above connector rows"),
    _parameter("Battery_Lead_Length", 14, "local pack pigtail; wiring module owns route to hub"),
    _parameter("Battery_Lead_Diameter", 3, "sheathed battery lead outside diameter"),
    _parameter("Battery_Plug_Length", 12, "battery barrel plug grip length"),
    _parameter("Battery_Plug_Diameter", 7, "battery barrel plug grip diameter"),
    _parameter("Strap_Width", 8, "provisional retention strap width along X"),
    _parameter("Strap_Thickness", 1, "provisional retention strap thickness"),
]


def _finish(feat, rgb, note, status="PRELIMINARY"):
    body = feat.bodies.item(0)
    util.tag(body, "status", status)
    util.tag(body, "evidence", note)
    util.color(body, rgb, "Electronics_%d_%d_%d" % rgb)
    return body


def _rounded(comp, a, b, radius, height, name):
    """Rounded rectangle, using the same arc API as util.slot."""
    x0, y0, z = a
    x1, y1, _ = b
    r = min(radius, (x1 - x0) / 3, (y1 - y0) / 3)
    sk = util.sketch(comp, "XY", name=name + "_outline")
    pts = [(x0+r,y0), (x1-r,y0), (x1,y0+r), (x1,y1-r),
           (x1-r,y1), (x0+r,y1), (x0,y1-r), (x0,y0+r)]
    q = r / math.sqrt(2)
    mids = [(x1-r+q,y0+r-q), (x1-r+q,y1-r+q),
            (x0+r-q,y1-r+q), (x0+r-q,y0+r-q)]
    lines, arcs = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchArcs
    for i in range(4):
        p, t, end = pts[2*i], pts[2*i+1], pts[(2*i+2) % 8]
        ln = lines.addByTwoPoints(util.sk_pt(sk,*p,0), util.sk_pt(sk,*t,0))
        arcs.addByThreePoints(ln.endSketchPoint, util.sk_pt(sk,*mids[i],0),
                             util.sk_pt(sk,*end,0))
    return util.extrude(comp, sk.profiles.item(0), height, start=z, name=name)


def _overlap(a, b):
    return all(min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]) > 1e-6
               for i in range(3))


def _battery_bounds(ctx):
    v = ctx.v
    c = params.battery_center(v)
    dims = [v["UNVERIFIED_Battery_" + k] for k in ("Length", "Width", "Height")]
    bounds = (tuple(c[i]-dims[i]/2 for i in range(3)),
              tuple(c[i]+dims[i]/2 for i in range(3)))
    forbidden = {k: b for k, b in ctx.keepouts.items()
                 if k.startswith(("MOTOR_", "WHEEL_", "SHAFT_"))}
    forbidden["HUB_BODY"] = ctx.keepouts["HUB_BODY"]
    # Conservatively treat the full plate XY envelope as solid web.
    forbidden["PLATE_Z_RANGE"] = ((-v["Chassis_Length"]/2, -v["Chassis_Width"]/2,
                                    params.plate_bottom_z(v)),
                                   (v["Chassis_Length"]/2, v["Chassis_Width"]/2,
                                    params.plate_top_z(v)))
    collisions = [k for k, b in forbidden.items() if _overlap(bounds, b)]
    if collisions:
        raise ValueError("Battery placement intersects " + ", ".join(collisions) +
                         "; integrator must revise shared UNVERIFIED_Battery_* parameters. "
                         "Electronics does not alter shared placement.")
    return c, dims, bounds


def build(ctx):
    v = ctx.v
    e = lambda key: v["UNVERIFIED_Elec_" + key]
    x, y, z = params.hub_center(v)
    length, width, height = [v["UNVERIFIED_Hub_" + k] for k in ("Length", "Width", "Height")]
    x0, x1, y0, y1 = x-length/2, x+length/2, y-width/2, y+width/2
    deck, top = z+e("Case_Base_Height"), z+height
    if height <= e("Case_Base_Height") or min(length, width) <= 2*e("Case_Radius"):
        raise ValueError("Hub height must exceed peripheral deck and outline must fit corner radii")
    holes = [ctx.anchors["HUB_HOLE_%d" % i]["p"] for i in range(1,5)]
    expected = [(x+sx*v["UNVERIFIED_Hub_Hole_Spacing_X"]/2,
                 y+sy*v["UNVERIFIED_Hub_Hole_Spacing_Y"]/2)
                for sx in (-1,1) for sy in (-1,1)]
    if any(not any(math.hypot(h[0]-p[0], h[1]-p[1]) < 1e-4 for h in holes)
           for p in expected):
        raise ValueError("Chassis HUB_HOLE anchors disagree with shared hub hole spacing")
    ctx.keepout("HUB_BODY", (x0,y0,z), (x1,y1,top+e("Graphic_Thickness")))
    battery_c, battery_dims, battery_bb = _battery_bounds(ctx)
    root = ctx.add(None, "04_Electronics")
    hub = ctx.add(root, "ORC_Control_Hub")
    ports = ctx.add(root, "Hub_Connectors")
    mounts = ctx.add(root, "Hub_Mounting_Standoffs")
    battery = ctx.add(root, "Battery_2S")
    holder = ctx.add(root, "Battery_Holder")
    dark, white, metal = (38,42,48), (230,230,220), (155,158,160)
    base = _finish(_rounded(hub.component, (x0,y0,z), (x1,y1,z), e("Case_Radius"),
                            "UNVERIFIED_Elec_Case_Base_Height", "Hub_Lower_Case"),
                   dark, "IMAGE_DERIVED rounded enclosure, preliminary dimensions")
    lid = _finish(_rounded(hub.component,
                           (x0+e("Lid_Inset_X"),y0+e("Lid_Inset_Rear"),deck),
                           (x1-e("Lid_Inset_X"),y1-e("Lid_Inset_Front"),deck),
                           e("Case_Radius"),
                           "UNVERIFIED_Hub_Height - UNVERIFIED_Elec_Case_Base_Height",
                           "Hub_Raised_Lid"), dark, "IMAGE_DERIVED raised central lid")
    for i, (hx,hy,_) in enumerate(holes, 1):
        util.cylinder(hub.component, (hx,hy,z), (hx,hy,top), e("Hole_Diameter")/2,
                      op="cut", participants=[base], name="Hub_Through_Hole_%d" % i)
        # Lid is inset so mounting screws remain exposed on the peripheral deck.
        if not (x0+e("Hole_Diameter")/2 < hx < x1-e("Hole_Diameter")/2 and
                y0+e("Hole_Diameter")/2 < hy < y1-e("Hole_Diameter")/2):
            raise ValueError("Hub mounting hole lies outside case")
        if x0+e("Lid_Inset_X") < hx < x1-e("Lid_Inset_X") and y0+e("Lid_Inset_Rear") < hy < y1-e("Lid_Inset_Front"):
            util.cylinder(hub.component,(hx,hy,deck),(hx,hy,top),e("Hole_Diameter")/2,
                          op="cut",participants=[lid],name="Lid_Through_Hole_%d" % i)
        _mount(ctx, mounts.component, hx, hy, z, deck, i, e, metal)
    # Sidewall receptacles occupy relieved case openings, not solid case plastic.
    sz = z+e("Side_Port_Z")
    util.box(hub.component,(x-e("USB_Width")/2,y0,sz-e("USB_Height")/2),
             (x+e("USB_Width")/2,y0+e("USB_Depth"),sz+e("USB_Height")/2),
             op="cut",participants=[base],name="Case_USB_C_Opening")
    util.cylinder(hub.component,(x+e("DC_Offset_X"),y0,sz),
                  (x+e("DC_Offset_X"),y0+e("DC_Depth"),sz),e("DC_Outer_Diameter")/2,
                  op="cut",participants=[base,lid],name="Case_DC5521_Opening")
    # util names bodies touched by cuts; restore physical-part names afterwards.
    base.name, lid.name = "Hub_Lower_Case", "Hub_Raised_Lid"
    _graphic(hub.component, (x0+e("Lid_Inset_X"), y0+e("Lid_Inset_Rear")),
             (x1-e("Lid_Inset_X"), y1-e("Lid_Inset_Front")),top,e("Graphic_Thickness"))
    _ports(ctx, ports.component, (x,y,z), (x0,x1,y0,y1), deck, e)
    for label, bx, by, color in (("BOOT",x1-e("Power_Inset"),y+e("Boot_Y"),(35,220,35)),):
        _finish(util.cylinder(hub.component,(bx,by,deck),(bx,by,deck+e("Button_Height")),
                              e("Button_Diameter")/2,name=label),color,
                "IMAGE_DERIVED button; RESET top cap is PRELIMINARY sidewall-actuator simplification")
        ctx.anchor("HUB_BTN_"+label,(bx,by,deck+e("Button_Height")),(0,0,1),
                   "UNVERIFIED cap position")
    reset_x = x + e("Reset_X")
    reset_z = z + e("Side_Port_Z")
    clearance = e("Button_Clearance")
    util.cylinder(hub.component, (reset_x,y0-clearance,reset_z),
                  (reset_x,y0+e("Button_Height")+clearance,reset_z),
                  e("Button_Diameter")/2+clearance, op="cut", participants=[base])
    _finish(util.cylinder(hub.component,(reset_x,y0+clearance,reset_z),
                          (reset_x,y0+e("Button_Height"),reset_z),
                          e("Button_Diameter")/2,name="RESET"),dark,
            "IMAGE_DERIVED recessed sidewall RESET; actuator dimensions UNVERIFIED")
    ctx.anchor("HUB_BTN_RESET",(reset_x,y0+clearance,reset_z),(0,-1,0),
               "UNVERIFIED recessed sidewall actuator position and dimensions")
    _finish(util.box(hub.component,(x1-e("Power_Inset")-2,y-4,deck),
                     (x1-e("Power_Inset")+2,y+1,deck+e("Button_Height")),name="OFF_ON_Switch"),
            dark,"IMAGE_DERIVED slide switch, UNVERIFIED dimensions")
    ctx.anchor("HUB_CENTER_TOP",(x,y,top),(0,0,1),"Raised lid centre reference")
    ctx.anchor("IMU_CENTER",(x,y,z+height/2),(0,0,1),
               "UNVERIFIED: IMU hidden; hub geometric centre placeholder, not sensor location")
    _battery(ctx,battery.component,holder.component,battery_c,battery_dims,e)
    ctx.keepout("BATTERY",*battery_bb)
    for occ in (hub,ports,mounts,battery,holder):
        util.rigid(occ,ctx.occ["Beam_X_Main_Plate"],occ.component.name+"_To_Plate")
    ctx.note("Electronics: IMAGE_DERIVED intrinsic port order; UNVERIFIED robot rotation: USB-C faces -Y. "
             "All mechanical dimensions and four M3 spacer assemblies need measurement. "
             "Battery body passed conservative drivetrain, web Z-band and hub AABB checks; "
             "retention and short pigtails require Fusion interference review.")


def _mount(ctx, comp, x, y, hub_z, deck, i, e, metal):
    pt, pb = params.plate_top_z(ctx.v), params.plate_bottom_z(ctx.v)
    sk = util.sketch(comp,"XY",name="Spacer_%d_Profile" % i)
    util.circle(sk,(x,y,0),e("Standoff_Diameter")/2)
    util.circle(sk,(x,y,0),e("Screw_Diameter")/2)
    _finish(util.extrude(comp,util.outer_profile(sk),"UNVERIFIED_Hub_Standoff_Height",
                         start=pt,name="M3_Standoff_%d" % i),metal,"PRELIMINARY assumed M3 spacer")
    screw = _finish(util.cylinder(comp,(x,y,hub_z-e("Screw_Head_Height")),(x,y,deck),
                                  e("Screw_Diameter")/2,name="Hub_Screw_%d" % i),metal,"PRELIMINARY M3 screw")
    util.cylinder(comp,(x,y,deck),(x,y,deck+e("Screw_Head_Height")),e("Screw_Head_Diameter")/2,
                  op="join",participants=[screw],name="Hub_Screw_%d" % i)
    lower = _finish(util.cylinder(comp,(x,y,pb-e("Nut_Height")),(x,y,pt+e("Screw_Head_Height")),
                                  e("Screw_Diameter")/2,name="Plate_Screw_%d" % i),metal,"PRELIMINARY lower M3 screw")
    util.cylinder(comp,(x,y,pb-e("Nut_Height")-e("Screw_Head_Height")),(x,y,pb-e("Nut_Height")),
                  e("Screw_Head_Diameter")/2,op="join",participants=[lower],name="Plate_Screw_%d" % i)
    sk = util.sketch(comp,"XY",name="Nut_%d_Profile" % i)
    r = e("Screw_Head_Diameter")/math.sqrt(3)
    util.polyline(sk,[(x+r*math.cos(k*math.pi/3),y+r*math.sin(k*math.pi/3),0) for k in range(6)])
    util.circle(sk,(x,y,0),e("Screw_Diameter")/2)
    _finish(util.extrude(comp,util.outer_profile(sk),e("Nut_Height"),start=pb-e("Nut_Height"),
                         name="Plate_Nut_%d" % i),metal,"PRELIMINARY hex nut, thread omitted")


def _graphic(comp, a, b, z, thickness):
    """Simple orange/white printed films; deliberately omit logo/text tracing."""
    x0,y0 = a
    x1,y1 = b
    dx,dy = x1-x0,y1-y0
    for i,(lo,hi) in enumerate(((.08,.39),(.60,.92)),1):
        def stripe_x(frac):
            return x0+dx*(.08+(frac-.08)*(.65-.08)/(.92-.08))
        sk = util.sketch(comp,"XY",name="Orange_Diagonal_Print_%d" % i)
        util.polyline(sk,[(stripe_x(lo),y0+dy*lo,0),(stripe_x(lo)+dx*.27,y0+dy*lo,0),
                         (stripe_x(hi)+dx*.27,y0+dy*hi,0),(stripe_x(hi),y0+dy*hi,0)])
        _finish(util.extrude(comp,sk.profiles.item(0),thickness,start=z,name="Lid_Orange_Print_Film_%d" % i),
                (245,114,25),"IMAGE_DERIVED graphic colours; PRELIMINARY simplified printed film")
    _finish(util.box(comp,(x0+dx*.04,y0+dy*.39,z),
                     (x1-dx*.04,y0+dy*.60,z+thickness),name="Lid_White_Label_Film"),
            (242,242,238),"IMAGE_DERIVED white CONTROL HUB band; text omitted; cosmetic film")


def _ports(ctx, comp, center, edges, deck, e):
    x,y,z = center
    x0,x1,y0,y1 = edges
    wall, h = e("Wall"), e("Socket_Height")

    def socket(name, px, py, w, d, rgb, anchor=None, note=""):
        a,b = (px-w/2,py-d/2,deck),(px+w/2,py+d/2,deck+h)
        body = _finish(util.box(comp,a,b,name=name),rgb,
                       "IMAGE_DERIVED location/order; UNVERIFIED housing envelope. "+note)
        util.box(comp,(a[0]+wall,a[1]+wall,deck+wall),
                 (b[0]-wall,b[1]-wall,deck+h),op="cut",participants=[body],name=name+"_Mouth")
        body.name = name
        ctx.anchor(anchor or "HUB_PORT_"+name,(px,py,deck+h),(0,0,1),
                   "IMAGE_DERIVED upward insertion; UNVERIFIED centre. "+note)

    row = [("E2",e("Encoder_Width")),("M4",e("Motor_Width")),("M3",e("Motor_Width")),
           ("M2",e("Motor_Width")),("M1",e("Motor_Width")),("E1",e("Encoder_Width")),
           ("S4",e("Servo_Width")),("S3",e("Servo_Width")),("S2",e("Servo_Width")),("S1",e("Servo_Width"))]
    total = sum(w for _,w in row)+e("Motor_Row_Gap")*(len(row)-1)
    cursor = x-total/2
    for label,w in row:
        socket(label,cursor+w/2,y1-e("Motor_Row_Inset"),w,
               e("Servo_Depth") if label.startswith("S") else e("Socket_Depth"),
               (25,25,25) if label.startswith("S") else (230,230,220),
               note="Official motor XH 2.0 wording is not standard JST XH 2.50 pitch; measure actual mating part.")
        cursor += w+e("Motor_Row_Gap")
    for i,label in enumerate(("A0","A1","D3/D4","D5/D6","D7/D8","I2C1","I2C2","I2C3"),1):
        rgb = (225,210,20) if i<3 else ((220,35,30) if i>5 else (230,230,220))
        socket("GROVE_%d_%s" % (i,label.replace("/","_")),x0+e("Grove_Inset"),
               y+e("Grove_Start_Y")-(i-1)*e("Grove_Row_Pitch"),e("Grove_Width"),e("Grove_Depth"),
               rgb,anchor="HUB_PORT_GROVE_%d" % i,note="Printed label "+label+"; HY2.0 nominal 2 mm pin pitch (STANDARD).")
    socket("PWR_T",x1-e("Power_Inset"),y+e("Power_Start_Y"),e("T_Width"),e("T_Depth"),(190,25,25))
    socket("PWR_XH",x1-e("Power_Inset"),y+e("Power_Start_Y")-e("Power_Row_Pitch"),
           e("Motor_Width"),e("Socket_Depth"),(230,230,220))
    sz = z+e("Side_Port_Z")
    usb = _finish(util.box(comp,(x-e("USB_Width")/2,y0,sz-e("USB_Height")/2),
                           (x+e("USB_Width")/2,y0+e("USB_Depth"),sz+e("USB_Height")/2),name="USB_C"),
                  (155,158,160),"STANDARD approximate 8.9 x 3.2 mm USB-C envelope, not OhStem verified")
    util.box(comp,(x-e("USB_Width")/2+wall/2,y0,sz-e("USB_Height")/2+wall/2),
             (x+e("USB_Width")/2-wall/2,y0+e("USB_Depth")-wall,sz+e("USB_Height")/2-wall/2),
             op="cut",participants=[usb],name="USB_C_Mouth")
    usb.name = "USB_C"
    ctx.anchor("HUB_PORT_USBC",(x,y0,sz),(0,-1,0),"IMAGE_DERIVED bottom sidewall; UNVERIFIED robot rotation")
    dx = x+e("DC_Offset_X")
    dc = _finish(util.cylinder(comp,(dx,y0,sz),(dx,y0+e("DC_Depth"),sz),e("DC_Outer_Diameter")/2,
                              name="PWR_DC5521"),(25,25,25),"STANDARD DC5521 mating interface; housing UNVERIFIED")
    util.cylinder(comp,(dx,y0,sz),(dx,y0+e("DC_Depth")-wall,sz),2.75,
                  op="cut",participants=[dc],name="DC5521_Bore")  # STANDARD 5.5 mm barrel mating bore.
    dc.name = "PWR_DC5521"
    ctx.anchor("HUB_PORT_DC5521",(dx,y0,sz),(0,-1,0),"DC5521 hub power input; selected for image-derived battery barrel lead")
    access = max(35,e("Access_Length"))
    ctx.keepout("USBC_ACCESS",(x-e("USB_Width")/2-5,y0-access,sz-5),
                (x+e("USB_Width")/2+5,y0,sz+e("Access_Height")))
    ctx.keepout("PWR_ACCESS",(dx-e("DC_Outer_Diameter"),y0-access,sz-5),
                (x1,y+e("Power_Start_Y")+e("T_Depth"),deck+h+e("Access_Height")))
    ctx.keepout("GROVE_ACCESS",(x0,y+e("Grove_Start_Y")-7*e("Grove_Row_Pitch")-e("Grove_Depth"),deck+h),
                (x0+2*e("Grove_Inset"),y+e("Grove_Start_Y")+e("Grove_Depth"),deck+h+e("Access_Height")))


def _battery(ctx, comp, holder, c, dims, e):
    x,y,z = c
    length,width,height = dims
    if width <= height:
        raise ValueError("Side-by-side battery width must exceed its height")
    r, offset = height/2,(width-height)/2
    blue = (30,75,230)
    # One wrapped physical pack: bridge plus two joined lobes, not exposed cells.
    pack = _finish(util.box(comp,(x-length/2,y-offset,z-r*0.8),
                            (x+length/2,y+offset,z+r*0.8),name="Blue_Shrinkwrapped_2S_Pack"),
                   blue,"IMAGE_DERIVED replacement pack form only; applicability to 2500mAh kit UNVERIFIED")
    for sy in (-1,1):
        util.cylinder(comp,(x-length/2,y+sy*offset,z),(x+length/2,y+sy*offset,z),r,
                      op="join",participants=[pack],name="Blue_Shrinkwrapped_2S_Pack")
    util.tag(pack,"electrical_spec","VERIFIED kit: 2S, 8.4 V listed, 2500 mAh; replacement listing 3000mAh differs")
    lead = (x+length/2,y,z)
    for i in (-1,1):
        py = y+i*e("Battery_Plug_Diameter")
        end = x+length/2+e("Battery_Lead_Length")
        _finish(util.cylinder(comp,(lead[0],py,z),(end,py,z),e("Battery_Lead_Diameter")/2,
                              name="Battery_%s_Pigtail" % ("Power" if i<0 else "Charge")),
                (20,20,20),"PRELIMINARY short local lead; wiring owns continuation to hub")
        if i < 0:
            ctx.anchor("BATTERY_LEAD_EXIT",(end,py,z),(1,0,0),
                       "UNVERIFIED physical power-pigtail end; wiring continues to inserted hub plug")
            lr = e("Battery_Lead_Diameter")/2
            ctx.keepout("BATTERY_POWER_PIGTAIL",(lead[0],py-lr,z-lr),(end,py+lr,z+lr))
            mouth = ctx.anchors["HUB_PORT_DC5521"]["p"]
            px,sy,pz = mouth
            back_y = sy-e("Battery_Plug_Length")
            body = _finish(util.cylinder(comp,(px,back_y,pz),(px,sy,pz),e("Battery_Plug_Diameter")/2,
                                        name="Battery_DC_Plug"),(20,20,20),
                           "IMAGE_DERIVED male barrel plug inserted at hub; dimensions UNVERIFIED")
            util.cylinder(comp,(px,sy,pz),(px,sy+e("Battery_Plug_Length")/2,pz),2.75,
                          op="join",participants=[body],name="Battery_DC_Plug")
            ctx.anchor("BATTERY_HUB_PLUG_LEAD",(px,back_y,pz),(0,-1,0),
                       "UNVERIFIED cable exit at rear of physically inserted DC5521 plug")
            continue
        grip_end = end+e("Battery_Plug_Length")
        body = _finish(util.cylinder(comp,(end,py,z),(grip_end,py,z),e("Battery_Plug_Diameter")/2,
                                    name="Battery_Charge_Socket"),
                       (20,20,20),"IMAGE_DERIVED barrel leads; DC5521 compatibility UNVERIFIED")
        util.cylinder(comp,(grip_end-e("Battery_Plug_Length")/2,py,z),(grip_end,py,z),2.75,
                      op="cut",participants=[body],name="Charging_Socket_Bore")
        body.name = "Battery_Charge_Socket"
        pr = e("Battery_Plug_Diameter")/2
        ctx.keepout("BATTERY_CHARGE_LEAD",(lead[0],py-pr,z-pr),(grip_end,py+pr,z+pr))
    # A single provisional U strap, joined at both bends. It touches the pack
    # envelope and plate, but does not occupy the pack volume.
    t, half = e("Strap_Thickness"),e("Strap_Width")/2
    above = ctx.v["UNVERIFIED_Battery_Mount"] >= 0.5
    cross_z = z+r if above else z-r-t
    strap = _finish(util.box(holder,(x-half,y-width/2-t,cross_z),
                             (x+half,y+width/2+t,cross_z+t),name="PRELIMINARY_U_Retention_Strap"),
                    (30,30,30),"PRELIMINARY bracket: actual retention not established")
    plate_z = params.plate_top_z(ctx.v) if above else params.plate_bottom_z(ctx.v)
    for sy in (-1,1):
        ya,yb = (y-width/2-t,y-width/2) if sy<0 else (y+width/2,y+width/2+t)
        util.box(holder,(x-half,ya,min(plate_z,cross_z)),
                 (x+half,yb,max(plate_z,cross_z+t)),op="join",participants=[strap],
                 name="PRELIMINARY_U_Retention_Strap")

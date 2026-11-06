import json,pathlib
root=pathlib.Path('.')
manifest=json.loads((root/'refs/image_manifest.json').read_text())
urls={x['file']:x['url'] for x in manifest}
pages={
 'beam':'https://ohstem.vn/san-pham/beam-x-khung-xe-robot-orc-k2/',
 'intro':'https://wiki.ohstem.vn/orc_bot/robot-orc-k2/gioi-thieu-update',
 'assembly':'https://wiki.ohstem.vn/orc_bot/robot-orc-k2/lap-rap-update',
 'hub':'https://ohstem.vn/san-pham/orc-control-hub/',
 'encoder':'https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v-encoder/',
 'plain':'https://ohstem.vn/san-pham/dong-co-giam-toc-6v-xanh-truc-kim-loai/',
 'yellow':'https://ohstem.vn/san-pham/dong-co-dc-giam-toc-6v/',
 'wheels':'https://ohstem.vn/san-pham/banh-xe-mecanum-60mm/',
 'battery':'https://ohstem.vn/san-pham/pin-sac-2s-dung-cho-robot-orc-k2/',
 'upgrade':'https://shop.ohstem.vn/san-pham/dong-co-oh-ga25-370-6v-250rpm-encoder/',
 'app':'https://app.ohstem.vn/#!/aib/view/cloud/a68ua8d4/'
}
B='refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-2.jpg'
BP='refs/img/beam-2025-08-khung-xe-robot-orc-k2-ohstem-.jpg'
BA='refs/img/beam-2024-12-khung-xe-robot-orc-k2-ohstem-6-1.png'
A='refs/img/assembly-k2-lapdongco1.PNG'; A3='refs/img/assembly-k2-lapdongco3.PNG'; AX='refs/img/assembly-k2-lapbanhxe1.PNG'
H='refs/img/intro-orc_hub.png'; HT='refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-4-1.png'
HS='refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-2-2.png'
HD='refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-6x4-min.png'
K='refs/img/intro-orc-k2.PNG'; E='refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-3.jpg'
EP='refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-5.jpg'
P='refs/img/k2-plain-motor-dong-co-giam-toc-6v-xanh-cho-robot-orc-k2-4.jpg'
W='refs/img/wheels-banh-xe-mecanum-60mm-ohstem.jpg'; WS='refs/img/wheels-banh-xe-mecanum-60mm-ohstem-1.jpg'
BAT='refs/img/battery-pin-sac-2s-orc-k2-1-e1730365029601.jpg'
V='VERIFIED'; I='IMAGE-DERIVED'; U='UNKNOWN'
def f(value,status,page,images=(),note=None):
 if isinstance(images,str): images=[images]
 d={'value':value,'status':status,'source':[pages[page]],'images':list(images)}
 for im in images:
  if im in urls: d['source'].append(urls[im])
 if note:d['note']=note
 return d
D={
 'schema_version':1,
 'research_date':'2026-10-29',
 'scope':'OhStem ORC K2 Starter Kit Beam X base car; older blue/black plastic gearmotor configuration. No Fusion access or changes.',
 'status_definitions':{V:'Explicit official text or legible numeric/label annotation; no photo scaling.',I:'Visible official image geometry/layout/count; never a measured dimension.',U:'Not established by reviewed official evidence. null means unknown; do not substitute a CAD dimension.'},
 'coordinate_convention':'Top view: robot front at page top; left/right are robot left/right. Hub device edges are independent of robot edges: top means motor-port edge with CONTROL HUB text upright. Slashes describe visible top roller axes.',
 'sources':pages,
 'plate':{
  'quantity':f(1,V,'beam',B),
  'catalog_size_mm':f([225,160],V,'beam',B,'Official text is 22.5 cm x 16 cm; not a flat-pattern drawing.'),
  'length_axis':f('225 is the long fore-aft axis; 160 is the shorter transverse axis in the depicted assembly',I,'beam',[B,BA],'Axis assignment is image-derived; the numeric size is separately VERIFIED. Bent/flat extent convention is unspecified.'),
  'outline':f('Broad front and rear crosspieces joined by a narrower waist: deep opposed side recesses with sloping shoulders; broad shallow central recess in each end edge leaves four outward corner ears. X-like outline, not a large X-shaped through-hole.',I,'beam',[B,BP]),
  'construction':f('Planar perforated web with four bent roughly right-angle downturned side flanges, one beside each wheel; bends stop at waist cut-outs. Not a purely flat plate.',I,'beam',BP),
  'colour':f('Black/dark grey finish',I,'beam',BP),
  'material_grade_and_thickness_mm':f(None,U,'beam',BP,'Metal-sheet appearance; alloy, steel versus aluminium, coating specification, thickness and bend radii not stated.'),
  'web_holes':f('Small round perforations; one large central round aperture; six rounded slots around it (two longitudinal and four diagonal); four transverse obround slots, one in each end ear.',I,'beam',B),
  'grid':f('Regular staggered round-hole lattice: alternate rows offset by half a column. Each broad end has seven fully populated rows alternating 10,9,10,9,10,9,10 holes; transition/waist rows are interrupted by outline and central apertures.',I,'beam',B,'Counts are read from top image, not a pitch or a complete hole inventory.'),
  'flange_holes':f('Round mounting perforations plus larger shaft-clearance opening and elongated slots; two through-body bolts mount each depicted encoder motor to its side flange.',I,'assembly',[A,BP]),
  'hole_pitch_diameters_coordinates_mm':f(None,U,'beam',B,'No hole pitch, hole diameter, slot lengths, flange height or exact contour coordinates found.')
 },
 'motors':{
  'kit_population':f({'plain_6v':2,'encoder_6v':2},V,'intro'),
  'motor_form_factor':f('Blue rectangular plastic gearbox with black motor shroud for plain motors; black rectangular plastic gearbox plus longer rear shroud for encoder motors. Offset transverse output shaft; TT/SK11S-style plastic gearmotor family, not cylindrical GA25/JGA25 or N20.',I,'assembly',[A,A3,P,E],'Exact manufacturer/model of the black encoder motor not stated.'),
  'yellow_tt_variant':f('Yellow TT plastic gearmotors appear in the older Beam X rendering and discontinued generic 6V motor listing; current assembly illustration uses blue plain and black encoder units.',I,'beam',[BA,'refs/img/plain-motor-dong-co-dc-giam-toc-6v-1.jpg'],'Do not model all four as yellow TT motors.'),
  'plain_spec':f({'operating_voltage_v':[3,9],'gear_ratio':'1:90','no_load_rpm_at_6v':200,'connector_title':'XH 2.54'},V,'plain',P,'Plain motor title says XH 2.54; hub text says XH 2.0. Physical mating/pitch needs checking.'),
  'encoder_spec':f({'recommended_voltage_v':6,'gear_ratio':'1:48','encoder':'Hall AB quadrature','connector_title':'6P 2.0 mm'},V,'encoder',EP),
  'encoder_external_appearance':f('Rear black enclosure behind motor can, with white six-pin socket at the tail. Small internal parts partly visible through side opening; no exposed slotted optical encoder disc is shown.',I,'encoder',[EP,E]),
  'encoder_disc_pcb_geometry':f(None,U,'encoder',EP,'Exact Hall PCB, magnet/disc shape, dimensions and internal location are hidden.'),
  'motor_mount':f('M3 x 25 through-body bolts and locking nuts',V,'assembly',A),
  'motor_mount_side':f('Motor bodies below web, inside the downturned side flanges; shaft projects outward through flange to wheel. Exploded assembly is inverted, with flanges upward.',I,'assembly',[A,A3,K]),
  'shaft_type':f('Metal output with opposed flats (double-D/flattened shaft appearance), axial hole visible; not an exposed hex shaft. Blue and black motors have similar flat-sided outputs.',I,'plain',[P,E],'Confirm actual flat profile, diameter, bore and protrusion with calipers; do not assume GA25 single-D dimensions.'),
  'shaft_and_body_dimensions_mm':f(None,U,'encoder',[E,P]),
  'ga25_upgrade':f('Official GA25-370 upgrade requires a different brass mecanum coupler when replacing old blue/black K2 motors; its dimensions must not be transferred to this kit.',V,'upgrade'),
  'official_encoder_corners':f(['RL','RR'],I,'assembly',AX,'Bottom pair explicitly labelled encoder left/right; top pair labelled left/right plain. Taking diagram top as front agrees with the assembled gripper-front photo. No front arrow is printed.'),
  'official_port_corner_map':f(None,U,'assembly',AX,'Official diagram establishes motor classes at corners, not M1/M2/E1/E2 wiring.'),
  'project_wiring':{'value':{'M1':'FL plain','M2':'FR plain','E1':'RL encoder','E2':'RR encoder'},'status':U,'source':['D:/mecanum-autonomous-robot/docs/hardware/orc-k2-bringup-checklist.md'],'images':[],'note':'Known user-project wiring read from canonical local checklist. UNKNOWN applies only to official corroboration of port numbers; motor-class positions agree with official images. Preserve this project map.'}
 },
 'wheels':{
  'quantity':f(4,V,'assembly',A3),
  'diameter_mm':f(60,V,'wheels',WS),
  'roller_count':f(9,I,'wheels',W,'Nine circumferential roller stations counted around the close-up; verify physically before detailed roller CAD.'),
  'roller_angle_deg':f(None,U,'wheels',W,'Oblique rollers look approximately 45 degrees, but no exact angle is stated or dimensioned; perspective does not verify 45.'),
  'hub_and_colour':f('Red scalloped wheel side frames, black rollers and black spoked central hub with axial screw hole. Light-coloured roller end bushes visible.',I,'wheels',W),
  'width_mm':f(None,U,'wheels',W),
  'coupler':f('Black plastic adapter, broad cylindrical inner collar with flat-sided shaft socket and external hexagonal outer section engaging wheel hub; axial screw retention. Not a flexible shaft coupling.',I,'wheels',[WS,A3],'Material plastic is stated in product title; socket exact profile/fit and hex across-flats remain unmeasured.'),
  'coupler_material':f('Plastic adapters supplied with screws',V,'wheels',WS),
  'roller_rule':f('Roller directions must form X when viewed from above',V,'assembly',AX),
  'roller_slant_top_view':{c:f(v,I,'assembly',AX,'Front at image top; slash is the visible top roller axis, not roller handedness viewed from outside wheel.') for c,v in {'FL':'\\','FR':'/','RL':'/','RR':'\\'}.items()},
  'roller_slant_description':f('FL: upper-left to lower-right; FR: upper-right to lower-left; RL: lower-left to upper-right; RR: lower-right to upper-left. Extending all four directions inward gives X.',I,'assembly',AX)
 },
 'hub':{
  'controller':f('ESP32-S3 ORC Control Hub',V,'hub'),
  'board_vs_case':f('Black/dark grey rounded rectangular enclosure with raised central lid, orange/white graphic and exposed recessed peripheral ports; official montage also shows separate controller and motor-driver PCBs. Model the enclosure, not a bare single PCB outline.',I,'hub',[H,'refs/img/hub-ORC-Control-Hub-bo-dieu-khien-robot-tai-ohstem-1-1.png']),
  'mounting_holes':f('Four round mounting holes near outer corners, approximately rectangular pattern, visible in wiki housing photo. Some older product photos show covered/filled corners.',I,'intro',H),
  'dimensions_hole_spacing_mm':f(None,U,'hub',[H,HD],'No dimension drawing located. 6x4-min is a Grove-category infographic; 2/3/3 count ports, not dimensions. No mm values appear.'),
  'plain_motor_ports':f({'count':4,'connector':'XH 2.0 2P'},V,'hub',HT),
  'encoder_motor_ports':f({'count':2,'connector':'PH 2.0 6P'},V,'hub',HT),
  'servo_ports':f({'count':4,'pins_per_port':3},V,'hub',HT),
  'grove_categories':f({'digital':3,'analog':2,'i2c':3},V,'hub',HD),
  'power_inputs':f(['T connector','XH 2P','DC 5521'],V,'hub',HS,'Official maximum input 12V; no inferred power pin pitch.'),
  'grove_printed_labels':f(['A0','A1','D3/D4','D5/D6','D7/D8','I2C1','I2C2','I2C3'],V,'hub',HT,'Transcribed legible labels; some earlier photos use I2C2/I2C3 instead of slash notation. D13 and RGB are indicator labels, not extra Grove ports.'),
  'motor_servo_printed_labels':f(['E2','M4','M3','M2','M1','E1','S4','S3','S2','S1'],V,'hub',HT,'Left to right along device top edge.'),
  'buttons':f(['BOOT','RESET'],V,'hub',HS),
  'power_switch':f('OFF/ON slide switch on top surface of device right strip, below battery sockets and above green BOOT button',I,'hub',HT),
  'imu':f('Integrated six-axis accelerometer and gyroscope',V,'hub'),
  'imu_position':f(None,U,'hub',H,'Hidden beneath enclosure; no identifiable physical IMU position in reviewed images.')
 },
 'hub_edges':{
  'device_top':f(['E2','M4','M3','M2','M1','E1','S4','S3','S2','S1'],I,'hub',HT,'Ports open upward in recessed top surface; do not assume all insertion vectors horizontal.'),
  'device_left':f(['A0','A1','D3/D4','D5/D6','D7/D8','I2C1','I2C2','I2C3'],I,'hub',HT,'Listed top to bottom; D13 indicator above and RGB indicator below.'),
  'device_right':f(['T power input','XH 2P power input','OFF/ON switch','BOOT'],I,'hub',HT,'Listed top to bottom; switch/button on upper face.'),
  'device_bottom_sidewall':f(['RESET small recessed button at left','USB-C near centre','DC 5521 barrel jack toward right'],I,'hub',HS,'Left/right stated with CONTROL HUB writing upright, motor edge at top.'),
  'robot_front':f(None,U,'intro',K,'Device-to-robot rotation not unambiguously established.'),
  'robot_left':f(None,U,'intro',K)
 },
 'hub_mount':{
  'position':f('Hub sits above chassis web near centre/rear, behind the front gripper structure in the Starter photo',I,'intro',K,'Gripper is only a front landmark; excluded from base-car CAD.'),
  'front_facing_device_edge':f(None,U,'intro',K,'Foreshortened/obscured photo is insufficient to fix exact case rotation.'),
  'standoffs':f(None,U,'intro',[H,K],'Four case holes do not establish four installed standoffs. Type, count, height, screw size and exact chassis holes unknown.')
 },
 'battery':{
  'kit_spec':f({'series_cells':2,'listed_voltage_v':8.4,'capacity_mah':2500},V,'intro','refs/img/intro-1.12.png','The illustrations 1.11/1.12 are generic cell/holder/protected-pack examples; not proof of supplied K2 holder.'),
  'replacement_listing_conflict':f({'listed_capacity_mah':3000,'listed_voltage_v':8.4,'text_colour':'green'},V,'battery',BAT,'Different from 2500mAh kit guide; product photo is blue. Do not silently replace kit specification.'),
  'form':f('Blue shrink-wrapped side-by-side two-cylinder pack with attached leads; not an exposed removable 2x18650 holder in dedicated K2 product photo',I,'battery',BAT,'Exact cell format (18650 or other), BMS and applicability to user 2500mAh pack remain unconfirmed.'),
  'connectors':f('Male DC barrel plug plus female barrel charging socket on two leads',I,'battery',BAT,'DC 5521 is supported by hub text, but exact battery plug diameters are not stated.'),
  'connector_dimensions_mm':f(None,U,'battery',BAT),
  'mount_position':f(None,U,'intro',K,'No unambiguous base-car battery location shown; cannot establish top/bottom or front/rear.'),
  'retention':f(None,U,'intro',K,'Holder, velcro, zip ties, count and orientation not established.')
 },
 'fasteners_and_wiring':{
  'encoder_mount_hardware':f({'M3x25_bolts':4,'locking_nuts':4,'motors_in_step':2},V,'assembly',A,'Step 1 covers encoder pair, two bolts per motor.'),
  'all_four_motor_hardware_total':f({'M3x25_bolts':8,'locking_nuts':8},I,'assembly',[A,A3],'Assembly-completion image repeats two body mounts for each plain motor; total inferred from pictured installation, not a published full BOM.'),
  'coupler_quantity':f(4,V,'assembly',A3),
  'wheel_screw_sets':f({'long_screws':4,'short_screws':4},I,'wheels',WS,'Product photo inventory; sizes, thread and exact allocation not stated.'),
  'encoder_pin_sequence':f(['M-','GND','A','B','VCC','M+'],V,'encoder','refs/img/encoder-motor-dong-co-dc-giam-toc-6v-encoder-cho-robot-orc-k2-so-do-chan.jpg','Numbered 1..6 as in official pin diagram; connector view matters.'),
  'base_motor_cables':f('Two ordinary two-wire motor leads plus two six-wire encoder/motor harnesses, routed to project M1/M2/E1/E2 map',I,'assembly',[A3,EP,P],'Counts follow installed motor population; harness lengths and routing are not verified.'),
  'cable_lengths_routes_and_other_fasteners':f(None,U,'intro',K,'No reliable base-car full BOM, hub/battery mounting hardware quantities, wire gauge or cut lengths found.')
 },
 'official_cad':{
  'step_dxf':f(None,U,'beam',B,'No official STEP/STP/DXF/CAD download found on reviewed pages or targeted official-domain searches. Absence from search is not proof none exists.'),
  'online_assembly':f('Linked official assembly app exists but fetch exposes only loading shell; actual cloud assembly content unavailable through static fetch',U,'app','', 'App URL is reachable; internal guide is not verified.')
 }
}
# Empty string is not an image path.
D['official_cad']['online_assembly']['images']=[]
(root/'docs/reference_layout.json').write_text(json.dumps(D,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
lines=['# ORC K2 base-car reference facts','',
'Researched 2026-10-29. Scope: Beam X base with older blue/black motors. No Fusion access or model changes. All writes are under `refs/` and `docs/`.','',
'**VERIFIED** = official text or readable annotation. **IMAGE-DERIVED** = visible shape/layout/count, never a measured dimension. **UNKNOWN** = not established. A photo-derived count does not verify any millimetre geometry. JSON `null` means unknown.','',
'**Axes:** top view has front at page top. Hub device edges use upright CONTROL HUB lettering and motor ports at top; these are not assigned to robot edges.','',
'## Sources and access','',
'All four requested official pages and additional motor/wheel/battery pages were fetched and read. The web reader could not open the hub product page, but direct HTTPS fetched it successfully. Windows curl failed with Schannel SEC_E_NO_CREDENTIALS; Invoke-WebRequest failed on receive. Python HTTPS fallback downloaded the images as data only. No downloaded content was executed. Verified absolute image URLs and local filenames are in [the image manifest](../refs/image_manifest.json). The online assembly app returned a loading shell; its internal guide could not be inspected. No official host was wholly unreachable.','']
for k,u in pages.items():lines.append(f'- [{k}]({u})')
lines.extend(['','## Findings',''])
titles={'plate':'a. Beam X chassis','motors':'b-c. Motors and corner assignment','wheels':'d. Mecanum wheels','hub':'e. ORC Control Hub','hub_edges':'e. Hub edge layout','hub_mount':'g. Hub installation','battery':'f. Battery','fasteners_and_wiring':'h. Fasteners, couplers and wiring','official_cad':'CAD availability'}
def row(path,d):
 val=d['value']
 if isinstance(val,(dict,list)): val=json.dumps(val,ensure_ascii=False)
 if val is None:val='Unknown'
 note=(' '+d['note']) if d.get('note') else ''
 src=[]
 for u in d['source']:
  if u in pages.values():src.append('['+next(k for k,v in pages.items() if v==u)+']('+u+')')
  elif u.startswith('D:'):src.append('local checklist: `'+u+'`')
 ims=['['+p.split('/')[-1]+'](../'+p+')' for p in d['images']]
 return '| '+path+' | '+str(val).replace('|','/').replace('\\','&#92;')+note.replace('|','/')+' | '+d['status']+' | '+', '.join(src+ims)+' |'
for section,title in titles.items():
 lines.extend(['### '+title,'','| Item | Value / description | Status | Evidence |','| --- | --- | --- | --- |'])
 for key,d in D[section].items():
  if 'status' in d:lines.append(row(key,d))
  else:
   for sub,v in d.items():lines.append(row(key+'.'+sub,v))
 lines.append('')
lines.extend(['## Practical conclusions and caliper work','',
'Official text verifies the 225 x 160 mm catalogue size, 60 mm wheel size, two plain plus two encoder 6V motors, M3 x 25 motor bolts, hub connector counts/types and 2S 8.4V 2500mAh kit specification. Images establish bent flanges, black/blue motor shapes, the rear encoder pair, X roller layout and the intrinsic hub port arrangement. The local checklist is authoritative for this robot: M1=FL, M2=FR, E1=RL+encoder, E2=RR+encoder. Official images agree on motor classes and are silent on those port assignments.','',
'Before dimensionally faithful CAD, measure:','',
'- Chassis thickness, actual overall envelope and extent convention, flange heights/bends, outline recesses/ears, hole diameters/pitch/coordinates and all slot geometry.','- Motor body and rear-encoder envelope, bolt-hole spacing, shaft centre offsets, shaft flats/bore/protrusion; coupler length, socket profile and hex across-flats.','- Wheel width, hub recess/bore, roller count/angle and roller geometry; wheelbase, track and installed shaft-centre heights.','- Hub enclosure width/length/height, four mounting-hole coordinates/diameters, connector/button offsets and opening sizes; actual installed rotation, spacer type/height/count. Locate IMU from board documentation or direct inspection.','- Actual 2500mAh battery envelope, label and cell/pack form, plug dimensions, mount position/retention; cable lengths, connector pitch compatibility and installed fastener sizes.','',
'Do not infer dimensions from perspective images, treat generic 18650 illustrations as the supplied pack, import GA25 upgrade dimensions into old motors, or interpret the filename 6x4 as a hub size.'])
(root/'docs/reference_facts.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print('Wrote reference_facts.md and reference_layout.json')

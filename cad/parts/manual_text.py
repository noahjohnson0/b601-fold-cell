# The words of the manual. Run through make_manual.py. Step = (title, picture ids, what you need, steps, notes). Notes starting with "!" are warnings.
ST=[
("Print the parts",["prints"],["2 kg Bambu ABS","Bambu H2D"],[
 "Print <b>mast_fit_test.stl</b> first. Push the aluminum tube into its three sockets: 25.5, 25.6 and 25.7 mm. Pick the one that slides in by hand and does not rattle.",
 "The mast foot and the sleeve are drawn for <b>25.6</b>. If another socket fits better, get new files before printing those two.",
 "Print <b>one base_plate.stl</b> and test it on an arm (step 4) before printing the second.",
 "Print the rest, each lying the way its file opens. All files are in <code>cad/parts/stl/</code>; the base plates, power supply covers and wrist mounts are built by <code>scripts/setup/build_cad.py</code>.",
 "Before <b>wrist_mount.stl</b>, print the fit test <b>wrist_fit_base.stl</b> and <b>wrist_lid.stl</b>. Set the camera board on the four pegs, plug side over the slot, and screw the lid down with two M3 x 8 screws. The board should sit flat, not rock, and the lid must not touch the lens. If it does not fit, measure the board, its hole spacing and the hole size, and get new files."],
 ["Settings: Bambu ABS preset, textured plate, 0.2 mm layers, no supports, door closed until the plate is cool.","Base plates, mast foot, sleeve, cradle, coupler and wrist mounts: 6 walls, 50% infill. Everything else: 30% infill. These are recommendations, not tested.","The corner stops carry no load: PLA, 2 walls and 15% infill is enough for them.","Check the slicer's total weight before you start: 2 kg is enough at these settings by estimate, but not if everything is solid."]),
("Set the boards on the table",["boards"],["2 breadboards","4 C-clamps, 6 in","scraps of neoprene"],[
 "Spin one 1/4-20 x 3/4 in screw into a breadboard hole <b>by hand</b>. It should turn freely. If it binds after a turn or two, stop: the board may be metric (M6).",
 "Lay the boards side by side, centered left to right. That leaves 6 in of table at each end.",
 "Line their front edges up with the table's front edge. They stick out 2 in at the back.",
 "Put the four clamps on the front edge, about 14 in and 21 in either side of the middle. Put a neoprene scrap under each jaw. Leave them loose for now."],
 []),
("Join the boards",["couplers"],["mast foot","front coupler","12 screws 1/4-20 x 3/4 in","12 washers"],[
 "Set the mast foot over the seam at the back. Its hole rows sit 1 in and 5 in from the boards' back edge.",
 "Set the front coupler over the seam at the front, on the row 1 in from the front edge.",
 "One washer per screw. Start every screw by hand.",
 "Tighten the round holes on the <b>left</b> board first. Then push the boards together and tighten the slotted holes on the right board.",
 "Now tighten the four clamps."],
 ["!Use only the 3/4 in screws, always with exactly one washer. A longer screw goes past the board's 6 mm limit."]),
("Put the new plate on each arm",["plateunder","plateswap"],["2 arms, unpowered","2 base plates","3 mm hex key"],[
 "Lay the arm on its side on a towel, with the base hanging over the table edge. Have someone hold it.",
 "Take a photo of the underside, so you can see how it was.",
 "Undo the four long M4 screws under the stock plate, and any small screws in the middle. Keep the base column pressed together: those long screws hold the whole base.",
 "Swap the plates. The side with <b>six wide pockets faces the arm</b>. The side with four small pockets faces the table.",
 "Put the same screws back, a little at a time, in a cross pattern. Their heads must sit below the surface.",
 "Turn the base by hand. It should move the way it did before."],
 ["These screws are taken from Seeed's drawings, not from a real arm. If yours looks different, stop and compare it with Seeed's assembly guide before going on."]),
("Bolt the arms down",["arms"],["both arms","12 screws 1/4-20 x 3/4 in","12 washers","3/16 in hex key"],[
 "Both arms face the front. The middle of each base sits 10 in from the seam and 4 in from the boards' back edge.",
 "Count holes: 10th hole out from the seam, 4th row from the back.",
 "Start all six screws by hand, then tighten them in a cross pattern. Snug, not hard: ABS gives under pressure.",
 "Check them again the next day."],
 ["The two bases must end up 20 in (50.8 cm) apart, center to center."]),
("Corner stops and folding surface",["stops"],["4 corner stops","8 screws and washers","one folding panel"],[
 "Bolt the two stops with a lip at the back and the two without a lip at the front.",
 "Build each panel 15 x 20 in and exactly 3/4 in thick in total, including the tile, carpet or cloth on top.",
 "Slide the panel's back edge under the lips, then lower the front.",
 "To swap surfaces, lift the front edge and pull."],
 []),
("Camera pole",["mast","camera"],["aluminum tube","sleeve and cradle","C920x webcam","3 M5 x 30 mm screws, nuts and washers","1 screw 1/4-20 x 3/4 in and washer","lamp"],[
 "Drop an M5 nut into the hex pocket on the foot. Push the tube all the way in, then tighten the M5 screw until the tube does not move.",
 "Slide the sleeve down from the top. Set its top edge 36 in above the boards and tighten its M5 screw.",
 "Fix the cradle to the sleeve with the third M5 screw.",
 "Screw the webcam to the cradle with the 1/4-20 screw and washer. Go gently: check first how deep the camera's thread is.",
 "Tilt the camera 75 degrees down, so it looks at the towel, then tighten the hinge.",
 "Clamp the lamp on the tube just above the sleeve."],
 ["If the picture shakes, move the lamp off the pole first.","You can lower the sleeve later, to 24 in above the boards at the lowest."]),
("Wrist cameras",["wrist"],["2 wrist mounts","2 innomaker cameras","8 M3 x 12 mm screws","8 M2 x 6 mm self-tapping screws","Velcro ties"],[
 "Screw each camera onto its mount with four M2 screws. Turn them slowly: they cut their own thread in the plastic.",
 "With the wrist at its zero position, find the side of the gripper facing <b>away</b> from the last motor. The mount goes there.",
 "Take out any screws already in the rear holes. Fit the mount with four M3 x 12 screws, two from the front and two from the rear.",
 "Tie the cable to the back of the mount with two Velcro ties. Leave a loop of about 9 in, then tie it to the forearm.",
 "Open and close the fingers by hand and turn the wrist. Nothing should touch or pull."],
 ["Keep wrist roll within 90 degrees either way, and roll both cameras outward. Rolled inward, they can hit each other."]),
("Wire the power supplies",["psuswitch","terminals"],["2 Mean Well LRS-350-24","2 grounded cords, 16 AWG","red and black 14 AWG wire","2 fuse holders","crimp tool and blue fork terminals","2 cable glands","2 front covers"],[
 "!Keep both cords unplugged through this whole step.",
 "Set the switch on the side of each supply to <b>115 V</b>. Do it now: on the left supply it ends up facing the board.",
 "Fit a cable gland in the front cover's large hole, nut on the inside.",
 "<b>Feed everything through the cover first</b>: the mains cord through the gland, then the red fuse lead and the black wire through the two small holes.",
 "Strip the cord and crimp a blue fork on each wire. Tug each one hard.",
 "Connect the mains: <b>black to 1 (L), white to 2 (N), green to 3 (ground)</b>.",
 "Connect 24 V: <b>black to one of 4 to 6 (-V), red fuse lead to one of 7 to 9 (+V)</b>.",
 "Check every wire against the label on the supply itself. Tug each one again."],
 ["If a cord's wires are not black, white and green, stop and identify each wire with a meter before connecting it."]),
("Close and mount the supplies",["covers"],["2 rear covers, 2 sliders, 2 brackets","6 screws M4 x 6 mm","4 screws M4 x 5 mm","2 screws M4 x 12 mm with washers","2 screws 1/4-20 x 3/4 in with washers"],[
 "Slide the front cover on. Fix it with two M4 x 6 screws, one per side.",
 "Zip-tie the two 24 V wires to the small bar inside. Tighten the gland until the cord cannot slide.",
 "Push the slider in from below. Fix it with two <b>M4 x 5</b> screws. The longer ones can hit the inside.",
 "Put the rear cover on. Use one M4 x 6 screw on the outer side.",
 "On the side facing the board, fix the bracket with the M4 x 12 screw and washer, through the cover.",
 "Set one supply in the gap at each end, covered terminals toward the back. Bolt the bracket to the outermost hole column, 14th hole from the back."],
 ["!No bare metal or terminal may be reachable with a finger once the covers are on."]),
("24 V wiring, left arm",["wireL"],["wiring tray","2 WAGO connectors","1 female XT30 lead","Seeed separation board and USB-CAN board","2 screws 1/4-20 and washers"],[
 "Bolt the tray to the board beside the left arm. Hold the small boards on it with Velcro ties through the slots.",
 "Red: supply, fuse, WAGO, then the red wire of the XT30 lead.",
 "Black: supply, WAGO, then the black wire of the XT30 lead.",
 "Strip each wire to the length marked on the WAGO (about 11 mm). Close the lever, then tug.",
 "Plug the small 2-pin cable from the separation board into the USB-CAN board.",
 "<b>Do not plug in the XT30 or the arm yet.</b> That comes after the voltage check."],
 []),
("24 V wiring, right arm with the e-stop module",["wireR"],["wiring tray","2 WAGO connectors","1 female XT30 lead","e-stop module","USB-CAN board","2-pin cable with one bare end"],[
 "Wire red and black the same way as the left arm. The XT30 goes to the module's 24 V input.",
 "The module replaces the separation board on this arm.",
 "Run the 2-pin cable from the USB-CAN board to the module's clamps: <b>H to CANH, L to CANL</b>.",
 "Leave air around the finned resistor. It gets hot. Keep cables, tape and neoprene off it.",
 "<b>Leave the XT30 and the arm unplugged for now.</b>"],
 ["The 2-pin cable may be in the module's box. If not, cut the spare one from this arm's separation board.","If the leaflet in the box disagrees with this page, follow the leaflet."]),
("Mains and stop button",["mains"],["power strip","push-button stop","10 ft extension cord"],[
 "Fix the strip under the wood, behind the front rail, where you can reach its switch.",
 "Plug both supplies into the strip. Plug nothing else into it.",
 "Plug the strip into the back of the stop button's plug. Plug that into the extension cord.",
 "Put the stop button on the front right corner of the table.",
 "Leave the extension cord out of the wall."],
 ["The hub, laptop and lamp go to other outlets, so they stay on when you press stop.","The button is rated 10 A. Switch on at the strip, and use the button only to stop."]),
("USB cables",["usb"],["USB hub with its power adapter","2 USB-A to USB-C cables","3 USB extensions"],[
 "Put the hub and laptop on a stand at the left end, off the table.",
 "Run all cables along the boards' back edge, over the mast foot and off the back.",
 "The three extensions go to the two wrist cameras and the overhead camera.",
 "The two USB-C cables go to the two USB-CAN boards. <b>Leave these two unplugged</b> until Seeed's setup asks for them.",
 "Label both ends of every cable."],
 []),
("First power-on, without the arms",["all"],["multimeter"],[
 "Both arms unplugged. Strip switched off. Stop button released.",
 "Everything still unplugged from the wall: check that each supply's metal case beeps to the round ground pin of its cord.",
 "Check that the two contacts of each XT30 do <b>not</b> beep to each other. A short chirp is fine.",
 "Plug into the wall, step back, and switch on at the strip.",
 "Set the meter to DC volts. Measure each XT30: it should read about <b>24 V</b>, positive on the side marked +.",
 "Press the stop button. Both supplies must go off.",
 "Switch off, pull the plug, and wait until the supplies' lights are out."],
 ["!If it reads negative, reads far from 24 V, trips or smells, unplug it and do not connect an arm."]),
("Connect the arms",["all"],["both arms","2 XT30 2+2 cables"],[
 "Power off and unplugged. Connect one arm only: 24 V XT30 first, then the XT30 2+2 cable to the arm's lowest motor.",
 "Check that the cable between motor 1 and motor 2 is plugged in.",
 "Clear the space around the arm and hold it, or rest it on something soft.",
 "Switch on at the strip, with your hand at the stop button.",
 "Follow <a href='https://wiki.seeedstudio.com/rebot_b601_dm_getting_started/'>Seeed's setup guide</a> to find the motors and set the zero position.",
 "Switch off. Do the same with the other arm on its own, then run both."],
 ["!Never plug or unplug an arm cable while the power is on.","!An arm falls when its power is cut. Keep hands and faces out from under it.","Stay at least 1 m away while an arm is moving.","Software for running both arms from the Quest, with the three cameras, is not finished; the real-arm backend in this repository is a stub."])]
FACTS=[("Screws into the boards","1/4-20 x 3/4 in, one washer each. 38 in total."),("Between the arms","20 in (50.8 cm), center to center"),("Folding panel","15 x 20 in, 3/4 in thick"),("Camera sleeve","top edge 36 in above the boards"),("Supply switch","115 V"),("Fuses","15 A, one per arm")]
e=lambda s:s
def li(s): return f'<li class="w">{s[1:]}</li>' if s[0]=="!" else f"<li>{s}</li>"
B=[]
for i,(t,im,need,do,notes) in enumerate(ST,1):
    v=lambda n:int((M/f"img/{n}.jpg").stat().st_mtime)
    B.append(f'<section id="s{i}"><h2><label><input type="checkbox" data-k="{i}"><span>{i}. {t}</span></label></h2>'+"".join(f'<img loading="lazy" src="img/{n}.jpg?v={v(n)}" alt="{t}" width="1800" height="1140">' for n in im)
      +f'<div class="c"><div><h3>You need</h3><ul>{"".join(f"<li>{x}</li>" for x in need)}</ul></div><div><h3>Do this</h3><ol>{"".join(li(x) for x in do)}</ol>'+"".join(f'<p class="{"w" if x[0]=="!" else "n"}">{x.lstrip("!")}</p>' for x in notes)+"</div></div></section>")
(M/"index.html").write_text(f'''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Towel cell assembly manual</title><style>
body{{margin:0;background:#fff;color:#16191c;font:17px/1.55 system-ui}}main{{max-width:980px;margin:0 auto;padding:32px 24px 90px}}h1{{font-size:32px;margin:0 0 6px}}h2{{font-size:25px;margin:0 0 14px}}h3{{font-size:15px;margin:0 0 6px;color:#59626b}}
section{{padding:34px 0;border-top:1px solid #d5dade}}img{{display:block;width:100%;height:auto;margin:0 0 16px;border:1px solid #e3e7ea;border-radius:6px}}.c{{display:grid;grid-template-columns:260px 1fr;gap:30px}}ul,ol{{margin:0;padding-left:22px}}li{{margin:0 0 8px}}
label{{display:flex;gap:12px;align-items:center;cursor:pointer}}input{{width:22px;height:22px;flex:none}}section.d h2 span{{color:#7b858e;text-decoration:line-through}}.w{{color:#b3261e;font-weight:600}}p{{margin:12px 0 0}}.n{{color:#59626b}}
nav{{columns:2;margin:20px 0 28px}}nav a{{display:block;padding:3px 0;color:#1f5fa8}}table{{border-collapse:collapse;width:100%;margin:0 0 26px}}td{{border-top:1px solid #e3e7ea;padding:7px 12px 7px 0}}code{{font-size:.9em}}a{{color:#1f5fa8}}
@media(max-width:760px){{.c{{grid-template-columns:1fr}}nav{{columns:1}}}}@media print{{section{{break-before:page;border:0;padding:0}}body{{font-size:13px}}nav{{display:none}}}}</style>
<main><h1>Towel cell assembly manual</h1><p class="n">Two reBot B601-DM arms on a 60 x 22 in table. In the pictures, colored parts are new in that step and pale parts are already there.</p>
<p class="w">Written before any parts arrived. Nothing has been test-fitted yet. If something does not match, stop and check it against the CAD before going on.</p>
<nav>{"".join(f'<a href="#s{i}">{i}. {s[0]}</a>' for i,s in enumerate(ST,1))}</nav><table>{"".join(f"<tr><td>{a}</td><td><b>{b}</b></td></tr>" for a,b in FACTS)}</table>
<p>Tools: 3/16 in, 4, 3 and 2.5 mm hex keys, small and medium Phillips screwdrivers, wire stripper, crimp tool, multimeter, tape measure.</p>
{"".join(B)}</main><script>document.querySelectorAll("input").forEach(b=>{{const k="step"+b.dataset.k,s=()=>b.closest("section").classList.toggle("d",b.checked);b.checked=localStorage[k]=="1";s();b.onchange=()=>{{localStorage[k]=b.checked?"1":"0";s()}}}})</script></html>''')
print("page written,",len(ST),"steps")

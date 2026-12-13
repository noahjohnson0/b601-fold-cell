"""Build the assembly manual: viewer/manual/index.html plus one picture per step, drawn from the same models as the viewer.
Needs serve.sh running.  uv run --no-project --with websocket-client python make_manual.py [shot ids to redraw; none = all, 'text' = page only]"""
import json,sys,time,base64,subprocess,urllib.request,pathlib,html,tempfile,shutil
H=pathlib.Path(__file__).parent; M=H/"viewer/manual"; SY=json.loads((H/"viewer/system.json").read_text()); PA=json.loads((H/"viewer/params.json").read_text())
P={p["file"][:-4]:dict(color=p["color"],metalness=p.get("metalness",0)) for p in SY["parts"]}
rgb=lambda c:"rgb(%d,%d,%d)"%tuple(round(255*v) for v in c)
P|={p["file"][:-4]:dict(color=rgb(p["color"])) for p in PA["parts"]}
P|={k:dict(color=c) for k,c in dict(plate=0xe2703a,coupler_front=0x3f9b8f,stop_back_left=0x8a6bb5,stop_back_right=0x8a6bb5,stop_front_left=0x8a6bb5,stop_front_right=0x8a6bb5,camera_pole=0xc4c9ce,mast_foot=0xc2527a,camera_sleeve=0xd97b9c,camera_cradle=0xc2527a,camera_body=0x23272b,camera_bolts=0xd9962a).items()}
P|={f"wrist{s}_{k}":dict(color=c) for s in "LR" for k,c in dict(mount=0x7fb03a,board=0x1d6b3a,lens=0x1b1d20,cable=0x5573a3,screws=0xd9962a).items()}
ARM=lambda s:[f"arm{s}_{i}" for i in range(7)]; W=lambda s:[f"wrist{s}_{k}" for k in("mount","board","lens","cable","screws")]
PLATES=[dict(n="plate",at=[0,y,0]) for y in (254,-254)]; STOPS=["stop_back_left","stop_back_right","stop_front_left","stop_front_right"]; MAST=["mast_foot","camera_pole","camera_sleeve","camera_cradle","camera_body","camera_bolts"]
TABLE=["sys_table","sys_frame"]; DECK=["boards","coupler_front","mast_foot"]; PSU=lambda s:[f"psu_{k}_{s}" for k in("case","terminals","switch","front","slider","rear","tie","gland","bolts")]
MAINS=lambda s:[f"sys_{k}_{s}" for k in("hot","neutral","earth")]; G=lambda n,x,y,**o:dict(n=n,part=1,grid=1,at=[x,y,0],**o)
ALL=[p["file"][:-4] for p in SY["parts"]]
SH={}
def shot(i,frm,to,new,old=(),labels=(),**o): SH[i]=dict(new=list(new),old=list(old),labels=list(labels),**{"from":frm,"to":to},**o)
shot("all",[2900,-2050,1750],[170,60,290],["boards","panel","towel","screws:base","screws:foot","screws:coupler","screws:stops",*PLATES,*ARM("L"),*ARM("R"),*W("L"),*W("R"),"coupler_front",*STOPS,*MAST,*ALL],fov=32,light=1500,
 labels=[["Left arm",[0,254,150],-210,-190],["Right arm",[0,-254,150],-190,-90],["Overhead camera",[30,0,870],210,-30],["Lamp",[40,200,1090],150,-10],["Stop button",[465,-691,35],-60,90],["Power supply",[180,-680,10],-190,40],["Power strip, underneath",[440,-113,-80],40,170],["Hub and laptop",[216,900,0],90,110]])
K={"base_plate":"#e2703a","mast_foot":"#c2527a","camera_sleeve":"#d97b9c","camera_cradle":"#c2527a","mast_fit_test":"#8a949c","coupler_front":"#3f9b8f","board_tray":"#4f9bd1","psu_front":"#d98a2b","psu_slider":"#b56f1c","psu_rear":"#4f9bd1","psu_tie":"#4f9bd1","wrist_mount":"#7fb03a"}
lay=[("base_plate",0,0),("base_plate",160,0),("mast_foot",330,0),("coupler_front",445,0),("board_tray",565,-50),("board_tray",565,50),("stop_back_left",-30,-180),("stop_back_right",20,-180),("stop_front_left",90,-180),("stop_front_right",175,-180),("camera_sleeve",275,-180),("camera_cradle",365,-180),("mast_fit_test",465,-180),("wrist_mount",570,-190),("wrist_mount",650,-190),
 ("psu_front",-30,-330),("psu_front",30,-330),("psu_rear",90,-330),("psu_rear",145,-330),("psu_slider",215,-330),("psu_slider",300,-330),("psu_tie",380,-330),("psu_tie",445,-330)]
shot("prints",[300,-1250,900],[300,-150,0],[G(n,x,y,c=K.get(n,"#8a6bb5")) for n,x,y in lay],fov=32,floor=0,labels=[["base plate x2",[60,80,14],30,-70],["mast foot",[300,20,104],40,-70],["front coupler",[445,80,14],30,-70],["wiring tray x2",[590,70,14],70,-60],["corner stops, 4 different",[20,-180,70],-150,-70],["sleeve",[275,-180,70],-10,-62],["cradle",[365,-180,24],15,-75],["test ring",[465,-180,20],0,-62],["wrist mount x2",[640,-190,38],80,-50],["power front cover x2",[0,-330,87],-120,110],["rear cover x2",[118,-330,45],0,105],["slider x2",[258,-330,3],20,85],["supply bracket x2",[412,-330,22],90,90]])
shot("boards",[1650,-1150,1050],[200,0,-20],["boards","sys_clamps"],TABLE,fov=32,light=1300,labels=[["Flush with the front edge",[508,120,0],170,80],["2 in over the back edge",[-95,-330,0],-110,-90],["Two boards, side by side",[200,0,0],40,-120],["4 C-clamps, front only",[516,345,10],150,-40]])
shot("couplers",[1050,-800,800],[190,0,20],[dict(n="coupler_front",at=[0,0,60]),dict(n="mast_foot",at=[0,0,60]),dict(n="screws:coupler",up=105),dict(n="screws:foot",up=105)],["boards"],fov=30,labels=[["Front coupler, 4 screws",[488,0,74],90,90],["Mast foot, 8 screws",[-50,0,164],-60,-95],["Round holes: left board",[-76,76,74],230,-60],["Slots: right board",[-76,-76,74],-230,10]])
shot("plateunder",[0,-520,-330],[0,0,0],[dict(n="base_plate",part=1,c="#e2703a",at=[-90,0,0]),dict(n="base_plate",part=1,c="#e2703a",at=[90,0,0],rot=[180,0,0])],fov=30,up=[0,0,1],sun=[-.4,-.9,-1.1],labels=[["UNDERSIDE: 4 pockets for the arm's long screws",[-58,-32,0],-90,-190],["TOP: 6 wide pockets for the board screws",[90,-76,-13],110,-235]])
shot("plateswap",[330,-460,190],[0,0,30],[dict(n="base_plate",part=1,c="#e2703a"),dict(n="m4x75",at=[0,0,-70])],[dict(n="seeed_base_link",part=1,at=[0,0,62])],fov=28,dash=[[[x,y,5],[x,y,62]] for x in(-32,32) for y in(-32,32)],labels=[["Arm's base column",[46,-10,100],170,-40],["New plate",[70,-40,8],190,10],["The arm's own four long M4 screws, from below",[32,-32,-60],250,60]])
shot("arms",[900,-900,720],[60,0,120],[*PLATES,*ARM("L"),*ARM("R"),dict(n="screws:base",up=70)],DECK+["screws:foot","screws:coupler"],fov=32,labels=[["Right arm",[0,-300,150],-190,-110],["Left arm",[424,250,95],60,120],["6 screws per arm",[50.8,-330,96],-200,60]])
shot("stops",[1150,-700,650],[265,0,30],[*STOPS,"screws:stops",dict(n="panel",at=[14,0,32],rot=[0,-9,0])],DECK+PLATES+["screws:base","screws:foot","screws:coupler"],fov=26,labels=[["1. Back edge goes under the lips",[90,-235,24],-60,-150],["2. Front edge drops down",[465,0,75],130,90],["Corner stop, 2 screws",[450,-279,20],-120,90]])
shot("mast",[420,-560,420],[-40,0,120],["mast_foot",dict(n="camera_pole",at=[0,0,130])],["boards","screws:foot",*PLATES,"screws:base"],fov=26,dash=[[[-50.8,0,104],[-50.8,0,134]]],labels=[["Aluminum tube",[-38,0,220],150,-30],["Pushes 4 in into the foot",[-38,0,104],210,10],["M5 x 30 pinch screw + nut",[-84,0,94],-200,-40]])
shot("camera",[430,-400,1080],[-5,0,920],["camera_sleeve","camera_cradle","camera_body","camera_bolts"],["camera_pole","sys_lamp","sys_lamp_neck"],fov=32,light=500,labels=[["Sleeve slides on the tube",[-30,-23,880],-220,60],["Sleeve top 36 in above the boards",[-60,0,918],-230,-70],["Tilt hinge",[-10,-14,906],70,-95],["Webcam, 75 degrees down",[50,-30,870],170,70],["Lamp clamps on above",[-30,-20,1000],190,0]])
shot("wrist",[700,620,330],[424,215,140],W("L"),ARM("L"),fov=24,light=500,labels=[["Camera lens",[424,240,148],190,70],["Printed mount",[440,262,166],190,-40],["USB cable",[424,225,188],170,-110],["Fingertips",[444,150,52],150,70]])
shot("psuswitch",[170,-1010,190],[190,-737,0],["psu_switch_R"],["psu_case_R"],fov=22,light=400,sun=[.2,-1,1],labels=[["Set to 115 V",[208,-738,-6],90,90]])
shot("terminals",[-190,760,330],[92,672,0],["psu_case_L","psu_terminals_L",*MAINS("L"),"sys_pos_L1","sys_neg_L"],fov=22,light=350,sun=[-.8,.2,1.2],labels=[["1  L: black",[81,633,2],190,-20],["2  N: white",[81,643,2],215,30],["3  ground: green",[81,652,2],235,85],["4 to 6  -V: black, 14 AWG",[81,681,2],-40,-190],["7 to 9  +V: red, 14 AWG",[81,700,2],-260,-130]])
shot("covers",[-330,1040,330],[150,675,0],[x for x in PSU("L") if x not in("psu_case_L","psu_terminals_L","psu_switch_L")],["boards","sys_table","psu_case_L"],fov=24,light=500,sun=[-.5,.6,1.2],labels=[["Front cover",[60,700,14],-190,60],["Cable gland, grips the cord",[10,640,-5],20,110],["Slider closes the bottom",[45,735,-24],-60,120],["Rear cover",[270,738,0],80,110],["Bracket to the board",[254,600,14],150,-60]])
shot("wireL",[-330,700,420],[-10,490,0],["sys_board_tray_L","sys_wago","sys_usb_can","sys_split_board","sys_split_xt30","sys_fuses","sys_pos_L1","sys_pos_L2","sys_neg_L","sys_xt_pos_L","sys_xt_neg_L","sys_arm_L","sys_can_L"],["boards","sys_table","psu_case_L","psu_front_L","psu_gland_L",dict(n="plate",at=[0,254,0]),dict(n="seeed_base_link",part=1,at=[0,254,14]),"sys_screws"],fov=28,light=500,sun=[-.6,.5,1.3],labels=[["Fuse, 15 A",[-29,575,15],-170,-40],["WAGO joints",[-60,409,14],-210,-60],["Yellow XT30 plug",[-23,427,18],-230,-120],["Separation board",[8,424,10],-150,-190],["USB-CAN board",[38,417,13],-60,-175],["To motor 1",[0,330,38],130,70]])
shot("wireR",[-190,-960,520],[50,-515,0],["sys_board_tray_R","sys_wago","sys_usb_can","sys_fuses","sys_pos_R1","sys_pos_R2","sys_neg_R","sys_xt_pos_R","sys_xt_neg_R","sys_arm_R","sys_can_R","sys_estop_case","sys_estop_button","sys_estop_xt30","sys_estop_resistor","sys_estop_clamps","sys_resistor_lead_0","sys_resistor_lead_1"],["boards","sys_table","psu_case_R","psu_front_R","psu_gland_R",dict(n="plate",at=[0,-254,0]),dict(n="seeed_base_link",part=1,at=[0,-254,14]),"sys_screws"],fov=28,light=500,sun=[-.6,-.5,1.3],labels=[["Fuse, 15 A",[-29,-575,15],-150,60],["WAGO joints",[35,-486,14],-230,-120],["USB-CAN board",[-63,-493,13],-170,-30],["24 V in",[76,-535,20],-20,170],["E-stop module",[115,-520,70],170,60],["Brake resistor: gets hot",[190,-490,45],190,-40],["To motor 1",[30,-355,32],-120,-120],["CAN H and L",[88,-425,15],110,-130]])
shot("usb",[-1750,1050,1400],[60,240,120],[x for x in ALL if x.startswith("sys_usb_") and x!="sys_usb_can"]+["sys_hub","sys_hub_power","sys_usb_can"],["boards",*TABLE,*PLATES,*ARM("L"),*ARM("R"),*W("L"),*W("R"),*MAST,"coupler_front","sys_laptop","sys_stand","psu_case_L","psu_front_L","psu_rear_L"],fov=32,light=1400,sun=[-.7,.4,1.3],labels=[["Hub",[-57,852,-8],-40,110],["Overhead camera",[0,0,870],-190,-30],["Right wrist camera",[-60,-290,60],40,110],["Right arm's USB-CAN board",[-63,-493,13],-20,-190],["Laptop",[216,900,0],-20,-150],["Left arm's USB-CAN board",[38,417,13],-60,-190]])
shot("mains",[1350,-1050,-520],[370,-330,-110],["sys_strip","sys_strip_switch","sys_plugs","sys_strip_cord","sys_stop_box","sys_stop_button","sys_stop_lead","sys_mains_in","sys_cord_L","sys_cord_R"],["sys_table","boards","psu_case_R","psu_front_R","psu_rear_R"],fov=28,light=1200,sun=[1,-.6,.5],labels=[["Stop button",[465,-691,35],190,-5],["Power strip, under the wood",[423,-60,-82],120,-150],["Both supplies plug in here",[424,-135,-105],160,90],["Stop button's plug, strip plugs into it",[433,-604,-215],-90,110],["Extension cord to the wall",[400,-705,-400],200,20]])
def draw(ids):
    (M/"shots.json").write_text(json.dumps(dict(parts=P,shots=SH))); import websocket; D=tempfile.mkdtemp()
    p=subprocess.Popen(["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome","--headless=new","--user-data-dir="+D,"--remote-debugging-port=9378","--remote-allow-origins=*","--enable-unsafe-swiftshader","about:blank"],stderr=subprocess.DEVNULL)
    try:
        for _ in range(60):
            try: T=json.load(urllib.request.urlopen("http://127.0.0.1:9378/json")); break
            except Exception: time.sleep(.5)
        w=websocket.create_connection([t for t in T if t["type"]=="page"][0]["webSocketDebuggerUrl"],timeout=90); n=0; err=[]
        def c(m,**a):
            nonlocal n; n+=1; w.send(json.dumps(dict(id=n,method=m,params=a)))
            while 1:
                r=json.loads(w.recv())
                if r.get("id")==n: return r
                if r["method"]=="Runtime.exceptionThrown": err.append(json.dumps(r["params"])[:400])
        c("Runtime.enable"); c("Page.enable"); c("Emulation.setDeviceMetricsOverride",width=1200,height=760,deviceScaleFactor=1.5,mobile=False)
        for i in ids:
            c("Page.navigate",url="about:blank"); c("Page.navigate",url=f"http://localhost:8642/manual/shot.html#{i}"); ok=False
            for _ in range(160):
                if c("Runtime.evaluate",expression="document.title")["result"]["result"].get("value")=="ready": ok=True; break
                if err: break
                time.sleep(.25)
            if ok: (M/f"img/{i}.jpg").write_bytes(base64.b64decode(c("Page.captureScreenshot",format="jpeg",quality=88)["result"]["data"]))
            print(i,"ok" if ok else "FAILED",err[-1:] if err else "",flush=True); err.clear()
    finally: p.kill(); p.wait(); shutil.rmtree(D,ignore_errors=True)
if __name__=="__main__":
    a=sys.argv[1:]
    if a!=["text"]: draw(a or list(SH))
    t=H/"manual_text.py"
    if t.exists(): exec(compile(t.read_text(),"manual_text","exec"))

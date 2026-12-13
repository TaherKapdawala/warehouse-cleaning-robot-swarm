"""Lightweight mall spill-cleaning scenario for Isaac Sim 6.2.

Scripted kinematic waypoint motion, centralized nearest-available assignment,
and explicitly simulated ground-truth detections; this is a visualization demo.
"""
import argparse, math
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('--headless',action='store_true')
parser.add_argument('--build-only',action='store_true')
parser.add_argument('--duration',type=float,default=75.0)
parser.add_argument('--characters',type=int,default=20)
args,_=parser.parse_known_args()
args.duration=max(30,min(args.duration,120)); args.characters=max(15,min(args.characters,25))
from isaacsim import SimulationApp
simulation_app=SimulationApp({'headless':args.headless or args.build_only,'renderer':'RaytracedLighting','width':1280,'height':720})
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Gf, Usd, UsdGeom, UsdLux, Vt
ROOT=Path(__file__).resolve().parents[1]
ASSET='https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac'
OUT=ROOT/'assets'/'mall_cleaning.usd'; FPS=24; D=args.duration
stage=Usd.Stage.CreateNew(str(OUT)); stage.SetStartTimeCode(0); stage.SetEndTimeCode(D*FPS)
stage.SetTimeCodesPerSecond(FPS); stage.SetFramesPerSecond(FPS)
UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage,1.0)

def box(path,pos,size,color):
 path=path.replace('-','m').replace('.','_')
 p=UsdGeom.Cube.Define(stage,path); p.GetSizeAttr().Set(1); p.AddTranslateOp().Set(Gf.Vec3d(*pos)); p.AddScaleOp().Set(Gf.Vec3d(*size)); p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)]); return p
def ball(path,pos,scale,color):
 path=path.replace('-','m').replace('.','_')
 p=UsdGeom.Sphere.Define(stage,path); p.AddTranslateOp().Set(Gf.Vec3d(*pos)); p.AddScaleOp().Set(Gf.Vec3d(*scale)); p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)]); return p
def cyl(path,pos,r,h,color):
 path=path.replace('-','m').replace('.','_')
 p=UsdGeom.Cylinder.Define(stage,path); p.CreateAxisAttr(UsdGeom.Tokens.z); p.GetRadiusAttr().Set(r); p.GetHeightAttr().Set(h); p.AddTranslateOp().Set(Gf.Vec3d(*pos)); p.GetDisplayColorAttr().Set([Gf.Vec3f(*color)]); return p
def keyed(prim,keys):
 x=UsdGeom.Xformable(prim); op=x.GetOrderedXformOps()[0] if x.GetOrderedXformOps() else x.AddTranslateOp()
 for t,v in keys: op.Set(Gf.Vec3d(*v),Usd.TimeCode(t*FPS))

# Polished tiled 48 x 22 m enclosed shopping mall.
box('/World/Mall/Floor',(0,0,-.16),(48,22,.30),(.27,.30,.31))
UsdGeom.Xform.Define(stage,'/World/Floor')
for x in range(-22,24,2): box(f'/World/Floor/TileX_{str(x).replace("-","m")}',(x,0,.002),(.012,21.8,.006),(.36,.38,.38))
for y in range(-10,11,2): box(f'/World/Floor/TileY_{str(y).replace("-","m")}',(0,y,.003),(47.8,.012,.006),(.36,.38,.38))
box('/World/Mall/BackWall',(0,10.9,4),(48,.3,8),(.32,.34,.35)); box('/World/Mall/FrontWall',(0,-10.9,4),(48,.3,8),(.32,.34,.35))
for x in (-23.7,23.7): box(f'/World/Mall/EndWall_{x}',(x,0,4),(.3,22,8),(.29,.31,.32))
# The ceiling is open above the concourse so the overhead CCTV and overview
# cameras can see the cleaning mission (roof beams and lighting remain visible).
for i,x in enumerate(range(-20,22,4)):
 for j,y in enumerate((-7,0,7)):
  box(f'/World/Lights/Panel_{i}_{j}',(x,y,7.98),(2.8,.82,.06),(.94,.91,.81))
  l=UsdLux.RectLight.Define(stage,f'/World/Lighting/Area_{i}_{j}'); l.CreateWidthAttr(2.8); l.CreateHeightAttr(.82); l.CreateIntensityAttr(550); UsdGeom.Xformable(l).AddTranslateOp().Set(Gf.Vec3d(x,y,7.75))
# Storefronts with signs, glass display windows and mannequins.
shops=[('LUMA',(.82,.26,.12)),('URBAN',(.16,.43,.50)),('STYLE',(.53,.25,.42)),('TECH',(.23,.38,.65)),('MARKET',(.37,.55,.28)),('CAFE',(.62,.36,.16)),('HOME',(.47,.36,.25)),('ACTIVE',(.16,.46,.38))]
for i,(name,col) in enumerate(shops):
 x=-18+i*5.1; y=9.6 if i<4 else -9.6
 box(f'/World/Shops/Shop_{i}/Fascia',(x,y,4.5),(4.8,.3,1.05),col); box(f'/World/Shops/Shop_{i}/Glass',(x,y,2.2),(4.7,.18,3.4),(.20,.27,.29))
 box(f'/World/Shops/Shop_{i}/Interior',(x,y+(0.38 if y>0 else -0.38),2.2),(4.2,.12,3.1),(.60,.56,.48))
 for dx in (-1.35,0,1.35):
  cyl(f'/World/Shops/Shop_{i}/Stand_{dx}',(x+dx,y+(0.6 if y>0 else -0.6),.7),.30,1.3,(.32,.31,.29)); ball(f'/World/Shops/Shop_{i}/Mannequin_{dx}',(x+dx,y+(0.6 if y>0 else -0.6),1.55),(.20,.19,.20),(.70,.54,.40))
for i,x in enumerate((-16,-8,0,8,16)):
 cyl(f'/World/Columns/Pillar_{i}',(x,0,3.4),.38,6.8,(.56,.54,.49)); cyl(f'/World/Columns/Cap_{i}',(x,0,6.9),.5,.24,(.68,.65,.57))
for i,(x,y) in enumerate(((-21,-5),(-11,5),(3,-5),(14,5),(21,-4))):
 box(f'/World/Planters/Pot_{i}',(x,y,.32),(1.4,1.1,.62),(.34,.25,.17))
 for dx in (-.35,0,.35): ball(f'/World/Planters/Plant_{i}_{dx}',(x+dx,y,1.1),(.3,.32,.85),(.15,.36,.18))
for i,(x,y) in enumerate(((-5,-6),(-2,-6),(1,-6))):
 box(f'/World/Cafe/Table_{i}',(x,y,1),(1.25,1.1,.12),(.43,.25,.14)); cyl(f'/World/Cafe/Leg_{i}',(x,y,.5),.08,.95,(.22,.20,.18))
 for side in (-1,1): box(f'/World/Cafe/Chair_{i}_{side}',(x+side*.9,y,.48),(.48,.48,.12),(.19,.22,.25))
for i in range(4):
 box(f'/World/Escalator/Step_{i}',(20,7-i*.5,.2+i*.3),(4.2,.48,.18),(.42,.43,.43)); box(f'/World/Escalator/Rail_{i}',(20+(1.85 if i%2 else -1.85),7-i*.5,.8+i*.3),(.12,.12,1.2),(.24,.25,.25))
# Replicator's camera helper works on the active Kit stage; re-open the partially
# built layer here, then finish authoring on that active stage.
stage.GetRootLayer().Save(); omni.usd.get_context().open_stage(str(OUT))
for _ in range(4): simulation_app.update()
stage=omni.usd.get_context().get_stage()
dome=UsdLux.DomeLight.Define(stage,'/World/Lighting/Dome'); dome.CreateIntensityAttr(450); dome.CreateColorAttr(Gf.Vec3f(.78,.84,.94))
UsdGeom.Xform.Define(stage,'/World/Cameras')
overview=rep.functional.create.camera(position=(0,-7.5,18),look_at=(0,0,1),look_at_up_axis=(0,0,1),parent='/World/Cameras',name='Overview',focal_length=14,horizontal_aperture=36,clipping_range=(.1,160))
for i,x in enumerate((-17,-6,6,17)):
 rep.functional.create.camera(position=(x,7.5,6),look_at=(x,-1.5,0),look_at_up_axis=(0,0,1),parent='/World/Cameras',name=f'CCTV_{i+1:02d}',focal_length=22,horizontal_aperture=24,clipping_range=(.1,100))

# Four scrubbers, distance-based assignment, route keys and simple battery model.
starts=[(-20,-2),(-20,2),(-17,-5),(-17,5)]; spills=[(-10,-2),(2,3),(11,-3),(17,2)]; colors=[(.08,.43,.75),(.08,.57,.47),(.83,.39,.08),(.47,.25,.72)]
# Greedy centralized allocator: only idle robots above reserve qualify; minimize
# Euclidean travel distance plus a small low-battery penalty. One task per robot.
battery=[100.0]*len(starts); available=set(range(len(starts))); assignment={}; remaining_battery=[100.0]*len(starts)
for si,target in enumerate(spills):
 candidates=[r for r in available if battery[r]>25]
 rid=min(candidates,key=lambda r:math.dist(starts[r],target)+.08*(100-battery[r]))
 assignment[si]=rid; available.remove(rid)
 battery[rid]=max(0,battery[rid]-(.45*math.dist(starts[rid],target)+12)); remaining_battery[rid]=battery[rid]
routes=[None]*len(spills)
for i,(sx,sy) in enumerate(starts):
 si=next((task for task,rid in assignment.items() if rid==i),None)
 target=spills[si] if si is not None else (sx,sy)
 root=f'/World/Robots/Scrubber_{i+1:02d}'; r=UsdGeom.Xform.Define(stage,root); r.AddTranslateOp().Set(Gf.Vec3d(sx,sy,.02))
 cyl(root+'/Body',(0,0,.30),.52,.40,colors[i]); cyl(root+'/Top',(0,0,.53),.36,.10,(.10,.13,.15)); cyl(root+'/Brush',(0,-.42,.1),.28,.07,(.94,.68,.1))
 for w,dx,dy in ((0,-.34,.29),(1,.34,.29),(2,-.34,-.3),(3,.34,-.3)): cyl(root+f'/Wheel_{w}',(dx,dy,.15),.13,.08,(.05,.06,.07))
 ball(root+'/StatusLamp',(0,0,.62),(.09,.09,.06),(.1,.92,.42)); box(root+'/RGB_Camera',(0,.43,.43),(.22,.12,.12),(.12,.14,.15))
 appearance=5+si*6 if si is not None else D; dep=appearance+2 if si is not None else 0
 arr=dep+max(5,math.dist((sx,sy),target)/1.35); finish=arr+6
 keyed(r,[(0,(sx,sy,.02)),(dep,(sx,sy,.02)),(arr,(target[0],target[1],.02)),(finish,(target[0],target[1],.02)),(D,(target[0],target[1],.02))])
 if si is not None: routes[si]=(dep,arr,finish,target,i)
for i,(x,y) in enumerate(spills):
 appearance=5+i*6; detected=appearance+1.5; clean=routes[i][2]
 p=ball(f'/World/Spills/Spill_{i+1:02d}',(x,y,.04),(1.12,.72,.035),(.12,.57,.68)); op=p.GetOrderedXformOps()[-1]
 for t,v in [(0,(0,0,0)),(appearance,(1.12,.72,.035)),(clean-0.1,(1.12,.72,.035)),(clean+3,(0,0,0))]: op.Set(Gf.Vec3d(*v),Usd.TimeCode(t*FPS))
 # Flat torus-shaped ring assembled from small red segments, with visibility-like scaling.
 ring=UsdGeom.Xform.Define(stage,f'/World/Detections/GroundTruthRing_{i+1:02d}'); ring.AddTranslateOp().Set(Gf.Vec3d(x,y,.07)); sop=ring.AddScaleOp()
 for t,v in [(0,(0,0,0)),(detected-.05,(0,0,0)),(detected,(1,1,1)),(clean,(1,1,1)),(clean+1,(0,0,0))]: sop.Set(Gf.Vec3d(*v),Usd.TimeCode(t*FPS))
 for j in range(20):
  a=2*math.pi*j/20; ball(f'{ring.GetPath()}/Dot_{j}',(.94*math.cos(a),.94*math.sin(a),0),(.07,.07,.012),(.98,.09,.05))

# Low-poly shopper stand-ins with varied clothing and skin tones. Each root
# follows a repeatable mall-walking route; legs stay simple to keep the render light.
outfits=[(.18,.32,.62),(.65,.24,.15),(.16,.48,.35),(.52,.27,.47),(.70,.47,.12),(.24,.43,.50)]
skins=[(.70,.50,.37),(.46,.30,.21),(.84,.67,.52),(.58,.39,.27)]
for i in range(args.characters):
 x0=-20+(i*7.13)%40; y0=-5.2 if i%2==0 else 5.2
 p=UsdGeom.Xform.Define(stage,f'/World/Pedestrians/Person_{i+1:02d}'); p.AddTranslateOp().Set(Gf.Vec3d(x0,y0,0)); p.AddScaleOp().Set(Gf.Vec3f(.92,.92,.92))
 body=ball(f'{p.GetPath()}/Torso',(0,0,1.10),(.24,.17,.43),outfits[i%len(outfits)])
 ball(f'{p.GetPath()}/Head',(0,0,1.67),(.145,.14,.17),skins[i%len(skins)])
 cyl(f'{p.GetPath()}/Leg_L',(-.11,0,.40),.075,.72,(.12,.14,.18)); cyl(f'{p.GetPath()}/Leg_R',(.11,0,.40),.075,.72,(.12,.14,.18))
 cyl(f'{p.GetPath()}/Arm_L',(-.29,0,1.10),.065,.58,outfits[i%len(outfits)]); cyl(f'{p.GetPath()}/Arm_R',(.29,0,1.10),.065,.58,outfits[i%len(outfits)])
 direction=1 if (i//2)%2==0 else -1; keyed(p,[(0,(x0,y0,0)),(5,(x0,y0,0)),(D*.50,(x0+direction*22,y0,0)),(D*.54,(x0+direction*22,y0,0)),(D,(x0,y0,0))])
stage.GetRootLayer().customLayerData={'simulation':'Mall spill detection and swarm cleaning prototype','detection':'SIMULATED GROUND TRUTH; not neural-network or camera-pixel inference','controller':'Greedy centralized assignment: Euclidean distance + battery penalty; idle robots only above 25% reserve; scripted kinematic waypoints','assignments':', '.join(f'S{si+1}->R{rid+1}' for si,rid in assignment.items()),'battery_remaining_percent':', '.join(str(round(v,1)) for v in remaining_battery),'duration_seconds':D,'pedestrians':str(args.characters),'robots':'4','spills':'4'}
stage.GetRootLayer().Save(); print(f'Created {OUT}')
if not args.build_only:
 ctx=omni.usd.get_context(); ctx.open_stage(str(OUT))
 for _ in range(90): simulation_app.update()
 tl=omni.timeline.get_timeline_interface(); tl.set_start_time(0); tl.set_end_time(D); tl.set_current_time(0)
 if not args.headless:
  from omni.kit.viewport.utility import get_active_viewport
  get_active_viewport().camera_path='/World/Cameras/Overview'; tl.play(); print('Playing mall cleaning demo; close Isaac Sim to exit.')
  while simulation_app.is_running(): simulation_app.update()
simulation_app.close()

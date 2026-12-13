"""Lightweight mall spill-cleaning scenario for Isaac Sim 6.2.

Scripted kinematic waypoint motion, centralized nearest-available assignment,
and explicitly simulated ground-truth detections; this is a visualization demo.
"""
import argparse, math
from itertools import permutations
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('--headless',action='store_true')
parser.add_argument('--build-only',action='store_true')
parser.add_argument('--duration',type=float,default=60.0)
parser.add_argument('--characters',type=int,default=12)
args,_=parser.parse_known_args()
args.duration=max(30,min(args.duration,120)); args.characters=max(8,min(args.characters,20))
from isaacsim import SimulationApp
simulation_app=SimulationApp({'headless':args.headless or args.build_only,'renderer':'RaytracedLighting','width':1280,'height':720})
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade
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
def pbr_material(name, color, roughness=.32, metallic=0.0, opacity=1.0):
 mat=UsdShade.Material.Define(stage, f'/World/Looks/{name}')
 shader=UsdShade.Shader.Define(stage, f'/World/Looks/{name}/PreviewSurface')
 shader.CreateIdAttr('UsdPreviewSurface')
 shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
 shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
 shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
 shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
 mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
 return mat

def bind(prim, material): UsdShade.MaterialBindingAPI(prim).Bind(material)

def path_keys(waypoints, speed=.9, start_at=0):
 """Smooth deterministic cubic paths through reviewed safe-floor waypoints."""
 pts=[tuple(p) for p in waypoints]
 dense=[]
 for i in range(len(pts)-1):
  p0=pts[max(0,i-1)]; p1=pts[i]; p2=pts[i+1]; p3=pts[min(len(pts)-1,i+2)]
  length=math.dist(p1,p2); samples=max(2,int(length/.18))
  for j in range(samples):
   u=j/samples; u2=u*u; u3=u2*u
   xy=[]
   for axis in range(2):
    xy.append(.5*((2*p1[axis])+(-p0[axis]+p2[axis])*u+(2*p0[axis]-5*p1[axis]+4*p2[axis]-p3[axis])*u2+(-p0[axis]+3*p1[axis]-3*p2[axis]+p3[axis])*u3))
   dense.append(tuple(xy))
 dense.append(pts[-1]); keys=[]; t=start_at; prev=dense[0]
 keys.append((t,prev[0],prev[1]))
 for point in dense[1:]:
  t+=math.dist(prev,point)/speed; keys.append((t,point[0],point[1])); prev=point
 return keys

# Premium mall finish: polished stone floor, lighter tile inserts, bronze trims.
stone=pbr_material('WarmGreyPolishedStone',(.34,.36,.37),.82,0.0)
tile_a=pbr_material('IvoryMarble',(.49,.48,.44),.72,0.0)
tile_b=pbr_material('CoolMarble',(.40,.43,.45),.68,0.0)
metal=pbr_material('BrushedChampagneMetal',(.48,.36,.19),.26,.72)
glass=pbr_material('StorefrontGlass',(.66,.78,.82),.08,.08,.16)
box('/World/Mall/Floor',(0,0,-.16),(48,22,.30),(.33,.35,.35)); bind(stage.GetPrimAtPath('/World/Mall/Floor'),stone)
UsdGeom.Xform.Define(stage,'/World/Floor')
for ix,x in enumerate(range(-22,24,2)):
 for iy,y in enumerate(range(-10,11,2)):
  tile=box(f'/World/Floor/StoneTile_{ix}_{iy}',(x,y,.001),(1.94,1.94,.012),(.42,.44,.45)); bind(tile,tile_a if (ix+iy)%2 else tile_b)
# Keep the camera-side mall entrance open to the eye-level master view.
box('/World/Mall/BackWall',(0,10.9,4),(48,.3,8),(.32,.34,.35)); box('/World/Mall/FrontBalustrade',(0,-10.9,.55),(48,.18,1.1),(.34,.36,.36))
for x in (-23.7,23.7): box(f'/World/Mall/EndWall_{x}',(x,0,4),(.3,22,8),(.29,.31,.32))
# The ceiling is open above the concourse so the overhead CCTV and overview
# cameras can see the cleaning mission (roof beams and lighting remain visible).
for i,x in enumerate(range(-20,22,4)):
 for j,y in enumerate((-7,0,7)):
  box(f'/World/Lights/Panel_{i}_{j}',(x,y,7.98),(2.8,.82,.06),(.94,.91,.81))
  l=UsdLux.RectLight.Define(stage,f'/World/Lighting/Area_{i}_{j}'); l.CreateWidthAttr(2.8); l.CreateHeightAttr(.82); l.CreateIntensityAttr(420); l.CreateColorAttr(Gf.Vec3f(1.0,.88,.74)); UsdGeom.Xformable(l).AddTranslateOp().Set(Gf.Vec3d(x,y,7.75))
# Storefronts with layered fascias, illuminated signs, glass, display shelving.
shops=[('LUMA',(.82,.26,.12)),('URBAN',(.16,.43,.50)),('STYLE',(.53,.25,.42)),('TECH',(.23,.38,.65)),('MARKET',(.37,.55,.28)),('CAFE',(.62,.36,.16)),('HOME',(.47,.36,.25)),('ACTIVE',(.16,.46,.38))]
for i,(name,col) in enumerate(shops):
 x=-18+i*5.1; y=9.6 if i<4 else -9.6
 box(f'/World/Shops/Shop_{i}/Fascia',(x,y,4.5),(4.8,.3,1.05),col); signband=box(f'/World/Shops/Shop_{i}/SignBand',(x,y-(.17 if y>0 else -.17),5.14),(4.8,.07,.20),(.92,.77,.47)); bind(signband,metal)
 storefront=box(f'/World/Shops/Shop_{i}/Glass',(x,y,2.2),(4.7,.10,3.4),(.35,.46,.48)); bind(storefront,glass)
 trim=box(f'/World/Shops/Shop_{i}/GlassTrim',(x,y-(.08 if y>0 else -.08),2.2),(4.78,.08,3.48),(.55,.56,.53)); bind(trim,metal)
 box(f'/World/Shops/Shop_{i}/Interior',(x,y+(0.38 if y>0 else -0.38),2.2),(4.2,.12,3.1),(.60,.56,.48))
 for dx in (-1.35,0,1.35):
  cyl(f'/World/Shops/Shop_{i}/Stand_{dx}',(x+dx,y+(0.6 if y>0 else -0.6),.7),.30,1.3,(.32,.31,.29)); ball(f'/World/Shops/Shop_{i}/Mannequin_{dx}',(x+dx,y+(0.6 if y>0 else -0.6),1.55),(.20,.19,.20),(.70,.54,.40))
 # Luminous sign panel and interior retail display shelving.
 box(f'/World/Shops/Shop_{i}/IlluminatedSign',(x,y-(.23 if y>0 else -.23),5.06),(1.65,.025,.12),(.98,.84,.57))
 for shelf in (-1.2,0,1.2): box(f'/World/Shops/Shop_{i}/Display_{shelf}',(x+shelf,y+(1 if y>0 else -1),1.05),(.72,.30,.12),(.35,.25,.16))
for i,x in enumerate((-16,-8,0,8,16)):
 cyl(f'/World/Columns/Pillar_{i}',(x,0,3.4),.38,6.8,(.56,.54,.49)); cyl(f'/World/Columns/Cap_{i}',(x,0,6.9),.5,.24,(.68,.65,.57))
for i,(x,y) in enumerate(((-21,-5),(-11,5),(3,-5),(14,5),(21,-4))):
 box(f'/World/Planters/Pot_{i}',(x,y,.32),(1.4,1.1,.62),(.34,.25,.17))
 for dx in (-.35,0,.35): ball(f'/World/Planters/Plant_{i}_{dx}',(x+dx,y,1.1),(.3,.32,.85),(.15,.36,.18))
for i,(x,y) in enumerate(((-5,-6),(-2,-6),(1,-6))):
 box(f'/World/Cafe/Table_{i}',(x,y,1),(1.25,1.1,.12),(.43,.25,.14)); cyl(f'/World/Cafe/Leg_{i}',(x,y,.5),.08,.95,(.22,.20,.18))
 for side in (-1,1): box(f'/World/Cafe/Chair_{i}_{side}',(x+side*.9,y,.48),(.48,.48,.12),(.19,.22,.25))
for i,(x,y) in enumerate(((-8,-3),(7,4))):
 box(f'/World/Seating/Bench_{i}/Seat',(x,y,.56),(2.0,.60,.12),(.31,.20,.13)); box(f'/World/Seating/Bench_{i}/Back',(x,y+.24,1.0),(2.0,.12,.75),(.31,.20,.13))
 for dx in (-.78,.78): cyl(f'/World/Seating/Bench_{i}/Leg_{dx}',(x+dx,y,.27),.055,.52,(.32,.34,.34))
for i,(x,y) in enumerate(((-4,7),(4,-8),(18,0))):
 cyl(f'/World/Bins/TrashBin_{i}',(x,y,.48),.30,.9,(.20,.25,.27)); cyl(f'/World/Bins/TrashBin_{i}/Rim',(x,y,.94),.32,.08,(.58,.48,.30))
for i in range(4):
 box(f'/World/Escalator/Step_{i}',(20,7-i*.5,.2+i*.3),(4.2,.48,.18),(.42,.43,.43)); box(f'/World/Escalator/Rail_{i}',(20+(1.85 if i%2 else -1.85),7-i*.5,.8+i*.3),(.12,.12,1.2),(.24,.25,.25))
# Replicator's camera helper works on the active Kit stage; re-open the partially
# built layer here, then finish authoring on that active stage.
stage.GetRootLayer().Save(); omni.usd.get_context().open_stage(str(OUT))
for _ in range(4): simulation_app.update()
stage=omni.usd.get_context().get_stage()
dome=UsdLux.DomeLight.Define(stage,'/World/Lighting/Dome'); dome.CreateIntensityAttr(400); dome.CreateColorAttr(Gf.Vec3f(.96,.88,.78))
UsdGeom.Xform.Define(stage,'/World/Cameras')
overview=rep.functional.create.camera(position=(0,-20,7.5),look_at=(0,0,1.1),look_at_up_axis=(0,0,1),parent='/World/Cameras',name='Overview',focal_length=16,horizontal_aperture=36,clipping_range=(.1,160))
cctv_cameras=[
 rep.functional.create.camera(position=(-8.0,8.0,8.4),look_at=(-8.0,-1.0,.1),look_at_up_axis=(0,0,1),parent='/World/Cameras',name='CCTV_01',focal_length=14,horizontal_aperture=30,clipping_range=(.1,100)),
 rep.functional.create.camera(position=(-2.0,-8.0,8.4),look_at=(-2.0,-5.2,.1),look_at_up_axis=(0,0,1),parent='/World/Cameras',name='CCTV_02',focal_length=14,horizontal_aperture=30,clipping_range=(.1,100))]

# Three manually reviewed floor routes; this demo deliberately has no local
# planner or reactive obstacle avoidance. Distinct parallel routes avoid peers.
starts=[(-20,-2),(-8,2),(19,-2)]
spills=[(-13,-2),(-2,-4),(10,-3)]
route_waypoints={
 0:[(-20,-2),(-18,-2),(-16,-2),(-14,-2),(-13,-2)],
 1:[(-8,2),(-6.3,1.8),(-5.5,.5),(-4,-2.5),(-2,-4)],
 2:[(19,-2),(17,-2),(15,-2),(13,-2),(10,-3)],
}
colors=[(.06,.39,.68),(.06,.48,.38),(.78,.31,.08)]
# Assignment minimizes distance + low-battery penalty over reachable routes;
# here the three demonstrated spill zones each have a validated fixed corridor.
robot_battery=[100.0,91.0,84.0]
robot_available=[True,True,True]
def feasible_route(robot_id, spill_id):
 # No implicit direct-to-spill route is permitted; only authored routes count.
 return robot_id == spill_id and len(route_waypoints[robot_id]) >= 2 and robot_available[robot_id]
def allocation_cost(robot_id, spill_id):
 path=route_waypoints[robot_id]
 route_length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
 battery_penalty=(100.0-robot_battery[robot_id])*.18
 availability_penalty=0.0 if robot_available[robot_id] else 1e6
 return route_length+battery_penalty+availability_penalty
assignment=min((dict(enumerate(order)) for order in permutations(range(3))
                if all(feasible_route(order[si],si) for si in range(3))),
 key=lambda item:sum(allocation_cost(item[si],si) for si in range(3)))
remaining_battery=[100.0]*3
for si,rid in assignment.items(): remaining_battery[rid]=max(30,100-(.55*math.dist(starts[rid],spills[si])+10))
appearance_times=[7,18,30]
departures={assignment[si]:appearance_times[si]+2.0 for si in range(3)}
robot_paths={}
routes=[None]*3
for si in range(3):
 rid=assignment[si]; wp=route_waypoints[rid]
 # Smooth spline is sampled densely; each segment stays in its marked route lane.
 path=path_keys(wp,.62,departures[rid]); robot_paths[rid]=path
 arrival=path[-1][0]; finish=arrival+6
 routes[si]=(departures[rid],arrival,finish,spills[si],rid)

def path_clearance(x,y):
 # Robot body radius is 0.52 m; these checks include that margin.
 for ox,oy in [(-16,0),(-8,0),(0,0),(8,0),(16,0)]:
  if math.hypot(x-ox,y-oy)<.92: return False
 for ox,oy in [(-21,-5),(-11,5),(3,-5),(14,5),(21,-4)]:
  dx=max(abs(x-ox)-.70,0); dy=max(abs(y-oy)-.55,0)
  if dx*dx+dy*dy<.52**2: return False
 for ox,oy in [(-4,-8),(4,-8),(18,0)]:
  if math.hypot(x-ox,y-oy)<.42+.52: return False
 for x0,x1,y0,y1 in [(-6.9,2.9,-6.65,-5.35),(-9.52,-6.48,-3.82,-2.18),
                      (5.98,8.02,3.08,4.92),(17.4,22.6,4.4,8.3)]:
  dx=max(x0-x,0,x-x1); dy=max(y0-y,0,y-y1)
  if dx*dx+dy*dy<.52**2: return False
 return -23.0<=x<=23.0 and -9.5<=y<=9.5

for rid,path in robot_paths.items():
 for _,x,y in path:
  if not path_clearance(x,y):
   raise RuntimeError(f'Authored route R{rid+1} enters a static obstacle clearance at ({x:.2f}, {y:.2f})')
print('Validated all fixed waypoint paths against columns, planters, benches, bins, cafe furniture and mall limits.')
pedestrian_routes=[]
for lane,(low,high) in enumerate(((-8.0,-6.8),(6.8,8.0))):
 count=(args.characters+1-lane)//2
 perimeter=2*(44+(high-low))
 for j in range(count): pedestrian_routes.append((low,high,j*perimeter/count,.58+.04*(j%5),14.0+2.0*(j%4),1.8))
def pedestrian_distance(elapsed,speed,walk_interval,pause_duration):
 period=walk_interval+pause_duration; laps=int(elapsed//period); within=elapsed-laps*period
 return speed*(laps*walk_interval+min(within,walk_interval))
def pedestrian_position(t):
 points=[]
 for low,high,phase,speed,walk_interval,pause_duration in pedestrian_routes:
  perimeter=2*(44+(high-low))
  d=(phase+pedestrian_distance(t,speed,walk_interval,pause_duration))%perimeter
  segments=[(44,(-22,low),(22,low)),(high-low,(22,low),(22,high)),
            (44,(22,high),(-22,high)),(high-low,(-22,high),(-22,low))]
  for length,a,b in segments:
   if d<=length:
    f=d/length; points.append((a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f)); break
   d-=length
 return points

def route_position(robot_id, t):
 path=robot_paths.get(robot_id)
 if not path or t<=path[0][0]: return starts[robot_id]
 for a,b in zip(path,path[1:]):
  if t<=b[0]:
   f=(t-a[0])/max(1e-9,b[0]-a[0]); return (a[1]+f*(b[1]-a[1]),a[2]+f*(b[2]-a[2]))
 return path[-1][1],path[-1][2]

for tick in range(int(D*4)+1):
 t=tick/4.0
 positions=[route_position(rid,t) for rid in range(3)]
 for left in range(3):
  for right in range(left+1,3):
   if math.dist(positions[left],positions[right])<1.05:
    raise RuntimeError(f'Waypoint routes put R{left+1} and R{right+1} within collision range at {t:.2f}s')
  for px,py in pedestrian_position(t):
   if math.dist(positions[left],(px,py))<.95:
    raise RuntimeError(f'Waypoint route R{left+1} intersects a pedestrian path at {t:.2f}s')
print('Validated time-separated robot and pedestrian clearances at 0.25 s intervals.')
for i,(sx,sy) in enumerate(starts):
 si=next((task for task,rid in assignment.items() if rid==i),None)
 root=f'/World/Robots/Scrubber_{i+1:02d}'; r=UsdGeom.Xform.Define(stage,root); posop=r.AddTranslateOp()
 rotop=r.AddRotateZOp()
 cyl(root+'/Body',(0,0,.30),.52,.40,colors[i]); cyl(root+'/Top',(0,0,.53),.36,.10,(.10,.13,.15)); cyl(root+'/Brush',(0,-.42,.1),.28,.07,(.94,.68,.1))
 for w,dx,dy in ((0,-.34,.29),(1,.34,.29),(2,-.34,-.3),(3,.34,-.3)): cyl(root+f'/Wheel_{w}',(dx,dy,.15),.13,.08,(.05,.06,.07))
 ball(root+'/StatusLamp',(0,0,.62),(.09,.09,.06),(.1,.92,.42)); box(root+'/RGB_Camera',(0,.43,.43),(.22,.12,.12),(.12,.14,.15))
 path=robot_paths.get(i,[(0,sx,sy)])
 keys=[(0,sx,sy)]+[(t,x,y) for t,x,y in path]
 if si is not None: keys.extend([(routes[si][2],spills[si][0],spills[si][1]),(D,spills[si][0],spills[si][1])])
 else: keys.append((D,sx,sy))
 for t,x,y in keys: posop.Set(Gf.Vec3d(x,y,.02),Usd.TimeCode(t*FPS))
 for (ta,ax,ay),(tb,bx,by) in zip(keys,keys[1:]):
  dx,dy=bx-ax,by-ay
  if math.hypot(dx,dy)>.02:
   rotop.Set(math.degrees(math.atan2(dy,dx))+90,Usd.TimeCode(ta*FPS))
 rotop.Set(0,Usd.TimeCode(0))

for i,(x,y) in enumerate(spills):
 appearance=appearance_times[i]; detected=appearance+1.5; clean=routes[i][2]
 p=ball(f'/World/Spills/Spill_{i+1:02d}',(x,y,.04),(1.12,.72,.035),(.12,.57,.68)); op=p.GetOrderedXformOps()[-1]
 for t,v in [(0,(0,0,0)),(appearance,(1.12,.72,.035)),(clean-0.1,(1.12,.72,.035)),(clean+3,(0,0,0))]: op.Set(Gf.Vec3d(*v),Usd.TimeCode(t*FPS))
 # Flat torus-shaped ring assembled from small red segments, with visibility-like scaling.
 ring=UsdGeom.Xform.Define(stage,f'/World/Detections/GroundTruthRing_{i+1:02d}'); ring.AddTranslateOp().Set(Gf.Vec3d(x,y,.07)); sop=ring.AddScaleOp()
 for t,v in [(0,(0,0,0)),(detected-.05,(0,0,0)),(detected,(1,1,1)),(clean,(1,1,1)),(clean+1,(0,0,0))]: sop.Set(Gf.Vec3d(*v),Usd.TimeCode(t*FPS))
 for j in range(20):
  a=2*math.pi*j/20; ball(f'{ring.GetPath()}/Dot_{j}',(.94*math.cos(a),.94*math.sin(a),0),(.07,.07,.012),(.98,.09,.05))

# Lightweight shoppers follow phased, deterministic paths in two walking bands.
outfits=[(.18,.32,.62),(.65,.24,.15),(.16,.48,.35),(.52,.27,.47),(.70,.47,.12),(.24,.43,.50)]
skins=[(.70,.50,.37),(.46,.30,.21),(.84,.67,.52),(.58,.39,.27)]
for i in range(args.characters):
 low,high,phase,speed,walk_interval,pause_duration=pedestrian_routes[i]; perimeter=2*(44+(high-low))
 def loop_position(distance):
  d=distance%perimeter
  segments=[(44,(-22,low),(22,low)),(high-low,(22,low),(22,high)),
            (44,(22,high),(-22,high)),(high-low,(-22,high),(-22,low))]
  for length,a,b in segments:
   if d<=length:
    f=d/length; return (a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f)
   d-=length
  return (-21,low)
 x0,y0=loop_position(phase)
 p=UsdGeom.Xform.Define(stage,f'/World/Pedestrians/Person_{i+1:02d}'); p.AddTranslateOp().Set(Gf.Vec3d(x0,y0,0)); p.AddScaleOp().Set(Gf.Vec3f(.92,.92,.92))
 body=ball(f'{p.GetPath()}/Torso',(0,0,1.10),(.24,.17,.43),outfits[i%len(outfits)])
 ball(f'{p.GetPath()}/Head',(0,0,1.67),(.145,.14,.17),skins[i%len(skins)])
 cyl(f'{p.GetPath()}/Leg_L',(-.11,0,.40),.075,.72,(.12,.14,.18)); cyl(f'{p.GetPath()}/Leg_R',(.11,0,.40),.075,.72,(.12,.14,.18))
 cyl(f'{p.GetPath()}/Arm_L',(-.29,0,1.10),.065,.58,outfits[i%len(outfits)]); cyl(f'{p.GetPath()}/Arm_R',(.29,0,1.10),.065,.58,outfits[i%len(outfits)])
 ppos=UsdGeom.Xformable(p).GetOrderedXformOps()[0]
 for t in [0.0]: ppos.Set(Gf.Vec3d(x0,y0,0),Usd.TimeCode(t*FPS))
 distance=0.0
 while distance<D:
  # Emit exact corner keys as well as evenly spaced samples along the loop.
  t=distance; walked=pedestrian_distance(t,speed,walk_interval,pause_duration)
  px,py=loop_position(phase+walked); ppos.Set(Gf.Vec3d(px,py,0),Usd.TimeCode(t*FPS)); distance+=.5
 px,py=loop_position(phase+pedestrian_distance(D,speed,walk_interval,pause_duration)); ppos.Set(Gf.Vec3d(px,py,0),Usd.TimeCode(D*FPS))
stage.GetRootLayer().customLayerData={'simulation':'Mall spill cleaning; scripted waypoint demo','detection':'SIMULATED GROUND TRUTH; no learned vision model','controller':'Centralized high-level assignment by route feasibility, distance, battery and availability; low-level movement follows prevalidated fixed waypoints; no obstacle avoidance','assignments':', '.join(f'S{si+1}->R{rid+1}' for si,rid in assignment.items()),'battery_remaining_percent':', '.join(str(round(v,1)) for v in remaining_battery),'duration_seconds':D,'pedestrians':str(args.characters),'robots':'3','spills':'3','camera_count':'2 CCTV feeds plus one master overview'}
stage.GetRootLayer().Save(); print(f'Created {OUT}')
if not args.build_only:
 ctx=omni.usd.get_context(); ctx.open_stage(str(OUT))
 for _ in range(90): simulation_app.update()
 tl=omni.timeline.get_timeline_interface(); tl.set_start_time(0); tl.set_end_time(D); tl.set_current_time(0)
 if not args.headless:
  import omni.ui as ui
  from omni.kit.viewport.utility import get_active_viewport
  from omni.kit.widget.viewport import ViewportWidget
  get_active_viewport().camera_path='/World/Cameras/Overview'
  popup={'window':None,'widgets':[]}
  popup['timestamps']=[]
  def open_cctv():
   if popup['window']:
    popup['window'].visible=True; popup['window'].focus(); return
   w=ui.Window('CCTV MONITOR  |  MALL SECURITY',width=1040,height=440,visible=True,position_x=180,position_y=100)
   popup['window']=w
   with w.frame:
    with ui.VStack(spacing=6):
     with ui.HStack(height=26):
      popup['timestamps'].append(ui.Label('CAM 01  |  MAIN CORRIDOR  |  ● REC  |  00:00',style={'color':0xffe8c778,'font_size':16}))
      popup['timestamps'].append(ui.Label('CAM 02  |  FOOD COURT  |  ● REC  |  00:00',style={'color':0xffe8c778,'font_size':16}))
     with ui.HStack(spacing=8):
      popup['widgets'].append(ViewportWidget(camera_path='/World/Cameras/CCTV_01',resolution=(500,300)))
      popup['widgets'].append(ViewportWidget(camera_path='/World/Cameras/CCTV_02',resolution=(500,300)))
     with ui.HStack(height=28):
      ui.Label('LIVE RENDER  •  SIMULATED SPILL GROUND TRUTH',style={'color':0xffbac6ce})
      ui.Button('CLOSE CCTV',width=130,clicked_fn=lambda: setattr(w,'visible',False))
  hud_state={'stats':None,'robots':[],'events':[]}
  hud=ui.Window('MALL OPERATIONS',width=395,height=365,visible=True,position_x=20,position_y=50)
  with hud.frame:
   with ui.VStack(spacing=7):
    ui.Label('MALL CLEANING SWARM',style={'font_size':20,'color':0xffe8c778})
    hud_state['stats']=ui.Label('ROBOTS 3  |  DETECTED 0/3  |  COMPLETED 0/3')
    for rid in range(3): hud_state['robots'].append(ui.Label(f'R{rid+1}  •  standby'))
    ui.Label('EVENT LOG  |  Ground-truth spill events')
    for _ in range(6): hud_state['events'].append(ui.Label(''))
    ui.Button('▣  OPEN TWO-CAMERA CCTV',height=34,clicked_fn=open_cctv)
  def update_mall_status(_event):
   now=tl.get_current_time()
   detected=sum(now>=appearance_times[si]+1.5 for si in range(3))
   completed=sum(now>=routes[si][2] for si in range(3))
   hud_state['stats'].text=f'ROBOTS 3  |  DETECTED {detected}/3  |  COMPLETED {completed}/3'
   for rid,label in enumerate(hud_state['robots']):
    si=next((task for task,owner in assignment.items() if owner==rid),None)
    if si is None: label.text=f'R{rid+1}  •  available'; continue
    depart,arrival,finish,_,_=routes[si]
    state='standby' if now<depart else 'en route' if now<arrival else 'cleaning' if now<finish else 'complete'
    fraction=max(0.0,min(1.0,(now-depart)/max(.01,arrival-depart)))
    battery=100-(100-remaining_battery[rid])*fraction
    label.text=f'R{rid+1}  •  S{si+1:02d}  •  {state}  •  battery {battery:.0f}%'
   events=[]
   for si,(depart,arrival,finish,_,rid) in enumerate(routes):
    moments=[(appearance_times[si]+1.5,f'CAM {1 if si!=1 else 2:02d}  |  Spill S{si+1:02d} detected'),
             (appearance_times[si]+1.6,f'ALLOCATOR  |  R{rid+1} assigned to S{si+1:02d}'),
             (depart,f'ROBOT R{rid+1}  |  Following fixed waypoint route'),
             (arrival,f'ROBOT R{rid+1}  |  Reached spill S{si+1:02d}'),
             (arrival+.2,f'ROBOT R{rid+1}  |  Cleaning started'),
             (finish,f'ROBOT R{rid+1}  |  Cleaning completed')]
    events.extend((stamp,message) for stamp,message in moments if stamp<=now)
   events.sort(key=lambda entry:entry[0],reverse=True)
   for i,row in enumerate(hud_state['events']):
    if i<len(events):
     stamp,message=events[i]; row.text=f'{int(stamp//60):02d}:{int(stamp%60):02d}  |  {message}'
    else: row.text='SIM READY  |  Awaiting ground-truth spill events' if not events and i==0 else ''
   if popup['window'] and popup['window'].visible:
    stamp=f'{int(now//60):02d}:{int(now%60):02d}'
    popup['timestamps'][0].text=f'CAM 01  |  MAIN CORRIDOR  |  ● REC  |  {stamp}'
    popup['timestamps'][1].text=f'CAM 02  |  FOOD COURT  |  ● REC  |  {stamp}'
  import omni.kit.app
  time_subscription=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update_mall_status)
  tl.play(); print('Playing mall cleaning demo. Use OPEN TWO-CAMERA CCTV on the operations panel.')
  while simulation_app.is_running(): simulation_app.update()
simulation_app.close()

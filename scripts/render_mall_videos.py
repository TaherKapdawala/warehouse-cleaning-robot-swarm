"""Render a mall-perspective replay with a two-feed CCTV popup sequence."""
import argparse, asyncio, os, shutil, subprocess, faulthandler, signal
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('--duration',type=int,default=60)
parser.add_argument('--fps',type=int,default=12)
parser.add_argument('--width',type=int,default=960)
parser.add_argument('--height',type=int,default=540)
args=parser.parse_args(); args.duration=max(3,min(args.duration,120))
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RaytracedLighting','disable_viewport_updates':True,'width':args.width,'height':args.height})
faulthandler.register(signal.SIGUSR1, all_threads=True)
import omni.usd, omni.timeline, omni.replicator.core as rep
from PIL import Image, ImageDraw, ImageFont
import numpy as np
ROOT=Path(__file__).resolve().parents[1]; stage_path=ROOT/'assets'/'mall_cleaning.usd'
OUT=ROOT.parents[1]/'outputs'; OUT.mkdir(parents=True,exist_ok=True)
WORK=ROOT/'work'/'mall_render'; shutil.rmtree(WORK,ignore_errors=True); WORK.mkdir(parents=True)
ctx=omni.usd.get_context(); ctx.open_stage(str(stage_path))
for _ in range(12): app.update()
print('Stage loaded',flush=True)
metadata=ctx.get_stage().GetRootLayer().customLayerData
assignment_label='TASKS '+metadata.get('assignments','')
battery_label='BAT '+ ' '.join(f'R{i+1}:{float(v):.0f}%' for i,v in enumerate(metadata.get('battery_remaining_percent','100,100,100,100').split(',')))
timeline=omni.timeline.get_timeline_interface(); timeline.set_start_time(0); timeline.set_end_time(args.duration); timeline.set_current_time(0)
cam_paths=['/World/Cameras/Overview','/World/Cameras/CCTV_01','/World/Cameras/CCTV_02']
sizes=[(args.width,args.height)]+[(640,360)]*2
camera_prims=[ctx.get_stage().GetPrimAtPath(p) for p in cam_paths]
products=[rep.create.render_product(p,s,name=f'Camera_{i:02d}') for i,(p,s) in enumerate(zip(camera_prims,sizes))]
rgb=[rep.annotators.get('rgb') for _ in products]
for annotator,product in zip(rgb,products): annotator.attach(product)
rep.orchestrator.set_capture_on_play(False)
print('RGB annotators attached; beginning capture',flush=True)
async def record():
 for frame in range(args.duration*args.fps):
  timeline.set_current_time(frame/args.fps)
  if frame==0: print('Capturing first frame',flush=True)
  await rep.orchestrator.step_async()
  for cam_index,annotator in enumerate(rgb):
   value=annotator.get_data()
   if isinstance(value,dict): value=value.get('data',value.get('rgb'))
   arr=np.asarray(value)
   if arr.ndim==3 and arr.shape[-1]==4: arr=arr[:,:,:3]
   Image.fromarray(arr.astype(np.uint8)).save(WORK/f'Camera_{cam_index:02d}_{frame:05d}.jpg',quality=92)
  if frame%60==0: print(f'Rendered {frame}/{args.duration*args.fps} frames',flush=True)
 await rep.orchestrator.wait_until_complete_async()
future=asyncio.ensure_future(record())
while not future.done(): app.update()
future.result()
for annotator in rgb: annotator.detach()
rep.orchestrator.stop()
for p in products: p.destroy()

fontpath='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
font=ImageFont.truetype(fontpath,16); small=ImageFont.truetype(fontpath,11)
def annotate(img,title,stamp):
 d=ImageDraw.Draw(img,'RGBA'); d.rectangle((0,0,img.width,40),fill=(8,14,20,220)); d.text((18,10),title,font=font,fill=(235,242,246,255)); d.text((img.width-185,12),f'● REC  {stamp:05.1f}s',font=small,fill=(255,70,58,255))
 d.rectangle((0,img.height-30,img.width,img.height),fill=(8,14,20,225))
 footer=('SIMULATED GROUND-TRUTH SPILLS  |  THREE ROBOTS  |  FIXED WAYPOINT ROUTES' if img.width>600
         else 'LIVE CAMERA RENDER  |  GROUND-TRUTH EVENTS')
 d.text((14,img.height-25),footer,font=small,fill=(255,220,125,255))

overview_out=OUT/'mall_swarm_overview.mp4'; cctv_out=OUT/'mall_cctv_dashboard.mp4'
temp1=WORK/'overview_frames'; temp2=WORK/'cctv_frames'; temp1.mkdir(); temp2.mkdir()
camera_views=[((-8.0,8.0,8.4),(-8.0,-1.0,.1),30.0),((-2.0,-8.0,8.4),(-2.0,-5.2,.1),30.0)]
spill_points=[(-13.0,-2.0,.05),(-2.0,-4.0,.05),(10.0,-3.0,.05)]
spill_labels=[(8.5,26.3),(19.5,41.2),(31.5,52.8)]
def project_floor_point(point, view, image_size):
 eye,target,aperture=view; forward=np.asarray(target,dtype=float)-np.asarray(eye,dtype=float); forward/=np.linalg.norm(forward)
 world_up=np.asarray((0.0,0.0,1.0)); right=np.cross(forward,world_up); right/=np.linalg.norm(right); up=np.cross(right,forward)
 rel=np.asarray(point,dtype=float)-np.asarray(eye,dtype=float); depth=float(np.dot(rel,forward))
 if depth<=.1: return None
 iw,ih=image_size; focal=14.0; aperture_v=aperture*ih/iw
 cx=iw/2+(np.dot(rel,right)/depth)*(focal/aperture)*iw
 cy=ih/2-(np.dot(rel,up)/depth)*(focal/aperture_v)*ih
 radius=max(8,(focal/aperture)*iw*.62/depth)
 if cx+radius<0 or cx-radius>=iw or cy+radius<0 or cy-radius>=ih: return None
 return (int(cx-radius),int(cy-radius),int(cx+radius),int(cy+radius))
for f in range(args.duration*args.fps):
 t=f/args.fps
 im=Image.open(WORK/f'Camera_00_{f:05d}.jpg').convert('RGB'); annotate(im,'MALL CLEANING SWARM  |  MASTER VIEW',t)
 drawer=ImageDraw.Draw(im,'RGBA')
 # Simulated event alert sequence is explicitly labelled as ground truth.
 visible_spills=[i+1 for i,(detected,cleared) in enumerate(spill_labels) if detected<=t<=cleared]
 if visible_spills:
  drawer.rounded_rectangle((18,52,430,91),radius=7,fill=(15,22,28,220),outline=(241,178,67,230),width=2)
  drawer.text((30,62),f'GROUND-TRUTH ALERT  |  S{visible_spills[0]:02d}  |  R{visible_spills[0]} ASSIGNED',font=small,fill=(255,220,125,255))
  drawer.text((32,80),f'Route status: cleaning task in progress  •  {t:05.1f}s',font=small,fill=(232,238,241,255))
 if 9.0<=t<43.0:
  # Two actual RTX camera renders inside one movable-style monitor overlay.
  x0,y0=im.width-494,im.height-190; panel_w,panel_h=478,174
  drawer.rounded_rectangle((x0-6,y0-26,x0+panel_w+6,y0+panel_h+6),radius=9,fill=(4,8,12,232),outline=(216,174,87,255),width=2)
  drawer.text((x0,y0-21),f'CCTV MONITOR  |  ● REC  |  {t:05.1f}s',font=small,fill=(255,89,70,255))
  for ci,label in enumerate(('CAM 01  MAIN CORRIDOR','CAM 02  FOOD COURT')):
   fx=x0+ci*239
   drawer.rectangle((fx,y0,fx+232,y0+18),fill=(8,14,20,230))
   drawer.text((fx+5,y0+3),label,font=small,fill=(238,225,188,255))
   feed=Image.open(WORK/f'Camera_{ci+1:02d}_{f:05d}.jpg').convert('RGB').resize((232,130))
   feed_draw=ImageDraw.Draw(feed,'RGBA')
   for spill_id,(detected,cleared) in enumerate(spill_labels):
    relevant_camera=(ci==0 and spill_id in (0,2)) or (ci==1 and spill_id==1)
    if relevant_camera and detected<=t<=cleared:
     box=project_floor_point(spill_points[spill_id],camera_views[ci],feed.size)
     if box:
      feed_draw.rectangle(box,outline=(255,54,42,255),width=3)
      label_y=box[1]-16 if box[1]>=16 else box[3]+1
      feed_draw.rectangle((box[0],label_y,box[2],label_y+15),fill=(130,15,12,235))
      feed_draw.text((box[0]+3,label_y),f'S{spill_id+1:02d} GT',font=small,fill=(255,244,240,255))
   im.paste(feed,(fx,y0+18))
   ImageDraw.Draw(im,'RGBA').rectangle((fx,y0+18,fx+232,y0+148),outline=(214,179,105,255),width=1)
   ImageDraw.Draw(im).text((fx+5,y0+151),f'● REC  {t:05.1f}s',font=small,fill=(255,80,68,255))
 im.save(temp1/f'{f:05d}.jpg',quality=90)
 # Secondary deliverable is a two-camera side-by-side live-render montage.
 board=Image.new('RGB',(960,540),(4,8,12))
 for ci,label in enumerate(('CAM 01  |  MAIN CORRIDOR','CAM 02  |  FOOD COURT')):
  sub=Image.open(WORK/f'Camera_{ci+1:02d}_{f:05d}.jpg').convert('RGB').resize((480,270))
  annotate(sub,label,t); board.paste(sub,(ci*480,0))
 ImageDraw.Draw(board,'RGBA').rectangle((0,270,960,540),fill=(4,8,12,255))
 d=ImageDraw.Draw(board,'RGBA'); d.text((18,300),'LIVE CCTV FEEDS  |  TWO CAMERA POPUP',font=font,fill=(235,242,246,255))
 d.text((18,335),f'{assignment_label}  |  {battery_label}',font=small,fill=(232,221,189,255))
 d.text((18,360),'Simulated spill ground truth • Waypoint-following demonstration',font=small,fill=(210,220,228,255))
 d.text((18,505),f'CAM 01 MAIN CORRIDOR   •   CAM 02 FOOD COURT   •   {t:05.1f}s',font=small,fill=(255,90,70,255))
 board.save(temp2/f'{f:05d}.jpg',quality=88)
def encode(src,dst):
 subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-framerate',str(args.fps),'-i',str(src/'%05d.jpg'),'-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(dst)],check=True)
encode(temp1,overview_out); encode(temp2,cctv_out)
preview_frame=min(args.duration*args.fps-1,15*args.fps)
for dest,src in ((OUT/'mall_swarm_overview.png',temp1/f'{preview_frame:05d}.jpg'),
                 (OUT/'mall_cctv_dashboard.png',temp2/f'{preview_frame:05d}.jpg')): shutil.copy2(src,dest)
print(f'Videos created: {overview_out} and {cctv_out}')
app.close()

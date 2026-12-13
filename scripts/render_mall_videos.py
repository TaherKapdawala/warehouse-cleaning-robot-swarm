"""Render two 60 s Isaac Sim replays from assets/mall_cleaning.usd.

Uses five RTX camera render products: one overview plus four CCTV views. The
CCTV products are composed into a labeled 2x2 screen after rendering.
"""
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
cam_paths=['/World/Cameras/Overview']+[f'/World/Cameras/CCTV_{i:02d}' for i in range(1,5)]
sizes=[(args.width,args.height)]+[(480,270)]*4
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
 footer=('GROUND-TRUTH SPILLS  |  TIME-EXPANDED A*  |  COLLISION-AWARE ROUTING' if img.width>600
         else 'A* ROUTING  |  ROBOT + SHOPPER AVOIDANCE')
 d.text((14,img.height-25),footer,font=small,fill=(255,220,125,255))

overview_out=OUT/'mall_swarm_overview.mp4'; cctv_out=OUT/'mall_cctv_dashboard.mp4'
temp1=WORK/'overview_frames'; temp2=WORK/'cctv_frames'; temp1.mkdir(); temp2.mkdir()
for f in range(args.duration*args.fps):
 t=f/args.fps
 im=Image.open(WORK/f'Camera_00_{f:05d}.jpg').convert('RGB'); annotate(im,'MALL CLEANING SWARM  |  OVERVIEW',t); im.save(temp1/f'{f:05d}.jpg',quality=90)
 feeds=[]
 for i in range(1,5):
  sub=Image.open(WORK/f'Camera_{i:02d}_{f:05d}.jpg').convert('RGB').resize((480,270)); annotate(sub,f'CCTV ZONE 0{i}',t); feeds.append(sub)
 board=Image.new('RGB',(960,540),(4,8,12))
 for i,im in enumerate(feeds): board.paste(im,((i%2)*480,(i//2)*270))
 # overall status bar overlays the join without obscuring view headers
 ImageDraw.Draw(board,'RGBA').rectangle((0,520,960,540),fill=(4,8,12,225))
 ImageDraw.Draw(board).text((12,524),f'{assignment_label} | {battery_label} | {t:05.1f}s',font=small,fill=(224,234,239))
 board.save(temp2/f'{f:05d}.jpg',quality=88)
def encode(src,dst):
 subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-framerate',str(args.fps),'-i',str(src/'%05d.jpg'),'-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(dst)],check=True)
encode(temp1,overview_out); encode(temp2,cctv_out)
for dest,src in ((OUT/'mall_swarm_overview.png',temp1/'00000.jpg'),(OUT/'mall_cctv_dashboard.png',temp2/'00000.jpg')): shutil.copy2(src,dest)
print(f'Videos created: {overview_out} and {cctv_out}')
app.close()

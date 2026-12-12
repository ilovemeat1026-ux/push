"""Operator-selected appearance tracking; never creates motion commands."""
import cv2,numpy as np

def selection(color,region):
 a=np.asarray(region,float)
 if a.shape!=(4,) or not np.isfinite(a).all():raise ValueError('框选坐标无效')
 x,y,w,h=map(lambda n:int(round(n)),a);height,width=color.shape[:2]
 if min(w,h)<24 or max(w,h)>320 or x<0 or y<0 or x+w>width or y+h>height:raise ValueError('请框选24到320像素的区域，并留在画面内')
 patch=color[y:y+h,x:x+w]
 if cv2.cvtColor(patch,cv2.COLOR_BGR2GRAY).std()<4:raise ValueError('所选区域纹理太少，请把按键边缘或附近文字一起框入')
 return dict(center=[x+w/2,y+h/2],polygon=[[x,y],[x+w,y],[x+w,y+h],[x,y+h]],area_px=float(w*h),method='manual_region')

def candidates(color,reference,reference_color,tracker):
 target=reference['target'];p=np.asarray(target['polygon'],float)
 x,y=p.min(axis=0).astype(int);x1,y1=p.max(axis=0).astype(int)
 template=cv2.cvtColor(reference_color[y:y1,x:x1],cv2.COLOR_BGR2GRAY)
 if template.size==0 or template.std()<4:return []
 image=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY);h,w=image.shape
 recent=tracker.reference_key==tracker.reference_id(reference) and tracker.last is not None and tracker.misses<3
 anchor=tracker.last if recent else target
 cx,cy=anchor['center'];ratio=np.sqrt(anchor['area_px']/target['area_px'])
 margin=max(64 if recent else 100,int(np.sqrt(anchor['area_px'])*(1.1 if recent else 2.2)));left=max(0,int(cx-margin));top=max(0,int(cy-margin));right=min(w,int(cx+margin));bottom=min(h,int(cy+margin))
 roi=cv2.resize(image[top:bottom,left:right],None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA);best=None
 scales=ratio*np.array([.94,1.,1.06]) if recent else np.linspace(.5,2.5,13)
 for scale in scales:
  tw=int(round(template.shape[1]*scale*.5));th=int(round(template.shape[0]*scale*.5))
  if min(tw,th)<16 or tw>=roi.shape[1] or th>=roi.shape[0]:continue
  resized=cv2.resize(template,(tw,th),interpolation=cv2.INTER_AREA);scores=cv2.matchTemplate(roi,resized,cv2.TM_CCOEFF_NORMED)
  _,score,_,loc=cv2.minMaxLoc(scores)
  if not np.isfinite(score) or score<.45:continue
  xx,yy=loc;scores[max(0,yy-th//2):yy+th//2+1,max(0,xx-tw//2):xx+tw//2+1]=-1
  second=float(scores.max())
  if score-second<.06:continue
  # Refine in original pixels so half-resolution search does not lose odd-pixel matches.
  px=xx*2+left;py=yy*2+top;fw=tw*2;fh=th*2
  sx=max(0,px-4);sy=max(0,py-4);ex=min(w,px+fw+5);ey=min(h,py+fh+5)
  full=cv2.resize(template,(fw,fh),interpolation=cv2.INTER_AREA)
  refined=cv2.matchTemplate(image[sy:ey,sx:ex],full,cv2.TM_CCOEFF_NORMED)
  _,score,_,loc=cv2.minMaxLoc(refined)
  if score<.78:continue
  if best is None or score>best[0]:best=(score,sx+loc[0],sy+loc[1],fw,fh)
 if best is None:return []
 score,x,y,tw,th=best
 return [dict(center=[x+tw/2,y+th/2],polygon=[[x,y],[x+tw,y],[x+tw,y+th],[x,y+th]],area_px=float(tw*th),method='manual_template',match_score=float(score))]

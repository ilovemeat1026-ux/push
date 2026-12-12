"""Refine the fixed contact point with its own local image, not the glove's bulk motion."""
import cv2
import numpy as np
class ContactPatch:
 def __init__(self,image,point):
  self.point=np.asarray(point,float);x,y=np.rint(self.point).astype(int);self.offset=self.point-[x,y];r=18
  if x-r<0 or y-r<0 or x+r>=image.shape[1] or y+r>=image.shape[0]:raise ValueError('接触点参考窗口不完整')
  gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY);patch=gray[y-r:y+r+1,x-r:x+r+1]
  if float(np.std(patch))<5:raise ValueError('接触点局部图像对比不足')
  self.bank=[]
  for scale in (.5,.65,.8,.9,1.,1.1,1.25,1.4):
   for angle in (-20,0,20):
    matrix=cv2.getRotationMatrix2D((r,r),angle,1.)
    rotated=cv2.warpAffine(patch,matrix,(37,37),borderMode=cv2.BORDER_REFLECT)
    size=int(round(37*scale));actual_scale=size/37.
    template=cv2.resize(rotated,(size,size),interpolation=cv2.INTER_LINEAR)
    delta=(matrix[:,:2]@self.offset)*actual_scale
    self.bank.append((template,delta,(size-1)/2.))
 def refine(self,image,predicted):
  point=np.asarray(predicted,float)
  if point.shape!=(2,) or not np.isfinite(point).all():return None
  gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY);x,y=np.rint(point).astype(int)
  x0=max(0,x-42);y0=max(0,y-42);roi=gray[y0:min(gray.shape[0],y+43),x0:min(gray.shape[1],x+43)]
  if min(roi.shape)<19:return None
  results=[]
  for template,offset,center in self.bank:
   if min(roi.shape)<template.shape[0]:continue
   response=cv2.matchTemplate(roi,template,cv2.TM_CCOEFF_NORMED)
   _,score,_,loc=cv2.minMaxLoc(response)
   refined=np.array([x0+loc[0]+center,y0+loc[1]+center],float)+offset
   if np.isfinite(score) and np.linalg.norm(refined-point)<=25:results.append((score,refined,response,offset,center))
  if not results:return None
  score,refined,_,_,_=max(results,key=lambda v:v[0])
  if score<.8:return None
  runner=-1.
  for _,_,response,offset,center in results:
   yy,xx=np.indices(response.shape);distance=(xx+x0+center+offset[0]-refined[0])**2+(yy+y0+center+offset[1]-refined[1])**2
   other=response[distance>=8**2]
   if other.size:runner=max(runner,float(other.max()))
  if score-runner<.05:return None
  return dict(point=refined.tolist(),score=float(score),correction_px=float(np.linalg.norm(refined-point)),method='fixed_contact_patch')

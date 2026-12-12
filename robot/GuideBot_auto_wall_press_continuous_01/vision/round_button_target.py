"""Silver circular elevator buttons; measured detections and optical-flow search.
Prediction guides search only. No frame is reported detected without current edges.
"""
import time
import cv2
import numpy as np


def _target(cx, cy, radius, method, contrast=0., support=0.):
    return dict(center=[float(cx),float(cy)],radius_px=float(radius),
        polygon=[[float(cx-radius),float(cy-radius)],[float(cx+radius),float(cy-radius)],
                 [float(cx+radius),float(cy+radius)],[float(cx-radius),float(cy+radius)]],
        area_px=float(4*radius*radius),method='round_button',circle_method=method,
        contrast=float(contrast),edge_support=float(support))


def _quality(gray, edges, cx, cy, radius):
    h,w=gray.shape
    if cx-radius*1.5<0 or cy-radius*1.5<0 or cx+radius*1.5>=w or cy+radius*1.5>=h:return None
    x0,x1=int(cx-radius*1.5),int(cx+radius*1.5)+1
    y0,y1=int(cy-radius*1.5),int(cy+radius*1.5)+1
    yy,xx=np.ogrid[y0:y1,x0:x1];dist=((xx-cx)**2+(yy-cy)**2)/(radius*radius)
    patch=gray[y0:y1,x0:x1]
    contrast=float(np.median(patch[dist<.75**2])-np.median(patch[(dist>1.15**2)&(dist<1.5**2)]))
    angles=np.linspace(0,2*np.pi,48,endpoint=False)
    dilated=cv2.dilate(edges[y0:y1,x0:x1],np.ones((3,3),np.uint8))
    ex=np.rint(cx+np.cos(angles)*radius).astype(int)-x0
    ey=np.rint(cy+np.sin(angles)*radius).astype(int)-y0
    support=float(np.mean(dilated[ey,ex]>0))
    return contrast,support


def circles(color,roi=None,radius_range=None,hough=False):
    height,width=color.shape[:2];left,top=0,0
    if roi is not None:
        left,top,rw,rh=roi;color=color[top:top+rh,left:left+rw]
    if min(color.shape[:2])<12:return []
    gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY)
    enhanced=cv2.createCLAHE(clipLimit=2.,tileGridSize=(8,8)).apply(gray)
    blur=cv2.GaussianBlur(enhanced,(3,3),0)
    edges=cv2.Canny(blur,20,70)
    lo,hi=radius_range or (4,min(90,width*.10))
    found=[]
    def add(cx,cy,radius,method):
        if not lo<=radius<=hi:return
        q=_quality(gray,edges,cx,cy,radius)
        if q is None or q[0]<8 or q[1]<.58:return
        item=_target(cx+left,cy+top,radius,method,*q)
        duplicate=next((i for i,v in enumerate(found) if np.linalg.norm(np.asarray(v['center'])-item['center'])<max(3,radius*.45)),None)
        if duplicate is None:found.append(item)
        elif radius>found[duplicate]['radius_px'] and q[1]>=.65:found[duplicate]=item
    for name,mask in [('clahe_edges',edges),('closed_edges',cv2.morphologyEx(edges,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8)))]:
        for contour in cv2.findContours(mask,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)[-2]:
            if len(contour)<12:continue
            area=cv2.contourArea(contour);perimeter=cv2.arcLength(contour,True)
            if area<35 or perimeter<=0 or 4*np.pi*area/perimeter**2<.58:continue
            (cx,cy),(ew,eh),_=cv2.fitEllipse(contour)
            if min(ew,eh)<=0 or min(ew,eh)/max(ew,eh)<.65 or not .65<area/(np.pi*ew*eh/4)<1.3:continue
            add(cx,cy,(ew+eh)/4,name)
    if hough:
        detected=cv2.HoughCircles(blur,cv2.HOUGH_GRADIENT,1.,max(6,int(lo)),param1=70,param2=12,minRadius=max(4,int(lo)),maxRadius=max(5,int(np.ceil(hi))))
        if detected is not None:
            for cx,cy,radius in detected[0]:add(float(cx),float(cy),float(radius),'local_hough')
    return found


def paired(found):
    result=[]
    for i,a in enumerate(found):
        cx,cy=a['center'];radius=a['radius_px'];partners=[]
        for j,b in enumerate(found):
            if i==j:continue
            bx,by=b['center'];br=b['radius_px'];diameter=radius+br
            if .65<radius/br<1.54 and abs(cx-bx)<diameter*.45 and 1.25<abs(cy-by)/diameter<4.:partners.append(b)
        if len(partners)!=1:continue
        item=dict(a);item['pair_position']='upper' if cy<partners[0]['center'][1] else 'lower';result.append(item)
    return sorted(result,key=lambda v:(v['center'][0],v['center'][1]))


def candidates(color):
    return paired(circles(color))


class RoundButtonTracker:
    def __init__(self):
        self.key=None;self.last=None;self.gray=None;self.last_time=0.;self.velocity=np.zeros(2);self.diagnostics={}

    def accept(self,color,result,reference):
        if not result.get('detected'):return
        target=result['target'];now=result['updated_at'];point=np.asarray(target['center'])
        if self.last is not None and 0<now-self.last_time<.5:
            measured=(point-np.asarray(self.last['center']))/(now-self.last_time)
            self.velocity=.5*self.velocity+.5*measured
        else:self.velocity=np.zeros(2)
        self.last=dict(target);self.gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY);self.last_time=now

    def find(self,color,reference,now=None):
        now=time.monotonic() if now is None else now
        key=(reference.get('image_sha256'),tuple(reference['target']['center']))
        if key!=self.key:self.__init__();self.key=key
        role=reference['target']['pair_position'];age=now-self.last_time
        self.diagnostics=dict(prediction_used=False,flow_points=0,measurement_valid=False)
        if self.last is not None and 0<=age<.8:
            center=np.asarray(self.last['center'],float);radius=self.last['radius_px']
            predicted=center+np.clip(self.velocity*age,-radius,radius)
            gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY)
            mask=np.zeros_like(self.gray);cv2.circle(mask,tuple(np.rint(center).astype(int)),max(6,int(radius*1.5)),255,-1)
            points=cv2.goodFeaturesToTrack(self.gray,maxCorners=40,qualityLevel=.01,minDistance=2,mask=mask,blockSize=3)
            if points is not None and len(points)>=4:
                nxt,ok,_=cv2.calcOpticalFlowPyrLK(self.gray,gray,points,None,winSize=(21,21),maxLevel=3)
                if nxt is not None:
                    back,ok2,_=cv2.calcOpticalFlowPyrLK(gray,self.gray,nxt,None,winSize=(21,21),maxLevel=3)
                    if back is not None:
                        good=(ok.ravel()>0)&(ok2.ravel()>0)&(np.linalg.norm(back-points,axis=2).ravel()<1.2)
                        p=points.reshape(-1,2)[good];q=nxt.reshape(-1,2)[good]
                        self.diagnostics['flow_points']=len(p)
                        if len(p)>=4:
                            matrix,inliers=cv2.estimateAffinePartial2D(p,q,method=cv2.RANSAC,ransacReprojThreshold=2.)
                            if matrix is not None and int(inliers.sum())>=max(4,int(len(p)*.6)):
                                scale=float(np.linalg.norm(matrix[:,0]));flow_center=matrix[:,:2]@center+matrix[:,2]
                                if .8<scale<1.25 and np.linalg.norm(flow_center-center)<max(35,radius*3):predicted=flow_center;radius*=scale
            self.diagnostics.update(prediction_used=True,predicted_center=predicted.tolist(),predicted_radius_px=float(radius),prediction_age_s=float(age))
            margin=max(24,radius*2.8);h,w=gray.shape;x0=max(0,int(predicted[0]-margin));y0=max(0,int(predicted[1]-margin));x1=min(w,int(predicted[0]+margin)+1);y1=min(h,int(predicted[1]+margin)+1)
            roi=[x0,y0,x1-x0,y1-y0]
            measured=circles(color,roi,(max(4,radius*.72),min(90,radius*1.35)))
            eligible=[c for c in measured if np.linalg.norm(np.asarray(c['center'])-predicted)<max(10,radius*1.0)]
            if not eligible:
                measured=circles(color,roi,(max(4,radius*.72),min(90,radius*1.35)),hough=True)
                eligible=[c for c in measured if np.linalg.norm(np.asarray(c['center'])-predicted)<max(10,radius*1.0)]
            if eligible:
                ranked=sorted(eligible,key=lambda c:np.linalg.norm(np.asarray(c['center'])-predicted)/radius+abs(np.log(c['radius_px']/radius)))
                best=ranked[0];best['pair_position']=role;best['tracking_source']='local_circle_flow'
                self.diagnostics.update(measurement_valid=True,source=best['circle_method'],search_roi=roi)
                return [best]
        paired_candidates=[c for c in candidates(color) if c['pair_position']==role]
        for c in paired_candidates:c['tracking_source']='pair_reacquire'
        self.diagnostics.update(measurement_valid=bool(paired_candidates),source='pair_reacquire')
        return paired_candidates

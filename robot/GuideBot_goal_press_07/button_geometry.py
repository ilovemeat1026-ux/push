import numpy as np

def estimate(depth,camera,center):
 u,v=map(float,center);x,y=int(round(u)),int(round(v));h,w=depth.shape
 if not 0<=x<w or not 0<=y<h:raise ValueError('按钮不在深度图内')
 # Central valid depth defines the button location, not a surrounding fitted plane.
 patch=depth[max(0,y-4):min(h,y+5),max(0,x-4):min(w,x+5)]*camera['depth_units_m'];good=patch[(patch>.15)&(patch<2.)]
 if len(good)<12:raise ValueError('按钮内部有效深度不足')
 z0=float(np.median(good))
 ys,xs=np.mgrid[max(0,y-18):min(h,y+19):2,max(0,x-18):min(w,x+19):2];z=depth[ys,xs]*camera['depth_units_m'];mask=(z>.15)&(z<2.)&(abs(z-z0)<.05)
 pts=np.column_stack(((xs[mask]-camera['cx'])/camera['fx']*z[mask],(ys[mask]-camera['cy'])/camera['fy']*z[mask],z[mask]))
 if len(pts)<30:raise ValueError('按压方向估计缺少有效深度')
 # Robust local orientation only. No all-points single-plane requirement.
 weights=np.ones(len(pts));normal=None
 for _ in range(5):
  mean=np.average(pts,axis=0,weights=weights);centered=pts-mean
  _,sv,vt=np.linalg.svd(centered*np.sqrt(weights[:,None]),full_matrices=False)
  if sv[1]<1e-5:raise ValueError('按压方向深度几何退化')
  normal=vt[-1];res=abs(centered@normal);scale=max(.001,float(np.median(res))*1.4826);weights=np.minimum(1.,1.5*scale/np.maximum(res,1e-9))
 point=np.array([(u-camera['cx'])/camera['fx']*z0,(v-camera['cy'])/camera['fy']*z0,z0])
 if normal@point>0:normal=-normal
 return point,normal,float(np.percentile(res,90)),len(pts)

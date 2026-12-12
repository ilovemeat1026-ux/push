"""Foreground-only fingertip tracking. Observed image matches, never predicted motion."""
import cv2
import numpy as np


class HandTracker:
    def __init__(self,image,reference,depth=None):
        self.ref=reference;self.image=image;self.gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        self.point=np.asarray(reference['button'],np.float32);self.depth_m=reference['depth_m'];self.expected_depth=self.depth_m
        px,py=np.rint(self.point).astype(int)
        if not (0<=px<self.gray.shape[1] and 0<=py<self.gray.shape[0]):
            raise ValueError('指端坐标超出画面')
        seed=self.gray[max(0,py-3):py+4,max(0,px-3):px+4]
        self.dark_limit=min(100.,float(np.median(seed))+25.)
        if depth is None:
            raise ValueError('需要对齐深度建立手部参考')
        # Use the same depth-first foreground policy at enrollment and tracking.
        # Grow context on the hand, keeping the operator's contact point fixed.
        z=depth*reference['camera']['depth_units_m']
        near=(depth>0)&(z>=.12)&(z<=1.)&(np.abs(z-self.depth_m)<.08)
        support=cv2.dilate(np.uint8(near),np.ones((17,17),np.uint8))>0
        holes=(depth==0)&support&(self.gray<=min(130.,self.dark_limit+20.))
        yy,xx=np.indices(self.gray.shape)
        local=(xx-px)**2+(yy-py)**2<=100**2
        candidate=np.uint8((near|holes)&local)
        _,labels=cv2.connectedComponents(candidate,connectivity=8)
        label=int(labels[py,px])
        if label==0:raise ValueError('实际接触点不在有近距离深度支持的手部前景上')
        mask=np.uint8(labels==label)*255
        self.mask=mask
        self.orb=cv2.ORB_create(nfeatures=800,edgeThreshold=5,fastThreshold=5,patchSize=15)
        self.kp,self.des=self.orb.detectAndCompute(self.gray,mask)
        if self.des is not None:
            keep=[]
            for i,k in enumerate(self.kp):
                u,v=np.rint(k.pt).astype(int)
                patch=self.gray[max(0,v-7):v+8,max(0,u-7):u+8]
                inside=mask[max(0,v-7):v+8,max(0,u-7):u+8]>0
                values=patch[inside]
                if len(values)>=25 and float(np.std(values))>=3.:keep.append(i)
            self.kp=[self.kp[i] for i in keep]
            self.des=self.des[keep] if keep else None
        if self.des is None or len(self.kp)<8:raise ValueError('手部自身纹理不足，未使用背景补足特征')
        self.previous=None;self.points=None;self.tip=None;self.anchor_age=0
        self.cumulative=None;self.reference_quality=None;self.last_reference_check=None;self.misses=0

    def foreground(self,color,depth,camera):
        gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY)
        z=depth*camera['depth_units_m']
        near=(depth>0)&(z>=.12)&(z<=1.)&(np.abs(z-self.expected_depth)<.12)
        if self.misses>=6:near|=(depth>0)&(z>=.12)&(z<=1.)&(np.abs(z-self.depth_m)<.08)
        # Measured near-hand depth is the primary foreground cue, regardless of RGB brightness.
        # Unknown depth gets only a narrow image-search band around measured foreground.
        support=cv2.dilate(np.uint8(near),np.ones((17,17),np.uint8))>0
        holes=(depth==0)&support&(gray<=min(130.,self.dark_limit+20.))
        mask=np.uint8(near|holes)*255
        # Search locally; do not silently attach to a different dark object across the image.
        if self.misses>=6:return gray,mask
        center=self.point if self.tip is None else self.tip
        region=np.zeros(mask.shape,np.uint8);x,y=np.rint(center).astype(int);region[max(0,y-120):y+121,max(0,x-160):x+161]=255
        return gray,cv2.bitwise_and(mask,region)

    @staticmethod
    def affine(source,target):
        if len(source)<8:return None,None
        transform,inliers=cv2.estimateAffinePartial2D(np.float32(source).reshape(-1,2),np.float32(target).reshape(-1,2),method=cv2.RANSAC,ransacReprojThreshold=2.,maxIters=1000)
        if transform is None or inliers is None:return None,None
        valid=inliers.ravel().astype(bool);scale=float(np.hypot(transform[0,0],transform[1,0]));angle=abs(float(np.arctan2(transform[1,0],transform[0,0])))
        if valid.sum()<8 or valid.mean()<.6 or not .45<scale<1.6 or angle>np.deg2rad(25):return None,None
        return transform,valid

    def texture_quality(self,gray,transform):
        yy,xx=np.where(self.mask>0)
        if len(xx)<40:return None
        points=np.column_stack((xx,yy,np.ones(len(xx))))@transform[:2].T
        values=cv2.remap(gray,points[:,0].astype(np.float32).reshape(-1,1),points[:,1].astype(np.float32).reshape(-1,1),cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT).ravel().astype(float)
        ref=self.gray[yy,xx].astype(float);ref-=ref.mean();values-=values.mean()
        norm=float(np.linalg.norm(ref)*np.linalg.norm(values))
        return None if norm<1e-6 else float(np.dot(ref,values)/norm)

    def locate(self,color,depth,camera):
        gray,mask=self.foreground(color,depth,camera);transform=None;method=None;count=0;tip=None
        if self.previous is not None and self.points is not None and self.cumulative is not None:
            new,status,_=cv2.calcOpticalFlowPyrLK(self.previous,gray,self.points,None,winSize=(21,21),maxLevel=2)
            if new is not None:
                back,back_status,_=cv2.calcOpticalFlowPyrLK(gray,self.previous,new,None,winSize=(21,21),maxLevel=2)
                if back is not None:
                    old=self.points.reshape(-1,2);dest=new.reshape(-1,2)
                    good=(status.ravel()>0)&(back_status.ravel()>0)&(np.linalg.norm(back.reshape(-1,2)-old,axis=1)<1.)
                    good&=(dest[:,0]>=0)&(dest[:,0]<gray.shape[1])&(dest[:,1]>=0)&(dest[:,1]<gray.shape[0])
                    indices=np.flatnonzero(good)
                    good[indices]&=mask[dest[indices,1].astype(int),dest[indices,0].astype(int)]>0
                    transform,inliers=self.affine(old[good],dest[good])
                    if transform is not None:
                        tip=transform@np.r_[self.tip,1.];method='foreground_flow';count=int(inliers.sum());self.anchor_age+=1
                        self.cumulative=np.vstack((transform,[0,0,1]))@self.cumulative
                        if self.anchor_age>=10:
                            quality=self.texture_quality(gray,self.cumulative)
                            threshold=max(.35,(self.reference_quality or .7)-.15)
                            if quality is not None and quality>=threshold:
                                self.last_reference_check=quality;self.anchor_age=0;method='flow_texture_verified'
                            else:tip=None
        if tip is None:
            kp,des=self.orb.detectAndCompute(gray,mask)
            if des is not None:
                bf=cv2.BFMatcher(cv2.NORM_HAMMING)
                reverse={m.queryIdx:m.trainIdx for m in bf.match(des,self.des)}
                matches=[pair[0] for pair in bf.knnMatch(self.des,des,k=2) if len(pair)==2 and pair[0].distance<.8*pair[1].distance and reverse.get(pair[0].trainIdx)==pair[0].queryIdx]
                source=[self.kp[m.queryIdx].pt for m in matches];dest=[kp[m.trainIdx].pt for m in matches]
                transform,inliers=self.affine(source,dest)
                if transform is not None:
                    tip=transform@np.r_[self.point,1.];method='foreground_relocalize';count=int(inliers.sum());self.anchor_age=0
                    self.cumulative=np.vstack((transform,[0,0,1]));self.reference_quality=self.texture_quality(gray,self.cumulative);self.last_reference_check=self.reference_quality
                    if self.reference_quality is None or self.reference_quality<.55:return self.lost('hand_reference_texture_mismatch')
        if tip is None or not np.isfinite(tip).all():return self.lost('hand_texture_not_matched')
        x,y=np.rint(tip).astype(int)
        if not (0<=x<gray.shape[1] and 0<=y<gray.shape[0]) or mask[y,x]==0:return self.lost('matched_point_not_on_hand_foreground')
        window=depth[max(0,y-3):y+4,max(0,x-3):x+4];values=window[window>0]*camera['depth_units_m']
        if len(values)>=max(5,window.size*.5):
            observed=float(np.median(values))
            if .12<observed<1. and abs(observed-self.expected_depth)<.04:self.expected_depth=observed
        self.tip=tip.astype(np.float32);self.previous=gray.copy()
        self.points=cv2.goodFeaturesToTrack(gray,80,.01,3,mask=mask,blockSize=3)
        if self.points is not None:
            near=np.linalg.norm(self.points.reshape(-1,2)-self.tip,axis=1)<80;self.points=self.points[near]
            if len(self.points)<8:self.points=None
        self.misses=0
        return dict(matched=True,button_pixel=tip.tolist(),inliers=count,method=method,reference_texture_score=self.last_reference_check,robot_control=False)

    def lost(self,reason):
        self.misses+=1
        self.previous=None;self.points=None;self.tip=None;self.anchor_age=0;self.cumulative=None;self.reference_quality=None;self.last_reference_check=None
        return dict(matched=False,reason=reason,robot_control=False)

"""Foreground-only fingertip tracking. Observed image matches, never predicted motion."""
import cv2
import numpy as np


class HandTracker:
    def __init__(self,image,reference,depth=None):
        self.ref=reference;self.image=image;self.gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        self.point=np.asarray(reference['button'],np.float32);self.depth_m=reference['depth_m']
        x,y,w,h=map(int,reference['panel']);mask=np.zeros(self.gray.shape,np.uint8);mask[y:y+h,x:x+w]=255
        px,py=np.rint(self.point).astype(int);seed=self.gray[max(0,py-3):py+4,max(0,px-3):px+4]
        self.dark_limit=min(100.,float(np.median(seed))+25.)
        mask[self.gray>self.dark_limit]=0
        if depth is not None:
            units=reference['camera']['depth_units_m'];valid=(depth==0)|(np.abs(depth*units-self.depth_m)<.08);mask[~valid]=0
        self.mask=mask
        self.orb=cv2.ORB_create(nfeatures=800,edgeThreshold=5,fastThreshold=5,patchSize=15)
        self.kp,self.des=self.orb.detectAndCompute(self.gray,mask)
        if self.des is None or len(self.kp)<8:raise ValueError('手部自身纹理不足，未使用背景补足特征')
        self.previous=None;self.points=None;self.tip=None;self.anchor_age=0

    def foreground(self,color,depth,camera):
        gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY);mask=np.uint8(gray<=self.dark_limit)*255
        z=depth*camera['depth_units_m'];mask[(depth>0)&((z<.12)|(z>1.)|(np.abs(z-self.depth_m)>.15))]=0
        # Search locally; do not silently attach to a different dark object across the image.
        center=self.point if self.tip is None else self.tip
        region=np.zeros(mask.shape,np.uint8);x,y=np.rint(center).astype(int);region[max(0,y-120):y+121,max(0,x-160):x+161]=255
        return gray,cv2.bitwise_and(mask,region)

    @staticmethod
    def affine(source,target):
        if len(source)<8:return None,None
        transform,inliers=cv2.estimateAffinePartial2D(np.float32(source).reshape(-1,2),np.float32(target).reshape(-1,2),method=cv2.RANSAC,ransacReprojThreshold=2.,maxIters=1000)
        if transform is None or inliers is None:return None,None
        valid=inliers.ravel().astype(bool);scale=float(np.hypot(transform[0,0],transform[1,0]));angle=abs(float(np.arctan2(transform[1,0],transform[0,0])))
        if valid.sum()<8 or valid.mean()<.6 or not .75<scale<1.3 or angle>np.deg2rad(25):return None,None
        return transform,valid

    def locate(self,color,depth,camera):
        gray,mask=self.foreground(color,depth,camera);transform=None;method=None;count=0;tip=None
        if self.previous is not None and self.points is not None and self.anchor_age<10:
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
                    if transform is not None:tip=transform@np.r_[self.tip,1.];method='foreground_flow';count=int(inliers.sum());self.anchor_age+=1
        if tip is None:
            kp,des=self.orb.detectAndCompute(gray,mask)
            if des is not None:
                bf=cv2.BFMatcher(cv2.NORM_HAMMING)
                reverse={m.queryIdx:m.trainIdx for m in bf.match(des,self.des)}
                matches=[pair[0] for pair in bf.knnMatch(self.des,des,k=2) if len(pair)==2 and pair[0].distance<.8*pair[1].distance and reverse.get(pair[0].trainIdx)==pair[0].queryIdx]
                source=[self.kp[m.queryIdx].pt for m in matches];dest=[kp[m.trainIdx].pt for m in matches]
                transform,inliers=self.affine(source,dest)
                if transform is not None:tip=transform@np.r_[self.point,1.];method='foreground_relocalize';count=int(inliers.sum());self.anchor_age=0
        if tip is None or not np.isfinite(tip).all():return self.lost('hand_texture_not_matched')
        x,y=np.rint(tip).astype(int)
        if not (0<=x<gray.shape[1] and 0<=y<gray.shape[0]) or mask[y,x]==0:return self.lost('matched_point_not_on_hand_foreground')
        self.tip=tip.astype(np.float32);self.previous=gray.copy()
        self.points=cv2.goodFeaturesToTrack(gray,80,.01,3,mask=mask,blockSize=3)
        if self.points is not None:
            near=np.linalg.norm(self.points.reshape(-1,2)-self.tip,axis=1)<80;self.points=self.points[near]
            if len(self.points)<8:self.points=None
        return dict(matched=True,button_pixel=tip.tolist(),inliers=count,method=method,robot_control=False)

    def lost(self,reason):
        self.previous=None;self.points=None;self.tip=None;self.anchor_age=0
        return dict(matched=False,reason=reason,robot_control=False)

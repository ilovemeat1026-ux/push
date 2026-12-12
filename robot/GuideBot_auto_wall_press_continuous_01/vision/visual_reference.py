"""Match a known panel's natural image features. Reports errors only; no motion commands."""
import math
import cv2
import numpy as np


def depth_at(depth,point,units,radius=7):
    if depth is None or depth.ndim!=2 or not math.isfinite(units) or units<=0:return None
    x,y=map(lambda v:int(round(v)),point)
    if not (0<=x<depth.shape[1] and 0<=y<depth.shape[0]):return None
    values=depth[max(0,y-radius):y+radius+1,max(0,x-radius):x+radius+1]
    valid=values[values>0]
    if len(valid)<max(5,values.size*.5):return None
    return float(np.median(valid))*units


def reference_features(image,panel,button,button_radius=0):
    if image is None or image.ndim!=3:raise ValueError('reference_color_missing')
    x,y,w,h=map(int,panel);height,width=image.shape[:2]
    if min(w,h)<40 or x<0 or y<0 or x+w>width or y+h>height:
        raise ValueError('invalid_panel_region')
    bx,by=map(float,button)
    if not x<=bx<x+w or not y<=by<y+h:raise ValueError('button_outside_panel')
    grey=cv2.cvtColor(image[y:y+h,x:x+w],cv2.COLOR_BGR2GRAY)
    detector=cv2.ORB_create(nfeatures=1500,edgeThreshold=15,fastThreshold=10)
    feature_mask=None
    if button_radius:
        feature_mask=np.full(grey.shape,255,np.uint8)
        cv2.circle(feature_mask,(int(round(bx-x)),int(round(by-y))),int(button_radius)+16,0,-1)
    keypoints,descriptors=detector.detectAndCompute(grey,feature_mask)
    if descriptors is None or len(keypoints)<20:raise ValueError('panel_has_too_few_natural_features')
    points=np.float32([[p.pt[0]+x,p.pt[1]+y] for p in keypoints])
    return points,descriptors


def locate_panel(reference,panel,button,current,button_radius=0,require_full_panel=True):
    result=dict(matched=False,robot_control=False,press_verified=False)
    ref_points,ref_descriptors=reference_features(reference,panel,button,button_radius)
    if current is None or current.ndim!=3:return dict(result,reason='current_color_missing')
    detector=cv2.ORB_create(nfeatures=2000,edgeThreshold=15,fastThreshold=10)
    points,descriptors=detector.detectAndCompute(cv2.cvtColor(current,cv2.COLOR_BGR2GRAY),None)
    if descriptors is None:return dict(result,reason='current_features_missing')
    pairs=cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(ref_descriptors,descriptors,k=2)
    matches=[pair[0] for pair in pairs if len(pair)==2 and pair[0].distance<.75*pair[1].distance]
    if len(matches)<12:return dict(result,reason='insufficient_feature_matches',matches=len(matches))
    src=np.float32([ref_points[m.queryIdx] for m in matches])
    dst=np.float32([points[m.trainIdx].pt for m in matches])
    transform,mask=cv2.findHomography(src,dst,cv2.RANSAC,3.)
    if transform is None or mask is None or not np.isfinite(transform).all():
        return dict(result,reason='panel_homography_unavailable')
    inliers=int(mask.sum());ratio=inliers/len(matches)
    if inliers<12 or ratio<.6:return dict(result,reason='panel_match_inconsistent',inliers=inliers,inlier_ratio=ratio)
    x,y,w,h=panel
    original=np.float32([[x,y],[x+w,y],[x+w,y+h],[x,y+h],button]).reshape(-1,1,2)
    projected=cv2.perspectiveTransform(original,transform).reshape(-1,2)
    if not np.isfinite(projected).all():return dict(result,reason='invalid_panel_projection')
    quad=projected[:4];point=projected[4];height,width=current.shape[:2]
    if not cv2.isContourConvex(quad.reshape(-1,1,2)) or not .25<=abs(cv2.contourArea(quad))/(w*h)<=4.:
        return dict(result,reason='implausible_panel_geometry')
    if require_full_panel and not (np.all(quad[:,0]>=0) and np.all(quad[:,0]<width) and np.all(quad[:,1]>=0) and np.all(quad[:,1]<height)):
        return dict(result,reason='panel_not_fully_visible')
    return dict(result,matched=True,reason='natural_panel_features_matched',
        button_pixel=point.tolist(),panel_polygon=quad.tolist(),
        pixel_error=(point-np.asarray(button)).tolist(),homography=transform.tolist(),
        inliers=inliers,inlier_ratio=ratio)


def match_panel(reference,panel,button,current,depth,units,reference_depth_m,button_radius=0):
    result=dict(matched=False,robot_control=False,press_verified=False)
    if current is None or current.ndim!=3:return dict(result,reason='current_color_missing')
    if depth is None or depth.shape!=current.shape[:2]:return dict(result,reason='aligned_depth_missing')
    report=locate_panel(reference,panel,button,current,button_radius)
    if not report['matched']:return report
    distance=depth_at(depth,report['button_pixel'],units)
    if distance is None:return dict(result,reason='button_region_depth_unavailable',button_pixel=report['button_pixel'])
    report.update(depth_m=distance,depth_error_m=None if reference_depth_m is None else distance-reference_depth_m)
    return report

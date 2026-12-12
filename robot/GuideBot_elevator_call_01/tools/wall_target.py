"""Wall target visual diagnostics only. No robot control."""
import base64,hashlib,json
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np
from visual_reference import depth_at


def squares(color):
    gray=cv2.cvtColor(color,cv2.COLOR_BGR2GRAY)
    edges=cv2.Canny(cv2.GaussianBlur(gray,(5,5),0),25,80)
    edges=cv2.morphologyEx(edges,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    contours=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)[-2]
    result=[]
    for contour in contours:
        p=cv2.approxPolyDP(contour,.025*cv2.arcLength(contour,True),True)
        if len(p)!=4 or not cv2.isContourConvex(p):continue
        vertices=p.reshape(-1,2).astype(float)
        sides=np.roll(vertices,-1,axis=0)-vertices
        lengths=np.linalg.norm(sides,axis=1)
        if min(lengths)<15 or max(lengths)/min(lengths)>1.8:continue
        cosines=np.sum(sides*np.roll(sides,1,axis=0),axis=1)/(lengths*np.roll(lengths,1))
        if np.max(np.abs(cosines))>.48:continue
        area=cv2.contourArea(p);x,y,w,h=cv2.boundingRect(p)
        rectangle=cv2.minAreaRect(p);rw,rh=rectangle[1]
        if area<250 or area>color.shape[0]*color.shape[1]*.3 or min(rw,rh)<=0 or area/(rw*rh)<.82:continue
        if x<3 or y<3 or x+w>=color.shape[1]-3 or y+h>=color.shape[0]-3:continue
        center=vertices.mean(axis=0)
        if any(np.linalg.norm(center-v['center'])<5 and .7<area/v['area_px']<1.4 for v in result):continue
        result.append(dict(polygon=p.reshape(-1,2).tolist(),center=center.tolist(),area_px=area))
    return result


def report(color,depth,camera,seed=None):
    found=squares(color)
    if seed is not None:
        seed=np.asarray(seed,float)
        if seed.shape!=(2,) or not np.isfinite(seed).all():raise ValueError('中心坐标无效')
        found=[v for v in found if cv2.pointPolygonTest(np.array(v['polygon'],np.int32),tuple(seed),False)>=0]
    target=found[0] if len(found)==1 else None
    image=color.copy();distance=None
    if target:
        cv2.polylines(image,[np.array(target['polygon'],np.int32)],True,(0,255,0),2)
        point=target['center'];cv2.drawMarker(image,tuple(map(lambda v:int(round(v)),point)),(0,0,255),cv2.MARKER_CROSS,18,2)
        distance=depth_at(depth,point,camera['depth_units_m'])
    ok,encoded=cv2.imencode('.jpg',image)
    if not ok:raise ValueError('图像编码失败')
    return dict(detected=target is not None,target=target,candidates=len(found),depth_m=distance,image_b64=base64.b64encode(encoded).decode(),robot_control=False,contact_verified=False)


def handle(state,payload):
    action=payload.get('action','latest')
    root=state.root.parent/'wall_target';root.mkdir(exist_ok=True)
    if action in ('latest','save'):
        paths=sorted((state.root/'captures').glob('*/camera.json'))
        if not paths:raise ValueError('请先冻结采集一张画面')
        token=payload.get('capture_id',paths[-1].parent.name)
        if not isinstance(token,str) or Path(token).name!=token:raise ValueError('无效采集编号')
        folder=state.root/'captures'/token
        camera=json.loads((folder/'camera.json').read_text())
        color=cv2.imread(str(folder/'color.png'));depth=cv2.imread(str(folder/'depth_aligned_u16.png'),cv2.IMREAD_UNCHANGED)
        if color is None or depth is None:raise ValueError('采集图像无效')
        result=report(color,depth,camera,payload.get('center'));result['capture_id']=token
        if action=='save':
            if payload.get('confirmed') is not True or not result['detected'] or result['depth_m'] is None:raise ValueError('请确认唯一方块且深度有效后保存')
            record=dict(schema_version=1,target_type='wall_tape_square',capture_id=token,capture=str(folder),target=result['target'],depth_m=result['depth_m'],nominal_side_m=.05,height_range_m=[1.1,1.2],height_measured=False,image_sha256=hashlib.sha256((folder/'color.png').read_bytes()).hexdigest(),robot_control=False,contact_verified=False)
            path=root/('reference_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
            path.write_text(json.dumps(record,ensure_ascii=False,indent=2));(root/'current.json').write_text(json.dumps(record,ensure_ascii=False,indent=2));result['saved']=str(path)
        return result
    if action=='check':
        result=current_tracking(state)
        return {k:v for k,v in result.items() if k!='jpeg'}
    raise ValueError('未知墙面测试操作')


def current_tracking(state):
    import threading
    from wall_tracking import WallTracker
    with state.lock:
        if not hasattr(state,'wall_tracker'):
            state.wall_tracker=WallTracker();state.wall_processing_lock=threading.Lock()
            state.wall_reference_cache=(None,None,None)
    with state.wall_processing_lock:
        root=state.root.parent/'wall_target';path=root/'current.json'
        stamp=path.stat().st_mtime_ns if path.exists() else None
        if stamp!=state.wall_reference_cache[0]:
            reference=json.loads(path.read_text()) if stamp else None
            reference_color=None if reference is None else cv2.imread(str(Path(reference['capture'])/'color.png'))
            if reference is not None and reference_color is None:raise ValueError('墙面参考图不可用，请重新保存')
            state.wall_reference_cache=(stamp,reference,reference_color);state.wall_tracker.seq=None
        _,reference,reference_color=state.wall_reference_cache
        color,depth,camera,sequence=state.frame()
        if state.wall_tracker.seq==sequence and state.wall_tracker.cache is not None:return state.wall_tracker.cache
        return state.wall_tracker.process(color,depth,camera,sequence,squares(color),reference,reference_color)

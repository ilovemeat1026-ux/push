"""Read-only stream adapter. Never imports an arm controller."""
import hashlib,json,threading
from pathlib import Path
import cv2
import numpy as np
from hand_tracking import HandTracker


def current(state):
    with state.lock:
        if not hasattr(state,'hand_tracking_lock'):
            state.hand_tracking_lock=threading.Lock();state.hand_tracking_key=None;state.hand_tracking_sequence=None
    with state.hand_tracking_lock:
        path=state.root.parent/'servo/hand_current.json'
        if not path.exists():raise ValueError('请先保存实际指端参考')
        encoded=path.read_bytes();key=hashlib.sha256(encoded).hexdigest()
        if key!=state.hand_tracking_key:
            reference=json.loads(encoded);folder=Path(reference['capture']);raw=(folder/'color.png').read_bytes()
            if hashlib.sha256(raw).hexdigest()!=reference['image_sha256']:raise ValueError('指端参考图校验失败')
            image=cv2.imread(str(folder/'color.png'));depth=cv2.imread(str(folder/'depth_aligned_u16.png'),-1)
            state.hand_tracker=HandTracker(image,reference,depth);state.hand_tracking_key=key;state.hand_tracking_sequence=None
        color,depth,camera,sequence=state.frame()
        if sequence==state.hand_tracking_sequence:return state.hand_tracking_result
        ref_camera=state.hand_tracker.ref['camera']
        if color.shape!=state.hand_tracker.image.shape or any(abs(camera[k]-ref_camera[k])>.01 for k in ('fx','fy','cx','cy')):raise ValueError('相机参数已改变，需要重新采指端参考')
        result=state.hand_tracker.locate(color,depth,camera)
        result.update(sequence=sequence,depth_m=None,position_3d_valid=False,motion_enabled=False)
        if result['matched']:
            from servo.perception import point3d
            try:
                xyz=point3d(result['button_pixel'],depth,camera);result.update(position_camera_m=xyz.tolist(),depth_m=float(xyz[2]),position_3d_valid=True)
            except ValueError as exc:result['depth_reason']=str(exc)
            p=tuple(np.rint(result['button_pixel']).astype(int));cv2.drawMarker(color,p,(0,0,255),cv2.MARKER_CROSS,20,2);cv2.circle(color,p,10,(0,255,0) if result['position_3d_valid'] else (0,200,255),1)
        cv2.putText(color,'HAND RGBD' if result['position_3d_valid'] else 'HAND 2D / NO DEPTH' if result['matched'] else 'HAND LOST',(12,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,0) if result['position_3d_valid'] else (0,180,255),2)
        ok,jpg=cv2.imencode('.jpg',color,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok:raise ValueError('图像编码失败')
        result['jpeg']=jpg.tobytes();state.hand_tracking_sequence=sequence;state.hand_tracking_result=result
        return result

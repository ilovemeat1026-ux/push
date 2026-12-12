"""Current-frame fingertip depth only; no hole filling or temporal prediction."""
import numpy as np

def point3d(pixel,depth,camera):
    if depth is None or depth.ndim!=2:raise ValueError('指端深度图缺失')
    px=np.asarray(pixel,float)
    if px.shape!=(2,) or not np.isfinite(px).all():raise ValueError('指端坐标无效')
    x,y=np.rint(px).astype(int)
    if x<3 or y<3 or x+3>=depth.shape[1] or y+3>=depth.shape[0]:raise ValueError('指端深度窗口超出画面')
    unit=float(camera['depth_units_m'])
    if not np.isfinite(unit) or unit<=0:raise ValueError('深度单位无效')
    window=depth[y-3:y+4,x-3:x+4];yy,xx=np.where(window>0);values=window[yy,xx]*unit
    if len(values)<8:raise ValueError('指端7x7窗口有效深度仅%d/49，至少需要8点'%len(values))
    if len(set(xx.tolist()))<3 or len(set(yy.tolist()))<3:raise ValueError('指端深度空间支持不足')
    if not np.isfinite(values).all() or np.any(values<=.12) or np.any(values>=1.):raise ValueError('指端测距超出范围')
    if float(np.ptp(values))>.004:raise ValueError('指端深度混合多个表面或噪声过大')
    z=float(np.median(values))
    fx,fy,cx,cy=[float(camera[k]) for k in ('fx','fy','cx','cy')]
    if not np.isfinite([fx,fy,cx,cy]).all() or min(fx,fy)<=0:raise ValueError('相机内参无效')
    if np.max(np.abs(np.asarray(camera.get('distortion_coeffs',[0]*5),float)))>1e-9:raise ValueError('需要SDK去畸变')
    return np.array([(px[0]-cx)/fx*z,(px[1]-cy)/fy*z,z])

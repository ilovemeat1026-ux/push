"""Fit observed finger displacement against measured joints, including moving samples."""
import numpy as np
SLOTS=[5,6,8]

def robust_fit(X,Y):
    design=np.column_stack((X,np.ones(len(X))));weights=np.ones(len(X))
    for _ in range(8):
        root=np.sqrt(weights)[:,None];coef=np.linalg.lstsq(design*root,Y*root,rcond=None)[0]
        residual=np.linalg.norm(design@coef-Y,axis=1);weights=np.minimum(1.,.0025/np.maximum(residual,1e-9))
    return coef

def summarize_motion(rows):
    unique={r['sequence']:r for r in rows if len(r.get('phase',''))>2 and r['phase'][0] in '012' and r['phase'][1]==':'}
    rows=list(unique.values())
    if len(rows)<48:raise ValueError('运动标定真实独立观测不足48帧')
    q=np.asarray([r['q'] for r in rows],float);p=np.asarray([r['relative_xyz_m'] for r in rows],float)
    if q.shape!=(len(rows),10) or p.shape!=(len(rows),3) or not np.isfinite(q).all() or not np.isfinite(p).all():raise ValueError('运动标定数据无效')
    groups={}
    for axis in range(3):
        for kind in ('base','step','returned'):
            key=str(axis)+':'+kind;indices=[i for i,r in enumerate(rows) if r['phase']==key]
            if len(indices)<6:raise ValueError(key+' 真实独立观测不足6帧')
            groups[key]=dict(q=np.median(q[indices],axis=0),point=np.median(p[indices],axis=0),frames=len(indices))
    center=groups['0:base']['q'][SLOTS];X=q[:,SLOTS]-center
    if np.max(np.percentile(np.abs(q[:,[i for i in range(10) if i not in SLOTS]]-groups['0:base']['q'][[i for i in range(10) if i not in SLOTS]]),95,axis=0))>.008:raise ValueError('非标定轴运动过大')
    # Actual three-axis excitation is required. Motor commands are never treated as measurements.
    if np.any(np.ptp(X,axis=0)<.008) or np.linalg.cond(X-X.mean(axis=0))>20:raise ValueError('实测关节运动不足或退化')
    holdout=(np.arange(len(rows))//4)%4==3
    if holdout.sum()<8 or np.linalg.matrix_rank(X[~holdout]-X[~holdout].mean(axis=0))<3:raise ValueError('缺少独立验证数据')
    trial=robust_fit(X[~holdout],p[~holdout]);errors=np.linalg.norm(np.column_stack((X[holdout],np.ones(holdout.sum())))@trial-p[holdout],axis=1)
    if np.percentile(errors,90)>.005:raise ValueError('运动映射验证误差超过5毫米')
    fit=robust_fit(X,p);J=fit[:3].T;sv=np.linalg.svd(J,compute_uv=False)
    if sv[-1]<.01 or sv[0]/sv[-1]>30:raise ValueError('运动映射退化')
    residual=np.linalg.norm(np.column_stack((X,np.ones(len(X))))@fit-p,axis=1)
    if np.percentile(residual,90)>.005:raise ValueError('运动映射拟合误差超过5毫米')
    evidence=[];dq=[]
    for axis in range(3):
        base=groups[str(axis)+':base'];step=groups[str(axis)+':step'];returned=groups[str(axis)+':returned'];change=step['q']-base['q'];delta=step['point']-base['point']
        if not .008<=change[SLOTS[axis]]<=(.055 if axis==0 else .035):raise ValueError('第%d轴实测变化不足或超出范围'%(axis+1))
        if np.linalg.norm(returned['point']-base['point'])>.005 or np.max(np.abs(returned['q']-base['q']))>.008:raise ValueError('第%d轴返回重复性不足'%(axis+1))
        dq.append(change[SLOTS]);evidence.append(dict(axis=axis,measured_dq_rad=change[SLOTS].tolist(),relative_dp_m=delta.tolist(),return_error_m=float(np.linalg.norm(returned['point']-base['point'])),frames={kind:groups[str(axis)+':'+kind]['frames'] for kind in ('base','step','returned')}))
    command_J=J@np.column_stack(dq)@np.diag(1./np.array([.04,.02,.02]))
    if np.linalg.cond(command_J)>40:raise ValueError('命令响应映射退化')
    return dict(schema_version=1,model_type='moving_measured_fit',sdk_joint_indices=[22,23,25],jacobian_m_per_rad=J.tolist(),command_jacobian_m_per_rad=command_J.tolist(),joint_center_rad=center.tolist(),local_joint_radius_rad=.03,singular_values=sv.tolist(),evidence=evidence,validation=dict(independent_frames=len(rows),holdout_frames=int(holdout.sum()),holdout_p90_m=float(np.percentile(errors,90)),fit_p90_m=float(np.percentile(residual,90))),field_validated=False,motion_enabled=False,contact_verified=False)

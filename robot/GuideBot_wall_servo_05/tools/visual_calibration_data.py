"""Offline validation of measured local motion; never sends robot commands."""
import numpy as np

SLOTS=[5,6,8]

def summarize(rows):
    groups={}
    for row in rows:
        phase=row['phase']
        if phase.split(':')[-1] not in ('base','step','returned'):continue
        groups.setdefault(phase,[]).append(row)
    summary={}
    for axis in range(3):
        for kind in ('base','step','returned'):
            key=str(axis)+':'+kind;g=groups.get(key,[])
            if len({r['sequence'] for r in g})<6:raise ValueError(key+' 有效独立帧不足6张，未生成映射')
            xyz=np.array([r['relative_xyz_m'] for r in g],float);q=np.array([r['q'] for r in g],float)
            if xyz.ndim!=2 or xyz.shape[1]!=3 or q.shape!=(len(g),10) or not np.isfinite(xyz).all() or not np.isfinite(q).all():raise ValueError('观测数据非有限或形状错误')
            # Median absorbs occasional valid-depth quantization, never fills missing depth.
            p=np.median(xyz,axis=0);j=np.median(q,axis=0)
            if np.percentile(np.linalg.norm(xyz-p,axis=1),90)>.004:raise ValueError(key+' 指端/目标相对测量波动超过4mm')
            if np.max(np.percentile(np.abs(q-j),90,axis=0))>.003:raise ValueError(key+' 关节未停稳')
            summary[key]={'point':p,'q':j,'frames':len(g)}
    dp=[];dq=[];evidence=[]
    for axis in range(3):
        base=summary[str(axis)+':base'];step=summary[str(axis)+':step'];returned=summary[str(axis)+':returned']
        qchange=step['q']-base['q'];pchange=step['point']-base['point']
        if not .008<=qchange[SLOTS[axis]]<=(.055 if axis==0 else .035):raise ValueError('轴'+str(axis)+' 实测关节变化不符合小步，未生成映射')
        if np.max(np.abs(qchange[[i for i in range(10) if i not in SLOTS]]))>.008:raise ValueError('非标定轴运动过大')
        if np.linalg.norm(returned['point']-base['point'])>.005 or np.max(np.abs(returned['q']-base['q']))>.008:raise ValueError('轴'+str(axis)+' 返回重复性不足')
        dp.append(pchange);dq.append(qchange[SLOTS]);evidence.append({'axis':axis,'measured_dq_rad':qchange[SLOTS].tolist(),'relative_dp_m':pchange.tolist(),'return_error_m':float(np.linalg.norm(returned['point']-base['point'])),'frames':{kind:summary[str(axis)+':'+kind]['frames'] for kind in ('base','step','returned')}})
    DQ=np.column_stack(dq);DP=np.column_stack(dp)
    if np.linalg.cond(DQ)>20:raise ValueError('实测关节变化退化')
    J=DP@np.linalg.inv(DQ);sv=np.linalg.svd(J,compute_uv=False)
    if sv[-1]<.01 or sv[0]/sv[-1]>30:raise ValueError('三维映射退化或测量噪声过大；需调整预备姿势后重试')
    return {'schema_version':1,'sdk_joint_indices':[22,23,25],'jacobian_m_per_rad':J.tolist(),'joint_center_rad':summary['0:base']['q'][SLOTS].tolist(),'local_joint_radius_rad':.03,'singular_values':sv.tolist(),'evidence':evidence,'field_validated':False,'motion_enabled':False,'contact_verified':False}

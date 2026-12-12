"""RGB-only camera/body registration with unknown rigid hand-marker offset."""
import numpy as np,cv2
from scipy.optimize import least_squares

def matrix(camera):
 k=np.array([[camera['fx'],0,camera['cx']],[0,camera['fy'],camera['cy']],[0,0,1.]],float)
 d=np.array(camera.get('distortion_coeffs',[0]*5),float)
 if not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0 or not np.isfinite(d).all():raise ValueError('相机内参无效')
 return k,d

def solve(rows,camera,model):
 if len(rows)<12:raise ValueError('至少需要12个不同姿态的有效二维采样')
 q=np.array([r['q'] for r in rows],float);uv=np.array([r['pixel'] for r in rows],float)
 if q.shape!=(len(rows),5) or uv.shape!=(len(rows),2) or not np.isfinite(q).all() or not np.isfinite(uv).all():raise ValueError('采样格式无效')
 if any(np.any(x<model.low) or np.any(x>model.high) for x in q):raise ValueError('实测角超出模型')
 if min(np.linalg.norm(q[i]-q[j]) for i in range(len(q)) for j in range(i))<.02:raise ValueError('重复姿态，不能替代不同位置采样')
 K,D=matrix(camera);T=np.array([model.fk(x) for x in q]);A=T[:,:3,:3];b=T[:,:3,3]
 # Verify camera distortion convention: current D435 color intrinsics have all-zero coefficients.
 if np.any(abs(D)>1e-10) and camera.get('distortion_model') not in (None,0,4):raise ValueError('当前畸变模型需要单独转换，未求解')
 val=np.arange(2,len(rows),4);train=np.array([i for i in range(len(rows)) if i not in val]);
 if len(train)<9:raise ValueError('训练姿态不足9个')
 def project(x,index):
  world=np.einsum('nij,j->ni',A[index],x[6:9])+b[index]
  R=cv2.Rodrigues(x[:3])[0];pc=world@R.T+x[3:6]
  if np.any(pc[:,2]<=.05):return np.full((len(index),2),1e5)
  return cv2.projectPoints(world,x[:3],x[3:6],K,D)[0].reshape(-1,2)
 lo=np.r_[[-6.3]*3,[-1.5]*3,[.025,-.075,-.09]];hi=np.r_[[6.3]*3,[1.5]*3,[.285,.085,.11]]
 solutions=[]
 for x0 in [.10,.19,.25]:
  for z0 in [-.025,.025]:
   tcp=np.array([x0,0,z0]);world=np.einsum('nij,j->ni',A[train],tcp)+b[train]
   try:
    ok,rv,tv=cv2.solvePnP(world,uv[train],K,D,flags=getattr(cv2,'SOLVEPNP_SQPNP',cv2.SOLVEPNP_EPNP))
    if not ok:continue
    seed=np.r_[rv.ravel(),tv.ravel(),tcp]
    if np.any(seed<=lo) or np.any(seed>=hi):continue
    fit=least_squares(lambda x:(project(x,train)-uv[train]).ravel(),seed,bounds=(lo,hi),loss='soft_l1',f_scale=1.5,max_nfev=800,xtol=1e-11,ftol=1e-11,gtol=1e-10)
    if np.max(np.abs(fit.fun))<1000:solutions.append(fit)
   except (cv2.error,ValueError):continue
 if not solutions:raise ValueError('未找到相机前方的有效解')
 fit=min(solutions,key=lambda f:np.median(np.linalg.norm(f.fun.reshape(-1,2),axis=1)));x=fit.x
 # Detect outliers in TRAINING data only; never remove or select using held-out errors.
 original_train=train.copy();training_errors=np.linalg.norm(project(x,train)-uv[train],axis=1)
 excluded=train[training_errors>4.0]
 max_excluded=min(2,len(original_train)//5)
 if 0<len(excluded)<=max_excluded and len(rows)-len(excluded)>=12 and len(train)-len(excluded)>=9:
  train=np.array([i for i in train if i not in excluded])
  fit=least_squares(lambda v:(project(v,train)-uv[train]).ravel(),x,bounds=(lo,hi),loss='soft_l1',f_scale=1.5,max_nfev=800,xtol=1e-11,ftol=1e-11,gtol=1e-10);x=fit.x
 else:excluded=np.array([],dtype=int)
 errors=np.linalg.norm(project(x,np.arange(len(rows)))-uv,axis=1)
 def raw(x):return (project(x,train)-uv[train]).ravel()
 eps=1e-6;J=np.column_stack([(raw(x+np.eye(9)[j]*eps)-raw(x-np.eye(9)[j]*eps))/(2*eps) for j in range(9)])
 sv=np.linalg.svd(J,compute_uv=False);condition=float(sv[0]/max(sv[-1],1e-15));sigma=max(1.,float(np.sqrt(np.mean(fit.fun**2))))
 uncertainty=np.sqrt(np.maximum(np.diag(np.linalg.pinv(J.T@J))*sigma**2,0))
 reasons=[]
 if np.percentile(errors[train],90)>3.:reasons.append('训练误差过大')
 if np.max(errors[val])>4.:reasons.append('未参与拟合的验证姿态误差过大')
 if condition>30000 or sv[-1]<.2:reasons.append('姿态变化不足，解不够确定')
 if max(uncertainty[3:6])>.025 or max(uncertainty[6:])>.025:reasons.append('相机位置或标记偏移估计不够稳定')
 if min(x[6:]-lo[6:])<.001 or min(hi[6:]-x[6:])<.001:reasons.append('标记偏移触及搜索边界')
 R=cv2.Rodrigues(x[:3])[0];Tcb=np.eye(4);Tcb[:3,:3]=R;Tcb[:3,3]=x[3:6]
 # Ambiguous near-equivalent solutions must not be presented as a valid calibration.
 for alt in solutions:
  if np.mean(alt.fun**2)<=np.mean(fit.fun**2)+.5 and np.linalg.norm(alt.x[6:]-x[6:])>.04:reasons.append('存在多个近似等价解');break
 return dict(schema_version=1,method='robot_fk_rgb_joint_camera_marker_fit',camera=camera,T_camera_from_torso=Tcb.tolist(),T_torso_from_camera=np.linalg.inv(Tcb).tolist(),marker_local_to_wrist_m=x[6:].tolist(),marker_is_press_tcp=False,train_indices=train.tolist(),original_train_indices=original_train.tolist(),excluded_training_indices=excluded.tolist(),training_outlier_threshold_px=4.0,validation_indices=val.tolist(),reprojection_errors_px=errors.tolist(),train_p90_px=float(np.percentile(errors[train],90)),validation_max_px=float(max(errors[val])),jacobian_condition=condition,parameter_std=uncertainty.tolist(),usable_for_conversion=not reasons,rejection_reasons=reasons,physical_accuracy_verified=False,motion_enabled=False)

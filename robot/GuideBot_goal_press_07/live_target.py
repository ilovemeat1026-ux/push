import math
def project_target(w,c):
 z=float(w['depth_m']);u,v=w['target']['center'];k=c['camera'];T=c['T_torso_from_camera']
 a=[(u-k['cx'])/k['fx']*z,(v-k['cy'])/k['fy']*z,z]
 p=[sum(T[i][j]*a[j] for j in range(3))+T[i][3] for i in range(3)]
 if not all(math.isfinite(x) for x in p) or not .15<z<1.8:raise ValueError('invalid live geometry')
 return p

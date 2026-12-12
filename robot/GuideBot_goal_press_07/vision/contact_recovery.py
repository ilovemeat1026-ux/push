"""Independent local contact patch evidence; never substitutes a predicted image point."""
import numpy as np

def recover(patch,color,reference_point,last_point=None):
    anchor=reference_point if last_point is None else last_point
    result=patch.refine(color,anchor)
    if result is None or result['score']<.85:return None
    point=np.asarray(result['point'],float)
    if point.shape!=(2,) or not np.isfinite(point).all() or np.linalg.norm(point-np.asarray(anchor))>25:return None
    return result

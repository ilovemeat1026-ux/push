"""Read-only check of the saved fixed fingertip against fresh robot RGB-D frames."""
from datetime import datetime
from pathlib import Path
import json,time
import cv2
from servo.perception import RGBD
from hand_tracking import HandTracker


def main():
    data=Path.home()/'.local/state/guidebot/hand_tracking_01'
    hand=data/'servo/hand_current.json'
    if not hand.exists():raise ValueError('尚未保存指端参考')
    sensor=RGBD('lab',hand)
    folder=data/'hand_checks'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True)
    reference_depth=cv2.imread(str(Path(sensor.hand['capture'])/'depth_aligned_u16.png'),cv2.IMREAD_UNCHANGED)
    tracker=HandTracker(sensor.hand_image,sensor.hand,reference_depth)
    rows=[]
    for i in range(5):
        row=dict(valid=False)
        try:
            seq,stamp,color,depth,camera=sensor.capture();row['sequence']=seq
            match=tracker.locate(color,depth,camera)
            if not match['matched']:raise ValueError('参考跟踪失败：'+match['reason'])
            from servo.perception import point3d
            pixel=match['button_pixel'];xyz=point3d(pixel,depth,camera)
            row.update(valid=True,point_camera_m=xyz.tolist(),pixel=pixel,inliers=match['inliers'])
            cv2.drawMarker(color,tuple(round(v) for v in pixel),(0,0,255),cv2.MARKER_CROSS,20,2)
            cv2.imwrite(str(folder/('frame_'+str(i)+'.jpg')),color)
        except (ValueError,OSError,KeyError) as exc:row['reason']=str(exc)
        rows.append(row);print(json.dumps(row,ensure_ascii=False),flush=True);time.sleep(.15)
    report=dict(samples=rows,valid_count=sum(v['valid'] for v in rows),total=5,robot_control=False,motion_enabled=False,
                note='匹配通过仍需在标记图核对红十字确实跟随同一指端；未证明接触或运动标定完成。')
    (folder/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print('检查记录：'+str(folder));print('有效观测：'+str(report['valid_count'])+'/5；未启动手臂。')

if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError) as exc:raise SystemExit(str(exc))

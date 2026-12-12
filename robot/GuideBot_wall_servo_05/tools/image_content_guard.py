"""Detect advancing counters with repeated raw-camera JPEG content; no motion or camera reset."""
import hashlib,math
class ImageContentGuard:
 def __init__(self):self.digest=None;self.changed_at=None;self.last_sequence=None;self.repeats=0
 def check(self,jpeg,sequence,now):
  if not math.isfinite(now) or not jpeg.startswith(b'\xff\xd8'):raise ValueError('相机图像内容不可用')
  digest=hashlib.sha256(jpeg).digest()
  if digest!=self.digest:
   self.digest=digest;self.changed_at=now;self.last_sequence=sequence;self.repeats=0;return
  if sequence!=self.last_sequence:self.repeats+=1;self.last_sequence=sequence
  if now-self.changed_at>=1. and self.repeats>=3:
   raise ValueError('相机彩色内容冻结：帧号在变化但图像相同，保持姿态，需恢复采集')

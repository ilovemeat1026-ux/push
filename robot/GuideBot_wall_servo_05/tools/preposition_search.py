"""Bounded free-space shoulder search; never a step toward the wall."""
import math
class Search:
 def __init__(self):self.origin=None;self.pending=None;self.loss=[];self.cooldown=0;self.exhausted=False
 def request(self,state,presence,now):
  phase=state.get('phase')
  if phase not in ('cal_ready','cal_raising'):return False
  q=float(state['command'][5])
  if not math.isfinite(q):raise ValueError('抬手搜索关节命令无效')
  if self.origin is None:self.origin=q
  if self.pending is not None:
   target,sent=self.pending
   if phase=='cal_ready' and abs(q-target)<1e-5:
    self.pending=None;self.cooldown=now+.4;self.loss=[]
   elif now-sent>6:raise ValueError('抬手搜索指令未确认，停止自动搜索')
   return False
  if phase!='cal_ready' or now<self.cooldown:return False
  if not presence or not 0<=now-presence['time']<=.25 or not presence['wall_stable']:
   self.loss=[];return False
  if presence['hand_matched']:
   self.loss=[];return False
  seq=presence['sequence']
  if not self.loss or seq!=self.loss[-1][0]:self.loss.append((seq,now))
  self.loss=self.loss[-8:]
  if len(self.loss)<3 or now-self.loss[0][1]<.4:return False
  target=max(self.origin-.175,q-.03)
  if q-target<1e-6:self.exhausted=True;return False
  self.pending=(target,now);self.loss=[];return True

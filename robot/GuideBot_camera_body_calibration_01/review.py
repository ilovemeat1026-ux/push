"""Review saved RGB clicks only. No DDS, motor command or motion process."""
from pathlib import Path
import argparse,json,threading,time,copy,base64,hashlib
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from urllib.parse import urlparse,parse_qs
import numpy as np
from planner import RightArm
from solver import solve
ROOT=Path(__file__).resolve().parent
STATE=Path.home()/'.local/state/guidebot/camera_body_calibration_01'
class Review:
 def __init__(self,session):
  self.source=session.resolve();previous=sorted(self.source.glob('review_*/samples_reviewed.jsonl'),reverse=True);sample_source=previous[0] if previous else self.source/'samples.jsonl';self.rows=[json.loads(s) for s in sample_source.read_text().splitlines()];self.rows=copy.deepcopy(self.rows)
  self.camera=json.loads((Path.home()/'.local/state/guidebot/hand_tracking_05/servo/hand_current.json').read_text())['camera'];self.checked={i for i,r in enumerate(self.rows) if r.get('manually_reviewed')};self.edited=set();self.fitting=False;self.fit_id=0;self.priority=[4,6,11] if previous else [];self.lock=threading.RLock();self.result=None;self.message='保留上次14个点；优先核对第5、7、12张，只复核图像，不控制机器人' if previous else '只复核保存的图像，不控制机器人'
  if len(self.rows)<12:raise ValueError('原始样本不足12个，无法仅靠重选像素完成标定')
  self.folder=self.source/('review_'+time.strftime('%Y%m%d_%H%M%S'));self.folder.mkdir()
  accepted=STATE/'current.json'
  if accepted.exists():
   candidate=json.loads(accepted.read_text());signature=hashlib.sha256(json.dumps([(r['q'],r['pixel']) for r in self.rows],separators=(',',':')).encode()).hexdigest()
   if candidate.get('usable_for_conversion') and candidate.get('sample_set_sha256')==signature:
    self.result=candidate;self.message='图像验证通过，坐标转换已保存；接下来核对贴纸坐标，尚未执行按压'
 def status(self):
  with self.lock:return dict(total=len(self.rows),checked=sorted(self.checked),pixels=[r['pixel'] for r in self.rows],message=self.message,result=self.result,robot_control=False,edited=sorted(self.edited),solving=self.fitting,priority=self.priority,initial_index=self.priority[0] if self.priority else 0)
 def image(self,index):
  if not 0<=index<len(self.rows):raise ValueError('照片序号无效')
  return (self.source/('pose_%02d.jpg'%self.rows[index]['pose_id'])).read_bytes()
 def update(self,data):
  i=int(data['index']);p=np.array([data['u'],data['v']],float)
  if not 0<=i<len(self.rows) or not np.isfinite(p).all() or not 0<=p[0]<self.camera['width'] or not 0<=p[1]<self.camera['height']:raise ValueError('点选坐标无效')
  with self.lock:
   if self.fitting:raise ValueError('正在计算，稍等片刻再改下一张')
   if self.result is not None and self.result.get('usable_for_conversion'):raise ValueError('结果已通过；本轮不再修改')
   self.rows[i]['pixel']=p.tolist();self.rows[i]['manually_reviewed']=True;self.checked.add(i);self.edited.add(i);self.result=None
   (self.folder/'samples_reviewed.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.rows))
   if len(self.checked)==len(self.rows):self.fitting=True;self.fit_id+=1;self.message='正在重算，原始采样不覆盖';threading.Thread(target=self.fit,daemon=True).start()
 def fit(self):
  try:
   urdf=Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf';result=solve(self.rows,self.camera,RightArm(urdf));result.update(session=str(self.folder),original_session=str(self.source),robot_model_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),reviewed_saved_images=True)
   (self.folder/'calibration.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(self.folder/('calibration_%02d.json'%self.fit_id)).write_text(json.dumps(result,ensure_ascii=False,indent=2))
   if result['usable_for_conversion']:
    tmp=STATE/'current.tmp';tmp.write_text(json.dumps(result,ensure_ascii=False,indent=2));tmp.replace(STATE/'current.json');message='图像验证通过，已保存坐标转换；实际接近精度仍待验证'
   else:message='本轮仍未通过：'+'；'.join(result['rejection_reasons'])
   with self.lock:self.result=result;self.message=message;self.fitting=False
   print(message,flush=True)
  except Exception as e:
   with self.lock:self.message='求解未完成：'+str(e);self.fitting=False
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def send(self,raw,typ='application/json; charset=utf-8',code=200):
  if not isinstance(raw,bytes):raw=json.dumps(raw,ensure_ascii=False).encode()
  self.send_response(code);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
 def do_GET(self):
  try:
   route=urlparse(self.path)
   if route.path=='/':self.send((ROOT/'review.html').read_bytes(),'text/html; charset=utf-8')
   elif route.path=='/api/status':self.send(self.server.review.status())
   elif route.path=='/image':self.send(self.server.review.image(int(parse_qs(route.query)['index'][0])),'image/jpeg')
   else:self.send({'error':'not found'},code=404)
  except Exception as e:self.send({'error':str(e)},code=409)
 def do_POST(self):
  try:
   n=int(self.headers.get('Content-Length',0))
   if n>4096:raise ValueError('请求过大')
   if self.path!='/api/point':raise ValueError('接口不存在')
   self.server.review.update(json.loads(self.rfile.read(n)));self.send({'ok':True})
  except Exception as e:self.send({'error':str(e)},code=409)
def main():
 p=argparse.ArgumentParser();p.add_argument('--session',type=Path);a=p.parse_args();source=a.session
 if source is None:
  sessions=sorted((STATE/'sessions').glob('*'),reverse=True);source=next((s for s in sessions if (s/'samples.jsonl').exists()),None)
 if source is None:raise ValueError('没有保存的采样数据')
 server=ThreadingHTTPServer(('0.0.0.0',8781),Handler);server.daemon_threads=True;server.review=Review(source)
 print('只读图片复核：http://100.101.36.77:8781；源数据不覆盖，无机器人动作',flush=True)
 try:server.serve_forever()
 except KeyboardInterrupt:pass
 finally:server.server_close()
if __name__=='__main__':
 try:main()
 except Exception as e:raise SystemExit(str(e))

from pathlib import Path
import sys,os,json,time,threading,subprocess,signal,collections,uuid,base64,hashlib
from urllib.request import build_opener,ProxyHandler
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from datetime import datetime
import numpy as np,cv2
from planner import prepare,GEOMETRY,RightArm
from scipy.optimize import least_squares
from reach110_50_plan import position
from reach_clearance import screen_path
from solver import solve
ROOT=Path(__file__).resolve().parent
STATE=Path.home()/'.local/state/guidebot/camera_body_calibration_01'
BASE='http://100.101.36.77:8765'
SLOTS=[15,16,17,18,19,22,23,24,25,26]
class Session:
 def __init__(self,preview=False):
  self.lock=threading.RLock();self.opener=build_opener(ProxyHandler({}));self.history=collections.deque(maxlen=1000);self.frames={};self.rows=[];self.pose=None;self.pose_since=0;self.total=16;self.message='等待现场RUN启动空载动作';self.result=None;self.ended=False;self.fd=None;self.child=None;self.sampler=None;self.retract_requested=False;self.sample_count=0;self.last_image=None
  self.pose_reference=None;self.jog_origin=None;self.adjusting=False;self.preview=preview;self.preview_exit=False
  if preview:self.message='只读预览已启动；请在机器人终端运行start_calibration.sh，再输入RUN开始标定'
  self.folder=STATE/('preview' if preview else 'sessions/'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));self.folder.mkdir(parents=True,exist_ok=preview)
  ref=json.loads((Path.home()/'.local/state/guidebot/hand_tracking_05/servo/hand_current.json').read_text());self.camera=ref['camera']
  self.urdf=Path.home()/'GuideBot_elevator_call_01/assets/kinematics/g1_23dof.urdf';self.model=RightArm(self.urdf)
 def get(self,path):
  with self.opener.open(BASE+path,timeout=.7) as response:return json.load(response)
 def sample_reader(self):
  for line in self.sampler.stdout:
   try:
    s=json.loads(line);ts=float(s['sampled_monotonic']);q=[s['motor_slots'][i]['q'] for i in SLOTS];dq=[s['motor_slots'][i]['dq'] for i in SLOTS]
    if not np.isfinite(q+dq).all() or not 0<=time.monotonic()-ts<.2:continue
    with self.lock:self.history.append((ts,q,dq,s))
   except (ValueError,KeyError,TypeError):continue
 def latest(self):
  with self.lock:
   if not self.history or time.monotonic()-self.history[-1][0]>.2:raise ValueError('关节采样没有更新')
   return self.history[-1]
 def frame(self):
  before=self.get('/api/status')
  with self.opener.open(BASE+'/snapshot.jpg',timeout=.7) as response:raw=response.read(2_000_000)
  status=self.get('/api/status');now=time.monotonic()
  if not status.get('ready') or max(before.get('age_s',10),status.get('age_s',10))>.25 or abs(status['sequence']-before['sequence'])>2:raise ValueError('相机画面未及时更新')
  image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
  if image is None or image.shape[:2]!=(self.camera['height'],self.camera['width']):raise ValueError('相机尺寸与内参不一致')
  if self.pose is None or self.adjusting:
   return dict(token=None,image='data:image/jpeg;base64,'+base64.b64encode(raw).decode(),pose_id=None,total=self.total,width=image.shape[1],height=image.shape[0],sequence=status['sequence'],ready_for_click=False)
  ts=now-float(status['age_s'])
  with self.lock:
   if not self.history:raise ValueError('等待关节状态')
   qt,q,dq,state=min(self.history,key=lambda a:abs(a[0]-ts))
   if abs(qt-ts)>.08 or max(abs(v) for v in dq)>.025:raise ValueError('手臂尚未停稳，稍等后点击')
   token=uuid.uuid4().hex
   self.frames[token]=dict(pose_id=self.pose,q=q[5:],sampled_monotonic=qt,pixel_frame_sequence=status['sequence'],image_sha256=hashlib.sha256(raw).hexdigest(),raw=raw,created=now)
   self.frames={k:v for k,v in self.frames.items() if now-v['created']<4}
  return dict(token=token,image='data:image/jpeg;base64,'+base64.b64encode(raw).decode(),pose_id=self.pose,total=self.total,width=image.shape[1],height=image.shape[0],sequence=status['sequence'],ready_for_click=True)
 def capture(self,data,skip=False):
  with self.lock:
   if self.pose is None or self.adjusting or time.monotonic()-self.pose_since<.5:raise ValueError('当前不在采样等待状态')
   if not skip:
    row=self.frames.get(data.get('token'))
    if row is None or row['pose_id']!=self.pose or time.monotonic()-row['created']>2:raise ValueError('点击的画面过期，请等画面更新再点')
    u,v=float(data['u']),float(data['v'])
    if not np.isfinite([u,v]).all() or not 0<=u<self.camera['width'] or not 0<=v<self.camera['height']:raise ValueError('点击坐标无效')
    _,current,dq,_=self.latest()
    if max(abs(x-y) for x,y in zip(current[5:],row['q']))>.008 or max(abs(x) for x in dq[5:])>.025:raise ValueError('点击期间手臂发生移动，未保存')
    if self.last_image==row['image_sha256']:raise ValueError('图像未随姿态改变，疑似冻结，未保存')
    clean={k:v for k,v in row.items() if k not in ('raw','created')};clean['pixel']=[u,v]
    (self.folder/('pose_%02d.jpg'%self.pose)).write_bytes(row['raw']);self.last_image=row['image_sha256'];self.rows.append(clean)
    with (self.folder/'samples.jsonl').open('a') as f:f.write(json.dumps(clean)+'\n')
   self.pose=None;self.message='已保存，手臂正在前往下一姿态' if not skip else '已跳过，前往下一姿态';self.frames={}
   os.write(self.fd,b'N')
 def jog(self,direction):
  with self.lock:
   if self.pose is None or self.adjusting or self.pose_reference is None:raise ValueError('当前不能微调，等待停稳')
   delta={'in':[0,.008,0],'out':[0,-.008,0],'up':[0,0,.008],'down':[0,0,-.008]}.get(direction)
   if delta is None:raise ValueError('微调方向无效')
   _,full,dq,_=self.latest();full=np.array(full);q=full[5:];current_position=position(self.model,q)
   if direction=='in':delta=[0,-float(np.clip(current_position[1],-.008,.008)),0]
   elif direction=='out':delta=[0,float(np.sign(current_position[1]) or -1)*.008,0]
   target=current_position+delta;axes=[0,1,2,3]
   lo=np.maximum(np.array([-1.35,-.70,-.35,-.85]),q[axes]-.055);hi=np.minimum(np.array([.40,.15,.23,1.00]),q[axes]+.055)
   def pose(x):
    v=q.copy();v[axes]=x;return v
   fit=least_squares(lambda x:np.r_[(position(self.model,pose(x))-target)*1000,(x-q[axes])*.5],np.clip(q[axes],lo+1e-8,hi-1e-8),bounds=(lo,hi),max_nfev=80)
   goal=pose(fit.x)
   if np.linalg.norm(position(self.model,goal)-target)>.001:raise ValueError('这一步在当前限幅内不可达，请换一个微调方向')
   shift=goal[axes]-q[axes];reference=np.array(self.pose_reference);candidate=reference.copy();candidate[5:9]+=shift
   if np.max(np.abs(candidate[5:9]-self.jog_origin[5:9]))>.20:raise ValueError('本姿态累计微调已达限幅，请采样或跳过')
   screen_path(self.model,[full.tolist(),np.r_[full[:5],goal].tolist()]);screen_path(self.model,[reference.tolist(),candidate.tolist()])
   os.write(self.fd,('J '+' '.join('%.10f'%v for v in shift)+'\n').encode());self.adjusting=True;self.frames={};self.message='微调请求已发送，等停稳后再点击采样'
 def motion_reader(self):
  with (self.folder/'motion.log').open('wb') as log:
   for line in iter(self.child.stdout.readline,b''):
    log.write(line);log.flush();os.write(sys.stdout.fileno(),line)
    text=line.decode(errors='replace').strip()
    with self.lock:
     if text.startswith('[CAL_CAPTURE_READY] '):
      d=json.loads(text.split('] ',1)[1]);self.pose=d['pose_id'];self.total=d['total'];self.pose_reference=d['reference'];self.jog_origin=np.array(d['reference']);self.adjusting=False;self.pose_since=time.monotonic();self.message='点击手上同一块胶带的中心一次，保存后自动换姿态'
     elif text.startswith('[CAL_JOG_BEGIN]'):self.pose=None;self.adjusting=True;self.frames={};self.message='正在小步微调，停稳后可采样'
     elif text.startswith('[CAL_JOG_DONE] '):
      d=json.loads(text.split('] ',1)[1]);self.pose=d['pose_id'];self.pose_reference=d['reference'];self.pose_since=time.monotonic();self.adjusting=False;self.message='微调完成，确认同一固定位置后点击采样'
     elif text.startswith('[CAL_JOG_REJECTED]'):self.adjusting=False;self.message=text
     elif text.startswith('[CAL_CAPTURE_CLOSED]') or text.startswith('[CAL_MOVE]') or text.startswith('[RETURN]'):self.pose=None;self.frames={}
     elif text.startswith('[CAL_SAMPLING_ENDED]'):self.retract_requested=True;self.message='正在沿原路径收回'
     elif 'STOP:' in text:self.message=text;self.pose=None
  self.child.wait();self.pose=None;self.ended=True
  if len(self.rows)>=12:
   self.message='动作已结束，正在计算相机坐标转换'
   try:
    result=solve(self.rows,self.camera,self.model);result.update(session=str(self.folder),robot_model_sha256=hashlib.sha256(self.urdf.read_bytes()).hexdigest())
    self.result=result;(self.folder/'calibration.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    if result['usable_for_conversion']:
     STATE.mkdir(parents=True,exist_ok=True);tmp=STATE/'current.tmp';tmp.write_text(json.dumps(result,ensure_ascii=False,indent=2));tmp.replace(STATE/'current.json');self.message='转换已生成并通过图像验证；尚未验证实际触碰精度'
    else:self.message='未接受此结果：'+'；'.join(result['rejection_reasons'])
   except Exception as e:self.message='标定未完成：'+str(e)
  else:self.message='有效样本%d个，不足12个；未生成有效转换'%len(self.rows)
  print('[CALIBRATION_RESULT] '+self.message,flush=True)
  if self.sampler:self.sampler.terminate()
 def status(self):
  with self.lock:return dict(pose_id=self.pose,total=self.total,saved=len(self.rows),message=self.message,ended=self.ended,result=self.result,session=str(self.folder),depth_required=False,preview_mode=self.preview)
 def retract(self):
  with self.lock:
   if self.fd is not None and self.child and self.child.poll() is None and not self.retract_requested:os.write(self.fd,b'R');self.retract_requested=True;self.pose=None;self.message='正在请求沿原路径收回'
 def start(self,check=False):
  checker=Path.home()/'GuideBot_wall_servo_05/tools/check_arm_conflicts.py'
  if subprocess.run(['/usr/bin/python3',str(checker)]).returncode:raise ValueError('请先正常退出其他上肢控制程序')
  st=self.get('/api/status')
  if not st.get('ready') or st.get('age_s',10)>.25:raise ValueError('相机未更新')
  self.sampler=subprocess.Popen([str(ROOT/'build/state_stream')],stdout=subprocess.PIPE,text=True,bufsize=1)
  threading.Thread(target=self.sample_reader,daemon=True).start()
  until=time.monotonic()+5
  while time.monotonic()<until:
   try:state=self.latest()[3];break
   except ValueError:time.sleep(.05)
  else:raise ValueError('没有收到关节状态')
  print('[PLAN] 正在检查多姿态空载路径，不发送动作。',flush=True)
  plan=prepare(state,self.urdf);(self.folder/'plan.json').write_text(json.dumps(plan,indent=2))
  if check:
   print('[CHECK_OK] 相机与状态有效，%d个空载姿态通过模型检查；未创建动作执行器。'%len(plan['capture_indices']),flush=True);return
  print('标定界面：http://100.101.36.77:8780；每个姿态点击同一块固定胶带中心。无需手部深度。',flush=True)
  rd,wr=os.pipe();self.fd=wr
  self.child=subprocess.Popen([str(ROOT/'build/calibration_motion_r3'),str(self.folder/'plan.json'),str(rd)],pass_fds=[rd],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,bufsize=0);os.close(rd)
  threading.Thread(target=self.motion_reader,daemon=True).start()
 def close(self):
  if self.child and self.child.poll() is None:
   self.child.send_signal(signal.SIGINT)
   try:self.child.wait(timeout=5)
   except subprocess.TimeoutExpired:pass
  if self.sampler and self.sampler.poll() is None:self.sampler.terminate()

class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def send_json(self,data,code=200):
  raw=json.dumps(data,ensure_ascii=False).encode();self.send_response(code);self.send_header('Content-Type','application/json; charset=utf-8');self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
 def do_GET(self):
  try:
   if self.path=='/':
    raw=(ROOT/'index.html').read_bytes();self.send_response(200);self.send_header('Content-Type','text/html; charset=utf-8');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
   elif self.path=='/api/status':self.send_json(self.server.state.status())
   elif self.path=='/api/frame':self.send_json(self.server.state.frame())
   else:self.send_error(404)
  except Exception as e:self.send_json({'error':str(e)},409)
 def do_POST(self):
  try:
   if int(self.headers.get('Content-Length',0))>4096:raise ValueError('请求太大')
   data=json.loads(self.rfile.read(int(self.headers.get('Content-Length',0))) or b'{}')
   if self.path=='/api/sample':self.server.state.capture(data)
   elif self.path=='/api/skip':self.server.state.capture(data,True)
   elif self.path=='/api/jog':self.server.state.jog(data['direction'])
   elif self.path=='/api/retract':self.server.state.retract()
   elif self.path=='/api/close-preview':
    if not self.server.state.preview:raise ValueError('标定正在运行，不能通过此接口关闭')
    self.server.state.preview_exit=True
   else:self.send_error(404);return
   self.send_json({'ok':True})
  except Exception as e:self.send_json({'error':str(e)},409)

def main():
 import argparse
 parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');parser.add_argument('--preview',action='store_true');args=parser.parse_args()
 if args.check:
  s=Session()
  try:s.start(check=True)
  finally:s.close()
  return
 # Reuse an existing full session; only replace this application's read-only preview.
 op=build_opener(ProxyHandler({}))
 try:
  status=json.load(op.open('http://127.0.0.1:8780/api/status',timeout=.5))
 except Exception:status=None
 if status is not None:
  if not status.get('preview_mode') or args.preview:
   print('界面已在运行：http://100.101.36.77:8780',flush=True);return
  from urllib.request import Request
  op.open(Request('http://127.0.0.1:8780/api/close-preview',data=b'{}',headers={'Content-Type':'application/json'}),timeout=1).read()
  for _ in range(30):
   try:op.open('http://127.0.0.1:8780/api/status',timeout=.2).read()
   except Exception:break
   time.sleep(.1)
 for attempt in range(30):
  try:server=ThreadingHTTPServer(('0.0.0.0',8780),Handler);break
  except OSError:
   if attempt==29:raise
   time.sleep(.1)
 server.daemon_threads=True;s=Session(preview=args.preview);server.state=s
 try:
  threading.Thread(target=server.serve_forever,daemon=True).start()
  if not args.preview:s.start()
  else:print('只读预览：http://100.101.36.77:8780；未启动DDS或动作执行器。',flush=True)
  print('在此终端输入RUN；程序回放空载姿态，网页负责二维点击采集。Ctrl+C取消并退出。',flush=True)
  while not s.preview_exit:time.sleep(.2)
 except KeyboardInterrupt:pass
 finally:s.close();server.shutdown();server.server_close()
if __name__=='__main__':
 try:main()
 except Exception as e:raise SystemExit('未开始/已结束：'+str(e))

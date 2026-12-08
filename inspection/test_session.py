"""Own only processes started by this test; bounded checks and durable stage reports.

This module does not import ROS or publish robot commands. Hardware probes are
separate read-only children; motion remains an explicitly confirmed GUI action.
"""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import zipfile


class SessionFailure(RuntimeError):pass


def verify_deployment(root):
    """Reject an incomplete or mixed release before hardware startup."""
    root = Path(root)
    manifest = root / 'deployment-manifest.json'
    if not manifest.is_file():
        raise SessionFailure('Missing deployment-manifest.json. Extract the full hardware archive.')
    data = json.loads(manifest.read_text(encoding='utf-8'))
    if data.get('version') != 'v0.1.0-lab-hardware':
        raise SessionFailure('Hardware release version mismatch. Extract the full hardware archive.')
    files = data['files']
    required = ('start.sh', 'inspection_workbench.py', 'tools/real_test_session.py',
                'inspection/test_session.py', 'config/robot.json')
    if any(name not in files for name in required):
        raise SessionFailure('Deployment manifest is incomplete.')
    mutable = {'config/workbench.json', 'config/robot.json', 'config/real_planning.json'}
    for name, digest in files.items():
        rel = Path(name)
        if rel.is_absolute() or '..' in rel.parts:
            raise SessionFailure('Invalid deployment path: ' + name)
        path = root / rel
        if not path.is_file():
            raise SessionFailure('Missing deployment file: ' + name)
        if name in mutable:
            continue
        raw = path.read_bytes()
        if rel.suffix == '.sh':
            raw = raw.replace(b'\r\n', b'\n')
        if hashlib.sha256(raw).hexdigest() != digest:
            raise SessionFailure('Deployment file has changed: ' + name + '. Extract a clean copy.')
    return data['version']


def atomic_json(path,value):
    path=Path(path)
    temp=path.with_name(path.name+'.tmp')
    temp.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    temp.replace(path)


class TestSession:
    def __init__(self,root,folder,popen=subprocess.Popen,clock=time.monotonic,sleep=time.sleep):
        self.root=Path(root);self.folder=Path(folder);self.folder.mkdir(parents=True,exist_ok=False)
        self.popen=popen;self.clock=clock;self.sleep=sleep;self.children=[];self.events=[]
        self.stop_requested=False
        self.state={'schema':'jetrover-test-session-v1','stage':'created','status':'starting',
                    'message':'准备现场测试','robot_motion_requested_by_launcher':False,
                    'hardware_acceptance_passed':False,'startup_checks_passed':False,'feedback':'not_started',
                    'folder':str(self.folder.resolve()),'events':self.events}
        self.env=dict(os.environ,PYTHONUNBUFFERED='1',PYTHONIOENCODING='utf-8',
                      PYTHONDONTWRITEBYTECODE='1',JETROVER_SESSION_DIR=str(self.folder.resolve()))
        (self.root/'runs').mkdir(parents=True,exist_ok=True)
        atomic_json(self.root/'runs/active_session.json',{'folder':str(self.folder.resolve()),'pid':os.getpid()})
        config=self.root/'config'
        for p in config.rglob('*.json'):
            if p.is_file() and not p.is_symlink():
                dest=self.folder/'config_at_start'/p.relative_to(config)
                dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(p.read_bytes())
        self.update('created','准备现场测试')

    def update(self,stage,message,status=None,**fields):
        if status in ('failed','feedback_fault','motion_fault','device_fault','cleanup_failed') and 'first_fault' not in self.state:
            self.state['first_fault']={'stage':stage,'status':status,'message':message,'unix':time.time()}
        self.state.update(stage=stage,message=message,updated_unix=time.time(),**fields)
        if status:self.state['status']=status
        self.events.append({'stage':stage,'message':message,'unix':time.time()})
        atomic_json(self.folder/'session.json',self.state)
        print('['+stage+'] '+message,flush=True)

    def heartbeat(self):
        self.state['heartbeat_unix']=time.time()
        atomic_json(self.folder/'session.json',self.state)

    def spawn(self,name,args,required=False):
        if any(c['name']==name and c['process'].poll() is None for c in self.children):
            raise SessionFailure('本轮进程重复启动：'+name)
        handle=(self.folder/(name+'.log')).open('w',encoding='utf-8')
        try:
            proc=self.popen(args,cwd=self.root,env=self.env,stdout=handle,stderr=subprocess.STDOUT,
                            start_new_session=os.name!='nt')
        except BaseException:
            handle.close();raise
        item={'name':name,'args':list(args),'process':proc,'file':handle,'required':required}
        self.children.append(item)
        atomic_json(self.folder/'processes.json',[{'name':c['name'],'pid':c['process'].pid,
                    'command':c['args']} for c in self.children])
        return proc

    def check_alive(self):
        if self.stop_requested:raise InterruptedError('用户结束测试')
        for child in self.children:
            code=child['process'].poll()
            if child['required'] and code is not None:
                raise SessionFailure(child['name']+'已退出，代码'+str(code)+'；查看'+child['name']+'.log')

    def stop_child(self,child):
        proc=child['process']
        if proc.poll() is None:
            print('[退出] '+child['name']+'；等待本轮进程正常关闭。',flush=True)
            # Separate process group belongs exclusively to this launcher.
            # Allow ROS launch's own 5s + 5s shutdown sequence to complete first.
            for sig,wait in ((signal.SIGINT,12.),(signal.SIGTERM,4.),(getattr(signal,'SIGKILL',signal.SIGTERM),2.)):
                try:
                    if os.name=='nt':proc.terminate()
                    else:os.killpg(proc.pid,sig)
                except ProcessLookupError:break
                try:proc.wait(timeout=wait);break
                except subprocess.TimeoutExpired:continue
        child['file'].close()
        if proc.poll() is None:raise SessionFailure('本轮进程尚未退出：'+child['name']+' PID='+str(proc.pid)+'；不能认定设备已释放。')

    def run_check(self,name,args,timeout):
        self.check_alive()
        proc=self.spawn(name,args)
        child=self.children[-1];end=self.clock()+timeout
        started=self.clock();notice=started+5
        try:
            while proc.poll() is None:
                self.check_alive()
                if self.clock()>=end:raise SessionFailure(name+'超过'+str(timeout)+'秒；查看'+name+'.log')
                if self.clock()>=notice:
                    print('  '+name+'检查中，已用'+str(int(self.clock()-started))+'秒；到时自动结束，不需重复操作。',flush=True)
                    notice=self.clock()+5
                self.sleep(.1)
            child['file'].flush()
            self.check_alive()
            if proc.returncode:
                detail=(self.folder/(name+'.log')).read_text(encoding='utf-8',errors='replace')[-2400:]
                raise SessionFailure(name+'失败；'+detail)
        finally:
            if proc.poll() is None:self.stop_child(child)

    def finish(self):
        # GUI must exit before the camera and driver. Never touch unrelated PIDs.
        errors=[]
        for child in reversed(self.children):
            try:self.stop_child(child)
            except Exception as error:errors.append(str(error))
        if errors:raise SessionFailure('；'.join(errors))

    def export(self):
        from .trial_policy import export_reusable_evidence
        destination=self.folder.parent/(self.folder.name+'_测试结果.zip')
        if destination.exists():raise FileExistsError(destination)
        reusable=export_reusable_evidence(self.folder)
        with tempfile.TemporaryDirectory(prefix='.export_',dir=destination.parent) as temporary:
            staged=Path(temporary)/destination.name
            with zipfile.ZipFile(staged,'x',zipfile.ZIP_DEFLATED,strict_timestamps=False) as archive:
                for p in self.folder.rglob('*'):
                    if p.is_file() and not p.is_symlink() and p.suffix not in ('.lock','.tmp'):
                        archive.write(p,'session/'+p.relative_to(self.folder).as_posix())
                for p in (self.root/'config').rglob('*'):
                    if p.is_file() and not p.is_symlink():archive.write(p,'config_at_exit/'+p.relative_to(self.root/'config').as_posix())
                if reusable is not None:
                    archive.writestr(zipfile.ZipInfo('reviewed_commission_snapshot.json'),
                                     json.dumps(reusable,ensure_ascii=False,indent=2),compress_type=zipfile.ZIP_DEFLATED)
                hashes={}
                for p in self.root.rglob('*'):
                    rel=p.relative_to(self.root)
                    if p.is_file() and not {'runs','__pycache__','.git'}.intersection(rel.parts) and p.suffix in ('.py','.sh','.json'):
                        hashes[rel.as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
                archive.writestr(zipfile.ZipInfo('program_sha256.json'),json.dumps(hashes,indent=2),
                                 compress_type=zipfile.ZIP_DEFLATED)
            if destination.exists():raise FileExistsError(destination)
            staged.replace(destination)
        return destination

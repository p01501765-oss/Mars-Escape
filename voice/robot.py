"""One owner of a WSL voice session. Only dispatch a step after READY."""
from pathlib import Path
import threading, subprocess, time, sys, os

ROOT=Path(sys.executable if getattr(sys,'frozen',False) else __file__).resolve().parent
BASE=('come','away','left','right','up','sit')
PICKS=('pick_red','pick_green','pick_blue')
DELIVERY=('deliver_red','deliver_green','deliver_blue')
START=BASE+PICKS+('ascend','goal')+DELIVERY


class Robot:
    def __init__(self,log=print,gui=True):
        self.gui=gui
        self.log=log
        self.proc=None
        self.allowed=START
        self.harmonic=os.environ.get('ME332_VOICE_RL')=='1'
        if self.harmonic:
            self.allowed=PICKS+DELIVERY
        self.done=False
        self.blocked=''
        self.stopped=False
        self.mode=None
        self.ready=threading.Event()

    def launch(self,mode):
        self.mode=mode
        self.allowed=()
        distro,script=('Ubuntu-24.04','rl_voice.py') if self.harmonic else ('Ubuntu-22.04','session.py')
        self.proc=subprocess.Popen(['wsl.exe','-d',distro,'--exec','python3','-u',
            script,str(self.gui).lower(),mode],cwd=ROOT/'sim',
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
            creationflags=subprocess.CREATE_NO_WINDOW,text=True,encoding='utf8',errors='replace')
        threading.Thread(target=self.read,daemon=True).start()

    def read(self):
        for raw in self.proc.stdout:
            line=raw.strip()
            self.log(line)
            if line.startswith('READY '):
                self.allowed=tuple(line.split()[1:])
                self.ready.set()
            elif line.startswith('BLOCKED '):
                self.blocked=line.split()[1]
            elif line=='DONE':
                self.done=True
                self.allowed=()
                self.ready.set()
        self.proc.wait()
        self.ready.set()

    def wait(self,limit):
        if not self.ready.wait(limit):
            self.stop()
            raise RuntimeError('仿真响应超时，已请求结束会话')
        if self.stopped:
            raise RuntimeError('会话已停止')
        if self.done:
            return
        if self.proc.poll() is not None or not self.allowed:
            raise RuntimeError('仿真未完成，请查看运行日志')

    def execute(self,steps,report=print):
        if self.stopped or self.done:
            raise RuntimeError('请先重置场景')
        if self.harmonic and not self.proc:
            if steps[0] not in self.allowed:
                raise RuntimeError('请先选择要抓取或运送的球')
            report(steps[0])
            self.launch(steps[0])
            self.wait(400)
            steps=steps[1:]
            if not steps:
                return
        if steps[0] in DELIVERY:
            if self.proc:
                raise RuntimeError('终点运送需要独立场景，请先重置')
            report('delivery')
            self.launch(steps[0].split('_')[1])
            self.wait(1800)
            return
        if not self.proc:
            report('loading')
            self.launch('standard')
            self.wait(190)
        for action in steps:
            if self.stopped:
                return
            if action not in self.allowed:
                raise RuntimeError('当前位置不能继续执行 '+action+'，后续动作已取消')
            report(action)
            self.allowed=()
            self.blocked=''
            self.ready.clear()
            self.proc.stdin.write(action+'\n')
            self.proc.stdin.flush()
            self.wait(1050)
            if self.blocked:
                raise RuntimeError('靠墙停车，后续动作已取消' if self.blocked=='wall' else '请先站起来')
            if self.done:
                break

    def stop(self):
        self.stopped=True
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.stdin.write('stop\n')
                self.proc.stdin.flush()
            except (BrokenPipeError,OSError):
                pass
        self.ready.set()

    def close(self):
        self.stop()
        if self.proc:
            self.proc.wait(35)

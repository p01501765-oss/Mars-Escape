"""Windows to WSL via a private stdin/stdout pipe, no network listener."""
import subprocess
import threading
from motion import ROOT


class Simulation:
    def __init__(self, color='blue', gui=True, *, play=False):
        self.allowed=[]
        self.status='Starting Gazebo'
        command = (['wsl.exe','-d','Ubuntu-24.04','--exec','bash','play.sh'] if play else
                   ['wsl.exe','-d','Ubuntu-22.04','--exec','bash','launch.sh',str(gui).lower(),color])
        self.proc=subprocess.Popen(command,cwd=ROOT,
                                   stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT,text=True,encoding='utf8',errors='replace')
        self.reader=threading.Thread(target=self.read,daemon=True)
        self.reader.start()

    def read(self):
        notice=''
        for line in self.proc.stdout:
            print(line.rstrip(),flush=True)
            if ' wall start ' in line:
                notice='WALL STOP | '
            elif line.startswith('Stand up first'):
                notice='Stand up first | '
            if line.startswith('READY '):
                self.status=notice+line.strip()
                notice=''
                self.allowed=line.split()[1:]
            if line.strip()=='DONE':
                self.status='DONE - ESC to close'
        self.allowed=[]
        self.status='Simulation closed - see console'

    def send(self,action):
        if action in self.allowed or action=='quit':
            self.allowed=[]
            self.status='Running '+action
            self.proc.stdin.write(action+'\n')
            self.proc.stdin.flush()

    def close(self):
        if self.proc.poll() is None:
            try:
                self.send('quit')
                self.proc.stdin.close()
            except BrokenPipeError:
                pass
            self.proc.wait()


if __name__=='__main__':
    import time
    sim=Simulation(gui=False)
    try:
        for action in ['pick','ascend','descend','place','DONE']:
            while action not in sim.allowed and not sim.status.startswith('DONE'):
                if sim.proc.poll() is not None:
                    raise RuntimeError('Simulation exited early')
                time.sleep(.2)
            if action=='descend':
                time.sleep(5)
            sim.send(action)
    finally:
        sim.close()

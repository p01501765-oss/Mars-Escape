"""WSL command relay. Only terminate process groups created for this voice session."""
import os
import sys
import signal
import selectors
import subprocess
import tempfile
import threading
from pathlib import Path

here=Path(__file__).resolve().parent
gui,mode=sys.argv[1:3]
delivery=mode in ('red','blue','green')
if delivery:
    root=Path.home()/'Mars-Escape'
    command=['bash','tools/go2_rl/run.sh','mission-demo' if gui=='true' else 'mission-test',mode]
else:
    root=here
    command=['bash','launch.sh',gui]
proc=subprocess.Popen(command,cwd=root,stdin=subprocess.PIPE,start_new_session=True,
                      stdout=subprocess.PIPE if delivery else None)
folder=None
def relay():
    global folder
    for raw in proc.stdout:
        line=raw.decode(errors='replace').strip()
        print(line,flush=True)
        if line.startswith('Results: '):
            path=Path(line[9:]).resolve()
            if path.parent==(Path.home()/'.cache/me332-go2').resolve():
                folder=path
if delivery:
    reader=threading.Thread(target=relay,daemon=True)
    reader.start()
last=-1
checked=False
retried=False
def progress():
    global last,checked
    path=folder/'trajectory.csv'
    if not path.exists() or checked:
        return
    with path.open('rb') as f:
        f.seek(max(0,path.stat().st_size-4096))
        lines=f.read().splitlines()
    if len(lines)<3:
        return
    fields=lines[-2].split(b',')
    if len(fields)<50:
        return
    stage=int(fields[26])
    if stage!=last:
        print('PHASE',stage,flush=True)
        last=stage
    if gui=='true' and float(fields[0])>=97:
        checked=True
        with tempfile.TemporaryDirectory() as tmp:
            sample=Path(tmp)/'trajectory.csv'
            with path.open('rb') as src,sample.open('wb') as dest:
                for _ in range(4851):
                    dest.write(src.readline())
            audit=subprocess.run([sys.executable,'tools/go2_rl/audit_mission.py',str(sample),mode],cwd=root)
            if audit.returncode:
                raise RuntimeError('Delivery audit failed')
            print('DONE',flush=True)
sel=selectors.DefaultSelector()
sel.register(0,selectors.EVENT_READ)
def end(*_):
    raise SystemExit(130)
signal.signal(signal.SIGTERM,end)
signal.signal(signal.SIGINT,end)
try:
    while True:
        code=proc.poll()
        if code==42 and not delivery and not retried:
            retried=True
            print('RETRY ROS startup',flush=True)
            proc=subprocess.Popen(command,cwd=root,stdin=subprocess.PIPE,start_new_session=True)
        elif code is not None:
            break
        if delivery and folder:
            progress()
        if sel.select(.15):
            line=sys.stdin.buffer.raw.readline()
            if not line or line.strip() in (b'quit',b'stop'):
                print('STOPPING',flush=True)
                break
            if not delivery:
                proc.stdin.write(line)
                proc.stdin.flush()
    if proc.poll() is not None:
        if delivery:
            reader.join(3)
        if delivery and proc.returncode==0 and gui=='false':
            print('DONE',flush=True)
        raise SystemExit(proc.returncode)
finally:
    if proc.poll() is None:
        try:
            os.killpg(proc.pid,signal.SIGINT)
            proc.wait(18)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(8)
        except ProcessLookupError:
            pass

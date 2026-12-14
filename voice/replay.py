"""Replay real WAV decoding and confirmation before sending ROS/Gazebo commands."""
from robot import Robot
from speech import Speech,ROOT
from dialogue import Dialogue
import argparse

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--task',choices=['basic','carry','delivery','pickup','stairs','goal','stop'],default='basic')
    p.add_argument('--gui',action='store_true')
    args=p.parse_args()
    ids=dict(basic=[16,18,17],carry=[19],delivery=[12],pickup=[8,11],stairs=[6,7],goal=[15],stop=[4])[args.task]
    r=Robot(gui=args.gui)
    d=Dialogue()
    decoder=Speech()
    def listen(i):
        alts=decoder.wav(ROOT/'samples'/f'{i}.wav')
        print('WAV',i,alts[0],flush=True)
        result=d.hear(alts,r.allowed)
        print(result.message,flush=True)
        return result
    try:
        for idx in ids:
            listen(idx)
            response=listen(32)
            expected=(ROOT/'cases.tsv').read_text(encoding='utf8').splitlines()[idx].split('\t')[0].split()
            if list(response.steps)!=expected:
                raise RuntimeError('Unexpected plan, abort')
            if args.task=='stop':
                import threading
                def interrupt():
                    if d.hear(decoder.wav(ROOT/'samples'/'21.wav'),busy=True).stop:
                        print('STOP FROM AUDIO',flush=True)
                        r.stop()
                def trigger(line):
                    print(line,flush=True)
                    if line=='BUSY left':
                        threading.Timer(1.,interrupt).start()
                r.log=trigger
            try:
                r.execute(response.steps)
                d.completed(response.steps)
            except RuntimeError:
                if not r.stopped or args.task!='stop':
                    raise
            if args.task=='stop' and not r.stopped:
                raise RuntimeError('Stop missed')
    finally:
        r.close()
    print('REPLAY PASS',args.task,flush=True)
if __name__=='__main__':
    main()

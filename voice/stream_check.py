"""File-backed microphone substitute. Exercise the actual endpoint detector without opening hardware."""
from unittest.mock import patch
import threading
import wave
import sys
import numpy as np
from speech import ROOT,Speech
from language import interpret

def replay(speech,path,noise=0):
    with wave.open(str(path),'rb') as f:
        assert (f.getnchannels(),f.getsampwidth(),f.getframerate())==(1,2,16000)
        samples=np.frombuffer(f.readframes(f.getnframes()),dtype='<i2').astype(float)
    rng=np.random.default_rng(332)
    pcm=np.pad(samples,(8000,20000))
    pcm+=rng.normal(0,noise,len(pcm))
    pcm=np.clip(pcm,-32768,32767).astype('<i2')
    class Playback:
        def __init__(self,**kwargs):
            self.callback=kwargs['callback']
        def __enter__(self):
            for offset in range(0,len(pcm)-799,800):
                self.callback(pcm[offset:offset+800].tobytes(),800,None,None)
            return self
        def __exit__(self,*args):
            return False
    with patch('sounddevice.RawInputStream',Playback):
        return speech.listen(threading.Event(),lambda _:None)

if __name__=='__main__':
    speech=Speech()
    lines=(ROOT/'cases.tsv').read_text(encoding='utf8').splitlines()
    ids=[0,1,2,3,4,5,6,7,8,11,12,16,18,19,20,21,24,32]
    for noise in map(int,sys.argv[1:] or [0,120,300]):
        good=0
        for i in ids:
            try:
                alts=replay(speech,ROOT/'samples'/f'{i}.wav',noise)
                predicted=interpret(alts).code()
            except Exception as exc:
                print('stream error',type(exc).__name__,noise,i,flush=True)
                break
            expected=lines[i].split('\t')[0]
            if predicted==expected:
                good+=1
            else:
                print('mismatch',i,expected,predicted,alts[:1],flush=True)
        print('simulated mic noise RMS',noise,'correct',good,'of',len(ids),flush=True)

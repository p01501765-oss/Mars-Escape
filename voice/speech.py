"""Offline Mandarin decoding. Audio remains in memory unless reading a test file."""
import json, queue, wave, time, sys, os
from pathlib import Path
import numpy as np
import vosk

ROOT=Path(sys.executable if getattr(sys,'frozen',False) else __file__).resolve().parent
RATE=16000
vosk.SetLogLevel(-1)


class Speech:
    def __init__(self):
        path=ROOT/'models/vosk-model-small-cn-0.22'
        self.model=vosk.Model(str(path.relative_to(ROOT) if Path.cwd()==ROOT else path))

    def decode(self,pcm):
        rec=vosk.KaldiRecognizer(self.model,RATE)
        rec.SetMaxAlternatives(4)
        rec.AcceptWaveform(pcm)
        data=json.loads(rec.FinalResult())
        return list(dict.fromkeys(t['text'].replace(' ','') for t in data.get('alternatives',[]) if t.get('text')))

    def wav(self,path):
        with wave.open(str(path),'rb') as f:
            if (f.getframerate(),f.getnchannels(),f.getsampwidth())!=(RATE,1,2):
                raise ValueError('需要 16 kHz 单声道 16 位 WAV')
            return self.decode(f.readframes(f.getnframes()))

    def listen(self,cancel,status,device=None,*,finish=None,level=None):
        import sounddevice as sd
        from collections import deque
        q=queue.Queue()
        def callback(data,frames,timing,flags):
            q.put(bytes(data))
        prefix=deque(maxlen=10)
        chunks=[]
        voiced=quiet=0
        ambient=deque(maxlen=20)
        threshold=240.
        with sd.RawInputStream(samplerate=RATE,blocksize=800,dtype='int16',channels=1,
                               device=device,callback=callback):
            status('请说话，停顿后自动识别')
            start=time.monotonic()
            while not cancel.is_set() and time.monotonic()-start<15:
                data=q.get(timeout=2)
                rms=float(np.sqrt(np.mean(np.frombuffer(data,'<i2').astype(float)**2)))
                if level is not None:
                    level(float(np.clip(40*np.log10(max(1.,rms)/25),0,100)))
                if finish is not None and finish.is_set():
                    if not chunks:
                        chunks.extend(prefix)
                    chunks.append(data)
                    break
                if not chunks:
                    prefix.append(data)
                    ambient.append(rms)
                    # Estimate the quiet end of recent 50 ms blocks. The prefix
                    # retains speech that starts during the 200 ms calibration.
                    if len(ambient)<4:
                        continue
                    threshold=max(160.,min(1600.,2.2*float(np.percentile(ambient,20))))
                    if len(ambient)==4 and min(ambient)>240 and max(ambient)>1.7*min(ambient):
                        threshold=max(240.,min(ambient)*1.15)
                    voiced=voiced+1 if rms>threshold else 0
                    if voiced>=2:
                        chunks.extend(prefix)
                        status('正在听…')
                else:
                    chunks.append(data)
                    quiet=quiet+1 if rms<threshold*.80 else 0
                    if quiet>=17 or len(chunks)>=250:
                        break
        if cancel.is_set() or not chunks:
            return []
        status('正在识别…')
        return self.decode(b''.join(chunks))


if __name__=='__main__':
    import sys
    folder=sys.argv[1] if len(sys.argv)>1 else 'samples'
    model=Speech()
    with (ROOT/'evidence'/f'{folder}.jsonl').open('w',encoding='utf8') as out:
        for p in sorted((ROOT/folder).glob('*.wav'),key=lambda p:int(p.stem)):
            print(json.dumps(model.wav(p),ensure_ascii=False),file=out,flush=True)

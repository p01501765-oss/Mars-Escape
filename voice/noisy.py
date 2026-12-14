"""Convert Windows OneCore WAV files to 16 kHz and mix controlled stationary noise."""
import sys,wave
import numpy as np
from speech import ROOT,RATE
voice=sys.argv[1]
snr=int(sys.argv[2]) if len(sys.argv)>2 else None
dest=ROOT/(voice+('' if not snr else str(snr)))
dest.mkdir(exist_ok=True)
rng=np.random.default_rng(332)
for f in sorted((ROOT/(voice+'-raw')).glob('*.wav')):
    with wave.open(str(f),'rb') as src:
        assert src.getnchannels()==1 and src.getsampwidth()==2
        data=np.frombuffer(src.readframes(src.getnframes()),'<i2').astype(float)
        rate=src.getframerate()
    pcm=np.interp(np.arange(0,len(data),rate/RATE),np.arange(len(data)),data)
    if snr:
        noise=rng.normal(size=len(pcm))
        pcm+=noise*np.sqrt(np.mean(pcm**2)/np.mean(noise**2))*10**(-snr/20)
    with wave.open(str(dest/f.name),'wb') as out:
        out.setparams((1,2,RATE,0,'NONE','NONE'))
        out.writeframes(np.clip(pcm,-32768,32767).astype('<i2').tobytes())

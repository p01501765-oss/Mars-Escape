"""Two-hand play gestures, independent of the single-hand course classifier."""
from collections import deque

ACTIONS = ('wiggle', 'dance', 'spin')


class Duet:
    def __init__(self):
        self.samples = deque()
        self.reset()

    def reset(self):
        self.samples.clear()
        self.locked = True
        self.empty_since = None
        self.prompt = 'Remove both hands'

    def feed(self, now, palms):
        """Mirrored palm centers, normalized x right, y up. One event per entry."""
        if self.locked:
            if palms:
                self.empty_since = None
            elif self.empty_since is None:
                self.empty_since = now
            elif now-self.empty_since >= .35:
                self.locked = False
                self.prompt = 'Show both hands'
            return
        a = self.samples
        if a and now-a[-1][0] > .24:
            a.clear()
            self.prompt = 'Show both hands'
        if len(palms) != 2:
            return
        (x,y),(u,v) = sorted(palms)
        a.append((now,x,y,u,v))
        while now-a[0][0] > 1.65:
            a.popleft()
        self.prompt = 'Clap  /  Sway together  /  Raise both'
        if len(a)<6 or now-a[0][0]<.22:
            return
        _,l,b,r,h = a[0]
        dx,du,dy,dv = x-l,u-r,y-b,v-h
        span = u-x
        if r-l<.25 or abs(b-h)>.22:
            return
        if (span<.17 and r-l-span>.21 and dx>.07 and du<-.07
                and abs(y-v)<.14 and max(abs(dy),abs(dv))<.18):
            action='wiggle'
        elif (min(dy,dv)>.235 and abs(dy-dv)<.13 and span>.20
              and max(abs(dx),abs(du))<.16):
            action='spin'
        elif (max(abs(dy),abs(dv))<.15 and abs(span-(r-l))<.12 and
              any(min(abs(i-l),abs(j-r))>.145 and (i-l)*(j-r)>0
                  and (i-x)*(j-u)>0 and min(abs(i-x),abs(j-u))>.14
                  and abs(k-b)<.15 and abs(m-h)<.15
                  for _,i,k,j,m in a)):
            action='dance'
        else:
            return
        self.reset()
        return action

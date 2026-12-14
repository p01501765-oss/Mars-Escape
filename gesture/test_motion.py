"""Replay independent scripted gestures through the live decision path."""
import unittest
import numpy as np
from motion import classify, recognize, LABELS


class GestureTest(unittest.TestCase):
    def test_early_turns(self):
        for direction,label in [(-1,'left'),(1,'right')]:
            samples=[]
            for t in np.arange(0,1.21,.05):
                x=.5+direction*.35*np.clip((t-.04)/.55,0,1)
                samples.append([t,x,.5,.96])
                decision=recognize(samples)
                if decision:
                    break
            self.assertEqual(decision[0],label)
            self.assertLess(t,1.)

    def test_actions(self):
        t=np.linspace(0,1,43)
        move=np.clip((t-.1)/.7,0,1)
        for action in LABELS:
            x,y,o=np.full_like(t,.45),np.full_like(t,.5),np.ones_like(t)
            if action=='come':
                o-=.9*np.sin(2*np.pi*t)**2
            if action=='away':
                x+=.16*np.sin(3*np.pi*t)
            if action in ('left','right'):
                x+=(.36 if action=='right' else -.36)*move
            if action in ('up','ascend'):
                y+=.32*move
            if action in ('sit','descend'):
                y-=.32*move
            if action in ('ascend','descend'):
                x-=.29*move
            if action=='pick':
                o-=.92*move
            if action=='place':
                o=.08+.92*move
            data=np.column_stack([t*1.65,x,y,o])
            with self.subTest(action=action):
                self.assertEqual(classify(data)[0],action)
                self.assertEqual(classify(data[::10])[0],'idle')
                data[:,0]=t*1.20
                for n in range(1,len(data)+1):
                    result=recognize(data[:n])
                    if result:
                        break
                self.assertEqual(result[0],action)


if __name__=='__main__':
    unittest.main()

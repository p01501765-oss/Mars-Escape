import unittest
from play_motion import Duet


class PlayTests(unittest.TestCase):
    def setUp(self):
        self.detector = Duet()
        self.now = 0.
        self.frames([[]]*10)

    def frames(self, frames):
        found = []
        for hands in frames:
            self.now += .05
            action = self.detector.feed(self.now,hands)
            if action:
                found.append(action)
        return found

    def test_clap_and_reset(self):
        clap = [[(.25+.022*i,.5),(.75-.022*i,.5)] for i in range(11)]
        self.assertEqual(self.frames(clap+clap),['wiggle'])
        self.frames([[]]*10)
        self.assertEqual(self.frames(clap),['wiggle'])

    def test_sway_requires_return(self):
        sway = [[(.25+.02*i,.5),(.65+.02*i,.5)] for i in range(11)]
        self.assertEqual(self.frames(sway),[])
        self.assertEqual(self.frames(sway[::-1]),['dance'])

    def test_raise(self):
        self.assertEqual(self.frames([[(.7,.3+.03*i),(.3,.3+.03*i)]
                                      for i in range(12)]),['spin'])

    def test_single_hand_and_dropouts(self):
        self.assertEqual(self.frames([[(.3,.3+.03*i)] for i in range(14)]),[])
        self.frames([[ (.25,.2),(.75,.2) ]]*10)
        self.frames([[]]*7)
        self.assertEqual(self.frames([[ (.25,.7),(.75,.7) ]]*15),[])

    def test_one_moves(self):
        self.assertEqual(self.frames([[ (.25,.25),(.75,.25+.03*i) ]
                                      for i in range(14)]),[])


if __name__=='__main__':
    unittest.main()

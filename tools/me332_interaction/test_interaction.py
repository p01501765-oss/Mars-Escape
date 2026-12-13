"""Synthetic landmarks and text tests. No camera or microphone required."""
import unittest
from types import SimpleNamespace
from intent import Motion, understand


def hand(x=.5, y=.5, bend=1.4):
    points = [SimpleNamespace(x=x, y=y) for _ in range(21)]
    points[5].x -= .05
    points[17].x += .05
    for index in [8, 12, 16, 20]:
        points[index].y -= bend*.10
    return points


class TestInteraction(unittest.TestCase):
    def test_natural_language(self):
        for text, expected in [
            ('把蓝色的小球捡起来，走过楼梯后把它放在地上', 'deliver_blue'),
            ('可以把绿球送到终点吗', 'deliver_green'),
            ('请帮我拿起红色的球', 'pick_red'),
            ('小狗过来一下', 'come'), ('离远一点', 'away'),
            ('请你去终点等我', 'goal'), ('先蹲下来', 'sit'),
            ('站起来吧', 'up'), ('停下', 'stop'),
            ('不要抓蓝色的小球', None), ('把红球和绿球送到终点', None),
            ('蓝色的球在哪里', None), ('向前一米', None),
            ('把球拿到另一边', None), ('把红色的包送到终点', None),
            ('过来然后退后', None)]:
            with self.subTest(text=text):
                self.assertEqual(understand(text), expected)

    def test_natural_motion(self):
        for key, trace, expected in [
            ('y', [.7, .4], 'up'), ('y', [.35, .68], 'sit'),
            ('x', [.3, .7, .3, .7], 'away'), ('bend', [1.6, .45, 1.6, .45], 'come'),
            ('x', [.5, .52, .49, .51], None), ('x', [.5, .5], None)]:
            detector = Motion()
            outputs = []
            now = 0.
            for a, b in zip(trace, trace[1:]):
                for i in range(10):
                    now += .048
                    value = a + (b-a)*i/9
                    action = detector.update(now, hand(**{key: value}))
                    if action:
                        outputs.append(action)
            self.assertEqual(outputs, [expected] if expected else [])

    def test_missing_hand_resets(self):
        detector = Motion()
        for i in range(10):
            self.assertIsNone(detector.update(.06*i, hand(y=.7)))
        detector.update(.66, [])
        self.assertIsNone(detector.update(.70, hand(y=.3)))


if __name__ == '__main__':
    unittest.main()

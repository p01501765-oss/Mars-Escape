"""Replay synthetic hand landmarks through the normal action dispatcher in an empty simulator."""
import sys
from unittest.mock import patch
import input_me332
from test_interaction import hand
from intent import Motion


def simulated_gestures(_):
    for key, path, expected in [
        ('x', [.3, .7, .3, .7], 'away'),
        ('bend', [1.6, .45, 1.6, .45], 'come'),
        ('y', [.35, .68], 'sit'),
        ('y', [.7, .4], 'up'),
    ]:
        motion = Motion()
        outputs = []
        now = 0.
        for a, b in zip(path, path[1:]):
            for i in range(10):
                now += .048
                result = motion.update(now, hand(**{key: a+(b-a)*i/9}))
                if result:
                    outputs.append(result)
        if outputs != [expected]:
            raise RuntimeError(f'{expected} gesture classified as {outputs}')
        print('Synthetic landmarks', key, path, flush=True)
        yield outputs[0]


if __name__ == '__main__':
    with patch.object(input_me332, 'gestures', simulated_gestures):
        sys.argv.append('--camera')
        input_me332.main()

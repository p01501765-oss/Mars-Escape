"""Shared, offline ME332 intent extraction. No ROS or camera needed for tests."""
from collections import deque
import re


def understand(text):
    s = re.sub(r'[\s，。！？、,.!?]+', '', text.lower())
    if re.fullmatch('(?:请|先|小狗|你)*不要[中动冻]', s) or re.search('停下|停住|停止|别动|不要动|取消|不动|急停|原地等', s):
        return 'stop'
    if re.search('不要|不许|别|不能|不想|不用|不必|不准|不去|不拿|不抓|不走|不动|先不|不需要|禁止|能不能不', s):
        return None
    colors = [name for key, name in [('红', 'red'), ('蓝', 'blue'), ('绿', 'green')] if key in s]
    if len(colors) > 1:
        return None
    pick = bool(re.search('拿|抓|捡|夹|拾|取|搬|运|带|送', s))
    traverse = bool(re.search('楼梯|台阶|阶梯|对面|另一边|那边|终点', s))
    release = bool(re.search('放|松开|送到|交给|送去', s))
    if '球' in s or colors:
        if not re.search('球|求', s):
            return None
        if pick and colors and traverse and release:
            return 'deliver_' + colors[0]
        if pick and colors and not traverse and not release:
            return 'pick_' + colors[0]
        return None
    if re.search('终点', s) and re.search('去|走|到|跑|前往|出发', s):
        return 'goal'
    groups = {'sit': '蹲|坐下|趴下|休息',
              'up': '站起|起立|起来|站好|站直',
              'come': '过来|靠近|来我|来这|到我|走近|往前走',
              'away': '走开|退后|离远|往后|后退|回去|退回'}
    matches = [a for a, pattern in groups.items() if re.search(pattern, s)]
    return matches[0] if len(matches) == 1 else None


class Motion:
    """Classify trajectories of the palm and fingers, not static finger counts."""
    def __init__(self):
        self.history = deque(maxlen=100)
        self.cooldown = 0.

    def update(self, now, hand):
        if not hand or now < self.cooldown:
            self.history.clear()
            return None
        palm = [hand[i] for i in (0, 5, 9, 13, 17)]
        x, y = (sum(getattr(p, attr) for p in palm)/5 for attr in ('x', 'y'))
        width = max(.02, abs(hand[5].x - hand[17].x))
        bend = sum(((hand[i].x-x)**2+(hand[i].y-y)**2)**.5 for i in (8, 12, 16, 20))/(4*width)
        h = self.history
        if h and now - h[-1][0] > .30:
            h.clear()
        h.append((now, x, y, bend))
        while h and now-h[0][0] > 1.55:
            h.popleft()
        if len(h) < 6 or now-h[0][0] < .32:
            return None
        _, xs, ys, bends = zip(*h)
        dx, dy = max(xs)-min(xs), max(ys)-min(ys)
        action = None
        if dy > .20 and dx < dy*.58 and abs(ys[-1]-ys[0]) > dy*.83:
            action = 'up' if ys[-1] < ys[0] else 'sit'
        elif dx > .21 and dy < .13 and self.reversals(xs, .12) >= 2:
            action = 'away'
        elif dx < .12 and dy < .12 and self.reversals(bends, .45) >= 2:
            action = 'come'
        if action:
            self.cooldown = now + 1.4
            h.clear()
        return action

    @staticmethod
    def reversals(values, threshold):
        peak, direction, count = values[0], 0, 0
        for v in values[1:]:
            delta = v - peak
            if abs(delta) >= threshold:
                sign = 1 if delta > 0 else -1
                count += int(direction and direction != sign)
                peak, direction = v, sign
            elif direction * delta > 0:
                peak = v
        return count

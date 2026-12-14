"""Two-step plan confirmation with state constraints. No direct process commands from speech."""
from dataclasses import dataclass
from time import monotonic
from language import interpret,describe,plan,NAMES
from robot import BASE,PICKS,DELIVERY,START


def validate(steps,allowed,standing=True,holding=False):
    if not steps:
        return '请先说明任务。'
    if not allowed:
        return '场景已结束或正在处理任务，请先重置。'
    for i,action in enumerate(steps):
        if action not in allowed:
            if action=='descend':
                return '下楼要从平台出发，请先上楼。'
            if action=='place':
                return '还没有到放球位置，请先拿球，或从平台下楼。'
            if action in PICKS+DELIVERY+('goal',):
                return '该任务要从初始站立位置开始，请先重置场景。'
            return '当前不能执行“'+NAMES.get(action,action)+'”。'
        if action in BASE:
            if action not in ('sit','up') and not standing:
                return '请先站起来再移动，可以说“先站起来，然后向前走”。'
            standing=action!='sit'
            allowed=BASE
        elif action in PICKS:
            allowed=('place','ascend')
        elif action=='ascend':
            allowed=('descend',)
        elif action=='descend':
            allowed=('place',) if any(x in PICKS for x in steps[:i]) or holding else ()
        else:
            allowed=()
    return ''


@dataclass
class Reply:
    message:str
    steps:tuple=()
    stop:bool=False


class Dialogue:
    def __init__(self):
        self.pending=()
        self.last=()
        self.deadline=0.
        self.standing=True
        self.holding=False

    def clear(self):
        self.pending=()
        self.deadline=0.

    def completed(self,steps):
        for action in steps:
            if action in ('sit','up'):
                self.standing=action=='up'
            if action in PICKS or action=='place':
                self.holding=action!='place'
        self.last=tuple(steps)

    def hear(self,words,allowed=START,busy=False,now=None):
        t=monotonic() if now is None else now
        if t>self.deadline:
            self.clear()
        text=words if isinstance(words,str) else (words[0] if words else '')
        result=interpret(words)
        if result.kind=='stop':
            self.clear()
            return Reply('正在中止本次仿真。' if busy else '已取消待执行任务。',stop=busy)
        if result.kind=='status':
            return Reply('正在执行。' if busy else ('当前可用动作：'+ '、'.join(NAMES[a] for a in allowed) if allowed else '本轮结束，请重置。'))
        if busy:
            return Reply('正在执行，暂不接收新任务。可说“停下”。')
        if result.kind=='help':
            return Reply('可以说“先蹲下再站起来”，或者“把蓝色小球送到终点”。说“执行”确认。')
        if text in ('再来一次','再做一遍','重复一次','再来一遍') and self.last:
            result=plan(*self.last)
        if result.kind=='confirm':
            if not self.pending:
                return Reply('没有有效的待确认任务，请重新说出指令。')
            if any('?' in a for a in self.pending):
                return Reply('还需要指定红色、绿色或蓝色。')
            steps=self.pending
            self.clear()
            issue=validate(steps,allowed,self.standing,self.holding)
            if issue:
                return Reply(issue)
            return Reply('开始执行：'+describe(steps),steps)
        if result.kind=='color':
            if not self.pending or not self.pending[0].startswith(('pick_','deliver_')):
                self.clear()
                return Reply('收到颜色，请说明要抓球还是送到终点。')
            result=plan(self.pending[0].split('_')[0]+'_'+result.steps[0],*self.pending[1:])
        self.clear()
        if result.kind=='ask':
            self.pending=result.steps
            self.deadline=t+45
            return Reply(result.info)
        if result.kind!='plan':
            return Reply(result.info)
        issue=validate(result.steps,allowed,self.standing,self.holding)
        if issue:
            return Reply(issue)
        self.pending=result.steps
        self.deadline=t+45
        return Reply('请确认：'+describe(self.pending)+'。说“执行”或点击确认。')

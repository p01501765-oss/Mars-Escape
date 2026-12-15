"""Two-step plan confirmation with state constraints. No direct process commands from speech."""
from dataclasses import dataclass
from time import monotonic
from language import interpret,describe,plan,NAMES,COLORS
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
            if action=='finish_delivery':
                return '请先指定颜色，例如“把蓝球送到终点”。'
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
        self.held_color=''
        self.at_pickup=False

    def clear(self):
        self.pending=()
        self.deadline=0.

    def completed(self,steps):
        for action in steps:
            if action in ('sit','up'):
                self.standing=action=='up'
            if action in PICKS:
                self.holding=True
                self.held_color=action.split('_')[1]
                self.at_pickup=True
            elif action in ('place','finish_delivery') or action in DELIVERY:
                self.holding=False
                self.held_color=''
                self.at_pickup=False
            elif action in ('ascend','descend'):
                self.at_pickup=False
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
        if self.holding and (result.steps==('place',) or result.steps[0] in DELIVERY):
            delivery=result.steps[0] in DELIVERY
            color=result.steps[0].split('_')[1] if delivery else result.ball
            if color and color!=self.held_color:
                ball=next(cn for cn,en in COLORS.items() if en==self.held_color)+'球'
                return Reply('现在拿的是'+ball+'，请核对颜色。')
            if delivery:
                result=plan('finish_delivery')
                if 'finish_delivery' not in allowed:
                    return Reply('请先带球走完楼梯，再说“送到终点”。')
            if result.original and not self.at_pickup:
                return Reply('已经离开取球点，不能放回原处。可以下楼后说“就地放下球”。')
        issue=validate(result.steps,allowed,self.standing,self.holding)
        if issue:
            return Reply(issue)
        self.pending=result.steps
        self.deadline=t+45
        if self.pending==('place',) and self.held_color:
            ball=next(cn for cn,en in COLORS.items() if en==self.held_color)+'球'
            target='放回取球点' if self.at_pickup else '放在当前地面'
            return Reply('请确认：把'+ball+target+'。说“执行”或点击确认。')
        return Reply('请确认：'+describe(self.pending)+'。说“执行”或点击确认。')

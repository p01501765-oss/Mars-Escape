"""Natural Chinese -> typed plan, with explicit refusal, clarification and confirmation."""
from dataclasses import dataclass
import re
from train import predict
from robot import BASE,PICKS,START,DELIVERY

COLORS={'红':'red','绿':'green','蓝':'blue'}
# The desk and the parser share the same short, natural phrases.
SHORT={'come':'向前走','away':'往后退','left':'向左转','right':'向右转',
       'sit':'蹲下','up':'站起来','ascend':'上楼梯','descend':'下楼梯',
       'place':'放下球','goal':'去终点'}
for color,code in COLORS.items():
    SHORT['pick_'+code]='抓'+color+'球'
    SHORT['deliver_'+code]='把'+color+'球送到终点'
SHORT['finish_delivery']='送到终点'
DIRECT={phrase:action for action,phrase in SHORT.items()}
DIRECT.update({'前进':'come','后退':'away','左转':'left','右转':'right',
               '坐下':'sit','起立':'up','上楼':'ascend','下楼':'descend','放球':'place'})

def direct_action(text):
    phrase=re.sub(r'^(?:小狗)?(?:请|帮我)?','',clean(text))
    phrase=re.sub(r'([红蓝绿])(?:色的?|的)?小?球',r'\1球',phrase)
    return DIRECT.get(phrase)

NAMES=dict(come='向前走约30厘米',away='后退约30厘米',left='左转90度',right='右转90度',
           sit='蹲下',up='站起来',ascend='上楼梯',descend='下楼梯',place='就地放下球',goal='走到终点')
NAMES['finish_delivery']='把手里的球送到终点并放下'
for cn,en in COLORS.items():
    NAMES['pick_'+en]='抓取'+cn+'球'
    NAMES['deliver_'+en]='取'+cn+'球，翻越楼梯，运到终点并放下'

def describe(plan):
    return ' → '.join(NAMES.get(x,x) for x in plan)

@dataclass(frozen=True)
class Result:
    kind:str
    steps:tuple=()
    info:str=''
    ball:str=''
    original:bool=False
    def code(self):
        return ' '.join(self.steps) if self.kind=='plan' else self.kind

def plan(*steps):
    return Result('plan',tuple(steps),describe(steps))

def reject(message='没听清具体动作，请换一种说法。'):
    return Result('reject',(),message)

def clean(text):
    return re.sub(r'[\s，。！？、,.!?；;：:“”「」]+','',text.lower())

def match(pattern,s):
    return re.search(pattern,s) is not None

def color_of(s):
    return [en for cn,en in COLORS.items() if cn in s]

def normalize(s):
    for a,b in [('不要中','不要动'),('不要冻','不要动'),('红求','红球'),('蓝求','蓝球'),
                ('绿求','绿球'),('的求','的球'),('小求','小球'),('色求','色球'),
                ('去重点','去终点'),('到重点','到终点'),('往左干转','往左边转'),
                ('在往后','再往后'),('在往前','再往前'),('在放下','再放下')]:
        s=s.replace(a,b)
    s=re.sub(r'(?<=个)求','球',s)
    s=re.sub(r'带我(?=上楼|下楼|上台阶|下台阶)','',s)
    s=re.sub(r'(?<=然后)在','再',s)
    s=re.sub(r'(?<=再)后腿','后退',s)
    s=s.replace('一小不好吗','一小步好吗')
    s=re.sub(r'(?<=来)在做下','再坐下',s)
    s=re.sub(r'(?<=来)在(?=坐下|蹲下|起立|站起|往后|往前|右转|左转)','再',s)
    return s

NEG=r'别|不许|不能不|不要|不必|不想|不用|不准|不需要|先不|不可以|禁止|不去|不拿|不抓|不走|不退|不站|不蹲|不转|不放|不捡|不动|不执行|无需|莫要|没让|暂不|不再|不往'
STOP=r'紧急停止|急停|停下|停住|停一停|暂停|停止|别动|不要动|别走了|停一下|原地等|取消|算了|停一会|^小狗停$|^停$|^停吧$|^等一下$'
PICK=r'拿|抓|捡|夹|拾|取|叼|衔|搬|运|带|送|拣|捧'
PLACE=r'放下|放到|放在|松开|松爪|放开|放回|放好|放这|放地|放掉|释放'
# Match the whole request. A colour is a property of the ball, not another action.
BALL=r'(?:手里(?:拿着)?的|手上拿的|爪子里的|抓到的|抓着的|这|那)?(?:一?[个颗只])?(?:[红绿蓝](?:色的?|的)?)?小?球'
PREFIX=r'(?:(?:请|麻烦)你?|小狗|狗狗|机器狗|帮我|给我|现在|先|能不能|可以|慢慢地?|轻轻地?)*'
SUFFIX=r'(?:一下|吧|好吗|可以吗|好不好|啊|呀)*'
HERE=r'(?:原地|原处|原来(?:的)?位置|刚才的位置|地上|地面上?|这里|这儿|旁边的地上)'
DROP=rf'(?:放下|放下来|放开|放掉|松开|放回(?:到{HERE}|{HERE})?|放(?:到|在)?{HERE}|放好|释放)'
GRAB=r'(?:抓取|抓住|抓起|抓起来|拿起|拿起来|拿到|捡起|捡起来|拾起|夹起|夹住|取出|拿|抓|取|捡|夹|叼起)'

def ball_request(s,colors):
    noun=rf'(?:把|将)?{BALL}'
    if re.fullmatch(rf'{PREFIX}{noun}放(?:到|在)终点{SUFFIX}',s):
        return plan('deliver_'+colors[0] if colors else 'finish_delivery')
    release=rf'(?:{noun}(?:轻轻地?|慢慢地?|就地)?{DROP}|{DROP}(?:一下)?(?:{BALL})?|放{BALL}(?:(?:到|在)?{HERE})?)'
    if re.fullmatch(rf'{PREFIX}(?:就地|原地)?{release}{SUFFIX}',s):
        return Result('plan',('place',),NAMES['place'],colors[0] if colors else '',
                      match('原地|原处|原来|刚才的位置|放回',s))
    if re.fullmatch(rf'{PREFIX}(?:{noun}{GRAB}|{GRAB}(?:一下)?{BALL}(?:起来)?){SUFFIX}',s):
        if not colors:
            return Result('ask',('pick_?',),'想抓哪种颜色的球？')
        return plan('pick_'+colors[0])
CROSS=r'翻过|穿过|跨过|越过|走过|翻越|上下楼|另一边|对面|那头|另一头|下楼|下台阶'
SPLIT=r'然后再|然后|接着|紧接着|随后|之后再|之后|再|并且|最后|接下来|接下去|完了以后|接下来'
PATTERNS={
'come':r'过来|来我|到我|到这|走近|靠近|靠我|往前|前进|向前|朝前|往我|来这|跟上|靠过来|来这里|来身边',
'away':r'退|往后|向后|朝后|走开|走远|离远|离我|往回|往后撤',
'left':r'左.{0,3}(转|拐|扭)|转.{0,3}左|面向左|朝左边',
'right':r'右.{0,3}(转|拐|扭)|转.{0,3}右|面向右|朝右边',
'up':r'站起|起身|起立|站好|站直|站稳|直起身|起来',
'sit':r'蹲|坐下|趴|坐好|坐着|休息|低下身',
'ascend':r'上楼|上台阶|爬楼|爬上|上去|上到平台|去楼上|到楼上|登上|往上爬|向上爬',
'descend':r'下楼|下台阶|下去|楼下|平台上?下来|台阶上下来|从楼梯.*下来|往下走|楼上下来|^下来',
'place':PLACE,
'goal':r'(去|到|前往|抵达|前进|跑向|走向)终点'
}

def simple(s,version):
    s=re.sub(r'^(小狗狗?|狗狗|小伙伴|机器狗|小白|小黑|请你?|麻烦你?|我想让你|帮我|能不能|能否|可以|一下子|现在|先|快点|快|给我|你)+','',s)
    s=re.sub(r'(好不好|可以吗|好吗|行吗|一下子|一下|吧|呢|啦|啊|呀|了|呗|嘛)+$','',s)
    if not s:
        return None
    if s in ('上来','上楼去','走上来','爬上来'):
        return 'ascend'
    if s in ('下来','下楼去','走下来'):
        return 'descend'
    if match(r'往后转|向后转|掉头|转一圈|后空翻|转身回去|向左走|向右走|平移',s):
        return None
    hits=[k for k,p in PATTERNS.items() if match(p,s)]
    if len(hits)>1:
        return None
    if version=='rules':
        return hits[0] if hits else None
    label,conf=predict(s,version)
    if hits:
        if label=='reject' and conf>.85:
            return None
        return hits[0]
    # Similarity alone cannot justify a directional turn, a mission or a release.
    if label in BASE and conf>.87 and match(r'走|来|身|靠|坐|起|立|休息|低|远|近|趴|退|蹲|转|拐|站|撤',s):
        if label in ('left','right') and not match('左|右',s):
            return None
        return label
    return None

def parse(text,version='policy'):
    action=direct_action(text)
    if action:
        return plan(action)
    s=normalize(clean(text))
    if not s or len(s)>110:
        return reject()
    if match(r'了[吗嘛么]$|过[吗嘛么]$|了没有|有没|做完没|走完没|你刚|能说说|你是不是|还记得|我没说|没叫你|我说过|我说的是|我想问|知道吗|会不会',s):
        return reject('这是询问或转述，请直接说希望执行的动作。')
    if match(r'不要停|别停|不用停|不要取消|别取消',s):
        return reject('未执行否定指令。')
    if match(STOP,s) or s in ('等等','停','小狗停','停一停吧','别走','停下来吧','马上停','停了吧','紧急停车','原地待命'):
        return Result('stop',(),'已取消。')
    if s in ('现在执行','执行任务','开始执行任务','就按你说的做','照这个做','就这么办','按计划执行','没错就这样','开始行动','请执行','执行一下','确定执行','没问题执行吧'):
        return Result('confirm')
    s=s.replace('放回刚才的位置','放回原处').replace('刚才抓到的球','抓到的球')
    if match(r'正在|没有|并未|没叫|不是让|并非|刚才|好像|可能|本来|假设|打算|上次|如果|看见|他在|她在|让[我他她]|看到|看着|同学|告诉|比赛|请问|拍张|这句话|据说|应该|我想去|我在|我自己|我准备|记得|你能说|学会|以为|解释|例子|意思|想象|谁在|计划|要是|曾经|我曾|你曾|刚刚|布阵|复诊|你得先学|演讲|念一遍|说一遍|会说|已经|让小狗|比如|他说|讲一讲|他想|打个比方|大家都|打算',s):
        return reject('听起来是描述、转述或提问，未下发动作。')
    if re.fullmatch(r'(好的?|可以|没错|对的?|确认|确定|是的?|执行|开始|出发|就这样|是这个|没问题|继续|走吧|按这个|就这么做|没错的)(执行|开始|行动|继续|出发|确认|吧|啊|了|就行|走吧)*',s):
        return Result('confirm')
    if s in ('帮助','你会什么','你能做什么','可以做什么','有什么功能','怎么用'):
        return Result('help')
    if s in ('状态','你在干什么','现在什么状态','你在哪里','现在在哪','做完了吗'):
        return Result('status')
    if match(r'哪里|在哪|为什么|谁|什么颜色|还是|或者|如果|假如|万一|是不是|怎么|听说|他说|她说|有没有|能否告诉|是否|可不可以不|我想知道|会不会|你会|喜欢|示范一下怎么|刚才|昨天|明天|已经|刚刚',s):
        return reject('这句话可能是提问或有多个选择，请指定一个任务。')
    correction=re.search(r'不是(.+?)(?:而是|是)(.+)',s)
    if correction:
        s=correction[2]
    if match(r'不对|说错了|改成|换成',s):
        parts=re.split('不对|说错了|改成|换成',s)
        if color_of(parts[-1]) and not match(PICK,parts[-1]) and match(PICK,parts[0]):
            s=re.sub('[红绿蓝]',lambda _:next(c for c in COLORS if c in parts[-1]),parts[0])
        else:
            s=parts[-1]
    if match(NEG,s) or '不' in re.sub('能不能|可不可以|好不好|行不行','',s):
        return reject('检测到否定，未执行。')
    if match(r'米|公里|步半|[两二三四五六七八九十0-9]步|[两二三四五六七八九十0-9]次|一圈|半圈|连续|一直|跳|跑快|加速|慢一点|倒立|握手|拍照|别的|橙色|黄色|白色|黑色|紫色',s):
        return reject('仅支持约30厘米短步和90度转向，或本场景任务。')
    if '度' in s and not match(r'(?<![零一二三四五六七八九十百\d])(九十|90)度',s):
        return reject('当前只支持90度转向。')
    if match(r'[0-9两二三四五六七八九十百半]',re.sub('九十度|90度','',s)):
        return reject('动作的数量、距离或角度不明确，请重新描述。')
    colors=color_of(s)
    if len(colors)>1 or match(r'都拿|都要|都抓|全拿|两个球|两种|两颗|红酒|球和|球跟|球与|球还有',s):
        return reject('一次只能选一种颜色。')
    request=ball_request(s,colors)
    if request:
        return request
    if match(r'桌上|桌子|椅子|架子|箱子|手上|水里|窗台|屋顶',s) and match(PLACE,s):
        return reject('目前只能在平地放球。')
    if re.fullmatch(r'(就|要|那就|选|用|换成|改成|是|我要|拿|帮我选)*(红|蓝|绿)(色)?(的)?(那个|那颗|那一个|那只|小球|球)?(吧|啊|的)?',s) and not match(PICK,s):
        return Result('color',tuple(colors))
    if '球' in s and match(PICK,s):
        if match(r'球衣|球场|球鞋|球拍|打篮球|踢足球|橙球|黄球|紫球|白球|黑球|篮球赛|排球|足球',s):
            return reject('只支持场景里的红、绿、蓝三种小球。')
        if match(r'左转|右转|蹲下|站起来|过来再|后退|先上楼|先下楼',s):
            return reject('请将平地动作与取球任务分开说。')
        if '终点' in s:
            steps=('deliver_?',)
        elif match(CROSS,s):
            steps=('pick_?','ascend','descend')
            if match(PLACE,s):
                steps+=('place',)
        elif match(r'台阶|楼梯|上楼|楼上|平台',s):
            if match(PLACE,s):
                return reject('楼梯平台不能放球，请先下楼。')
            steps=('pick_?','ascend')
        elif match(PLACE,s):
            steps=('pick_?','place')
        elif match('送|运|交给|带回来',s):
            return reject('请说明是送到终点，还是只拿起球。')
        else:
            steps=('pick_?',)
        if not colors:
            return Result('ask',steps,'要哪种颜色的球？可以说红色、绿色或蓝色。')
        return plan(*(x.replace('?',colors[0]) for x in steps))
    if colors or ('球' in s and not match(PLACE,s)):
        return reject('请说明对球做什么。')
    if match(PICK,s):
        if match('捡|拣|取|夹|抓|叼|拿',s) and match('求|仇|球|桥|乔',s):
            return Result('ask',('pick_?',),'请再说一次球的颜色。')
        return reject('没有听清物品，请说清颜色和任务。')
    if match(r'终点',s) and match('送|带|运|放',s):
        return reject('请说明要送哪种颜色的球。')
    s=re.sub(r'(过来|站起来|坐下来|蹲下|起立|坐下|后退|左转|右转)(?=蹲下|坐下|站起来|起立|左转|右转|往前走|往后退)',r'\1然后',s)
    s=re.sub(r'^(?:麻烦你?|请你?|小狗|狗狗|机器狗|能不能|可以|先|再|接下来|然后|接着)+','',s)
    parts=[p for p in re.split(SPLIT,s) if p]
    if not 1<=len(parts)<=5:
        return reject('请一次说一到五个动作。')
    steps=[]
    for sub in parts:
        if match(r'翻过楼梯|走过楼梯|跨过台阶|越过台阶|翻越楼梯',sub):
            steps.extend(['ascend','descend'])
            continue
        action=simple(sub,version)
        if not action:
            return reject()
        steps.append(action)
    return plan(*steps)

def interpret(texts,version='policy'):
    if isinstance(texts,str):
        return parse(texts,version)
    if not texts:
        return reject('没有听清，请靠近麦克风再说一次。')
    # A displayed short phrase takes precedence over guesses from the classifier.
    # Conflicting commands, negatives and stops still require clarification.
    direct=direct_action(texts[0])
    if direct and direct!='place':
        if any(match(NEG,normalize(clean(t))) for t in texts[1:]):
            return reject('可能包含否定，请再说一次。')
        for alternative in texts[1:]:
            other=parse(alternative,'rules')
            if other.kind in ('stop','confirm') or (other.kind=='plan' and other.steps!=(direct,)):
                return reject('听到了不同的指令，请只说一个动作。')
        return plan(direct)
    results=[parse(s,version) for s in texts]
    top=results[0]
    if top.kind=='stop':
        return top
    if re.fullmatch(r'(请|先|小狗)?不要[总重种冻中动]',clean(texts[0])):
        return Result('stop',(),'已取消。')
    if any(match(NEG,normalize(clean(t))) for t in texts):
        return reject('可能包含否定，未执行。')
    if top.kind=='confirm' and any(r.kind in ('plan','stop') for r in results[1:]):
        return reject('确认语音存在歧义，请重新说出指令。')
    if top.kind=='reject' and top.info.startswith('没听清'):
        candidates={r.steps for r in results[1:] if r.kind=='plan'}
        if len(candidates)==1:
            steps=next(iter(candidates))
            if ('吞下' in texts[0] and steps[0]=='sit') or (
                    len(steps)==1 and steps[0] in BASE+('ascend','descend') and
                    match('楼上|楼下|转|拐|近|远|身|退|来|坐|站|蹲',texts[0])):
                return plan(*steps)
            if len(steps)==2 and sum(r.steps==steps for r in results)>=2 and match('拐|转',texts[0]):
                return plan(*steps)
    if top.kind=='reject' and match('小秋|小邱|小仇|小乔|色的招|色的九|色的酒',texts[0]) and match(PICK,texts[0]) and not match('还是|或者|都|不|已经|没有|想买',texts[0]):
        for r in results[1:]:
            if r.kind=='plan' and len(r.steps)==1 and r.steps[0] in PICKS and color_of(texts[0])==[r.steps[0][5:]]:
                return r
    if top.kind=='plan':
        if top.steps==('place',):
            balls={r.ball for r in results if r.ball}
            if len(balls)>1:
                return reject('没有听清球的颜色，请再说一次。')
            top=Result('plan',top.steps,top.info,next(iter(balls),''),any(r.original for r in results))
        alternatives={r.steps for r in results[:3] if r.kind=='plan'}
        if len(alternatives)>1:
            return reject('语音可能对应多个动作，请再说一次。')
    return top

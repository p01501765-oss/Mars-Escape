"""ME332 Chinese voice desk. Microphone is opt-in. All UI mutation stays on the Tk thread."""
import argparse
import os
import queue
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, scrolledtext
from speech import Speech,ROOT
from dialogue import Dialogue
from language import NAMES,SHORT,describe
from robot import Robot,START,BASE,PICKS,DELIVERY

BG='#eff3f6'; WHITE='#ffffff'; INK='#122e40'; DIM='#4c6578'; SEA='#00766c'; RED='#b5333c'
FONT='Microsoft YaHei UI'
PHASES={0:'准备站立',1:'前往楼梯',2:'调整朝向',3:'接近小球',4:'机械臂取球',7:'对准台阶',5:'携球越阶',6:'进入出口',15:'准备放球',16:'放下小球',17:'收臂并检查落点'}

def thread(fn):
    threading.Thread(target=fn,daemon=True).start()

class Desk:
    def __init__(self,root,live=False,headless=False):
        self.root=root
        self.root.title('ME332  |  火星探索 · 普通话交互')
        self.root.geometry('980x770')
        self.root.minsize(880,710)
        self.root.configure(bg=BG)
        self.q=queue.Queue()
        self.live=live
        self.headless=headless
        self.decoder=None
        self.recording=False
        self.speaking=False
        self.busy=False
        self.resetting=False
        self.closing=False
        self.cancel=threading.Event()
        self.cont=tk.BooleanVar(value=False)
        self.tts=tk.BooleanVar(value=False)
        self.mode=tk.StringVar(value='Gazebo 仿真' if live else '仅预览')
        self.devices={'系统默认麦克风':None}
        self.device=tk.StringVar(value='系统默认麦克风')
        self.status=tk.StringVar(value='正在加载离线语音模型…')
        self.message=tk.StringVar(value='点击“开始说话”，自然说出任务。待确认后，说“执行”或点击确认。')
        self.plan=tk.StringVar(value='等待指令')
        self.detail=tk.StringVar(value='')
        self.mic_state=tk.StringVar(value='麦克风待机 · 点击「开始说话」或按 F2')
        self.text=tk.StringVar()
        self.state=tk.StringVar()
        self.generation=0
        self.new()
        self.build()
        self.root.bind('<Escape>',lambda e:self.abort())
        self.root.bind('<F2>',lambda e:self.listen())
        self.root.protocol('WM_DELETE_WINDOW',lambda:self.reset(True))
        self.root.after(60,self.poll)
        thread(self.load)
        self.update_state()

    def new(self):
        self.d=Dialogue()
        self.r=Robot(self.log,gui=not self.headless)
        self.preview=START

    def load(self):
        try:
            self.decoder=Speech()
            self.event('status','离线模型就绪')
        except Exception as exc:
            self.event('status','模型未加载，请检查 models 目录')
            self.log(str(exc))
        try:
            import sounddevice as sd
            devices={f'{i}  {d["name"]}':i for i,d in enumerate(sd.query_devices()) if d['max_input_channels']>0}
            self.event('devices',devices)
        except Exception as exc:
            self.log(str(exc))

    def build(self):
        def box(parent,bg=WHITE,**kw):
            return tk.Frame(parent,bg=bg,**kw)
        def label(parent,s,size=11,fg=INK,bold=False,**kw):
            key={'textvariable':s} if isinstance(s,tk.Variable) else {'text':s}
            return tk.Label(parent,**key,bg=parent['bg'],fg=fg,font=(FONT,size,'bold' if bold else 'normal'),anchor='w',justify='left',**kw)
        def button(parent,title,fn,bg=SEA,fg=WHITE):
            return tk.Button(parent,text=title,command=fn,font=(FONT,11,'bold'),bg=bg,fg=fg,bd=0,
                             padx=13,pady=8,cursor='hand2',activebackground='#d0ebe7',activeforeground=INK)
        top=box(self.root,INK,padx=24,pady=14); top.pack(fill='x')
        label(top,'ME332    /    机器狗语音控制台',17,WHITE,True).pack(side='left')
        self.toggle=ttk.Combobox(top,textvariable=self.mode,values=['仅预览','Gazebo 仿真'],state='readonly',width=15,font=(FONT,11))
        self.toggle.pack(side='right',pady=5)
        self.toggle.bind('<<ComboboxSelected>>',self.switch)
        label(top,self.status,10,'#a9e8d8').pack(side='right',padx=18)
        main=box(self.root,BG,padx=20,pady=14); main.pack(fill='both',expand=True)
        row=box(main,padx=16,pady=12); row.pack(fill='x')
        self.mic=button(row,'开始说话   F2',self.listen); self.mic.pack(side='left')
        self.inputs=ttk.Combobox(row,textvariable=self.device,values=list(self.devices),state='readonly',width=24,font=(FONT,10))
        self.inputs.pack(side='left',padx=12)
        for title,var in [('连续听写',self.cont),('语音反馈',self.tts)]:
            tk.Checkbutton(row,text=title,variable=var,bg=WHITE,fg=INK,font=(FONT,10),command=self.options).pack(side='left')
        button(row,'导入 WAV',self.wav,BG,INK).pack(side='right')
        meter=box(main,padx=16,pady=4); meter.pack(fill='x')
        self.level=ttk.Progressbar(meter,length=180,maximum=100)
        self.level.pack(side='left',padx=(0,12))
        label(meter,self.mic_state,10,SEA).pack(side='left')
        line=box(main,padx=16,pady=8); line.pack(fill='x')
        self.entry=ttk.Entry(line,textvariable=self.text,font=(FONT,13))
        self.entry.pack(side='left',expand=True,fill='x',ipady=5)
        self.entry.bind('<Return>',lambda e:self.submit())
        button(line,'分析文本',self.submit,INK).pack(side='right',padx=(8,0))
        label(main,self.detail,10,DIM).pack(fill='x',pady=5)
        mid=box(main,padx=18,pady=12); mid.pack(fill='x')
        label(mid,self.plan,15,SEA,True,wraplength=790).pack(fill='x')
        label(mid,self.message,11,INK,wraplength=790).pack(fill='x',pady=6)
        label(mid,self.state,10,DIM,wraplength=790).pack(fill='x')
        ctrl=box(mid); ctrl.pack(fill='x',pady=(10,0))
        self.go=button(ctrl,'确认执行',lambda:self.process('执行')); self.go.pack(side='left')
        button(ctrl,'取消 / 停止   Esc',self.abort,RED).pack(side='left',padx=10)
        button(ctrl,'重置场景',self.reset,BG,INK).pack(side='right')
        button(ctrl,'运行日志',self.logs,BG,INK).pack(side='right',padx=8)
        body=box(main,BG); body.pack(fill='both',expand=True,pady=(12,0))
        examples=box(body,padx=14,pady=10); examples.pack(side='right',fill='y',padx=(12,0))
        label(examples,'常用说法',11,INK,True).pack(fill='x')
        label(examples,'说完等复述，再说“执行”',10,DIM).pack(fill='x',pady=3)
        self.phrases=box(examples)
        self.phrases.pack(fill='x')
        self.shown=None
        history=box(body,padx=14,pady=10); history.pack(side='left',fill='both',expand=True)
        label(history,'本轮对话',11,INK,True).pack(fill='x')
        self.transcript=scrolledtext.ScrolledText(history,wrap='word',state='disabled',font=(FONT,10),bd=0,height=7,width=30,fg=INK,spacing3=4)
        self.transcript.pack(fill='both',expand=True,pady=(5,0))
        self.transcript.tag_configure('系统',foreground=SEA)
        self.history=[]
        self.say('仅预览模式不会启动仿真。终点运送使用独立场景。' if not self.live else '仿真模式已开启，确认首条命令后启动场景。')

    def options(self):
        if self.cont.get():
            self.tts.set(False)
            if not self.recording:
                self.listen()
        elif self.recording:
            self.cancel.set()

    def switch(self,_):
        if self.busy or self.r.proc or self.resetting or self.recording or self.cont.get():
            self.mode.set('Gazebo 仿真' if self.live else '仅预览')
            self.say('切换前请关闭听写，并重置已启动的场景。')
            return
        self.live=self.mode.get()=='Gazebo 仿真'
        self.new()
        self.plan.set('等待指令')
        self.say('已切换到'+self.mode.get()+'，请重新说出任务。')
        self.update_state()

    def event(self,k,v):
        self.q.put((k,v))

    def log(self,line):
        self.event('log',line)

    def poll(self):
        for _ in range(100):
            try: key,v=self.q.get_nowait()
            except queue.Empty: break
            if key in ('heard','audio_error'):
                self.level.configure(value=0)
                self.mic_state.set('麦克风待机 · 点击「开始说话」或按 F2' if key=='heard' else '录音失败 · 请检查输入设备')
                self.inputs.configure(state='readonly')
            if key=='level':
                self.level.configure(value=v)
            elif key=='mic_status':
                self.mic_state.set(v)
                self.status.set(v)
            elif key=='status':
                self.status.set(v)
            elif key=='devices':
                self.devices.update(v)
                self.inputs.configure(values=list(self.devices))
            elif key=='log':
                self.history.append(v)
                if v.startswith('PHASE '):
                    self.detail.set('仿真 · '+PHASES.get(int(v.split()[1]),'前往终点'))
                elif 'NAV PASS' in v:
                    self.detail.set('导航已到位')
                elif 'PHYSICAL PICK PASS' in v:
                    self.detail.set('小球已抬起')
                elif 'STAIR PASS' in v:
                    self.detail.set('已通过楼梯')
            elif key=='progress':
                self.detail.set({'loading':'正在启动 ROS 2 和 Gazebo，首次启动需要等待','delivery':'正在加载终点运送场景'}.get(v,NAMES.get(v,v)))
                self.write('系统',self.detail.get())
            elif key=='heard':
                self.recording=False
                self.mic.configure(text='开始说话   F2')
                self.status.set('离线模型就绪')
                if v and not self.cancel.is_set():
                    self.text.set(v[0])
                    self.process(v)
                elif not self.cancel.is_set() and not self.cont.get():
                    self.say('没有听清，请检查麦克风或换种说法。')
            elif key=='audio_error':
                self.cont.set(False)
                self.recording=False
                self.mic.configure(text='开始说话   F2')
                self.status.set('录音失败')
                self.say(v)
            elif key=='spoken':
                self.speaking=False
            elif key=='finish':
                gen,steps,error=v
                if gen==self.generation:
                    self.busy=False
                    if error:
                        self.say('未完成。'+error)
                        self.plan.set('任务中止')
                        if self.r.proc is not None and self.r.proc.poll() is not None:
                            self.r.stopped=True
                    else:
                        self.d.completed(steps)
                        self.plan.set('任务完成')
                        self.say('已完成：'+describe(steps))
                    self.update_state()
            elif key=='closed':
                if self.closing:
                    self.root.destroy()
                    return
                self.resetting=False
                self.busy=False
                self.new()
                self.plan.set('等待指令')
                self.detail.set('场景已重置')
                self.say('已清空任务，可以开始新一轮。')
                self.update_state()
        if self.cont.get() and not self.recording and not self.resetting and not self.speaking and self.decoder:
            self.listen()
        if self.d.pending and time.monotonic()>self.d.deadline:
            self.d.clear()
            self.plan.set('确认超时，请重新下达指令')
            self.update_state()
        self.root.after(80,self.poll)

    def listen(self,path=None):
        if self.recording:
            self.cont.set(False)
            self.finish_audio.set()
            return
        if self.resetting or self.speaking or not self.decoder:
            return
        self.recording=True
        self.finish_audio=threading.Event()
        self.cancel=threading.Event()
        cancel=self.cancel
        device=self.devices.get(self.device.get())
        self.inputs.configure(state='disabled')
        self.mic_state.set('正在读取音频' if path else '正在打开麦克风…')
        self.mic.configure(text='结束并识别 F2')
        def capture():
            try:
                result=self.decoder.wav(path) if path else self.decoder.listen(
                    cancel,lambda s:self.event('mic_status',s),device,
                    finish=self.finish_audio,level=lambda value:self.event('level',value))
                self.event('heard',result)
            except Exception as e:
                self.event('audio_error','请检查输入设备或 WAV 格式。'+str(e))
        thread(capture)

    def wav(self):
        if self.recording:
            return
        p=filedialog.askopenfilename(initialdir=ROOT/'samples',filetypes=[('WAV','*.wav')])
        if p:
            self.listen(p)

    def fill(self,s):
        self.text.set(s)
        self.entry.focus_set()

    def submit(self):
        if self.text.get().strip():
            self.process(self.text.get().strip())

    def write(self,who,s):
        self.transcript.configure(state='normal')
        self.transcript.insert('end',who+'  ·  '+s+'\n',who)
        self.transcript.configure(state='disabled')
        self.transcript.see('end')

    def say(self,s):
        self.write('系统',s)
        self.message.set(s)
        if self.tts.get() and not self.speaking and not self.recording:
            self.speaking=True
            def speak():
                try:
                    subprocess.run(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(ROOT/'speak.ps1')],
                        input=s.encode('utf8'),creationflags=subprocess.CREATE_NO_WINDOW,timeout=25,check=True)
                except Exception as e:
                    self.log(str(e))
                finally:
                    self.event('spoken',None)
            thread(speak)

    def allowed(self):
        return self.r.allowed if self.live else self.preview

    def update_state(self):
        if self.busy:
            phrases=['停下']
        elif self.d.pending:
            phrases=(['红色','绿色','蓝色'] if any('?' in a for a in self.d.pending)
                     else ['执行'])+['取消']
        elif self.d.standing:
            phrases=[s for a,s in SHORT.items() if a in self.allowed()]
        else:
            phrases=['站起来'] if 'up' in self.allowed() else []
        if self.shown!=phrases:
            self.shown=phrases
            for widget in self.phrases.winfo_children():
                widget.destroy()
            for i,s in enumerate(phrases):
                tk.Button(self.phrases,text=s,command=lambda phrase=s:self.process(phrase),
                          bg='#e9f4f3',fg=SEA,relief='flat',cursor='hand2',font=(FONT,10),
                          padx=7,pady=2).grid(row=i//2,column=i%2,padx=2,pady=2,sticky='ew')
        self.go.configure(state='normal' if self.d.pending and not any('?' in s for s in self.d.pending) and not self.busy else 'disabled')
        if self.busy:
            s='执行中，可说“停下”或按 Esc 结束本次仿真'
        elif self.r.stopped or self.r.done or not self.allowed():
            s='本轮结束。点击重置场景开始下一轮。'
        elif not self.d.standing:
            s='已蹲下，请先说“站起来”。'
        elif self.allowed()==START:
            s='起点 · 支持平地动作、取球、楼梯、终点运送'
        else:
            s='当前可用 · '+' / '.join(NAMES[x] for x in self.allowed())
        self.state.set(s)

    def process(self,words):
        if self.resetting or self.r.stopped:
            return
        self.write('你',words if isinstance(words,str) else words[0])
        reply=self.d.hear(words,self.allowed(),self.busy)
        if reply.stop:
            self.abort()
            return
        if not self.busy:
            self.plan.set('请补充颜色' if any('?' in a for a in self.d.pending) else describe(self.d.pending) or '等待指令')
        if not reply.steps:
            self.say(reply.message)
        elif not self.live:
            for a in reply.steps:
                if a in PICKS: self.preview=('ascend','place')
                elif a=='ascend': self.preview=('descend',)
                elif a=='descend': self.preview=('place',) if self.d.holding or any(x in PICKS for x in reply.steps) else ()
                elif a not in BASE: self.preview=()
            self.d.completed(reply.steps)
            self.plan.set('预览 · '+describe(reply.steps))
            self.say('预览通过，未发送运动指令。')
        else:
            self.busy=True
            self.plan.set(describe(reply.steps))
            self.say(reply.message)
            robot=self.r
            gen=self.generation
            def work():
                error=''
                try:
                    robot.execute(reply.steps,lambda a:self.event('progress',a))
                except Exception as e:
                    error=str(e)
                    self.log(error)
                self.event('finish',(gen,reply.steps,error))
            thread(work)
        self.update_state()

    def abort(self):
        self.cancel.set()
        self.cont.set(False)
        self.d.clear()
        if self.busy:
            self.r.stop()
            self.say('已请求结束当前仿真。请重置后再开始。')
        else:
            self.say('已取消待执行指令。')
        self.plan.set('已取消')
        self.update_state()

    def reset(self,closing=False):
        self.closing=self.closing or closing
        if self.resetting:
            return
        self.resetting=True
        self.generation+=1
        self.cont.set(False)
        self.cancel.set()
        self.d.clear()
        self.plan.set('正在关闭本轮仿真…')
        robot=self.r
        def shutdown():
            try: robot.close()
            except Exception as e: self.log(str(e))
            self.event('closed',None)
        thread(shutdown)

    def logs(self):
        win=tk.Toplevel(self.root); win.title('本轮日志')
        output=scrolledtext.ScrolledText(win,width=105,height=32,wrap='word')
        output.pack(fill='both',expand=True)
        output.insert('end','\n'.join(self.history) or '暂无仿真输出。')
        output.configure(state='disabled')
        output.see('end')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--self-test',action='store_true')
    args=parser.parse_args()
    os.chdir(ROOT)
    root=tk.Tk()
    if args.self_test:
        root.withdraw()
        d=Desk(root)
        def check():
            if d.decoder is None:
                if time.monotonic()-since>35:
                    (ROOT/'check.txt').write_text('FAIL '+str(d.history),encoding='utf8')
                    root.destroy()
                else:
                    root.after(250,check)
                return
            d.process(d.decoder.wav(ROOT/'samples'/'16.wav'))
            ok=d.d.pending==('sit','up')
            d.process('执行')
            d.process('帮我拿一个球')
            d.process('蓝色的')
            ok=ok and d.d.pending==('pick_blue',)
            (ROOT/'check.txt').write_text(('PASS' if ok else 'FAIL')+' '+d.plan.get(),encoding='utf8')
            root.destroy()
        since=time.monotonic()
        root.after(200,check)
    else:
        Desk(root,args.execute,args.headless)
    root.mainloop()

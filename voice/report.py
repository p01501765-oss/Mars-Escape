"""Build the editable course report from the verified test results."""
from pathlib import Path
from docx import Document
from docx.shared import Pt,Inches,RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.enum.text import WD_ALIGN_PARAGRAPH
doc=Document()
s=doc.sections[0]
s.page_width=Inches(8.5)
s.page_height=Inches(11)
s.top_margin=s.bottom_margin=s.left_margin=s.right_margin=Inches(1)
for name,size in [('Normal',12),('Heading 1',15),('Title',18),('Header',10),('Footer',10)]:
    sty=doc.styles[name]
    sty.font.name='Times New Roman'
    sty.font.size=Pt(size)
    sty.font.color.rgb=RGBColor(0,0,0)
    pr=sty.element.get_or_add_rPr()
    font=pr.rFonts
    for k in list(font.attrib):
        if 'theme' in k.lower(): del font.attrib[k]
    font.set(qn('w:eastAsia'),'宋体' if name=='Normal' else '微软雅黑')
    sty.paragraph_format.space_before=Pt(10 if name=='Heading 1' else 0)
    sty.paragraph_format.space_after=Pt(6)
    sty.paragraph_format.line_spacing=1.1
for el in doc.styles['Title'].element.xpath('./w:pPr/w:pBdr/w:bottom'):
    el.set(qn('w:val'),'nil')
s.header.paragraphs[0].text='ME332     /     机器人操作系统课程设计                                         Mars-Escape'
foot=s.footer.paragraphs[0]
foot.alignment=WD_ALIGN_PARAGRAPH.CENTER
f=OxmlElement('w:fldSimple')
f.set(qn('w:instr'),'PAGE')
foot._p.append(f)
p=doc.add_paragraph
def h(a):doc.add_heading(a,1)
def title(a):
    x=p(a,style='Title')
    x.runs[0].bold=True
def table(widths,rows):
    t=doc.add_table(rows=0,cols=len(widths))
    t.autofit=False
    borders=OxmlElement('w:tblBorders')
    for side in ['top','bottom','left','right','insideH','insideV']:
        b=OxmlElement('w:'+side)
        for k,v in [('val','single'),('sz','5'),('color','D9D9D9')]:
            b.set(qn('w:'+k),v)
        borders.append(b)
    t._tbl.tblPr.append(borders)
    for c,w in zip(t.columns,widths):c.width=Inches(w)
    for i,row in enumerate(rows):
        tr=t.add_row()
        if i==0:tr._tr.get_or_add_trPr().append(OxmlElement('w:tblHeader'))
        for cell,w,text in zip(tr.cells,widths,row):
            cell.width=Inches(w)
            x=cell.paragraphs[0]
            x.paragraph_format.space_before=Pt(3)
            x.paragraph_format.space_after=Pt(3)
            x.paragraph_format.line_spacing=1.04
            if '/' in text and text[0].isdigit(): x.alignment=WD_ALIGN_PARAGRAPH.RIGHT
            r=x.add_run(text); r.font.size=Pt(10.5)
            if not i:
                r.bold=True
                sh=OxmlElement('w:shd');sh.set(qn('w:fill'),'DFEAF0')
                cell._tc.get_or_add_tcPr().append(sh)
title('四足机器人普通话交互与仿真任务控制')
p('本项目让操作者用自然中文指挥机器狗。系统先把口语整理为动作计划，再请操作者确认。仿真验证覆盖了平地运动、夹球越阶、终点运送和执行中取消。所有语音实验使用合成音频，尚未测量真人在教室中的识别率。')
h('一、从一句话到一组动作')
p('以“把球送到终点”为例，缺少颜色时程序保留运送目标，只追问颜色。操作者说“蓝色的”，再说“改成红色”，程序更新球色并复述整个任务。只有确认当前计划后，系统才启动仿真。')
table([2.5,4],[
['自然表达','解释与响应'],
['“先蹲下，接着站起来”','依次下蹲、起立。前一步完成后再发下一步。'],
['“朝左转，再往右拐”','按机身朝向分别转约 90°，用实时位姿控制。'],
['“带着蓝球走过台阶再放下”','抓球、上楼、下楼、出口放球。'],
['“把绿色的小球送到终点”','进入独立运送场景，抓球后越阶、绕行、放球。'],
['“不要向前走”或“你后退了吗”','不发送运动指令，清除上一条待确认任务。'],
['“马上停下”','等待确认时撤销计划，动作执行中结束本轮仿真。']])
h('二、识别与执行的分工')
p('Windows 端采集 16 kHz 单声道音频。Vosk 离线解码保留最多四个候选，程序检查否定、冲突、动作顺序和球色。意图分类器利用汉字及拼音特征补充口语表达。若不同候选给出相互矛盾的任务，程序要求重说。')
p('对话模块把计划保留 45 秒。确认前后各检查一次动作是否合法，例如蹲下时不能直接行走，未到平台不能下楼。Windows 与 WSL 通过进程管道传递预定义动作，原始语句不会作为系统命令运行。')
p('系统面向课程 Gazebo 场景。普通动作使用 ROS 2 控制器，终点任务调用已有 Go2 策略与路线控制程序。语音确认只负责选择任务，运动结果由仿真反馈判定。')
doc.add_page_break()
title('训练方法与识别实验')
h('三、奖励训练改变了什么')
p('系统复用中文声学模型，训练对象为短句意图分类器。训练集由 229 个基础表达扩写为 2,977 条样本。输入包含 8,383 个汉字和拼音片段特征，输出包括平地动作、楼梯、放球、终点及拒识共 11 类。球色与跨阶段顺序由解析器单独处理。')
p('先用 550 批监督样本训练分类器，再用上下文多臂老虎机做 900 次策略梯度更新。每批 96 条，其中一半来自低置信度样本。正确奖励 1，漏识别扣 0.2，其他误判扣 2，把无关句当命令扣 5。随机种子为 332。')
p('在基于相同基础表达改写的 229 条验证句中，首选分类正确率从 98.25% 升至 99.56%。该结果衡量模板内分类。本轮音频回归中，监督模型与奖励模型在规则组合后得分接近，不能将整套系统的提升全部归因于强化学习。')
h('四、按完整计划判分')
p('下面比较同一批录音、相同识别候选下的结果。命令、球色与顺序均一致才算正确。拒绝、追问、停止与确认也各有独立标签。旧版不支持部分新增动作。')
table([2.25,1.1,1.1,2.05],[
['合成语音条件','旧版','修订版','用途'],
['慧慧，常速','25 / 44','43 / 44','开发回归'],
['慧慧，较快','29 / 60','58 / 60','口语与否定句'],
['瑶瑶，干净／加噪','48 / 72','71 / 72','同一组 36 句重放'],
['康康，干净／加噪','45 / 72','68 / 72','同一组 36 句重放'],
['慧慧，较慢','15 / 30','29 / 30','新句首测为 28 / 30'],
['回归总计','162 / 278','269 / 278','含同句不同音色']])
p('加噪条件为全段信噪比 15 dB 的合成白噪声。复测用例参与过调试。最后 30 条新句首测中，“你往后退了吗”被当作后退，增加疑问句过滤后修正。“去终点吧”被听成“其中点吧”，系统拒绝执行。')
p('记录见 evidence 目录中的 training.txt、各组 CSV 和 JSONL。文件名带 before 的表保留修改前结果。所有比例均基于合成语音，不能直接外推到真人。')
doc.add_page_break()
title('仿真验收与现场演示')
h('五、确认后核对仿真结果')
p('回放程序先解码任务 WAV，再解码“好的，执行吧”。它只在计划与期望完全一致时下发动作。以下是本机无界面运行的单次记录，不能据此估计长期成功率。')
table([1.38,3.58,1.54],[
['场景','观测结果','证据文件'],
['平地动作','蹲下后机身高 13.8 cm，起立后 29.1 cm。左转 89.21°，右转 89.29°，前后位移各约 29 cm。','basic.log'],
['蓝球越阶','抬升 6.5 cm。登上三级后在平台等待，再下三级。出口放球误差 3 mm，松爪后漂移 2 mm。','carry.log'],
['蓝球到终点','越阶用时 6.96 仿真秒。放球后球心距终点中心 0.279 m，静置漂移 0.04 mm，收臂和停车检查通过。','confirmed.log'],
['执行中停止','转向期间输入“马上停下”的音频，收到中止事件并结束会话。','stop_final.log']])
h('六、复现实验')
p('在 Windows 解压完整目录，双击 VoiceDesk.exe。默认仅预览。点击“开始说话”或按 F2，讲完后停顿约一秒。可以改用“导入 WAV”从 samples 选择测试录音。')
p('先试“帮我拿一下球”，补充“蓝色的”，然后说“改成绿色”，检查计划是否更新。说“取消”后再说“执行”，此时没有任务可以执行。')
p('切换到 Gazebo 仿真，导入 16.wav，再导入 32.wav，验证蹲下与起立。重置场景后用 12.wav 和 32.wav 验证终点运送。首次启动需要等待仿真加载。')
h('七、适用范围与改进方向')
p('避墙依赖已知地图。终点运送复用了项目中的步态策略和已知路径点，不支持任意开放环境。语音停止依赖录音和解码，现场需要立即结束仿真时可直接按 Esc。')
p('后续应按说话人划分真人测试集，在安静与课堂噪声下分别测量整句任务正确率、误触发率和响应时间。当前版本未录制用户声音。')
doc.save(Path(__file__).resolve().parent.parent/'delivery'/'ME332-Voice.docx')

"""Assemble the hand-in without personal environment paths or failed experiment logs."""
from pathlib import Path
import subprocess,sys,zipfile,hashlib,shutil,re,json,csv
root=Path(__file__).resolve().parent
out=root.parent/'delivery'
dest=root.parent/'ME332-Voice-Course.zip'
source=out/'Source'
source.mkdir(exist_ok=True)
for path in root.iterdir():
    if path.suffix in ('.py','.ps1','.tsv','.npz','.json','.md') or path.name=='requirements.txt':
        shutil.copy2(path,source/path.name)
shutil.copytree(root/'sim',source/'sim',dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
e=source/'evidence'
e.mkdir(exist_ok=True)
for path in (root/'evidence').iterdir():
    if path.suffix in ('.txt','.jsonl','.csv'):
        shutil.copy2(path,e/path.name)
    if path.name in ('unit.log','basic.log','stop_final.log','carry.log','confirmed.log','goal.log','goal_retry.log','stream_before.log','stream_final.log'):
        data=re.sub('/home/[^/]+/','~/',path.read_text(encoding='utf-8-sig'))
        (e/path.name).write_text(data,encoding='utf8')
docs=root.parent/'docs'/'voice'
shutil.copy2(docs/'Package.md',out/'README.md')
for item in ['ME332-Voice.pdf','ME332-Voice.docx','Replay.html']:
    shutil.copy2(docs/item,out/item)
(out/'先读我.txt').write_text('ME332 机器狗普通话交互课程设计\n\n1. 将整个压缩包解压到本机。双击 VoiceDesk 目录下的 VoiceDesk.exe。\n2. 预览不需要 ROS。可按 F2 说话，也可以导入 samples 下的 16.wav，再导入 32.wav 确认。\n3. 双击 Replay.html 查看本次语音触发的 Gazebo 运球实测轨迹。可离线拖动和变速。\n4. 实时仿真需已编译的 WSL 工作区。详细说明见 README.md。\n5. ME332-Voice.pdf 是报告，Word 版可编辑。Source 是本次源码和实验证据。Mars-Escape 是依赖的仿真源码。\n',encoding='utf-8-sig')
assert (out/'VoiceDesk/check.txt').read_text(encoding='utf8').startswith('PASS')
for name in ['basic','carry','confirmed','stop_final']:
    assert 'REPLAY PASS' in (e/(name+'.log')).read_text(encoding='utf8')
data=[]
for name in ['samples','unseen','Yaoyao','Yaoyao15','Kangkang','Kangkang15','finaltest']:
    with (e/(name+'.csv')).open(encoding='utf-8-sig') as f:data.extend(csv.DictReader(f))
print('evaluation',len(data),sum(r['audio']==r['expected'] for r in data))
repo=Path(sys.argv[1])
bundle=root.parent/'.voice-env'/'simulation.zip'
subprocess.run(['git','-C',str(repo),'archive','--format=zip','--prefix=Mars-Escape/','-o',str(bundle),'HEAD','src','tools/go2_rl','tools/run_me332.sh','tools/check_me332_run.py','docs/ME332_运行与验收.md'],check=True)
with zipfile.ZipFile(dest,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as z:
    for file in out.rglob('*'):
        if file.is_file() and '__pycache__' not in file.parts and file.name!='check.txt':
            z.write(file,str(file.relative_to(out)))
    with zipfile.ZipFile(bundle) as dep:
        for name in dep.namelist():
            if not name.endswith('/'):
                z.writestr(name,dep.read(name))
with zipfile.ZipFile(dest) as z:
    assert z.testzip() is None
    print('verified',len(z.namelist()),dest.stat().st_size)
    for name in ['VoiceDesk/VoiceDesk.exe','VoiceDesk/models/vosk-model-small-cn-0.22/am/final.mdl','Source/evidence/confirmed.log','ME332-Voice.pdf','Mars-Escape/tools/go2_rl/run.sh','VoiceDesk/sim/bridge.py']:
        assert name in z.namelist(),name
dest.with_suffix('.zip.sha256').write_text(hashlib.sha256(dest.read_bytes()).hexdigest()+'  '+dest.name+'\n')

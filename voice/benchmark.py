"""Compare the original recognizer with each course iteration on identical transcripts."""
import json, csv, sys
from collections import Counter
from speech import ROOT
from baseline import understand
from language import interpret

def test(name='cases',folder='samples'):
    cases=[s.split('\t') for s in (ROOT/(name+'.tsv')).read_text(encoding='utf8').splitlines()]
    rows=[json.loads(s) for s in (ROOT/'evidence'/(folder+'.jsonl')).read_text(encoding='utf8').splitlines()]
    assert len(rows)==len(cases)
    methods=['baseline','rules','supervised','policy','audio']
    correct=Counter(); unsafe=Counter()
    with (ROOT/'evidence'/(folder+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f)
        writer.writerow(['id','expected','text','recognized']+methods)
        for i,((expected,text),alts) in enumerate(zip(cases,rows)):
            top=alts[0] if alts else ''
            predictions=[understand(top) or 'reject']+[interpret(top,m).code() for m in methods[1:4]]+[interpret(alts).code()]
            writer.writerow([i,expected,text,top]+predictions)
            for k,p in zip(methods,predictions):
                correct[k]+=int(p==expected)
                if expected in ('reject','ask','stop') and p not in ('reject','ask','stop','color','confirm','help','status'):
                    unsafe[k]+=1
            if predictions[-1]!=expected:
                print(i,text,top,expected,'=>',predictions[-1])
    print(folder,len(rows),'exact',dict(correct),'false commands on stop/ask/reject',dict(unsafe))

if __name__=='__main__':
    test(*sys.argv[1:])

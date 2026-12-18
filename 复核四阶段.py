"""Read-only consistency checks for the packaged Gazebo run. Python 3.8+."""
from pathlib import Path
import re, csv, json, hashlib, sys, math
def require(test,msg):
    if not test: raise ValueError(msg)
def audit(root):
    folder=root/'结果/四阶段验证'
    def rows(name):
        with (folder/name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    def read(name):return (folder/name).read_text(encoding='utf-8-sig')
    for line in (root/'SHA256SUMS.txt').read_text(encoding='utf-8').splitlines():
        digest,name=line.split('  ',1)
        f=(root/name).resolve()
        require(root in f.parents and not f.is_symlink(),name)
        require(hashlib.sha256(f.read_bytes()).hexdigest()==digest,'Changed file: '+name)
    scores=rows('score/score.csv')
    obs=read('observer.log')
    sim=read('simulator.log')
    summary=json.loads(read('vm_summary.json'))
    vis=rows('vision/vision.csv')
    frames=rows('vision/frames.csv')
    require(summary['status']=='all_four_complete' and summary['score_last']==scores[-1],'summary')
    require(len(vis)==summary['vision_rows']==107 and len(frames)==158,'vision count')
    require(all(math.isfinite(float(v)) for row in vis for v in row.values()),'vision values')
    require(all(float(vis[i]['sim_s'])<float(vis[i+1]['sim_s']) for i in range(len(vis)-1)),'vision time')
    names=('fixed_hits','random_fixed_hits','small_hits','big_hits')
    prev=[0]*4
    t=-1
    shots=0
    seen=[]
    events=[]
    updates=[]
    for i,row in enumerate(scores,2):
        hits=[int(row[k]) for k in names]
        tick=float(row['sim_s'])
        total,pen,n=[int(row[k]) for k in ('sim_score','penalty','shots')]
        require(i!=2 or (hits==[0]*4 and n==0),'zero start')
        require(t<=tick and n>=shots and n>=sum(hits) and pen==0,'clock / shots')
        diffs=[x-y for x,y in zip(hits,prev)]
        require(min(diffs)>=0 and sum(diffs)<=1,'non-sequential counts')
        require(total==sum(a*b for a,b in zip(hits,[30,40,50,60])),'points')
        if sum(diffs):
            j=diffs.index(1)
            require(j==len(seen),'stage order')
            events.append((30+j*10,total))
            if hits[j]==5:
                seen.append((tick,i))
                print(f'{names[j]}  {tick:.3f} s   score.csv line {i}')
        updates.append(hits+[len(seen),4,total,pen,n])
        prev,t,shots=hits,tick,n
    valid=[list(map(int,re.findall(r'\d+',line))) for line in obs.splitlines() if line.startswith('Valid hits')]
    require(len(valid)==43 and updates==valid,'score.csv / observer.log')
    referee=[tuple(map(int,m)) for m in re.findall(r'有效命中: target=(\d+) \+(\d+) 分 .*?累计 (\d+) 分',sim)]
    recorded=[tuple(map(int,m)) for m in re.findall(r'^HIT target=(\d+) valid=True score=(\d+)',obs,re.M)]
    require([e[1:] for e in referee]==events and [e[:2] for e in referee]==recorded,'referee / observer')
    require(len(events)==20 and all(sorted(p[0] for p in recorded[j:j+5])==list(range(5)) for j in range(0,20,5)),'five distinct ids')
    require(prev==[5]*4 and shots==22 and total==900 and len(seen)==4,'final')
    print(f'PASS   completed=4/4  hits={prev}  shots={shots}  score={total}  penalty={pen}')
    print(f'{len(scores)} score updates, {len(events)} valid events, {len(vis)} vision rows. Stored data only.')
if __name__=='__main__':
    try:audit(Path(__file__).resolve().parent)
    except Exception as exc:sys.exit('CHECK FAILED: '+str(exc))

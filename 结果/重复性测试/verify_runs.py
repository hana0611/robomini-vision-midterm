"""Read-only audit of the 18 December three-run batch. Standard Python 3 only."""
from pathlib import Path
from datetime import datetime
import csv,json,re,math,sys,hashlib
sys.dont_write_bytecode=True
def need(test,msg):
    if not test:raise ValueError(msg)
def text(p):return p.read_text(encoding='utf-8-sig',errors='replace')
def csvdata(p):
    with p.open(encoding='utf-8-sig', newline='') as f:return list(csv.DictReader(f))
def audit(p):
    meta=json.loads(text(p/'vm_summary.json'))
    score=csvdata(p/'score/score.csv')
    frames=csvdata(p/'vision/frames.csv')
    vision=csvdata(p/'vision/vision.csv')
    sim=text(p/'simulator.log')
    obs=text(p/'observer.log')
    stages=('fixed_hits','random_fixed_hits','small_hits','big_hits')
    need(len(score)>=1 and score[-1]==meta['score_last'],'score_last')
    need(len(vision)==meta['vision_rows'],'vision_rows')
    for records in [score,frames,vision]:
        times=[float(r['sim_s']) for r in records]
        need(all(map(math.isfinite,times)) and sorted(times)==times,'clock')
    updates=[]
    prev=[0]*4
    shots=0
    first=[None]*4
    for i,row in enumerate(score,2):
        hits=[int(row[k]) for k in stages]
        s,pts,pen=[int(row[k]) for k in ['shots','sim_score','penalty']]
        if i==2:need(hits==[0]*4 and s==0 and pts==pen==0,'nonzero start')
        need(all(x>=y for x,y in zip(hits,prev)) and s>=shots and s>=sum(hits),'counters')
        need(sum(v*k for v,k in zip(hits,(30,40,50,60)))==pts,'score values')
        for k,v in enumerate(hits):
            if v>=5 and first[k] is None:first[k]=round(float(row['sim_s']),3)
        updates.append(hits+[sum(v>=5 for v in hits),4,pts,pen,s])
        prev,shots=hits,s
    printed=[list(map(int,re.findall(r'\d+',l))) for l in obs.splitlines() if l.startswith('Valid hits')]
    need(updates==printed,'observer and scoreboard disagree')
    judge=[tuple(map(int,m)) for m in re.findall(r'有效命中: target=(\d+) \+(\d+) 分 .*?累计 (\d+) 分',sim)]
    ids=[tuple(map(int,m)) for m in re.findall(r'^HIT target=(\d+) valid=True score=(\d+)',obs,re.M)]
    need([e[:2] for e in judge]==ids,'ordered event ids / points')
    need(len(judge)==sum(hits),'event count')
    need([sum(x[1]==val for x in judge) for val in [30,40,50,60]]==hits,'per-stage events')
    for val in [30,40,50,60]:
        group=[x[0] for x in judge if x[1]==val]
        for i in range(0,len(group),5):
            chunk=group[i:i+5]
            need(len(set(chunk))==len(chunk),'repeated id')
    complete=sum(x is not None for x in first)
    need((complete==4)==(meta['status']=='all_four_complete'),'completion flag')
    none=[i for i,l in enumerate(sim.splitlines(),1) if re.search(r'待激活靶 \d+ -> None',l)]
    ix=max((i+1 for i,r in enumerate(frames) if int(r['n_pending'])>0),default=0)
    tail=frames[ix:]
    row=dict(id=p.name,status=meta['status'],threads=int(meta['render_threads']),stages=complete,hits=hits,shots=shots,pts=pts,penalty=pen,first=first,score_end=round(float(score[-1]['sim_s']),3),frames=len(frames),vision=len(vision),frame_end=round(float(frames[-1]['sim_s']),3),changes=len(score),none=none,tail=len(tail),tail_start=round(float(tail[0]['sim_s']),3) if tail else None,shutdown='ExternalShutdownException' in sim)
    if (p/'start.txt').exists():
        row['seconds']=int((datetime.fromisoformat(text(p/'end.txt').strip())-datetime.fromisoformat(text(p/'start.txt').strip())).total_seconds())
        need('NOVA_SCORE_ZERO confirmed' in text(p/'console.log'),'startup')
        need(row['threads']==8 and 'render_backend=cpu' in sim,'software rendering')
        rec=json.loads(text(p/'recording.json'))
        need(rec['run'] in text(p/'console.log'),'recording run id')
        mp4=p/(p.name+'.mp4')
        if mp4.is_file():
            need(hashlib.sha256(mp4.read_bytes()).hexdigest()==rec['sha256_mp4'],'MP4 checksum')
    return row
def main():
    base=Path(__file__).resolve().parent
    for n in ['R1','R2','R3']:
        r=audit(base/n)
        print(n,r['status'],str(r['stages'])+'/4',r['hits'],'score=',r['pts'],'penalty=',r['penalty'],'None lines=',r['none'])
    past=base.parent/'同版对照'
    old=audit(past)
    need(old['hits']==[5,5,4,0] and old['none']==[246] and old['tail']==112,'prior timeout')
    prior=csvdata(past/'vision/frames.csv')
    need(all(row['n_groups']=='4' and row['n_pending']=='0' for row in prior[-112:]),'prior frames')
    need('待激活靶 0 -> 2' in text(base/'R2/simulator.log').splitlines()[243],'R2 comparison')
    print('Prior timeout: no pending item in the final 112 processed images. R2: alternative available.')
    sys.path.insert(0,str(base))
    from timer_probe import probe
    result=probe(base.parents[1])
    need(result==json.loads(text(base/'timer_cases.json')),'timer cases')
    print('PASS: run logs are consistent. Referee timer tests reproduced:',result['fixture_count'])
    print('PASS refers to data checks, not a contest grade or a new simulation.')
if __name__=='__main__':
    if not __debug__:raise SystemExit('Run without -O')
    main()

"""Offline unit tests on a separate, in-memory referee. No ROS and no score messages."""
import sys,random,hashlib,json,itertools
from pathlib import Path
sys.dont_write_bytecode=True
def probe(root):
    path=root/'upstream/robomini_sim/ros2_ws/src/robomini_sim'
    sys.path.insert(0,str(path))
    from robomini_sim import rune_state_machine as m
    assert Path(m.__file__).resolve()==(path/'robomini_sim/rune_state_machine.py').resolve()
    results=[]
    for mode in [m.FIXED,m.RANDOM_FIXED,m.SMALL,m.BIG]:
        for active in [3,4]:
            for pos in range(5):
                fixture=m.RuneStateMachine(rng=random.Random(123))
                fixture.set_mode(mode,now=0.0)
                # Synthetic fixture, independent of all recorded competition and replay logs.
                fixture.pending=pos
                fixture.stage_hits=active
                fixture.target_states=[m.TARGET_OFF]*5
                fixture.target_states[pos]=m.TARGET_PENDING
                for j in range(1,active+1):
                    fixture.target_states[(pos+j)%5]=m.TARGET_ACTIVE
                assert fixture.switch_interval==3 and fixture.accepting_hits
                state=[]
                for t in (2.95,3.00,6.05,30.,60.):
                    fixture.tick(t)
                    state.append(fixture.pending)
                assert state[0]==pos
                if mode==m.FIXED:assert all(x==pos for x in state)
                elif active==3:assert state[1]!=pos and None not in state
                else:assert state[1:]==[None]*4
                results.append(dict(mode=mode,active=active,start=pos,after_2_95=state[0],after_3=state[1],after_6_05=state[2],after_30=state[3],after_60=state[4]))
    return dict(file_sha256=hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest(),fixture_count=len(results),cases=results)
if __name__=='__main__':
    if not __debug__:raise SystemExit("Use python without -O")
    root=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parents[2]
    out=probe(root)
    print(json.dumps(out,ensure_ascii=False,indent=2))

"""I9 | Combined task controller. No archived movement input.
Accept a small set of dimensions, timing, desired turn and effort.
"""
from freight13 import *
from shift_frame13 import outshift,progress_model
from exit_flow13 import assist
from swing_load13 import heel_ready
from support_pick13 import choose_station
from basket13 import arrange,service_set
from clear_haul13 import clean_release
from carry_balance13 import stable_turn
from hand_after13 import turn_out
from shoulder_load13 import take_weight,leave_arms
from arrive_haul13 import choose_entry,integrate_entry
from reach_shelf13 import body_on_shelf,place_at_depth,refresh_tables
def events(a):
    e=[(name,t)for name,t in a.events if name not in ('起步','走近','转向','跨出','转出','过弯','收步')]
    e.append(('跨出',a.launch[0].peak))
    if a.depart:e.append(('转出',float(.5*(a.launch[0].peak+a.launch[1].peak))))
    if a.p.turn:e.append(('过弯',a.mid))
    if a.p.bends:
        for g,s in a.p.bends[1:-1]:
            bit=np.argmin(abs(a.fraction-g))
            e.append(('换向',a.t[bit]))
    e.append(('收步',a.stop[-1].peak))
    if a.p.kind=='tray':
        e=[('托稳茶盘'if name=='承重'else name,t)for name,t in e]
    a.events=[[name,float(t)]for name,t in sorted(e,key=lambda v:v[1])]
def complete(p,debug=False,weights=None,recovery=None,*,weight_shift=1.,counter=.89,service=None,egress=None):
    q=Freight(**p)if isinstance(p,dict)else p
    q=q.closed()
    if q.kind=='tray' and not .111<q.size*q.grip<.165:raise ValueError('tray handle above base must lie in a comfortable band')
    original=q
    q,approach=choose_entry(q)
    a=transport_clock(q)
    if not a.walking:a=choose_station(a,False,True)
    turn,first=weights if weights is not None else (None,None)
    plan_steps(a,turn,lambda b,d:outshift(b,d,first))
    if a.walking:
        assist(a,.183,1.432,.017)
        heel_ready(a,None,'same')
        stable_turn(a)
    moving_support(a)
    integrate_entry(a,approach)
    load_path(a)
    if q.take_inset or q.put_inset:
        body_on_shelf(a)
        place_at_depth(a)
    if weight_shift:take_weight(a,weight_shift)
    if q.kind=='box':
        confer(a);gaze(a);brace_arms(a);stage(a)
    else:(service or arrange)(a)
    if q.walk_off:
        clean_release(a,turn,first,egress=egress)
        stage(a)
        if q.kind=='tray':
            a.scene['objects']=[object_motion('双耳茶盘',a.t,a.itemCenter,a.itemRotation,service_set(q),gone=a.u+.236 if a.give else None)]
    if q.release and (a.give or a.put):
        turn_out(a,recovery,.917*q.release,.431,10.,.0,False,1.)
    if q.walk_off and counter:leave_arms(a,counter)
    refresh_tables(a)
    x=fixq(from_world(a.root,a.r))
    if a.walking:events(a)
    if approach is not None:
        a.events+= [['走近',float(a.incoming.peak)],['落脚接手',float(a.reached.peak)]]
        a.events.sort(key=lambda w:w[1])
    if q.walk_off:
        step=a.leave
        a.events+=[['转身离开',float(step.t+step.b.launch[0].peak)],
                   ['下一步',float(step.t+step.b.launch[1].peak)]]
        a.events.sort(key=lambda w:w[1])
    a.p=original
    if not np.isfinite(x).all():raise ValueError('invalid transport motion')
    return (x,a)if debug else x

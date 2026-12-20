"""Upper-body expansion. All lengths in metres, +X forward, +Y anatomical left.

Each family shares grip, load and equipment geometry. The profile table drives
both the motion dispatch and upper.json (regenerate via python3.13 upper.py).
"""
import json
from pathlib import Path
from math import cos, sin, pi, sqrt
import numpy as np

import body, core, legs, press, pull
from geometry import O, X, Y, Z, Model, at, along, frame, rotate_y, unit, v, rad, compose
from motion import GRIP, UPPER, FORE, FEMUR, TIBIA, HIPS, ik, lower_body, phase
from pull import dumbbell, segment, connect, span, lift, reach, grip_basis, place_arm
from press import shoulder, trunk, leg, smooth

SIDES = (-1,1)
ONE = {404,408,426,427,428,452,453,454,455,472,479,480,489,492,495,497,
       498,499,516,531,540,541,542,543,551,552}
ALTERNATE = {397,398,419,425,514,515,547,553}
PROFILES = {}
BUILDERS = {}


def register(make, animate, family, muscles, secondary, equipment, az=48, el=10, seconds=4.2):
    for i, item in equipment.items():
        assert i not in PROFILES
        spec = dict(family=family, equipment=item, seconds=seconds,
                    camera=[az,el,0,0,0], primary_muscles=list(muscles),
                    secondary_muscles=list(secondary))
        if i in ONE or i in ALTERNATE:
            spec.update(work=.223, seconds=round(1.8*seconds,2))
            if i in ONE:
                spec.update(sides=True, follow_side=True)
            else:
                spec.update(alternating=True)
            if i not in {547,553}:
                spec['unilateral'] = list(muscles)+list(secondary)
        PROFILES[i] = spec
        BUILDERS[i] = make, animate


def camera(ids, az, el):
    for i in ids:
        PROFILES[i]['camera']=[az,el,0,0,0]


def model(i):
    m = Model()
    body.build(m,i in (402,403,438,464,507,526))
    m.attach('root')
    BUILDERS[i][0](i,m)
    return m


def pose(i,t):
    p = {'root':frame(O)}
    active = -1 if t < .5 else 1
    time = t*2%1 if i in ONE or i in ALTERNATE else t%1
    q = phase(time,(.035,.37,.09,.505))
    BUILDERS[i][1](i,p,q,active,time)
    return p


def stand(p, tilt=0, bend=0):
    c=lower_body('squat' if bend else 'master',bend,p)
    trunk(p,c,tilt,head=.83*tilt,pelvic=.45*tilt)


def seated(p, tilt=0, spread=.19, offset=.408):
    trunk(p,.532*Z,tilt,head=.85*tilt,pelvic=.4*tilt)
    press.feet(p,spread,offset)


def seat(m):
    m.attach('root')
    pull.bench(m,-.206,.235,.426)


def bench_pose(p, key=45):
    # Reuse the bench and its fixed feet but solve both arms in the new pose.
    press.bench_pose(key,p,0)
    for s in SIDES:
        p.pop('weight'+str(s),None)
    p.pop('bar',None)


def prone(m, incline=False, height=.824):
    if incline:
        m.attach('root')
        r=rotate_y(57,v(-.227,0,.829))
        a,b=[at(r,v(.161,0,z)) for z in (.075,.431)]
        pull.pad(m,a,b,.279)
        press.base(m,a[0],.126,a[2]+.049,.843+.012)
    else:
        pull.bench(m,-.846,.425,height,.294)


def face_down(p, incline=False, height=.824):
    if incline:
        pull.trunk(73,p,0,-1)
    else:
        c=Z*(height+.126)
        trunk(p,c,90,head=85)
        for s in SIDES:
            hip=c+s*HIPS*Y
            knee=hip-FEMUR*X
            ankle=knee-TIBIA*X
            leg(p,s,knee,ankle,90)


def forearm(p,s,a,u,d,palm,hint=X,handdir=None):
    e=a+UPPER*unit(u)
    w=e+FORE*unit(d)
    return place_arm(p,s,a,e,w,grip_basis(d if handdir is None else handdir,palm),hint)


def resting(p,s,thigh=False):
    a=shoulder(p,s)
    if thigh:
        g=p['shin'+str(s)][:,3]+.082*Z-.082*X
        if np.linalg.norm(g+.078*Z+.024*s*Y-a)<.58:
            return reach(p,s,a,g,-X+.18*s*Y,grip_basis(-Z,-s*Y))
    return lift(p,s,a,-Z+.20*s*Y,-Z+.165*X+.17*s*Y,-s*Y,X)


def weight(p,s,g,single=False):
    h=p['hand'+str(s)].copy()
    h[:,3]=g
    p['weight' if single else 'weight'+str(s)]=h


def weights(m,i,radius=.067):
    if i in ONE:
        dumbbell(m,'weight',radius)
    else:
        for s in SIDES:
            dumbbell(m,'weight'+str(s),radius)


def ez_bar(m, half=.139):
    m.attach('bar')
    for s in SIDES:
        y=s*Y
        path=[O,(half-.066)*y+.032*Z,(half+.066)*y-.032*Z,.341*y,.458*y]
        for a,b in zip(path,path[1:]):
            m.tube('chrome',a,b,.016)
            m.oval('steel',b,(.016,)*3)
        m.tube('steel',.428*y,.58*y,.025)
        m.tube('rubber',.455*y,.508*y,.123,steps=32)
        m.tube('frame',.507*y,.514*y,.085)
        m.tube('steel',.509*y,.528*y,.045)


def pulley(m,hub,tag='',top=None,base=None):
    """Compact fixed cable outlet. The moving attachment determines the line."""
    m.attach('root')
    x,y,h=hub
    floor=v(x,y,.035)
    foot=floor if base is None else base
    m.beam('frame',foot-.165*Y,foot+.165*Y,.143,.07)
    end=hub if top is None else top
    m.beam('steel',foot,end,.067,.071)
    if top is not None:
        m.beam('frame',end,hub,.084,.071)
    m.tube('rubber',hub-.04*Y,hub+.04*Y,.064)
    for s in SIDES:
        m.tube('steel',hub+.038*s*Y,hub+.048*s*Y,.048)
        m.tube('accent',hub+.047*s*Y,hub+.054*s*Y,.013)
    span(m,'line'+tag,'chrome',.0055)


def cable_bar(m,half=.291):
    m.attach('handle')
    m.tube('chrome',-half*Y,half*Y,.016)
    for s in SIDES:
        m.tube('rubber',s*Y*(half-.158),s*Y*half,.019)
        m.tube('frame',s*Y*half,s*Y*(half+.018),.025)
    m.oval('steel',O,(.026,)*3)


def rope(m):
    m.attach('handle')
    m.oval('chrome',O,(.023,)*3)
    for s in SIDES:
        span(m,'rope'+str(s),'rubber',.014)
        m.attach('stop'+str(s))
        m.tube('rubber',O,.089*Z,.014)
        m.tube('frame',.052*Z,.086*Z,.031)


def attach(p,grips,hub,length=0):
    """Constant-length rope branches meet at the attachment on the taut cable."""
    c=sum(grips.values())/len(grips)
    if length:
        half=np.linalg.norm(grips[1]-c)
        c=c+unit(hub-c)*sqrt(length**2-half**2)
        for s,g in grips.items():
            p['rope'+str(s)]=connect(c,g)
            p['stop'+str(s)]=along(g,2*g-c,Y)
    p['handle']=frame(c)
    p['line']=connect(c,hub)


def plate(m,bone='plate',radius=.165):
    m.attach(bone)
    m.tube('rubber',-.024*Z,.024*Z,radius,steps=40)
    for s in SIDES:
        m.tube('frame',s*.023*Z,s*.027*Z,radius*.79,steps=36)
        m.tube('chrome',s*.026*Z,s*.033*Z,.039)
        m.tube('rubber',s*.032*Z,s*.035*Z,.026)


# Curls. The palm rolls around the axis of the forearm independently of flexion.
CURLS = {
    397:'Alternating dumbbells, neutral grip',398:'Incline bench and alternating dumbbells',
    400:'Incline chest pad and straight bar',405:'Low pulley and split rope',
    409:'Preacher pad and low cable',414:'Narrow EZ bar',415:'EZ bar with foot-anchored bands',
    418:'Straight bar, narrow underhand grip',419:'Dumbbells, diagonal neutral grip',
    424:'Straight bar against torso',425:'Alternating dumbbells, rotating grip',
    429:'Incline chest pad and two dumbbells',433:'Incline bench, dumbbells with wrists extended',
    434:'Dual high cables',436:'Incline bench, neutral dumbbells',437:'Incline bench, outward dumbbells',
    447:'High flat bench and straight bar',448:'Raised flat bench and dumbbells',
    449:'Seated lever curl with arm support',450:'Lever preacher curl',451:'Lever triceps extension',
    452:'Preacher pad and one dumbbell',456:'Overhead crossover cables',
    463:'Preacher pad and two neutral dumbbells',465:'Straight bar, pronated grip',
    466:'Preacher pad and pronated bar',467:'Low cable with pronated bar',
    469:'Weight plate held at edges',474:'Wide seat and close-grip bar',
    475:'Seat and rotating dumbbells',476:'Seat and outward dumbbells',
    488:'Spider pad and barbell',491:'Low cable, straight bar',
    492:'One dumbbell, hinged stance',493:'Two pronated dumbbells',
    494:'Two dumbbells, outward curl',497:'Single low cable handle',
    498:'Inclined arm pad and one dumbbell',506:'Preacher pad and two dumbbells',
    508:'Straight bar, wide grip',511:'Dumbbells with grip reversal',
    512:'Preacher pad and dumbbells with grip reversal'
}
PREACHER={409,449,450,451,452,463,466,506,512}
INCLINED={398,433,436,437}
CHEST_PAD={400,429,488,498}
CURL_DB={397,398,419,425,429,433,436,437,448,452,463,475,476,492,493,494,498,506,511,512}
LOW_CURL={405,409,467,491,497}
DOUBLE_CABLE={434,456}
MACHINE_CURL={449,450,451}


def curl_build(i,m):
    if i in PREACHER:
        seat(m)
        pull.pad(m,v(.205,0,.828),v(.421,0,.675),.631)
        m.beam('steel',v(.212,0,.302),v(.31,0,.74),.079,.053)
    if i in INCLINED:
        seat(m)
        pull.incline(m,.032,.837,-30)
    if i in CHEST_PAD:
        prone(m,True)
    if i in (474,475,476):
        seat(m)
    if i==488:
        # A vertical rear support distinguishes the reverse side of a spider pad.
        for s in SIDES:
            pull.pad(m,v(.105,s*.227,.793),v(.105,s*.227,1.045),.15,.055)
        m.beam('frame',v(.106,-.237,.894),v(.106,.237,.894),.051,.052)
    if i==447:
        prone(m)
    if i==448:
        pull.bench(m,-.96,.113,.644,.279)
    if i in CURL_DB:
        weights(m,i,.061 if i in PREACHER else .068)
    elif i in (414,415):
        ez_bar(m)
        if i==415:
            for s in SIDES:
                span(m,'band'+str(s),'band',.011)
    elif i in LOW_CURL:
        pulley(m,v(1.081,0,.125))
        if i==405:
            rope(m)
        elif i==497:
            dumb_handle(m)
        else:
            cable_bar(m)
    elif i in DOUBLE_CABLE:
        for s in SIDES:
            pulley(m,v(.18,1.259*s,1.747 if i==434 else 2.011),str(s))
            dumb_handle(m,str(s))
    elif i in MACHINE_CURL:
        for s in SIDES:
            side=s*Y
            e=v(.344,.343*s,.837)
            m.attach('root')
            m.beam('frame',v(.16,s*.343,.036),e,.069,.067)
            m.beam('frame',v(-.14,s*.343,.036),v(.54,s*.343,.036),.071,.068)
            m.tube('steel',e-.055*side,e+.074*side,.075)
            m.attach('lever'+str(s))
            m.beam('steel',O,.343*Z,.055,.051)
            if i==449:
                m.tube('steel',.343*Z-.166*side,.343*Z,.018)
                m.tube('rubber',.343*Z-.155*side-.073*X,.343*Z-.155*side+.073*X,.018)
            else:
                m.tube('rubber',.343*Z-.193*side,.343*Z,.019)
            m.tube('frame',.124*Z,.124*Z+.112*side,.087)
    elif i==469:
        plate(m,radius=.199)
    else:
        pull.barbell(m,77)


def dumb_handle(m,key=''):
    m.attach('handle'+key)
    m.tube('rubber',-.082*Y,.082*Y,.017)
    for s in SIDES:
        m.tube('steel',.082*s*Y,.105*Z,.011)


def single_cable(p,g,hub,k='',axis=Y):
    z=unit(hub-g)
    x=unit(np.cross(axis,z))
    p['handle'+k]=frame(g,x,np.cross(z,x),z)
    p['line'+k]=connect(g+.105*z,hub,front=X if abs(z@Y)>.87 else Y)


def curl_pose(i,p,q,active,t):
    if i in PREACHER:
        pull.trunk(82,p,q,active)
    elif i in INCLINED:
        pull.trunk(80,p,q,active)
    elif i in CHEST_PAD or i==447:
        face_down(p,i!=447)
    elif i==448:
        trunk(p,.756*Z,-90)
        press.feet(p,.189,.38)
    elif i==474:
        pull.trunk(81,p,q,active)
    elif i in (475,476):
        seated(p)
    else:
        stand(p,69 if i==492 else 0,.25 if i==492 else 0)
    if i in (511,512):
        q=phase(t,(.02,.305,.18,.34)) if t<.845 else 0
    grips={}
    for s in SIDES:
        side=s*Y
        k=str(s)
        if i in ONE and s!=active:
            resting(p,s,i in (452,492,498))
            continue
        a=shoulder(p,s)
        f=q if i not in ALTERNATE or s==active else 0.
        if i in DOUBLE_CABLE:
            angle=rad((6 if i==434 else 21)+123*f)
            u=side+.079*X+(.25*Z if i==456 else O)
            d=cos(angle)*side+sin(angle)*Z+.21*X
            g=lift(p,s,a,u,d,cos(angle)*Z-sin(angle)*side,Z)
            single_cable(p,g,v(.18,1.259*s,1.747 if i==434 else 2.011),k,X)
            continue
        if i==424:
            g=v(.169+.009*f,.228*s,.809+.55*f)
            grips[s]=reach(p,s,a,g,-X+.102*side,grip_basis(unit(X*f-Z*(1-f)),X*(1-f)+Z*f))
            continue
        base=55 if i in PREACHER else -4 if i in INCLINED else -13 if i==448 else 11
        if i in CHEST_PAD or i in (447,492):base=0
        if i==474:base=-5
        if i==451:f=1-f
        if i==469:base=17
        angle=rad(base+8+(96 if i in PREACHER else 125)*f)
        if i==474:angle=rad(29+106*f)
        if i==419:angle=rad(19+108*f)
        if i==447:angle=rad(8+105*f)
        if i==488:angle=rad(9+106*f)
        if i==448:angle=rad(-3+139*f)
        start=rad(base)
        spread={414:.016,415:.016,418:.024,469:.025,474:.268,508:.250}.get(i,
                     .050 if i in PREACHER else .22 if i in CURL_DB else .119)
        u=sin(start)*X-cos(start)*Z+spread*side
        d=sin(angle)*X-cos(angle)*Z
        palm=cos(angle)*X+sin(angle)*Z
        if i in (405,414,415,418,474,508):
            d=unit(d+{405:-.23,414:-.14,415:-.14,418:-.29,474:-.32,508:.29}[i]*side)
        if i in CURL_DB:
            outward=.169 if i in PREACHER else .267 if i in INCLINED or i in (475,476,448) else .186
            if i==475:outward=.315
            if i==419:
                outward=.182-.882*f
            elif i in (437,476,494):
                outward+=.502*f
            d=unit(d+outward*side)
        if i in (414,415):palm=unit(palm-.47*side)
        if i in (465,466,467,469,493):palm=-palm
        if i in (397,405,419,436,449,463):
            palm=-side
        elif i in (398,425,475,476,494,511,512):
            roll=(1-smooth(f*1.43))*pi*.5
            if i in (511,512):
                roll=pi*(smooth((t-.325)/.18)-smooth((t-.844)/.156))
            palm=palm*cos(roll)-side*sin(roll)
        hint=X*cos(start)+Z*sin(start)
        g=forearm(p,s,a,u,d,palm,hint,d-.365*palm if i==433 else d)
        grips[s]=g
        if i in CURL_DB:
            weight(p,s,g,i in ONE)
        if i in MACHINE_CURL:
            e=p['forearm'+k][:,3]
            pivot=e*v(1,0,1)+side*.343
            axis=unit((g-e)*v(1,0,1))
            p['lever'+k]=frame(pivot,np.cross(Y,axis),Y,axis)
    if i in CURL_DB | DOUBLE_CABLE | MACHINE_CURL:
        return
    center=sum(grips.values())/len(grips)
    if i==497:
        single_cable(p,center,v(1.081,0,.125))
    elif i in LOW_CURL:
        attach(p,grips,v(1.081,0,.125),.311 if i==405 else 0)
    elif i in (414,415):
        z=-unit(p['hand1'][:,0]+p['hand-1'][:,0])
        p['bar']=frame(center,np.cross(Y,z),Y,z)
        if i==415:
            for s in SIDES:
                p['band'+str(s)]=connect(v(.114,.098*s,.018),at(p['bar'],s*.334*Y))
    elif i==469:
        p['plate']=frame(center,p['hand1'][:,2],Y,-p['hand1'][:,0])
    else:
        p['bar']=frame(center)


register(curl_build,curl_pose,'Curl',['biceps'],['forearms'],CURLS,43,10)
PROFILES[451].update(family='Triceps extension',primary_muscles=['triceps'],secondary_muscles=[])
camera({397,419,425,434,456,494,508},21,9)
camera(CHEST_PAD|{447,448},76,15)
camera({451},114,8)
camera({449},59,11)
camera({488},51,12)
camera({448},62,13)
camera({474},12,10)


# Wrist isolation and grip work. Finger joints have their own transforms on
# exercises where the load rolls between the palm and fingertips.
WRISTS={
    411:'Low pulley with short wrist bar',426:'Prone bench and dumbbell',
    427:'Side-lying bench and dumbbell',432:'Straight bar, rolling finger grip',
    457:'Bench and two overhand dumbbells',458:'Bench and overhand bar',
    459:'Bench and underhand bar',460:'Bench and two underhand dumbbells',
    462:'Paired weight plates, smooth faces out',477:'Seat and overhand dumbbells',
    478:'Seat and underhand dumbbells',479:'Seat and one overhand dumbbell',
    480:'Seat and one underhand dumbbell',481:'Seat and underhand barbell',
    482:'Seat and overhand barbell',484:'Low pulley and wide wrist bar',
    496:'Olympic plates, rim grip',501:'Straight bar held behind hips',
    509:'Wrist roller with suspended plate',510:'Straight unloaded bar'
}
WRIST_DB={426,427,457,460,477,478,479,480}
WRIST_PAD={457,458,459,460}
WRIST_SEAT={411,477,478,479,480,481,482,484}
PINCH={462,496}
ROLL={432,459,478,481,496,501}


def kneel(p,lean,x=0):
    hip=v(x,0,.475)
    trunk(p,hip,lean,head=.81*lean,pelvic=.55*lean)
    for s in SIDES:
        h=hip+s*HIPS*Y
        k=h-FEMUR*Z
        leg(p,s,k,k-TIBIA*X,161)


def wrist_build(i,m):
    if i in ROLL:
        for s in SIDES:
            pieces=[part for part in m.parts if part.bone=='hand'+str(s)]
            assert len(pieces)==25
            for j in range(4):
                for k,level in enumerate((0,1,2,0,1)):
                    pieces[1+j*5+k].bone='fingers'+str(level)+'_'+str(s)
    if i in WRIST_SEAT:
        seat(m)
    if i in WRIST_PAD:
        pull.bench(m,.071,.497,.456,.589)
    if i in (426,427):
        pull.bench(m,-.909 if i==427 else -.741,.77,.524,.725 if i==427 else .61)
    if i==427:
        pull.pad(m,v(.472,0,.59),v(.759,0,.59),.287,.14)
    if i in WRIST_DB:
        weights(m,i,.059)
    elif i in PINCH:
        for s in SIDES:
            plate(m,'plate'+str(s),.137 if i==462 else .155)
            if i==462:
                m.tube('rubber',-.008*Z,.008*Z,.14,steps=36)
    elif i in (411,484):
        pulley(m,v(.988,0,.102))
        cable_bar(m,.256 if i==411 else .354)
    elif i in (509,510):
        m.attach('bar')
        half=.303 if i==509 else .623
        m.tube('chrome',-Y*half,Y*half,.022)
        for s in SIDES:
            m.tube('rubber',s*Y*.103,s*Y*.278,.027)
            m.tube('steel',s*Y*(half-.013),s*Y*(half+.009),.037)
        if i==509:
            m.tube('frame',-.052*Y,.052*Y,.046)
            span(m,'cord','band',.008)
            plate(m,radius=.142)
    else:
        pull.barbell(m,77)


def finger_roll(p,s,amount):
    # Rotate each successive phalanx about its own joint, using the shared
    # palm frame for lateral spacing.
    h=p['hand'+str(s)]
    for level,(x,z,degrees) in enumerate([(-.006,-.071,11),(.014,-.112,31),(.048,-.102,36)]):
        pivot=v(x,0,z)
        rot=rotate_y(degrees*amount)
        rot[:,3]=pivot-at(rot,pivot)
        h=compose(h,rot)
        p['fingers'+str(level)+'_'+str(s)]=h


def rotation_pose(i,p,q,s):
    # The supported wrist remains past the pad edge during the quarter-turn.
    side=Y*s
    if i==426:
        face_down(p,height=.524)
        d=X
        # The torso rests on the bench, elbow flexed forward on the support.
        c=.65*Z
        trunk(p,c,70,head=118,neck=83,pelvic=90)
        a=shoulder(p,s)
        u=.62*X-Z
        reach(p,-s,shoulder(p,-s),v(.633,-s*.033,.576),.34*X-side,grip_basis(side,-Z))
    else:
        c=.758*Z
        r=frame(c,-side,-s*Z,X)
        p.update(pelvis=r,spine=r,neck=frame(c+.516*X,-side,-s*Z,X),
                 head=frame(c+.631*X-.018*side,-side,-s*Z,X))
        for j in SIDES:
            h=at(r,HIPS*j*Y)
            k=h-FEMUR*unit(X+.199*Z-.19*side)
            ankle=k-TIBIA*unit(X+.042*Z+.182*side)
            segment(p,'thigh'+str(j),h,k,-side)
            segment(p,'shin'+str(j),k,ankle,-side)
            p['foot'+str(j)]=frame(ankle,-side,-s*Z,X)
        a=shoulder(p,s)
        u=.19*X-side+.02*Z
        d=X
        reach(p,-s,shoulder(p,-s),c+.146*Z-.095*side,-X+Z,grip_basis(-X,-Z))
    angle=rad((86 if i==427 else -86)*q)
    palm=-side*cos(angle)+Z*sin(angle)
    g=lift(p,s,a,u,d,palm,X)
    weight(p,s,g,True)
    # Anatomical pronation/supination also rotates the forearm mesh.
    key='forearm'+str(s)
    f=p[key]
    p[key]=frame(f[:,3],p['hand'+str(s)][:,0],p['hand'+str(s)][:,1],-X)


def wrist_pose(i,p,q,active,t):
    if i in (426,427):
        rotation_pose(i,p,q,active)
        return
    if i in WRIST_SEAT:
        seated(p,36,.202)
    elif i in WRIST_PAD:
        kneel(p,47,-.076)
    else:
        stand(p)
    grips={}
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        if i in ONE and s!=active:
            resting(p,s,True)
            continue
        if i in PINCH or i in (432,501):
            angle=rad(-16 if i==501 else 13 if i==432 else 2)
            u=sin(angle)*X-cos(angle)*Z+(.438 if i in PINCH else .129)*side
            d=unit(u+.074*X)
            palm=-side if i in PINCH else -X if i==501 else X
            if i==462:
                a+=q*.014*Z
            flex=.84*q if i==501 else .102*q if i in ROLL else 0
            g=forearm(p,s,a,u,d,palm,X,unit(d+flex*palm))
            if i in PINCH:
                z=s*Y
                p['plate'+str(s)]=frame(g-(.131 if i==462 else .157+.042*(1-q))*Z,X,np.cross(z,X),z)
        elif i in (509,510):
            # Regrip alternately while keeping the bar's axis in place.
            wave=s*sin(t*pi*(12 if i==509 else 8))
            g=v(.594,s*.192,1.408)
            hand=grip_basis(X+.43*wave*Z,-Z)
            reach(p,s,a,g,-X-Z,hand)
        else:
            down=i in (457,458,477,479,482)
            w=rad(-27+64*q)
            d=cos(w)*X+sin(w)*Z
            palm=(cos(w)*Z-sin(w)*X)*(-1 if down else 1)
            u=(-.126 if i in WRIST_PAD else -.198)*X-Z
            e=a+UPPER*unit(u)
            wrist=e+FORE*unit(X-(.29 if i==411 else .15 if i==484 else 0)*side)
            g=place_arm(p,s,a,e,wrist,grip_basis(d,palm),X)
            if i in WRIST_DB:
                weight(p,s,g,i in ONE)
        if i in ROLL:
            finger_roll(p,s,1-q)
            if i!=496:
                g=g-(1-q)*p['hand'+str(s)][:,2]*.038
                if i==478:
                    weight(p,s,g)
        grips[s]=g
    if i in WRIST_DB|PINCH:
        return
    if i in (411,484):
        attach(p,grips,v(.988,0,.102))
    else:
        c=(grips[-1]+grips[1])*.5
        p['bar']=frame(c)
        if i==509:
            load=c-(1.051-.809*q)*Z
            p['cord']=connect(c,load)
            p['plate']=frame(load)
            p['bar']=rotate_y(1020*q,c)


register(wrist_build,wrist_pose,'Wrist and grip',['forearms'],[],WRISTS,66,19,3.6)
camera({426},47,28)
camera({427},-52,21)
camera({432,462,496},31,7)
camera({501},142,9)
camera({509,510},46,11)
PROFILES[509].update(seconds=7.8)


# Bench and floor work. The same elbow arc can drive a free weight, cable
# or elastic, while bench angle, hand orientation and endpoint vary.
BENCHES={
 399:'Flat bench and two anchored bands',401:'Bench press, barbell and chest boards',
 406:'Incline bench and low cable',407:'Flat bench and low cable',
 413:'Transverse bench and one dumbbell',416:'Flat bench and close-grip EZ bar',
 420:'Decline bench and close barbell',421:'Decline bench and neutral dumbbells',
 422:'Decline bench and EZ bar',430:'Flat bench and pronated dumbbells',
 431:'Flat bench and EZ bar',435:'Incline bench and barbell',
 439:'Flat bench and straight bar',441:'Flat bench and low cable rope',
 442:'Low cable, floor and foot brace',443:'Flat bench and overhead pulley',
 444:'Long bench and narrow barbell',445:'Short bench and barbell',
 446:'Flat bench and neutral dumbbells',453:'Floor and center-grip barbell',
 454:'Flat bench and one pronated dumbbell',455:'Flat bench and one supinated dumbbell',
 470:'Bench press with reverse grip',486:'Flat bench on Smith rails',
 503:'Flat bench and two flared dumbbells',519:'Flat bench and barbell',
 521:'Incline bench and high cable'
}
BENCH_DB={421,430,446,454,455,503}
BENCH_EZ={416,422,431}
BENCH_HUB={406:v(-1.216,0,.235),407:v(-1.209,0,.245),441:v(-1.28,0,.132),
           442:v(1.244,0,.151),443:v(-.552,0,1.684),521:v(-1.08,0,1.953)}
PRESSES={401,413,416,439,445,453,470,486}


def bench_key(i):
    return 48 if i in (420,421,422) else 46 if i in (406,435,521) else 45


def smith(m,x,height=1.581,half=.412):
    m.attach('root')
    for s in SIDES:
        base=v(x,s*half,.034)
        m.beam('frame',base-.24*X,base+.24*X,.128,.068)
        m.tube('steel',base,base+height*Z,.021)
        m.beam('frame',base-.134*X,base-.134*X+height*Z,.068,.061)
        m.beam('frame',base-.18*X+height*Z,base+.048*X+height*Z,.096,.057)
        m.attach('bar')
        m.tube('frame',s*half*Y-.079*Z,s*half*Y+.079*Z,.047)
        m.attach('root')


def bench_build(i,m):
    if i==413:
        pull.bench(m,-.741,-.435,.407,.766)
        dumbbell(m,'weight',.096)
        return
    if i==442:
        m.beam('frame',v(.968,-.257,.029),v(.968,.257,.029),.198,.057)
        for s in SIDES:
            m.beam('pad',v(.967,s*.132,.051),v(.967,s*.132,.335),.168,.064)
    elif i in (443,445):
        pull.bench(m,-.561,.192,.434,.314)
    elif i!=453:
        press.make_bench(bench_key(i),m)
    if i==401:
        for j in range(3):
            m.beam('trim',v(-.527,0,.711+j*.034),v(-.267,0,.711+j*.034),.178,.032)
    if i in BENCH_DB:
        weights(m,i,.062)
    elif i in BENCH_EZ:
        ez_bar(m,.174)
    elif i in BENCH_HUB:
        hub=BENCH_HUB[i]
        if i==443:
            top=hub-.594*X
            pulley(m,hub,top=top,base=v(top[0],0,.034))
        else:
            pulley(m,hub)
        if i==441:
            rope(m)
        else:
            cable_bar(m)
    elif i==399:
        for s in SIDES:
            m.attach('root')
            m.tube('steel',v(-.666,s*.117,.05),v(-.666,s*.269,.05),.019)
            span(m,'band'+str(s),'band',.011)
            dumb_handle(m,str(s))
    else:
        pull.barbell(m,77)
        if i==486:
            smith(m,-.312)


def floor_supine(p,straight=False):
    c=.125*Z
    trunk(p,c,-90)
    if straight:
        for s in SIDES:
            h=c+s*HIPS*Y
            k=h+FEMUR*X
            leg(p,s,k,k+TIBIA*X,-90)
    else:
        press.feet(p,.172,.398)


def press_arm(i,p,s,a,q,tilt):
    side=s*Y
    width={401:.371,413:.049,416:.174,439:.217,445:.162,453:.334,470:.218,486:.185,420:.173}[i]
    palm=-X if i==470 else -side if i==413 else X
    if i==416:
        palm=unit(X-.47*side)
    endx={486:-.312,413:a[0],470:a[0]-.024}.get(i,a[0]+.024)
    hand=grip_basis(Z,palm)
    # Place lockout on the actual wrist reach sphere, including the grip offset.
    top=v(endx,width*s,a[2])
    delta=top-a-hand[:,:3]@GRIP
    top[2]+=.078+sqrt(.579**2-delta[:2]@delta[:2])
    bottom=at(p['spine'],v(.17,width*s,.266))
    if i==401:
        bottom=v(-.337,width*s,.807)
    elif i==439:
        bottom=v(-.538,width*s,.807)
    elif i==445:
        bottom=v(-.566,width*s,.801)
    elif i==470:
        bottom=v(-.348,width*s,.697)
    elif i==486:
        bottom=v(-.312,width*s,.717)
    elif i==453:
        bottom=v(-.325,width*s,.393)
    elif i==413:
        bottom=v(-.363,width*s,.836)
    # Elbows track down and toward the hips, clear of the head and bench.
    flare={401:1.18,413:.8,439:.33,445:.43,453:.89}.get(i,.402)
    pole=X+flare*side-Z*(.09 if i in (439,445) else .82)
    if i==420:
        # The press and the lying extension share the same lockout, down
        # to the 5 degree elbow bend and wrist angle. Keep the elbows tucked.
        start=rotate_y(-5)
        direction=rotate_y(-5*(1-q))
        hand=grip_basis(direction[:,2],direction[:,0])
        top=a+UPPER*Z+FORE*start[:,2]+grip_basis(start[:,2],start[:,0])[:,:3]@GRIP
        pole=X+.28*q*side
    return reach(p,s,a,(1-q)*top+q*bottom,pole,hand)


def bench_motion(i,p,q,active,time):
    if i in (442,453):
        floor_supine(p,i==442)
    elif i==413:
        legs.bridge(p,28,.5)
        p.pop('bar')
    else:
        bench_pose(p,bench_key(i))
    if i==420:
        # One narrow press followed by one isolated elbow extension.
        q=phase(2*time,(.038,.394,.094,.474))
    if i==470:
        q=phase(time,(.045,.607,.06,.288))
    grips={}
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        if i in ONE and s!=active:
            if i==453:
                lift(p,s,a,.73*X+side-.137*Z,X+.56*side-.107*Z,-Z)
            else:
                g=shoulder(p,active)+.234*Z+.063*side
                reach(p,s,a,g,X+.182*Z,grip_basis(-side,-X))
            continue
        if i in PRESSES or (i==420 and time<.5):
            g=press_arm(i,p,s,a,q,bench_key(i))
        elif i==442:
            angle=rad(17+121*q)
            d=X*cos(angle)+Z*sin(angle)
            g=lift(p,s,a,X+.13*side,d,-X*sin(angle)+Z*cos(angle),Z)
        elif i in (519,521):
            angle=rad((7+104*q) if i==519 else (-77+128*q))
            d=Z*cos(angle)-X*sin(angle)
            u=Z*cos(angle-.243)-X*sin(angle-.243)+(.24 if i==519 else .18)*side
            g=lift(p,s,a,u,d,np.cross(Y,d),np.cross(Y,d))
        elif i==503:
            # Dumbbell axes remain vertical as the ends approach the pecs.
            grip=v(a[0]+.032,s*(.159-.058*q),a[2]+.641-.39*q)
            g=reach(p,s,a,grip,side-.148*X,grip_basis(Z-q*.78*side,X))
        else:
            base={406:18,435:19,441:15,444:28,443:0,420:0}.get(i,3)
            angle=rad(base+5+({443:96,444:99,406:100,435:100,441:103}.get(i,108))*q)
            d=cos(angle)*Z-sin(angle)*X
            u=cos(rad(base))*Z-sin(rad(base))*X
            palm=np.cross(Y,d)
            if i in (443,455):palm=-palm
            if i in (421,446,441,399):palm=-side
            if i in BENCH_EZ:
                palm=unit(palm-.47*side)
                u=u-.018*side
            if i in BENCH_DB:
                u=u+.291*side
            if i in (444,443):u=u-.133*side
            if i==441:d=d+(.017-.251*q)*side
            g=lift(p,s,a,u,d,palm,-X if i==420 else -X-.35*side)
        grips[s]=g
        if i in BENCH_DB:
            weight(p,s,g,i in ONE)
        elif i==399:
            anchor=v(-.666,.202*s,.05)
            single_cable(p,g,anchor,str(s),X)
            p['band'+str(s)]=p.pop('line'+str(s))
    if i in BENCH_DB or i==399:
        return
    c=sum(grips.values())/len(grips)
    if i in BENCH_HUB:
        attach(p,grips,BENCH_HUB[i],.315 if i==441 else 0)
    elif i==413:
        p['weight']=frame(c-.028*Z,X,Z,-Y)
    elif i in BENCH_EZ:
        z=-unit(p['hand1'][:,0]+p['hand-1'][:,0])
        p['bar']=frame(c,np.cross(Y,z),Y,z)
    else:
        p['bar']=frame(c)


register(bench_build,bench_motion,'Triceps extension',['triceps'],[],BENCHES,111,16)
for i in PRESSES|{420}:
    PROFILES[i].update(family='Bench press',secondary_muscles=['chest','shoulders'])
for i in (401,413,453):
    PROFILES[i].update(primary_muscles=['chest'],secondary_muscles=['triceps','shoulders'])
PROFILES[453].update(unilateral=['chest','triceps','shoulders'])
for i in (442,443):
    PROFILES[i].update(family='Cable curl',primary_muscles=['biceps'],secondary_muscles=['forearms'])
for i in (519,521):
    PROFILES[i].update(family='Pullover',primary_muscles=['lats'],secondary_muscles=['chest','shoulders','triceps'] if i==519 else ['triceps'])
PROFILES[420].update(seconds=7.8,work=.226)
PROFILES[470].update(work=.675)
camera({401,413,453},57,24)
camera({442,443},62,21)
camera({503},16,27)
camera({519,521},125,12)


EXTENSIONS={
 408:'Single high handle, underhand',410:'Low cable behind, rope overhead',
 412:'Flat bench and hanging chain handles',423:'Seated lever dip machine',
 428:'Seat and one overhead dumbbell',440:'Kneeling high cable and rope',
 468:'High pulley with reverse-grip bar',472:'Seat and one dumbbell, hinged',
 473:'Seat and two dumbbells, hinged',483:'Seat and one vertical dumbbell',
 485:'Pull sled and two straps',487:'Resistance band on floor anchor',
 489:'One dumbbell, hip hinge',490:'Two dumbbells, hip hinge',
 495:'Low cable behind, single handle',499:'Standing, one overhead dumbbell',
 500:'Overhead straight bar',502:'Towel with partner resistance',
 504:'High pulley behind, overhead rope',505:'High pulley and angled V-bar',
 513:'Kettlebell held by the horns'
}
TRICEP_HUB={408:v(.806,0,2.019),410:v(-.919,0,.138),440:v(-1.076,0,1.79),
            468:v(.806,0,2.019),495:v(-.719,0,.104),504:v(-1.159,0,1.695),
            505:v(.891,0,2.034)}
KICKBACK={472,473,489,490}
EXT_DB=KICKBACK|{428,499}


def partner(m):
    helper=Model()
    body.build(helper,False)
    for part in helper.parts:
        part.bone='helper_'+part.bone
        if part.material not in ('rubber','shoe','sole'):
            part.material='frame'
        m.parts.append(part)


def assist(p,origin,targets):
    other={}
    stand(other,9,.078)
    for s in SIDES:
        g=targets[s]-origin
        reach(other,s,shoulder(other,s),g,-X-Z,grip_basis(X,-s*Y))
    for key,b in other.items():
        b=b.copy()
        b[:,3]+=origin
        p['helper_'+key]=b


def sled(m):
    m.attach('sled')
    for s in SIDES:
        m.beam('steel',v(-.246,s*.166,.036),v(.246,s*.166,.036),.052,.069)
    m.beam('frame',v(0,-.196,.047),v(0,.196,.047),.337,.08)
    m.tube('chrome',.071*Z,.395*Z,.024)
    for j in range(4):
        m.tube('rubber',(.088+.044*j)*Z,(.127+.044*j)*Z,.186,steps=36)
    for s in SIDES:
        span(m,'strap'+str(s),'band',.009)


def move_sled(p,grips,length):
    g=grips[1]
    x=g[0]-sqrt(length**2-(g[2]-.076)**2-(g[1]-.166)**2)
    p['sled']=frame(x*X)
    for s in SIDES:
        p['strap'+str(s)]=connect(v(x,s*.166,.076),grips[s])


def extension_build(i,m):
    if i in (423,428,472,473,483):
        seat(m)
    if i in EXT_DB:
        weights(m,i,.061)
    if i==483:
        dumbbell(m,'weight',.094)
    if i==412:
        press.make_bench(45,m)
        for s in SIDES:
            m.attach('chain'+str(s))
            m.tube('rubber',-.079*Y,.079*Y,.017)
            for d in SIDES:
                m.tube('chrome',d*.078*Y,-.104*Z,.009)
            for j in range(9):
                c=-(.115+.052*j)*Z
                side=(X if j%2 else Y)*.017
                for sign in SIDES:
                    m.tube('steel',c+.031*Z,c+sign*side,.008)
                    m.tube('steel',c+sign*side,c-.031*Z,.008)
    if i in TRICEP_HUB:
        pulley(m,TRICEP_HUB[i])
        if i in (408,495):
            dumb_handle(m)
        elif i in (410,440,504):
            rope(m)
        elif i==468:
            cable_bar(m)
        else:
            m.attach('handle')
            for s in SIDES:
                d=s*Y-.465*Z
                m.tube('steel',O,d*.212,.018)
                m.tube('rubber',d*.082,d*.196,.021)
                m.tube('frame',d*.201,d*.223,.036)
    if i==423:
        pull.pad(m,v(-.139,0,.46),v(-.139,0,.98),.279)
        for s in SIDES:
            e=v(-.31,s*.354,.671)
            m.attach('root')
            m.beam('frame',e,e-.629*Z,.065,.062)
            m.beam('frame',e-.629*Z,v(.279,s*.354,.042),.114,.083)
            m.tube('steel',e-.052*Y,e+.052*Y,.069)
            m.attach('lever'+str(s))
            m.beam('steel',O,.454*Z,.051,.054)
            m.tube('rubber',.454*Z,.454*Z-.161*s*Y,.018)
            m.tube('rubber',.17*Z,.17*Z+.085*s*Y,.091)
    if i==485:
        sled(m)
    if i==487:
        m.beam('frame',v(-.713,-.327,.034),v(-.713,.327,.034),.198,.067)
        for s in SIDES:
            span(m,'band'+str(s),'band',.011)
    if i==500:
        pull.barbell(m,77)
    if i==502:
        partner(m)
        for s in SIDES:
            span(m,'towel'+str(s),'trim',.022)
    if i==513:
        core.bell(m,'bell')


def extension_pose(i,p,q,active,t):
    if i==487:
        q=phase(t,(.066,.201,.086,.647))
    if i in (472,473):
        pull.trunk(81,p,q,active)
        trunk(p,p['pelvis'][:,3],61,head=49,pelvic=21)
    elif i in (423,428,483):
        seated(p)
    elif i==412:
        bench_pose(p)
    elif i==440:
        kneel(p,36)
    elif i in KICKBACK:
        stand(p,71,.27)
    elif i in (408,468,505):
        stand(p,9,.084)
    else:
        stand(p,23 if i==504 else 8 if i in (410,485,487) else 0,.15 if i==504 else 0)
    if i==485:
        trunk(p,.892*Z,8,head=6,pelvic=4)
    if i==504:
        # Staggered feet resist the pull from the high outlet behind the body.
        trunk(p,.871*Z,23,head=13,pelvic=8)
        press.feet(p,.163,.197)
        h=p['pelvis'][:,3]-HIPS*Y
        a=v(-.227,-.163,.09)
        leg(p,-1,ik(h,a,X,FEMUR,TIBIA),a,0)
    grips={}
    for s in SIDES:
        side=s*Y
        k=str(s)
        a=shoulder(p,s)
        if i in ONE and s!=active:
            resting(p,s,i in (472,489,428))
            continue
        if i in KICKBACK:
            d=-cos(rad(88*q))*Z-sin(rad(88*q))*X
            spread=.78 if i in (472,473) else .415
            g=lift(p,s,a,-X+spread*side,d+side*(.47 if i in (472,473) else .04),-side,-Z)
        elif i in (408,468,505):
            angle=rad(111-96*q)
            d=sin(angle)*X-cos(angle)*Z
            u=.128*X-Z+.096*side
            palm=-np.cross(Y,d)
            if i==505:
                d=unit(d-.201*side)
                palm=unit(np.cross(Y,d)-.27*side)
            g=lift(p,s,a,u,d,palm,X-.22*side)
        elif i==423:
            # Handles travel on a single rigid arc around the seat pivot.
            pivot=v(-.31,s*.354,.671)
            d=rotate_y(60+54*q)[:,2]
            p['lever'+k]=frame(pivot,np.cross(Y,d),Y,d)
            g=pivot+.454*d-side*.087
            reach(p,s,a,g,-X+.28*side,grip_basis(-Z,-X))
        elif i==412:
            angle=rad(6+96*q)
            d=cos(angle)*Z-sin(angle)*X
            g=lift(p,s,a,Z+.52*side,d+.09*side,np.cross(Y,d),-X)
            p['chain'+k]=frame(g)
        elif i==483:
            angle=rad(13+114*q)
            d=cos(angle)*Z-sin(angle)*X
            g=lift(p,s,a,Z-.216*X-.175*side,d-.158*side,-side,-X-.216*Z-.5*side)
        else:
            # Cable variations begin loaded, free weights begin overhead.
            loaded=i in TRICEP_HUB or i in (485,487,502)
            lean={504:45,440:52,485:31,487:15,410:15}.get(i,0)
            f=1-q if loaded else q
            theta=rad(lean-(9+115*f))
            u=rotate_y(lean)[:,2]
            d=sin(theta)*X+cos(theta)*Z
            palm=-side
            if i in (410,440,485,487,502,504):
                d=d+(.208-.387*f)*side
            if i in (428,495,499):
                u=u+.183*side
                d=d-.181*f*side
            if i==500:
                palm=np.cross(Y,d)
            if i==513:
                u=u-.187*side
                d=d-.157*side
            g=lift(p,s,a,u,d,palm,-X-.26*side)
            if i==487:
                p['band'+k]=connect(v(-.713,s*.255,.061),g)
        grips[s]=g
        if i in EXT_DB:
            weight(p,s,g,i in ONE)
    c=sum(grips.values())/len(grips)
    if i in TRICEP_HUB:
        hub=TRICEP_HUB[i]
        if i in (408,495):
            single_cable(p,c,hub)
        elif i==505:
            p['handle']=frame(c+.066*Z)
            p['line']=connect(c+.066*Z,hub)
        else:
            attach(p,grips,hub,.356 if i!=468 else 0)
    elif i==485:
        move_sled(p,grips,2.302)
        # The camera tracks the torso. Walk forward on the return, leaving
        # the sled in place and both straps taut. These are the two sled
        # positions from the strap solve at full extension and full flexion.
        end,start=-.95188037,-1.79555579
        distance=end-start
        progress=(end-p['sled'][0,3])/distance if t>.495 else 0
        for s in SIDES:
            if s<0:
                step=smooth(progress/.29)+smooth((progress-.71)/.29)
                x=.5*step
            else:
                step=smooth((progress-.235)/.53)
                x=step
            ankle=v((x-progress)*distance,.14*s,.09+.089*sin(pi*step)**2)
            hip=p['pelvis'][:,3]+s*HIPS*Y
            leg(p,s,ik(hip,ankle,X,FEMUR,TIBIA),ankle,0)
    elif i==483:
        p['weight']=frame(c-.029*Z-.055*X,X,Z,-Y)
    elif i==500:
        p['bar']=frame(c)
    elif i==502:
        # Keep each towel taut while the partner yields at the elbows.
        targets={s:g-.838*unit(g-v(-.735+.119*q,s*.179,1.065+.152*q)) for s,g in grips.items()}
        assist(p,-1.083*X,targets)
        for s in SIDES:
            p['towel'+str(s)]=connect(targets[s],grips[s])
    elif i==513:
        d=rotate_y(38-24*q)
        p['bell']=frame(c-.022*X,d[:,0],Y,d[:,2])


register(extension_build,extension_pose,'Triceps extension',['triceps'],[],EXTENSIONS,122,9)
for i in (495,499):
    PROFILES[i].update(secondary_muscles=['shoulders'],unilateral=['triceps','shoulders'])
PROFILES[423].update(family='Dip',secondary_muscles=['shoulders','chest'])
PROFILES[487].update(seconds=2.5,work=.303)
camera({505},50,13)
camera({472,489},41,15)
camera({483,513},139,8)
camera({440,485,502,504},103,9)


SUPPORTS={
 402:'Fixed high bar, feet on floor',403:'Floor, forearm plank',
 404:'One kettlebell, inverted catch',417:'One dumbbell on the floor',
 438:'Fixed low bar, narrow grip',461:'Parallel bars',464:'Floor, close palms',
 471:'Suspended rings',507:'Flat bench and lap plate'
}


def fixed_bar(m,x,h,width=.544):
    m.attach('root')
    press.stand(m,x,h,width)
    a=v(x,0,h)
    m.tube('chrome',a-width*Y,a+width*Y,.018)


def rings(m,h):
    for s in SIDES:
        tag=str(s)
        m.attach('ring'+tag)
        for j in range(24):
            a=j*pi/12
            b=a+pi/12
            r=.101
            m.tube('trim',r*(sin(a)*X+(1-cos(a))*Z),r*(sin(b)*X+(1-cos(b))*Z),.014)
        span(m,'strap'+tag,'rubber',.014)
    m.attach('root')
    m.tube('frame',v(0,-.587,h),v(0,.587,h),.035)


def suspended(p,s,g,h):
    p['ring'+str(s)]=frame(g)
    p['strap'+str(s)]=connect(g+.202*Z,v(0,.269*s,h))


def support_build(i,m):
    if i==402:
        fixed_bar(m,1.564,.854)
    if i==438:
        fixed_bar(m,1.164,.53)
    if i==404:
        core.bell(m,'bell')
    if i==417:
        c=v(1.258,0,.086)
        m.tube('chrome',c-.167*Y,c+.167*Y,.017)
        for s in SIDES:
            m.tube('rubber',c+s*.129*Y,c+s*.197*Y,.086,steps=12)
            m.tube('steel',c+s*.196*Y,c+s*.21*Y,.028)
    if i==461:
        fixture=press.model(89)
        m.parts.extend(part for part in fixture.parts if part.bone=='root')
    if i==471:
        rings(m,2.34)
    if i==507:
        press.box(m,-.448,.424,.458,.83)
        plate(m,radius=.141)


def push_body(p,height,stance=HIPS):
    ankle=.218*Z
    z=(height-ankle[2])/(FEMUR+TIBIA+.493)
    d=unit(v(sqrt(1-z*z),0,z))
    angle=90-np.rad2deg(np.arcsin(z))
    trunk(p,ankle+(FEMUR+TIBIA)*d,angle,head=angle-15)
    for s in SIDES:
        foot=ankle+s*stance*Y
        if stance==HIPS:
            leg(p,s,foot+TIBIA*d,foot,90)
        else:
            hip=p['pelvis'][:,3]+s*HIPS*Y
            leg(p,s,ik(hip,foot,Z,FEMUR,TIBIA),foot,90)


def support_motion(i,p,q,active,t):
    if i in (461,471):
        press.dip_pose(89,p,q)
        if i==471:
            for s in SIDES:
                g=v(.005,.269*s,press.DIP_HEIGHT)
                suspended(p,s,g,2.34)
        return
    if i==507:
        press.bench_dip(p,q)
        h=p['pelvis'][:,3]
        d=unit(p['shin1'][:,3]-v(0,HIPS,0)-h)
        n=np.cross(d,Y)
        p['plate']=frame(h+.216*d+.124*n,d,Y,n)
        return
    if i==404:
        load=1-phase(t,(.018,.299,.248,.435))
        c=v(-.16*load,0,.933-.106*load)
        trunk(p,c,43*load,head=30*load,pelvic=18*load)
        for s in SIDES:
            side=s*Y
            core.planted(p,s,v(0,.202*s,.09),rotate_y(0),X+side*.314)
            if s!=active:
                resting(p,s)
                continue
            a=shoulder(p,s)
            g=a+v(-.118+.374*q+.256*sin(pi*q),s*(-.173+.192*q),-.603+.718*q)
            d=unit(-cos(pi*q)*Z+sin(pi*q)*X)
            palm=unit(cos(pi*q)*X+sin(pi*q)*Z)
            reach(p,s,a,g,-X-.502*Z+.286*side,grip_basis(d,palm))
            p['bell']=frame(g,palm,Y,-d)
        return
    height={402:1.134-.376*q,403:.365+.176*q,417:.728-.423*q,
            438:1.132-.335*q,464:.59-.361*q}[i]
    push_body(p,height)
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        if i==403:
            wrist=v(1.567,.191*s,.026)
            press.arm(p,s,frame(wrist,-Z,-Y,-X),-X-Z)
        elif i==464:
            wrist=v(1.299,.086*s,.026)
            press.arm(p,s,frame(wrist,-Z,-Y,-X),-X+.225*side)
        else:
            x,h,w={402:(1.564,.854,.184),417:(1.258,.086,.065),438:(1.164,.53,.093)}[i]
            grip=v(x,w*s,h)
            direction=unit((X-.14*Z) if i==402 else (-Z+.109*X))
            reach(p,s,a,grip,-X-Z*(1.218 if i==402 else .03)+.201*side,
                  grip_basis(direction,-X-Z))


register(support_build,support_motion,'Bodyweight press',['triceps'],['chest','shoulders'],SUPPORTS,114,11)
PROFILES[404].update(family='Clean',primary_muscles=['forearms'],secondary_muscles=['biceps','shoulders','glutes'],
                     unilateral=['forearms','biceps','shoulders'])
for i in (461,471,507):PROFILES[i].update(family='Dip')
camera({404},64,9)
camera({507},58,22)
camera({417,438,464},55,18)
camera({471},133,10)


ROWS={
 514:'Two kettlebells, alternating rows',515:'Two kettlebells, plank position',
 516:'One-arm landmine, grip behind plates',517:'Landmine, stacked grip',
 518:'Two dumbbells, neutral grip',522:'Incline pad and two dumbbells',
 527:'Incline pad and wide straight bar',535:'High flat bench and cambered bar',
 536:'Incline pad and T-bar',537:'Incline pad and two dumbbells, arms straight',
 542:'One kettlebell, free hand supported',543:'One-arm landmine, collar grip',
 544:'Power rack with low band anchors',545:'Power rack and barbell on pins',
 546:'Straight bar, underhand grip',555:'Bar on Smith rails',
 556:'Straight bar with bench support',558:'Two kettlebells, simultaneous rows'
}
ROW_KB={514,515,542,558}
ROW_DB={518,522,537}
LANDMINE={516,517,536,543}
RACK={544,545}


def row_build(i,m):
    if i in (522,537):
        prone(m,True)
    if i==535:
        pull.bench(m,-.736,.375,.824,.296)
    if i in (527,536):
        # Outboard rails keep the center free for a moving T-bar shaft.
        r=rotate_y(57,v(-.227,0,.829))
        a,b=[at(r,v(.161,0,z)) for z in (.074,.365)]
        pull.pad(m,a,b,.279)
        for s in SIDES:
            foot=v(-.121,s*.392,.046)
            m.beam('frame',foot-.236*X,foot+.326*X,.089,.089)
            m.beam('steel',foot,a+.392*s*Y,.052,.051)
            m.beam('frame',a+.392*s*Y,a,.05,.046)
    if i in ROW_KB:
        for s in (SIDES if i!=542 else (0,)):
            core.bell(m,'bell'+str(s))
    elif i in ROW_DB:
        weights(m,i,.069)
    elif i in LANDMINE:
        m.attach('base')
        m.beam('frame',-.178*Y-.064*Z,.178*Y-.064*Z,.163,.06)
        m.tube('rubber',-.071*Y,.071*Y,.077)
        m.attach('pivot')
        m.tube('chrome',O,1.783*X,.017)
        if i==536:
            m.tube('steel',v(1.24,-.314,.034),v(1.24,.314,.034),.022)
            for s in SIDES:
                m.tube('rubber',v(1.17,s*.288,.034),v(1.326,s*.288,.034),.018)
        if i==543:
            m.tube('steel',1.24*X,1.43*X,.033)
        start=1.551 if i==536 else 1.441
        for j in range(2):
            m.tube('rubber',(start+.049*j)*X,(start+.049*j+.047)*X,.122,steps=32)
        m.tube('steel',(start+.098)*X,(start+.134)*X,.049)
    elif i==535:
        m.attach('bar')
        m.tube('steel',-.208*Y-.126*Z,.208*Y-.126*Z,.018)
        for s in SIDES:
            side=s*Y
            m.tube('steel',.202*side-.127*Z,.269*side,.018)
            m.tube('chrome',.262*side,.802*side,.018)
            m.tube('rubber',.561*side,.621*side,.172,steps=40)
            m.tube('steel',.619*side,.733*side,.035)
    else:
        pull.barbell(m,55)
    if i in RACK:
        temp={}
        legs.hinge(temp,22,.32)
        bar=temp['bar'][:,3]
        m.attach('root')
        for s in SIDES:
            side=s*Y
            base=v(bar[0],.45*s,.04)
            m.beam('frame',base-.31*X,base+.31*X,.092,.08)
            for d in SIDES:
                pole=base+d*.252*X
                m.beam('steel',pole,pole+1.23*Z,.062,.056)
            pin=bar+.45*side-.045*Z
            m.tube('frame',pin-.278*X,pin+.278*X,.029)
            if i==544:
                m.tube('chrome',base,base+.234*side,.018)
                span(m,'band'+str(s),'band',.011)
                m.attach('root')
    if i==555:
        smith(m,.235,1.39,.54)
    if i==556:
        m.attach('root')
        pull.bench(m,.202,.516,.461,.743)


def rack_row(p,i,q):
    legs.hinge(p,22,.32+.68*q)
    if i==544:
        for s in SIDES:
            b=p['bar'][:,3]+s*.64*Y
            p['band'+str(s)]=connect(v(.18,s*.64,.049),b)


def row_motion(i,p,q,active,t):
    if i in RACK:
        rack_row(p,i,q)
        return
    if i in (522,527,535,536,537):
        face_down(p,i!=535)
    elif i==515:
        c=v(.689,0,.655)
        trunk(p,c,60,head=67)
        for s in SIDES:
            foot=v(-.015,s*.281,.218)
            hip=c+s*HIPS*Y
            leg(p,s,ik(hip,foot,Z,FEMUR,TIBIA),foot,90)
    else:
        tilt={514:71,516:62,517:60,518:75,542:62,543:69,
              546:69,555:68,556:59,558:70}[i]
        stand(p,tilt,.304 if i in LANDMINE else .265)
    if i in LANDMINE:
        base=v(-.98 if i==536 else -.931,
               active*(.333 if i==543 else .274) if i in ONE else 0,.094)
        p['base']=frame(base)
        start={516:18.2,517:20.5,536:16.3,543:15.3}[i]
        end={536:30.9,517:30.58}.get(i,35.6)
        p['pivot']=rotate_y(-(start+(end-start)*q),base)
    grips={}
    for s in SIDES:
        side=s*Y
        if i in ONE and s!=active:
            resting(p,s,True)
            continue
        f=q if i not in ALTERNATE or s==active else 0.
        a=shoulder(p,s)
        if i==515:
            g=v(1.086-.138*f,s*.283,.256+.403*f)
            reach(p,s,a,g,-X+.185*side,grip_basis(-Z,-side))
        elif i in LANDMINE:
            target={516:v(1.261,0,0),517:v(1.258+.048*s,0,0),
                    536:v(1.24,s*.288,.034),543:v(1.319,0,0)}[i]
            g=at(p['pivot'],target)
            reach(p,s,a,g,-X+(.628 if i==517 else .313)*side,grip_basis(-p['pivot'][:,2],-side))
        elif i==537:
            a=a+p['spine'][:,0]*(.031-.071*q)+side*(.007-.044*q)
            g=lift(p,s,a,-Z+.397*side,-Z+.374*side+.032*X,-side,X)
        else:
            a+=p['spine'][:,0]*(.024-.049*f)
            x=a[0]-.124*f
            width=.31 if i in ROW_DB|ROW_KB else .389 if i in (527,535) else .238
            z=a[2]-.634+(.402 if i not in (535,527) else .376)*f
            if i==527:
                z+=.024*(1-f)-.035*f
                x+=.105*f
            if i==535:
                z=.326+.455*f
                x=.537-.127*f
            if i==555:x=.235
            if i==556:
                z=.476+.405*f
                x=.346-.079*f
            if i==542:x-=.034*f
            g=v(x,width*s,z)
            palm=-side if i in ROW_KB|ROW_DB else X if i==546 else -X
            pole=-X+(.973 if i in (527,535) else .244)*side
            reach(p,s,a,g,pole,grip_basis(-Z,palm))
        grips[s]=g
        if i in ROW_DB:
            weight(p,s,g)
        if i in ROW_KB:
            p['bell'+str(0 if i==542 else s)]=frame(g,-side,s*X,Z)
    if i not in ROW_DB|ROW_KB|LANDMINE:
        p['bar']=frame((grips[1]+grips[-1])*.5)


register(row_build,row_motion,'Row',['middle back'],['lats','biceps'],ROWS,123,13)
for i in RACK:
    PROFILES[i].update(family='Hinge',primary_muscles=['lower back','glutes'],secondary_muscles=['hamstrings','traps'])
PROFILES[537].update(family='Scapular retraction',secondary_muscles=['traps'])
PROFILES[515].update(secondary_muscles=['lats','biceps','abdominals'])
camera({514,515},143,21)
camera({516,517,536,543},115,13)
camera({535,537},138,22)


PULLEYS={
 523:'Elevated platform, low pulley and V handle',524:'Twin pulleys with crossed cables',
 530:'Kneeling high row with split rope',531:'Kneeling high pulley, one handle',
 532:'Seated high-row levers with thigh pad',533:'Independent plate-loaded row levers',
 541:'Single-arm high pulley with thigh pad',549:'Straight-arm rope pulldown',
 551:'Seated low pulley with one handle',552:'Single cable in a staggered stance',
 554:'Pull sled and two handles',559:'High cable, underhand straight bar',
 560:'High cable, narrow triangular handle',564:'Wide bar behind the neck'
}
PULLDOWN={524,541,559,560,564}
PULL_HUB={523:v(1.44,0,.35),530:v(1.222,0,1.75),531:v(1.087,0,1.715),
          541:v(.177,0,1.973),549:v(1.345,0,2.014),551:v(1.39,0,.595),
          552:v(1.464,0,1.015),559:v(.136,0,1.969),560:v(.146,0,1.967),
          564:v(-.153,0,1.955)}
LEVER_ORIGIN={532:v(.90,0,.929),533:v(.574,0,1.527)}


def pulley_build(i,m):
    if i in PULLDOWN|{532,533}:
        seat(m)
        m.tube('pad',v(.245,-.204,.672),v(.245,.204,.672),.059)
        m.beam('steel',v(.246,0,.671),v(.202,0,.331),.04,.045)
    if i in (523,551):
        pull.bench(m,-.182,.844,.313,.404)
        for s in SIDES:
            m.beam('pad',v(.945,s*.135,.202),v(.945,s*.135,.601),.176,.08)
            m.beam('frame',v(.957,s*.135,.034),v(.957,s*.135,.401),.074,.063)
    if i in LEVER_ORIGIN:
        for s in SIDES:
            side=s*Y
            pivot=LEVER_ORIGIN[i]+.358*side
            m.attach('root')
            foot=pivot*v(1,1,0)+.045*Z
            m.beam('frame',foot-.415*X,foot+.23*X,.091,.088)
            m.beam('steel',foot,pivot,.068,.059)
            m.tube('frame',pivot-.067*side,pivot+.067*side,.073)
            m.attach('lever'+str(s))
            length=.778 if i==532 else .734
            # On the high row the grip travels down, so load the far side
            # of the pivot. The horizontal row already lifts the grip.
            sleeve=Z*(-.289 if i==532 else .335)
            m.beam('steel',sleeve if i==532 else O,Z*length,.047,.05)
            m.tube('rubber',Z*length,-.214*side+Z*length,.018)
            m.tube('steel',sleeve,sleeve+.213*side,.027)
            m.tube('rubber',sleeve+.069*side,sleeve+.131*side,.145,steps=32)
        return
    if i==524:
        for s in SIDES:
            pulley(m,v(.207,-s*.855,1.966),str(s))
            dumb_handle(m,str(s))
        return
    if i==554:
        sled(m)
        for s in SIDES:
            dumb_handle(m,str(s))
        return
    hub=PULL_HUB[i]
    if i in PULLDOWN:
        top=v(.864,0,hub[2])
        pulley(m,hub,base=v(.864,0,.034),top=top)
    else:
        pulley(m,hub)
    if i in (530,549):
        rope(m)
    elif i in (531,541,551,552):
        dumb_handle(m)
    elif i in (523,560):
        m.attach('handle')
        for s in SIDES:
            c=s*.096*Y
            m.tube('rubber',c-.068*X,c+.068*X,.018)
            for j in SIDES:
                m.tube('steel',c+j*.067*X,.045*Z,.013)
        m.tube('chrome',O,.045*Z,.014)
    else:
        cable_bar(m,.276 if i==559 else .524)


def stagger(p,active):
    c=v(-.06,0,.818)
    trunk(p,c,13,head=9)
    for s in SIDES:
        a=v(-.354 if s==active else .273,.129*s,.09)
        leg(p,s,ik(c+s*HIPS*Y,a,X,FEMUR,TIBIA),a,0)


def retreat(p,q,t):
    # As the elbows extend, step back under tension to reset the reach.
    step=1-q if t>.495 else 0
    c=v(-.5695*step,0,.878)
    trunk(p,c,10-7*q,head=6)
    for s in SIDES:
        frac=smooth(2*step-(0 if s<0 else 1))
        a=v(-.5695*frac,.145*s,.09+.094*sin(frac*pi))
        leg(p,s,ik(c+s*HIPS*Y,a,X,FEMUR,TIBIA),a,0)
    p['root']=frame(c[0]*X)


def pulley_pose(i,p,q,active,t):
    if i in (523,551):
        c=v(0,0,.423)
        trunk(p,c,12-17*q,head=6-9*q)
        for s in SIDES:
            hip=c+s*HIPS*Y
            ankle=v(.831,s*.123,.425)
            leg(p,s,ik(hip,ankle,Z,FEMUR,TIBIA),ankle,-90)
    elif i in (530,531):
        kneel(p,5-11*q)
    elif i==549:
        stand(p,21,.196)
    elif i==552:
        stagger(p,active)
    elif i==554:
        retreat(p,q,t)
    else:
        seated(p,{524:-11,532:-11,533:5,541:0,559:-14,560:-15,564:12}.get(i,0))
    grips={}
    for s in SIDES:
        side=s*Y
        k=str(s)
        if i in ONE and active!=s:
            resting(p,s,i!=552)
            continue
        a=shoulder(p,s)
        if i in LEVER_ORIGIN:
            h=LEVER_ORIGIN[i]+.358*side
            if i==532:
                d=rotate_y(-46-43*q)[:,2]
                length=.778
            else:
                d=rotate_y(-184+33*q)[:,2]
                length=.734
            p['lever'+k]=frame(h,np.cross(Y,d),Y,d)
            g=h+length*d-.107*side
            palm=unit(X*(1-q)-Z*q)
            reach(p,s,a,g,-X+.421*side-Z*(.61 if i==533 else .95),grip_basis(unit(X+Z*(1-q)),-Z))
        elif i==549:
            theta=rad(106-98*q)
            d=sin(theta)*X-cos(theta)*Z
            u=sin(theta-.117)*X-cos(theta-.117)*Z+.152*side
            g=lift(p,s,a,u,d+(-.369+.501*q)*side,-side,-np.cross(Y,d))
        elif i in PULLDOWN:
            width={524:.17+.206*q,541:.205,559:.171,560:.096,564:.428}[i]
            x={524:.161-.086*q,541:.135+.019*q,559:.116-.05*q,
               560:.139-.043*q,564:-.126+.073*q}[i]
            z={524:1.587-.645*q,541:1.633-.691*q,559:1.599-.621*q,
               560:1.597-.591*q,564:1.55-.473*q}[i]
            g=v(x,s*width,z)
            palm=-X if i==559 else X if i==564 else -side
            if i==524:
                palm=unit((1-q)*X-q*side)
            pole=-.48*X+side*(.835 if i in (524,564) else .624)-1.23*Z
            reach(p,s,a,g,pole,grip_basis(Z,palm))
            if i==524:
                single_cable(p,g,v(.207,-s*.855,1.966),k,p['hand'+k][:,1])
        else:
            a+=p['spine'][:,0]*(.029-.046*q)
            if i in (530,531):
                g=v(.556-.44*q,s*(.097+.14*q if i==530 else .227),1.287-.432*q)
            elif i==523:
                g=v(.738-.534*q,s*.096,.827-.189*q)
            elif i==551:
                g=v(.746-.614*q,s*.216,.824-.187*q)
            elif i==552:
                g=a+v(.607-.516*q,.061*s,-.165-.126*q)
            else:
                g=a+v(.61-.56*q,.044*s,-.176-.136*q)
            palm=unit(-side*(1-q)+q*Z) if i==552 else -side
            direction=X+.37*Z*(1-q) if i in (530,531) else X
            if i==523:
                # Grip the parallel handles aligned along the world Z axis.
                direction=X
            reach(p,s,a,g,-X-.918*Z+side*.371,grip_basis(direction,palm))
        grips[s]=g
    if i in LEVER_ORIGIN or i==524:
        return
    if i==554:
        c=(grips[1]+grips[-1])*.5
        x=c[0]+sqrt(1.705**2-(c[2]-.076)**2-(grips[1][1]-.166)**2)
        p['sled']=frame(x*X)
        for s,g in grips.items():
            anchor=v(x,s*.166,.076)
            single_cable(p,g,anchor,str(s),Z)
            p['strap'+str(s)]=p.pop('line'+str(s))
        return
    if i in ONE:
        single_cable(p,grips[active],PULL_HUB[i],axis=p['hand'+str(active)][:,1])
    else:
        attach(p,grips,PULL_HUB[i],.366 if i in (530,549) else 0)
        if i==523:
            p['handle']=rotate_y(90,p['handle'][:,3])


register(pulley_build,pulley_pose,'Cable row',['middle back'],['lats','biceps'],PULLEYS,123,12)
for i in PULLDOWN|{532,549}:
    PROFILES[i].update(family='Pulldown',primary_muscles=['lats'],
                       secondary_muscles=['triceps'] if i==549 else ['middle back','biceps'])
PROFILES[554].update(travel=True)
camera({524,541,559,564},154,12)
camera({549,554},112,10)


HANGS={
 525:'Pull-up bar, sternum finish',529:'High rings with kipping swing',
 538:'Fixed bar, mixed grip',539:'High rings, strict transition',
 540:'Pull-up bar and assistance towel',547:'Bar, alternate chest and neck pulls',
 550:'Pull-up bar, straight arms',553:'Wide bar, alternating sides',
 561:'Fixed V handle',563:'Pull-up bar, dipping belt and plate',
 565:'Wide bar, neck finish',566:'Fixed bar, sustained hang'
}
BAR=2.318


def hang_build(i,m):
    if i in (529,539):
        rings(m,3.49)
        return
    h=BAR+.154 if i==561 else BAR
    fixed_bar(m,0,h,.694)
    if i==540:
        m.attach('towel')
        m.tube('trim',.035*Z,-.345*Z,.032)
        m.tube('trim',-.018*X-.325*Z,-.041*X-.389*Z,.024)
    if i==561:
        m.attach('root')
        for s in SIDES:
            g=v(0,.099*s,BAR)
            for j in SIDES:
                m.tube('chrome',Z*h,g+j*.091*X,.017)
            m.tube('rubber',g-.09*X,g+.09*X,.018)
    if i==563:
        plate(m,radius=.148)
        m.attach('pelvis')
        m.oval('frame',O,(.127,.171,.069))
        for s in SIDES:
            span(m,'belt'+str(s),'trim',.013)


def suspended_legs(p,kick=0):
    for s in SIDES:
        hip=at(p['pelvis'],HIPS*s*Y)
        knee=hip+FEMUR*rotate_y(-kick-7)[:,:3]@(-Z)
        angle=33-kick*.78
        ankle=knee-TIBIA*rotate_y(angle)[:,2]
        leg(p,s,knee,ankle,angle+18)


def muscle_up(i,p,q,t):
    # Rise behind the rings, roll over the hands, then press to support.
    def transition(a,b):
        return smooth((q-a)/(b-a))
    q=phase(t,(.026,.44,.045,.489))
    lift=transition(0,.575)
    roll=transition(.49,.833)
    push=transition(.695,1)
    swing=sin(2*pi*q) if i==529 else 0.
    x=-.085-.149*lift+.404*roll-.121*push-.068*swing
    z=BAR-.633+.705*lift+.187*roll+.368*push
    angle=-11*lift+37*roll-23*push-17*swing
    c=v(x,0,z)-.493*rotate_y(angle)[:,2]
    trunk(p,c,angle,head=.5*angle)
    suspended_legs(p,33*swing+24*sin(pi*q) if i==529 else 0)
    for s in SIDES:
        side=s*Y
        g=v(0,.269*s,BAR)
        suspended(p,s,g,3.49)
        hand=rotate_y(180*roll)
        reach(p,s,shoulder(p,s),g,-X+.756*side-.517*Z,
              grip_basis(hand[:,2],-side))


def hang_motion(i,p,q,active,t):
    if i in (529,539):
        muscle_up(i,p,q,t)
        return
    back=i==565 or (i==547 and active==1)
    width={525:.184,538:.238,540:.213,547:.398,550:.293,553:.39,561:.099,
           563:.305,565:.401,566:.231}[i]
    if i in (550,566):
        # Keep the hands and elbows still. Only scapular elevation or a
        # small breathing motion moves the suspended body.
        shift=.053*q if i==550 else .006*q
        q=0
    else:
        shift=0
    # A long-arm hang is measured to the wrist, not the bar center.
    if i in (547,550,553,561,563,566):
        dx,dy=(.106,width-.191+.024) if i==561 else (.082,width-.191)
        z0=BAR-.078-sqrt(.580**2-dx**2-dy**2)
    else:
        z0=BAR-.078-sqrt(.577**2-(width-.191)**2-.128**2)
    if i==540:z0+=.004
    z=BAR+(.149 if i==525 else .004 if back else .063)
    if i==525:
        angle=-14-28*q
    elif back:
        angle=10*q
    else:
        angle=-5-(22 if i==547 else 12)*q
    if i==547 and back:angle-=5*(1-q)
    x=(-.106*(1-q)+(.122 if back else -.181)*q)
    if i==565:x=.113+.020*q
    if i==525:x-=.138*q
    if i==547 and not back:x-=.017*q
    if i==547 and back:x=-.106+.23*smooth(q/.503)
    y=.176*active*q if i==553 else 0
    c=v(x,y,z0+(z-z0)*q+shift)-.493*rotate_y(angle)[:,2]
    trunk(p,c,angle,head=angle+(16*q if back else 0),pelvic=angle*.5)
    suspended_legs(p,16*q if i==525 else 0)
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)-shift*Z
        g=v(0,(.366 if i==540 and s!=active else width)*s,BAR)
        palm=-X if i==525 or (i==538 and s==1) else -side if i==561 else X
        d=Z
        if i==540 and s!=active:
            p['towel']=frame(g)
            g-=.207*Z
            d=X
            palm=-side
        elif i==540:
            palm=-X
        pole=-X*.534+side*(.285 if i==525 else 1)-.736*Z
        reach(p,s,a,g,pole,grip_basis(d,palm))
    if i==563:
        center=c+.228*X-.376*Z
        p['plate']=frame(center,X,-Z,Y)
        for s in SIDES:
            p['belt'+str(s)]=connect(c+.103*X+.132*s*Y,center+.032*s*Y)


register(hang_build,hang_motion,'Pull-up',['lats'],['middle back','biceps'],HANGS,146,11)
for i in (529,539):
    PROFILES[i].update(family='Muscle-up',secondary_muscles=['biceps','triceps','chest'],seconds=5.6)
PROFILES[540].update(secondary_muscles=['biceps','forearms','middle back'],unilateral=['lats'])
PROFILES[550].update(primary_muscles=['middle back'],secondary_muscles=['lats','traps'])
PROFILES[566].update(family='Hold',primary_muscles=['forearms','lats'],secondary_muscles=['shoulders'])
camera({525,529,539},119,8)
camera({540,561,547},132,10)
camera({553},171,7)
camera({563},126,13)


SUSPENSION={
 520:'Two fixed bars, knees hooked',526:'High bench with partner ankle support',
 528:'High suspended straps, heels on floor',534:'Climbing rope and raised foot box',
 548:'Climbing rope, feet locked',557:'Chest-height suspension straps',
 562:'Stability ball, foot block and chest plate'
}
ROPE_TOP=v(.273,0,2.65)
STRAP_TOP={528:v(-1.023,0,1.965),557:v(.095,0,1.771)}


def suspension_build(i,m):
    if i==520:
        fixed_bar(m,0,1.082,.513)
        fixed_bar(m,-.781,1.185,.513)
    elif i==526:
        pull.bench(m,-.847,.017,.858,.422)
        partner(m)
    elif i in STRAP_TOP:
        top=STRAP_TOP[i]
        m.tube('frame',top-.546*Y,top+.546*Y,.036)
        for s in SIDES:
            span(m,'strap'+str(s),'rubber',.017)
            dumb_handle(m,str(s))
    elif i==534:
        press.box(m,0,.257,.413,.565)
        m.tube('frame',ROPE_TOP-.351*Y,ROPE_TOP+.351*Y,.038)
        span(m,'rope','trim',.019)
        span(m,'tail','trim',.019)
    elif i==548:
        m.tube('trim',v(.073,0,.04),v(.073,0,2.879),.022)
        m.tube('frame',v(.073,-.35,2.879),v(.073,.35,2.879),.037)
        for h in range(8):
            m.tube('steel',v(.073,0,.117+.343*h),v(.073,0,.129+.343*h),.023)
    elif i==562:
        m.oval('pad',v(-.037,0,.36),(.36,.36,.36),resolution=38)
        m.beam('frame',v(-.541,-.269,.034),v(-.541,.269,.034),.142,.068)
        m.beam('rubber',v(-.516,-.215,.133),v(-.516,.215,.133),.188,.091)
        plate(m,radius=.143)


def posterior(p,i,q):
    if i==526:
        c=.984*Z
        trunk(p,c,90+56*q,head=89+45*q,pelvic=90)
        targets={}
        for s in SIDES:
            h=c+s*HIPS*Y
            knee=h-FEMUR*X
            ankle=knee-TIBIA*X
            leg(p,s,knee,ankle,90)
            targets[s]=ankle+.057*Z+.07*X
        assist(p,-1.188*X,targets)
        core.folded(p,-1)
        core.folded(p,1)
    else:
        c=.837*Z
        trunk(p,c,31+55*q,head=26+49*q,pelvic=32)
        plate_center=at(p['spine'],.173*X+.342*Z)
        p['plate']=frame(plate_center,-p['spine'][:,2],Y,p['spine'][:,0])
        for s in SIDES:
            h=c+s*HIPS*Y
            foot=v(-.404,s*.149,.091)
            leg(p,s,ik(h,foot,X,FEMUR,TIBIA),foot,0)
            g=plate_center+.137*s*Y
            reach(p,s,shoulder(p,s),g,-Z-.77*X+.48*s*Y,grip_basis(p['spine'][:,2],-s*Y))


def rope_climb(p,q):
    # Lift and pinch the feet, stand on the lock, then move one hand at a time.
    lift=smooth((q-.19)/.413)
    tuck=smooth(q/.29)
    c=v(-.182,0,1.113+.361*lift)
    trunk(p,c,-7,head=0)
    for s in SIDES:
        ankle=v(-.045,s*.062,.356+.37*tuck)
        hip=c+s*HIPS*Y
        leg(p,s,ik(hip,ankle,X,FEMUR,TIBIA),ankle,34)
        regrip=smooth((q-(.544 if s==1 else .765))/.223)
        g=v(.073,s*.089*sin(pi*regrip),2.035-.068*s+.359*regrip)
        reach(p,s,shoulder(p,s),g,-Z+.288*s*Y,grip_basis(X,-s*Y))


def london(p,q):
    heel_pitch=-max(0,q-.2)*47
    ankle=v(-.063,0,.257)+rotate_y(heel_pitch)[:,:3]@v(.063,0,.09)
    angle=-8-65*q
    d=rotate_y(angle)[:,2]
    c=ankle+(FEMUR+TIBIA)*d
    trunk(p,c,angle,head=angle*.76)
    axis=unit(c+.493*d-ROPE_TOP)
    distances=[]
    for s in SIDES:
        h=ankle+HIPS*s*Y
        leg(p,s,h+TIBIA*d,h,heel_pitch)
        # A hand advances only while the other one grips a fixed rope point.
        def length_at(angle):
            d=rotate_y(angle)[:,2]
            return np.linalg.norm(ankle+(FEMUR+TIBIA+.493)*d-ROPE_TOP)
        start=length_at(-8)
        step=(length_at(-73)-start)/8
        progress=(length_at(angle)-start)/step
        reach_length=start-.417+s*.5*step
        release=0
        for n in range(8):
            if (n%2==0)==(s==-1):
                advance=smooth(progress-n)
                reach_length+=2*step*advance
                release+=sin(pi*advance)
        g=ROPE_TOP+reach_length*axis+s*.093*release*Y
        distances.append(reach_length)
        reach(p,s,shoulder(p,s),g,-axis[2]*X+axis[0]*Z+s*.34*Y,grip_basis(-axis,-s*Y))
    end=ROPE_TOP+axis*max(distances)
    p['rope']=connect(ROPE_TOP,end)
    p['tail']=connect(end,end-.304*Z)


def suspension_motion(i,p,q,active,time):
    if i in (526,562):
        posterior(p,i,q)
        return
    if i==534:
        london(p,q)
        return
    if i==548:
        rope_climb(p,q)
        return
    if i==520:
        anchor=v(0,0,1.152)
        d=rotate_y(-131+32*q)[:,2]
        c=anchor+FEMUR*d
        trunk(p,c,-131+32*q,head=-116+24*q)
        for s in SIDES:
            k=anchor+HIPS*s*Y
            leg(p,s,k,k+TIBIA*unit(.326*X-Z),-21)
            g=v(-.781,s*.302,1.185)
            reach(p,s,shoulder(p,s),g,-X-Z+.472*s*Y,grip_basis(Z,X))
        return
    angle=(-78+25*q) if i==528 else (-53+17*q)
    ankle=v(0,0,.076)
    d=rotate_y(angle)[:,2]
    c=ankle+(FEMUR+TIBIA)*d
    trunk(p,c,angle,head=angle+6)
    hub=STRAP_TOP[i]
    x=(-1.12+.227*q) if i==528 else (-.625+.078*q)
    length=1.029 if i==528 else .883
    z=hub[2]-sqrt(length**2-(hub[0]-x)**2)
    for s in SIDES:
        foot=ankle+HIPS*s*Y
        leg(p,s,foot+TIBIA*d,foot,-90)
        g=v(x,s*.264,z)
        reach(p,s,shoulder(p,s),g,-X-Z+.432*s*Y,grip_basis(unit(X+Z),-s*Y))
        single_cable(p,g,hub+s*.264*Y,str(s),Y)
        p['strap'+str(s)]=p.pop('line'+str(s))


register(suspension_build,suspension_motion,'Suspended row',['middle back'],['lats','biceps'],SUSPENSION,116,10)
for i in (526,562):
    PROFILES[i].update(family='Back extension',primary_muscles=['lower back'],secondary_muscles=['glutes','hamstrings'])
for i in (534,548):
    PROFILES[i].update(family='Rope climb',primary_muscles=['lats','forearms'],secondary_muscles=['biceps','abdominals'],seconds=7.6)
camera({526,562},134,12)
camera({520},122,-24)
camera({534,548},121,8)


PROFILES[534].update(seconds=9.2)


if __name__=='__main__':
    # Keep the checked-in motion manifest reproducible from these profiles.
    output=Path(__file__).with_suffix('.json')
    entries=['  "'+str(i)+'":'+json.dumps(PROFILES[i],separators=(',',':')) for i in sorted(PROFILES)]
    output.write_text('{\n'+',\n'.join(entries)+'\n}\n')

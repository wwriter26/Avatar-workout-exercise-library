"""Leg, locomotion and loaded conditioning scenes in metres, +X facing forwards.

Each family registers its own equipment and motion together. The model pass
constructs permanent pieces, and the pose pass supplies rigid transforms plus
endpoint-driven cables. The catalog owns timing, cameras and muscle selection.
"""
from math import sin, cos, pi, sqrt, atan2, degrees
import numpy as np
from geometry import X,Y,Z,O,Model,v,unit,frame,rotate_y,at,along,compose,rad
from motion import HIPS,GRIP,FEMUR,TIBIA,UPPER,FORE,ik,yaw
from legs import (SIDES,cycle,smooth,shoulder,arm,leg,torso,hang,grasp,
                  high_bar,squat_chain,barbell,balance,forefoot,direction,
                  bench_pad,box,swing_arms)
import body, core, legs, equipment

SCENES = {}
OPEN_HANDS = {139,192,218}


def scenes(*numbers):
    def register(fn):
        for i in numbers:
            assert i not in SCENES
            SCENES[i]=fn
        return fn
    return register


def model(i):
    m=Model()
    body.build(m,i in OPEN_HANDS)
    m.attach('root')
    SCENES[i](i,m,None,0.)
    return m


def pose(i,t):
    p={'root':frame(O)}
    SCENES[i](i,None,p,t%1.)
    return p


def side(t):
    return -1 if t<.5 else 1


def phases(t,keys):
    """Cosine interpolation of a list of (time, value...) waypoints."""
    for a,b in zip(keys,keys[1:]):
        if t<=b[0]:
            u=smooth(t,a[0],b[0])
            return tuple(x+(y-x)*u for x,y in zip(a[1:],b[1:]))
    return keys[-1][1:]


def shift(p,offset):
    for k,b in p.items():
        if k!='root':
            b[:,3]+=offset


def follow(p):
    p['root'][0,3]=p['pelvis'][0,3]


def lead(m,name,r=.011,mat='band'):
    m.attach(name)
    m.tube(mat,O,Z,r,steps=10)


def span(p,name,a,b):
    d=b-a
    hint=X if abs(unit(d)[0])<.82 else Z
    p[name]=along(a,b,hint)
    p[name][:,2]*=np.linalg.norm(d)


def plank(m,center,w=.55,d=.48,h=.06,mat='frame'):
    m.beam(mat,center-X*d*.5,center+X*d*.5,w,h)


def platform(m,x,h,w=.58,d=.44):
    m.attach('root')
    plank(m,v(x,0,h/2),w,d,h)
    plank(m,v(x,0,h-.009),w+.005,d+.005,.018,'rubber')


def rack(m,x=.03,width=.731,height=1.95,smith=False):
    m.attach('root')
    for s in SIDES:
        a=v(x,s*width,0)
        plank(m,a+.035*Z,.111,.778,.07)
        if smith:
            m.tube('chrome',a,a+height*Z,.022)
            m.tube('frame',a+.105*Z,a+.198*Z,.049)
        else:
            m.beam('steel',a,a+height*Z,.045,.056)
        m.beam('frame',a+height*Z,a+height*Z-.219*s*Y,.044,.054)
    m.beam('frame',v(x,width,height),v(x,-width,height),.057,.057)


def shoe_pair(p,width,shin,thigh,lean,q,base=O,turn=12):
    hip,knee,ankle=squat_chain(width,2+(shin-2)*q,2+(thigh-2)*q,q)
    torso(p,hip+base,lean*q,pelvis=.52*lean*q)
    for s in SIDES:
        flip=v(1,s,1)
        leg(p,s,yaw(base+ankle*flip,s*turn),base+knee*flip,twist=turn)


def reaching(p,s,d,palm,pole=None):
    start=shoulder(p,s)
    if pole is None:
        d=unit(d)
        arm(p,s,start+.581*d,palm,-d,elbow=start+UPPER*d)
    else:
        arm(p,s,start+d,palm,-unit(d),pole)


def bell_in_hand(p,s,grip,axis=Z,tag='bell'):
    x=unit(np.cross(Y,axis))
    p[tag]=frame(grip,x,Y,axis)


def frontal_rack(p,clean=False,free=False):
    b=at(p['spine'],v(.087,0,.549))
    p['bar']=frame(b)
    for s in SIDES:
        if free:
            reaching(p,s,X,-Z)
        elif clean:
            # Fingers curl underneath the front bar with the elbow lifted.
            grasp(p,s,b+s*.236*Y,Z,X,v(.91,s*.4,.26))
        else:
            grasp(p,s,b+s*.031*Y,-Z,s*Y,v(1,s*.27,.2))


def straps(m,names):
    for name in names: lead(m,name)


def band_handles(i,m,p):
    for s in SIDES:
        suf=str(s)
        if m is not None:
            lead(m,'loop'+suf,.009)
            if i!=109:
                m.attach('handle'+suf)
                m.tube('rubber',-.078*Y,.078*Y,.016)
            else:
                m.attach('spine')
                m.tube('band',v(-.087,-.3,.54),v(-.087,.3,.54),.012)
            continue
        foot=at(p['foot'+suf],v(.084,s*.03,-.086))
        if i==109:
            top=at(p['spine'],v(-.087,s*.3,.54))
            grasp(p,s,top,X,-Z,v(-1,s*.9,-1))
        else:
            top=at(p['spine'],v(.154,s*.32,.509))
            p['handle'+suf]=frame(top)
            grasp(p,s,top,X,Z,v(.5,s*.43,-1))
        span(p,'loop'+suf,foot,top)


CHAINS={119,129,205,212}
LOW_BANDS={118,128,202,204,211}
HIGH_BANDS={177,178,179,180}
SMITH={193,194,195,196,197,198,199}
DEAD={107,127,128,129,130,178,180,200,201,211,212}
BOXED={118,119,177,202}
GOOD_MORNING={109,144,146,187,210}
FRONT={139,140,141,151}


def add_attachments(i,m,p):
    if m is not None and i in HIGH_BANDS|{144,146}:
        rack(m,.207 if i in (144,146) else .055,width=.945,height=2.05)
        if i==144:
            low=legs.pose(41,.5)['bar'][2,3]
            for s in SIDES:
                a=v(.205,.73*s,low-.04)
                m.beam("steel",a,a+s*.215*Y,.06,.05)
                m.beam('frame',a-.26*X,a+.27*X,.077,.05)
    for s in SIDES:
        y=s*Y
        tag=str(s)
        if i in CHAINS:
            # Individual chain links settle flat on the floor as slack builds.
            n=15 if i in DEAD else 27
            if m is not None:
                for j in range(n):
                    m.attach(f'chain{s}.{j}')
                    for u in SIDES:
                        a=.019*X*u+.032*Z
                        m.tube('steel',a,a-.064*Z,.008,steps=6)
                        m.tube('steel',u*.033*Z-.022*X,u*.033*Z+.022*X,.008,steps=6)
            else:
                b=p['bar'][:,3]+.697*y
                for j in range(n):
                    h=b[2]-.060*j
                    fold=smooth(h,.03,.09)
                    z=direction(90-90*fold)
                    x=Y if j%2 else np.cross(Y,z)
                    a=b*v(1,1,0)+X*min(0,h-.06)+max(.025,h)*Z
                    p[f'chain{s}.{j}']=frame(a,x,np.cross(z,x),z)
        if i in LOW_BANDS|HIGH_BANDS|{146}:
            bottom=.074*X+.698*y+.048*Z
            if i in HIGH_BANDS|{146}:
                bottom=v(.207 if i==146 else .055,.696*s,2.05)
            if m is not None:
                if i in LOW_BANDS-{211}:
                    m.attach('root')
                    plank(m,bottom-.014*Z,.18,.307,.064)
                    m.tube('steel',bottom-.076*Y,bottom+.076*Y,.021)
                lead(m,'resist'+tag,.013,'rubber' if i==146 else 'band')
                if i==146: lead(m,'slack'+tag,.013,'rubber')
            else:
                if i==211: bottom=at(p['foot'+tag],v(.06,0,-.086))
                end=p['bar'][:,3]+y*(.397 if i==211 else .696)
                if i==146:
                    slack=sqrt(max(0,.94412**2-np.dot(bottom-end,bottom-end)))
                    midpoint=(bottom+end)/2-slack*.5*unit(np.cross(Y,bottom-end))
                    span(p,'slack'+tag,midpoint,end)
                    end=midpoint
                span(p,'resist'+tag,bottom,end)


def squat_load(i,m):
    if i in BOXED:
        box(m,-.589,-.14,.418)
    if i in (115,134,140):
        bench_pad(m,.399,-.58,-.107,.418)
    if i in (166,199): bench_pad(m,.286,-.692,-.416,.512)
    if i==187: box(m,-.284,.217,.472)
    if i in (130,184): platform(m,.046,.065)
    if i in SMITH:
        x={197:-.118,198:.151,199:-.053}[i]
        rack(m,x,smith=True)
    if i==134: return equipment.dumbbells(m)
    if i in (109,207): return band_handles(i,m,None)
    if i==192: return
    if i==167: return core.bell(m,'bell')
    if i==142:
        for s in SIDES: core.bell(m,'bell'+str(s))
        return
    if i==173:
        m.attach('dumbbell')
        m.tube('chrome',-.132*Z,.132*Z,.018)
        for s in SIDES: m.tube('rubber',.091*s*Z,.151*s*Z,.103)
        return
    if i==218:
        for s in SIDES:
            a=s*.286*Y
            plank(m,a+.177*Z,.187,.508,.354)
            plank(m,a+.349*Z,.192,.514,.029,'rubber')
        m.attach('belt')
        m.tube('pad',-.025*Z,.036*Z,.151)
        m.tube('chrome',-.352*Z-.06*Y,-.352*Z+.06*Y,.025)
        m.tube('rubber',-.352*Z-.044*Y,-.352*Z+.044*Y,.14)
        for s in SIDES: m.tube('steel',.118*s*Y,-.352*Z+.046*s*Y,.009)
        return
    barbell(m,22 if i in DEAD else 16)
    if i==107: m.tube('steel',-.52*Y,.52*Y,.029)
    if i in SMITH:
        for s in SIDES:
            a=.731*s*Y
            m.tube('frame',a-.058*Z,a+.058*Z,.046)
    add_attachments(i,m,None)


def competition_pull(i,p,q):
    # Tighter clean start, deficit depth, or the wider snatch grip. Solve the
    # hinge at bottom so each grip reaches a grounded pair of 450 mm plates.
    w,shin,knee,span_y={
        127:(.136,19,79,.293),130:(.149,17,77,.27),
        200:(.148,17,78,.437),201:(.148,17,78,.437)
    }[i]
    height=.065 if i==130 else 0
    target=.146
    lo,hi=15.,89.
    bottom=squat_chain(w,shin,knee,1.)[0]+height*Z
    for _ in range(19):
        angle=(lo+hi)/2
        a=bottom+.493*direction(angle)+.191*Y
        d=np.linalg.norm(a-v(target+.024,span_y,.303))
        if d>.581: lo=angle
        else: hi=angle
    extend=1-q
    start=height*Z
    if i==201:
        pull=smooth(q,.773,1)
        extend=1-smooth(q,0,.83)
        heel=forefoot(.209*X,16*pull)
        start=heel[:,3]-.09*Z
    shoe_pair(p,w,shin,knee,angle,extend,start,turn=7)
    for s in SIDES:
        if i==201: p['foot'+str(s)]=rotate_y(16*pull,p['foot'+str(s)][:,3])
        a=shoulder(p,s)
        d=v(target+.024+.045*sin(pi*extend),span_y*s,0)-a*v(1,1,0)
        wrist=a+d-sqrt(.581**2-np.dot(d,d))*Z
        if i==201:
            # Keep the elbows in the pull plane even before the bar rises.
            wrist+=(.0002+pull*.1768)*Z
            arm(p,s,wrist,-X,Z,-.1*X+s*Y+.14*Z)
        else:
            arm(p,s,wrist,-X,Z,elbow=a+(wrist-a)*UPPER/.581)
        p['bar']=frame(at(p['hand'+str(s)],GRIP)-s*span_y*Y)


def rack_squat(i,p,q):
    width,shin,thigh,lean,turn={
        112:(.177,34,111,31,17),113:(.169,33,87,19,12),
        115:(.179,17,87,30,14),134:(.179,17,87,25,14),
        139:(.173,33,96,21,17),140:(.179,17,87,19,14),
        141:(.167,32,99,21,14),142:(.181,34,100,22,14),
        151:(.16,17,18,2,9),163:(.095,31,93,31,5),
        165:(.162,37,111,21,15),167:(.199,33,93,23,21),
        170:(.196,35,93,21,19),173:(.312,24,90,14,38),
        179:(.257,16,93,38,24),192:(.168,22,88,27,12),
        197:(.168,23,93,17,11),203:(.174,27,93,32,11),
        204:(.223,17,94,39,21),205:(.224,17,94,39,20),
        207:(.164,30,92,25,14),218:(.289,22,93,19,27),
        219:(.288,25,97,32,32),221:(.202,30,95,23,14),
    }[i]
    shoe_pair(p,width,shin,thigh,lean,q,.3635*Z if i==218 else O,turn)
    if i in FRONT:
        return frontal_rack(p,i in (141,151),i==139)
    if i==207: return band_handles(i,None,p)
    if i==197: return guided_rack(p,-.118)
    if i==218: p['belt']=frame(p['pelvis'][:,3])
    if i not in (113,134,142,167,170,173,192,218,221):
        return high_bar(p)
    for s in SIDES:
        y=s*Y
        a=shoulder(p,s)
        if i==113:
            d=v(-.18-.083*q,s*.265,0)-a*v(1,1,0)
            d-=sqrt(.581**2-np.dot(d,d))*Z
            arm(p,s,a+d,-X,Z,elbow=a+d*(UPPER/.581))
            p['bar']=frame(at(p['hand'+str(s)],GRIP)-.265*y)
        if i==134: hang(p,s,load=True,spread=.153)
        if i==142:
            grip=at(p['spine'],v(.144,.187*s,.495))
            grasp(p,s,grip,-y,Z,v(.44,s*.15,-1))
            # The bell rests outside the forearm while the handle stays in hand.
            axis=unit(Z-.91*y)
            p['bell'+str(s)]=frame(grip,unit(np.cross(-s*X,axis)),-s*X,axis)
        if i==167:
            if s==p['active']:
                reaching(p,s,Z,-y)
                p['bell']=frame(at(p['hand'+str(s)],GRIP),s*Y,-s*X,Z)
            else: balance(p,s,55,.85)
        if i==170:
            d=unit(v(-.096,s*.493,1))
            reaching(p,s,d,X)
            grip=at(p['hand'+str(s)],GRIP)
            p['bar']=frame(grip*v(1,0,1))
        if i==173:
            point=at(p['spine'],v(.159,.043*s,-.121))
            grasp(p,s,point,-y,Z,-X+.23*y)
            p['dumbbell']=frame(point*v(1,0,1)-.099*Z)
        if i==192: reaching(p,s,X,-Z)
        if i==218: reaching(p,s,y+X*.2,-Z)
        if i==221:
            elbow=a+UPPER*unit(.75*X-.18*y-Z)
            d=unit(.35*X-.51*y+Z)
            arm(p,s,elbow+FORE*d,-y,-d,elbow=elbow)
            p['bar']=frame(elbow*v(1,0,1)+.058*Z-.027*X)
    p.pop('active',None)


def guided_rack(p,x):
    h=p['pelvis'][:,3]
    lean=degrees(np.arcsin(np.clip((x-h[0])/.551,-.9,.9)))+9.82
    torso(p,h,lean)
    high_bar(p)
    p['bar'][0,3]=x


@scenes(107,109,112,113,115,117,118,119,127,128,129,130,134,139,140,
        141,142,144,146,151,163,165,166,167,170,173,177,178,179,180,
        184,187,192,197,198,199,200,201,202,203,204,205,207,210,211,
        212,216,218,219,220,221)
def strength(i,m,p,t):
    if m is not None: return squat_load(i,m)
    q=cycle((t*2)%1 if i in (166,167,199) else t)
    if i in (202,203): q=smooth(t,.026,.59)-smooth(t,.67,.92)
    if i in (127,130,200,201): competition_pull(i,p,q)
    elif i in DEAD:
        legs.hinge(p,26 if i in (180,211,212) else 22,q)
    elif i in GOOD_MORNING:
        if i==187:
            hip=.61*Z
            torso(p,hip,68*q)
            for s in SIDES:
                leg(p,s,frame(v(.44,.205*s,.09)),pole=Z)
            high_bar(p)
        elif i==210:
            shoe_pair(p,.144,-3,16,82,q,turn=7)
            high_bar(p)
        else:
            legs.hinge(p,41,1-q if i in (144,146) else q)
            if i==109:
                p.pop('bar')
                band_handles(i,None,p)
    elif i in (184,198,220):
        if i!=220:
            legs.hinge(p,23 if i==184 else 24,q)
            if i==184: shift(p,.065*Z)
            if i==198: p['bar'][0,3]=.151
        else:
            shoe_pair(p,.297,-3,17,78,q,turn=24)
            for s in SIDES:
                a=shoulder(p,s)
                d=v(.18,.158*s,0)-a*v(1,1,0)
                d-=sqrt(.581**2-np.dot(d,d))*Z
                arm(p,s,a+d,-X,Z,elbow=a+d*UPPER/.581)
                p['bar']=frame(at(p['hand'+str(s)],GRIP)-s*.158*Y)
    elif i in (117,166,199):
        if i==117: legs.lunge(p,34,t)
        else:
            legs.lunge(p,37,t)
            for s in SIDES: p.pop('weight'+str(s))
        if i==199: guided_rack(p,-.053)
        else: high_bar(p)
    elif i in BOXED: legs.squat(p,20,q)
    elif i==216:
        legs.jump(p,44,t)
        high_bar(p)
    else:
        if i==167:p['active']=side(t)
        rack_squat(i,p,q)
    add_attachments(i,None,p)


# Floor contacts, bridges and posterior chain work
OPEN_HANDS.update({108,120,132,137,138,149,164,171,172,174,176,
                   222,223,224,225,226,227,229,233})


def ball(m,name='ball',r=.30):
    m.attach(name)
    m.oval('steel',O,(r,r,r),resolution=42)
    for h in np.arange(-.77,.8,.172):
        m.tube('frame',Z*(h*r-.0015),Z*(h*r+.0015),r*sqrt(1-h*h)+.001,steps=44)


@scenes(108,120,149,171,172,224)
def supine(i,m,p,t):
    if m is not None:
        if i in (108,171): ball(m)
        if i==149:
            for s in SIDES:
                lead(m,'band'+str(s),.017)
                m.attach('root')
                plank(m,v(.02,.394*s,.027),.11,.224,.054)
            m.attach('hipband')
            m.tube('band',-.129*Y,.129*Y,.018)
        if i==172:
            m.attach('slide')
            plank(m,O,.122,.213,.013,'pad')
        return
    q=cycle(t*2%1) if i in (172,224) else cycle(t)
    lift=1 if i in (172,224) else q
    if i==108: lift=1+.4*q
    lean=-90-26*lift
    h=v(-.479,0,.1302-.007*lift)-.479*direction(lean)
    if i==171:
        lean=-46-37*q
        support=v(-.446,0,.30)
        p['ball']=frame(support)
        h=support+.41*direction(lean+90)-.454*direction(lean)
    torso(p,h,lean,(-34-34*q if i==171 else -99.7+14.7*lift),lean)
    for s in SIDES:
        y=s*Y
        if i==171:
            leg(p,s,frame(v(.427,s*.192,.09)),pole=Z)
            core.folded(p,s)
            continue
        arm(p,s,v(-.057,s*.365,.037),-Z,-X,v(0,s,-.14))
        if i==108:
            x=.715-.354*q
            a=v(x,.101*s,.653)
            leg(p,s,rotate_y(-77+20*q,a),pole=Z)
            p['ball']=rotate_y(-68*q,v(x-.031,0,.30))
        elif i==172 and s==side(t):
            a=v(.390+.338*q,.128*s,.091)
            leg(p,s,rotate_y(-82,a),pole=Z)
            p['slide']=frame(v(a[0]-.041,a[1],.007))
        elif i==224 and s!=side(t):
            leg(p,s,rotate_y(-42*q,v(.387-.13*q,s*.128,.09+.388*q)),pole=Z)
        else:
            leg(p,s,frame(v(.387,s*.128,.09)),pole=Z)
        if i==149:
            target=h-.083*X+.094*Z
            p['hipband']=frame(target)
            span(p,'band'+str(s),v(.02,.394*s,.048),target+y*.129)


@scenes(176,233)
def kickback(i,m,p,t):
    if m is not None:return
    legs.kick(p,t)
    if i==176:
        q=cycle(t*2%1)
        s=side(t)
        knee=p['shin'+str(s)][:,3]
        ankle=knee-TIBIA*direction(90+13*q)
        leg(p,s,rotate_y(162-40*q,ankle),knee)


@scenes(137,143,164,226)
def nordic(i,m,p,t):
    high=i==143
    knee_z=.738 if high else .057
    if m is not None:
        if high:
            platform(m,-.234,.08,.58,.99)
            for x in (-.512,.066):
                m.beam('steel',v(x,0,.041),v(x,0,.659),.083,.08)
            m.tube('pad',v(.066,-.212,.567),v(.066,.212,.567),.121)
            m.beam('frame',v(-.515,0,.505),v(-.515,0,.844),.397,.064)
            m.tube('pad',v(-.37,-.22,.637),v(-.37,.22,.637),.058)
        else:
            platform(m,-.366,.026,.479,.302)
        for s in SIDES:
            a=v(-.363,.189*s,.078 if high else .014)
            m.beam('steel',a,v(a[0],a[1],knee_z+.095),.049,.047)
        m.tube('pad',v(-.363,-.202,knee_z+.094),v(-.363,.202,knee_z+.094),.06)
        return
    q=cycle(t)
    angle=(87-84*q) if high else (81 if i!=164 else 75)*q
    hip=knee_z*Z+FEMUR*direction(angle)
    torso(p,hip,angle,angle*.9,angle)
    for s in SIDES:
        knee=v(0,HIPS*s,knee_z)
        ankle=knee-.43*X
        leg(p,s,rotate_y(97 if high else 157,ankle),knee)
        if high: core.folded(p,s)
        else:
            a=shoulder(p,s)
            wrist=a+v(.303,.074*s,-.292)
            reach=smooth(q,.56,.975)
            target=v(1.061,.257*s,.037)
            arm(p,s,wrist*(1-reach)+reach*target,-Z,-X,-X+s*.95*Y+.64*Z)


def therapist(p,t,s,point):
    # A second neutral figure kneels beside the limb. Its palm follows the
    # distal calf through the curl without changing the patient's highlights.
    helper={}
    start=v(-.532-s*.191,s*.501,.48)
    rot=yaw(O,-90*s)
    torso(helper,O,58,61)
    for h in SIDES:
        knee=.087*h*Y-.423*Z
        leg(helper,h,rotate_y(166,knee-.43*X),knee)
        if h==1:
            wrist=rot[:,:3].T@(point-start)
            arm(helper,h,wrist,-Z,-X,-X+Y)
        else: arm(helper,h,v(.07,h*.114,-.14),-X,Z,-X+h*Y)
    for key,b in helper.items():
        p['support'+key]=compose(frame(start,*rot[:,:3].T),b)


@scenes(132,138,174,181)
def prone_work(i,m,p,t):
    h={132:.612,138:.762,174:.134,181:1.003}[i]
    if m is not None:
        if i==132: return ball(m,r=.248)
        if i==174:
            helper=Model()
            body.build(helper,True)
            for part in helper.parts:
                part.bone='support'+part.bone
                if part.material not in ('sole','shoe','skin','neck','face','trim'):part.material='suit'
            m.parts.extend(helper.parts)
            return
        bench_pad(m,h-.118,.01,.726,.451)
        if i==181:
            for s in SIDES:
                a=v(.788,.281*s,h-.257)
                m.beam('frame',v(.608,.13*s,h-.182),a+.092*X,.047,.036)
                m.tube('rubber',a-.1*X,a+.115*X,.02)
        return
    q=cycle(t*2%1 if i==174 else t)
    torso(p,h*Z,90,82,90)
    for s in SIDES:
        hip=h*Z+HIPS*s*Y
        if i==174:
            knee=hip-.423*X
            angle=90+(96*q if s==side(t) else 0)
            leg(p,s,rotate_y(180,knee-TIBIA*direction(angle)),knee)
            arm(p,s,v(.756,.125*s,.037),-Z,-X,s*Y+.27*Z)
            if s==side(t):
                point=knee-.364*direction(angle)+.118*direction(angle-90)
                therapist(p,t,s,point)
            continue
        angle={132:64+26*q,138:90+s*12*cos(2*pi*t),181:26+64*q}[i]
        knee=hip-FEMUR*direction(angle)
        leg(p,s,rotate_y(angle+28,knee-TIBIA*direction(angle)),knee)
        if i==132:
            p['ball']=frame(v(.179,0,.248))
            arm(p,s,v(.547,.236*s,.037),-Z,-X,-X+s*.19*Y)
        elif i==138:
            arm(p,s,v(.617,.169*s,h-.071),-Z,-X,-X+.48*s*Y)
        else:
            grasp(p,s,v(.788,.281*s,h-.257),-s*Y,-X,-X+s*.41*Y)


@scenes(222,223)
def lateral_floor(i,m,p,t):
    if m is not None:
        if i==222:
            straps(m,('band1','band-1','cap1','cap-1'))
        return
    s=side(t)
    q=cycle(t*2%1)
    center=.246*Z
    front=s*Y
    up=s*Z
    # Body lies on the opposite side. The top knee rotates about a line
    # between hip and ankle for the clamshell.
    p['spine']=frame(center,front,unit(up-s*.068*X),unit(X+.068*Z))
    p['pelvis']=frame(center,front,up,X)
    p['neck']=frame(center+.516*X+.035*Z,front,up,X)
    p['head']=frame(center+.626*X-.022*Z,front,up,X)
    joints={}
    for h in SIDES:
        hip=center+h*HIPS*up
        if i==222:
            ankle=hip-.651*X+.066*front-(.124 if h==s else .084)*Z
            pole=front+Z*(2.38*q if h==s else -.17)
            knee=ik(hip,ankle,pole,FEMUR,TIBIA)
        else:
            d=unit(-X+Z*((.88*q-.19) if h==s else -.119))
            knee=hip+FEMUR*d
            ankle=knee+TIBIA*d
        joints[h]=knee*.82+hip*.18
        for name,a,b in [('thigh',hip,knee),('shin',knee,ankle)]:
            f=along(b,a,front)
            f[:,3]=a
            p[name+str(h)]=f
        p['foot'+str(h)]=frame(ankle,front,up,X)
        if h==s:
            arm(p,h,v(.106,.15*s,.39),-Z,X,s*.3*Y+Z)
        else:
            reaching(p,h,X,-Z)
    if i==222:
        for h in SIDES:
            span(p,'band'+str(h),joints[1]+.064*up+.069*h*X,joints[-1]-.064*up+.069*h*X)
            point=joints[h]+.064*up*h
            span(p,'cap'+str(h),point-.076*X,point+.076*X)


@scenes(225)
def wall_sit(i,m,p,t):
    if m is not None:
        m.beam('frame',v(-.152,0,0),v(-.152,0,1.495),.618,.05)
        return
    hip=v(0,0,.516+.002*cos(2*pi*t))
    torso(p,hip,-1)
    for s in SIDES:
        leg(p,s,frame(v(.423,.14*s,.09)),pole=Z)
        reaching(p,s,X,-Z)


# Low pulley, resistance bands and supported hip exercises
def pulley(m,base):
    m.attach('root')
    plank(m,base+.034*Z,.392,.302,.067)
    for s in SIDES:
        a=base+s*.135*Y
        m.tube('chrome',a,a+.926*Z,.021)
    m.beam('steel',base-.183*Y+.926*Z,base+.183*Y+.926*Z,.064,.064)
    m.tube('rubber',base-.08*Y+.145*Z,base+.08*Y+.145*Z,.066)
    m.attach('stack')
    for j in range(5):
        plank(m,base+Z*(.235+j*.034),.27,.145,.029,'pad')
    lead(m,'wire',.005,'chrome')


def rail(m,x=.803,y=0.,height=1.213):
    m.attach('root')
    a=v(x,y,0)
    plank(m,a+.028*Z,.557,.297,.055)
    for s in SIDES:
        b=a+s*.227*Y
        m.tube('steel',b,b+height*Z,.022)
    m.tube('rubber',a-.262*Y+height*Z,a+.262*Y+height*Z,.02)


def hold_rail(p,x,height):
    for s in SIDES:
        grasp(p,s,v(x,.197*s,height),-Z,-X,-X+.26*s*Y-Z)


def standing_legs(p,hip,width=.138):
    for s in SIDES:
        leg(p,s,frame(v(0,width*s,.09)))


@scenes(110,121,175)
def low_hinge(i,m,p,t):
    cable=i!=110
    anchor=v(.872 if i==121 else -1.014,0,0)
    if m is not None:
        if cable: pulley(m,anchor)
        else:
            m.attach('root')
            plank(m,anchor+.051*Z,.429,.278,.102)
            m.tube('steel',anchor,anchor+.208*Z,.036)
            lead(m,'wire',.012)
        for s in SIDES:
            lead(m,'rope'+str(s),.014,'rubber' if cable else 'band')
            m.attach('handle'+str(s))
            if i==121: m.tube('rubber',-.088*Y,.088*Y,.015)
            else:m.oval('frame',O,(.029,.029,.029))
        return
    q=cycle(t)
    if i==121:
        legs.hinge(p,22,q)
        tip=p.pop('bar')[:,3]+.191*X
        for s in SIDES:
            a=at(p['hand'+str(s)],GRIP)
            p['handle'+str(s)]=frame(a)
            span(p,'rope'+str(s),a,tip)
        p['stack']=frame(.227*q*Z)
    else:
        shoe_pair(p,.235,8 if i==175 else 2,57 if i==175 else 43,68,q,turn=18)
        hip=p['pelvis'][:,3]
        tip=hip+v(.164-.277*q,0,-.187)
        for s in SIDES:
            a=shoulder(p,s)
            goal=tip+.099*X+s*.066*Y
            d=unit(goal-a)
            wrist=a+.577*d
            arm(p,s,wrist,-s*Y,-d,X+s*.155*Y)
            grip=at(p['hand'+str(s)],GRIP)
            p['handle'+str(s)]=frame(grip)
            span(p,'rope'+str(s),grip,tip)
        if cable:p['stack']=frame(.196*(1-q)*Z)
    span(p,'wire',anchor+.145*Z,tip)


@scenes(111,122,147,148,156,169,189,227)
def standing_hip(i,m,p,t):
    s=side(t)
    adduct=i in (111,122)
    cable=i in (122,169)
    front=i in (147,169,227)
    hold=i in (156,169,189)
    ankle_band=i in (111,122,147,148,169,227)
    if m is not None:
        if hold:
            if i==189:
                bench_pad(m,.486,.413,.817,.433)
                m.beam('pad',v(.44,0,.471),v(.46,0,1.055),.437,.044)
                m.tube('steel',v(.46,-.253,1.054),v(.46,.253,1.054),.019)
            else: rail(m,.672 if i==169 else .494,height=1.16)
        if ankle_band:
            if cable:
                for part in m.parts:
                    if part.bone=='root':part.bone='rail'
                pulley(m,O)
            else:
                m.attach('root')
                plank(m,.031*Z,.239,.322,.062)
                m.tube('steel',O,(.813 if i==227 else .278)*Z,.025)
                lead(m,'wire',.011)
            m.attach('cuff')
            radius=.068 if i==227 else .049
            m.tube('band',-.033*Z,.033*Z,radius)
        return
    q=cycle(t*2%1)
    hip=v(0,0,.931)
    if i==227:hip=v(.042+.017*q,0,.913+.026*q)
    torso(p,hip,29 if i==169 else 3)
    leg(p,-s,frame(v(0,-.128*s,.09)))
    start=hip+HIPS*s*Y
    if i==227:
        leg(p,s,frame(v(.087,s*.134,.09)))
    elif i==148:
        knee=start-FEMUR*direction(-18-74*q)
        ankle=knee-TIBIA*direction(6+18*q)
        leg(p,s,rotate_y(1+20*q,ankle),knee)
    else:
        if adduct:d=unit(v(.27,s*(.478-.859*q),-1))
        elif i==189:d=unit(v(.07,s*(.164+.94*q),-1))
        else:d=unit(v(-.19-(.94 if i==169 else .65)*q,s*.103,-1))
        knee=start+FEMUR*d
        ankle=knee+TIBIA*d
        pitch=2 if adduct or i==189 else 3+36*q
        leg(p,s,rotate_y(pitch,ankle),knee)
    if hold:
        hold_rail(p,.46 if i==189 else .672 if i==169 else .494,1.054 if i==189 else 1.16)
    else:
        for h in SIDES: arm(p,h,hip+v(.013,.201*h,.146),-h*Y,Z,-X+h*.55*Y)
    if ankle_band:
        anchor=.935*s*Y if adduct else (.949 if front else -.931)*X
        p['root']=frame(anchor)
        p['cuff']=compose(p['shin'+str(s)],frame((-.034 if i==227 else -.36)*Z))
        point=p['cuff'][:,3]
        span(p,'wire',anchor+(.513 if i==227 else .145)*Z,point)
        if cable:
            p['rail']=frame(O)
            p['stack']=frame(anchor+.287*q*Z)


@scenes(152,229)
def single_hinge(i,m,p,t):
    if m is not None:
        if i==152:core.bell(m,'bell')
        return
    s=side(t)
    q=cycle(t*2%1)
    lean=4+73*q
    knee=v(.049+.048*q,.119*s,.09+sqrt(TIBIA**2-(.049+.048*q)**2))
    h=knee+direction(-10-29*q)*sqrt(FEMUR**2-.032**2)-.119*s*Y
    torso(p,h,lean,pelvis=.8*lean)
    leg(p,s,frame(v(0,.119*s,.09)),knee)
    back=direction(15+62*q)
    k=h-HIPS*s*Y-FEMUR*back
    leg(p,-s,rotate_y(2+68*q,k-TIBIA*back),k)
    for a in SIDES:
        if i==152 and a==-s:
            hang(p,a,spread=.055)
            bell_in_hand(p,a,at(p['hand'+str(a)],GRIP))
        else: balance(p,a,11*q,.17+1.23*q)


# Ankle work, sleds, and seated lever machines
OPEN_HANDS.add(194)
SEATED_CALF={133,186}


@scenes(125,126,131,133,183,186,193,196,208,209,230)
def raises(i,m,p,t):
    lifted=i in (125,133,230)
    s=side(t) if lifted else 0
    h=.096 if i==125 else 0 if i in (126,183) else .133
    if m is not None:
        if i==125:
            m.tube('chrome',v(.131,-.217,.081),v(.131,.217,.081),.015)
            for a in SIDES:
                m.tube('rubber',v(.131,a*.178,.081),v(.131,a*.242,.081),.081,steps=8)
        elif h:
            a,b=(-.131,.043) if i==196 else (.087,.267)
            if i==133:
                m.attach('step')
                plank(m,v(.17,0,h/2),.152,.17,h)
            else: platform(m,(a+b)/2,h,.474,b-a)
        if i in (125,230):rail(m,.483,height=1.191)
        if i==126:band_handles(i,m,None)
        if i==131:
            rail(m,.92,height=.974)
            m.attach('root')
            m.beam('frame',v(-.406,0,.043),v(-.406,0,1.438),.107,.087)
            plank(m,v(-.406,0,.044),.575,.266,.088)
            m.attach('pad')
            m.beam('frame',v(-.406,0,.19),v(.09,0,.19),.088,.06)
            plank(m,v(-.004,0,.141),.367,.233,.082,'pad')
        if i in (183,193,196,208):
            if i in SMITH:rack(m,-.073,smith=True)
            barbell(m,16)
        if i==209:equipment.dumbbells(m)
        if i in SEATED_CALF:
            bench_pad(m,.516,-.671,-.209,.372)
            if i==133:
                m.attach('load')
                m.tube('steel',-.123*Z,.123*Z,.017)
                for a in SIDES:m.tube('rubber',.077*a*Z,.145*a*Z,.079)
            else:
                m.beam('frame',v(.413,0,.05),v(.413,0,.637),.081,.078)
                m.beam('frame',v(-.451,0,.047),v(.457,0,.047),.084,.079)
                m.attach('lever')
                m.beam('frame',O,-.487*X,.046,.078)
                m.tube('steel',-.238*Y,.238*Y,.036)
                m.beam('pad',v(-.475,-.219,-.061),v(-.475,.219,-.061),.134,.061)
                m.tube('steel',v(-.476,-.32,.017),v(-.476,.32,.017),.017)
                for a in SIDES:
                    m.tube('rubber',a*.093*Y,a*.149*Y,.106)
        return
    u=t*2%1 if lifted else t
    q=cycle(u)
    free=0
    if i==230:
        q=smooth(u,.02,.235)-smooth(u,.34,.913)
        free=smooth(u,.231,.335)-smooth(u,.906,.99)
    angle=(-14 if h else 0)+(47 if h else 31)*q
    foot=forefoot(v(.209,0,h),angle)
    if i==196:
        foot=rotate_y(12-36*q)
        foot[:,3]=-.065*X+h*Z-at(foot,-.065*X-.09*Z)
    if i==125:
        foot=rotate_y(angle)
        foot[:,3]=v(.131,0,h)-at(foot,v(.131,0,-.09))
        free=1
    if i==133:p['step']=frame(.121*s*Y)
    if i in SEATED_CALF:hip=v(-.464,0,.635)
    else:hip=v(.021 if i!=196 else 0,0,foot[2,3]+.846)
    torso(p,hip,67 if i==131 else 12 if i in SEATED_CALF else 2)
    for a in SIDES:
        f=foot.copy()
        f[:,3]+=a*.121*Y
        if a==-s:
            f[:,3]+=free*v(-.136,0,.178)
            if i==133:f=frame(v(-.006,.193*a,.09))
        leg(p,a,f,pole=X+.66*Z if i in SEATED_CALF else X)
    if i in (125,230):hold_rail(p,.483,1.191)
    if i==126:band_handles(i,None,p)
    if i==131:
        hold_rail(p,.92,.974)
        p['pad']=frame(hip)
    if i in (183,193,196,208):high_bar(p)
    if i==209:
        for a in SIDES:hang(p,a,load=True)
    if i in SEATED_CALF:
        knee=p['shin'+str(s or 1)][:,3]
        if i==133:
            pos=hip+.79*(knee-hip)+.224*Z
            p['load']=frame(pos)
            grasp(p,s,pos,-s*Y,Z,-X+.6*s*Y)
            arm(p,-s,hip+v(.211,-.187*s,.106),-Z,-X,-X-.33*s*Y)
        else:
            pivot=v(.413,0,.637)
            a=degrees(np.arcsin((knee[2]+.156-.637)/.475))
            p['lever']=rotate_y(a,pivot)
            for b in SIDES:
                grip=at(p['lever'],v(-.476,.256*b,.017))
                grasp(p,b,grip,-Z,-X,-X+b*.32*Y)


@scenes(123,124,162)
def leg_press(i,m,p,t):
    if m is not None:
        legs.legpress(m)
        if i!=162:
            # Lengthen the two carriage links to keep the bearings concentric
            # with the rails when only the forefoot rests on the plate.
            offset=.383 if i==124 else .361
            for s in SIDES:
                at_rail=-.453*legs.PLANE+s*.363*Y
                actual=at_rail-offset*legs.PLANE
                m.beam('steel',at_rail,actual,.061,.061)
                m.tube('steel',actual-.14*legs.RAIL,actual+.068*legs.RAIL,.056)
        return
    q=cycle(t)
    is_calf=i!=162
    legs.press(p,0 if is_calf else q)
    r=legs.RAIL
    normal=legs.PLANE
    for s in SIDES:
        ankle=legs.PRESS_BASE+r*(.836 if is_calf else .832-.221*q)+s*(.111 if i==123 else .158 if i==124 else .078)*Y
        angle=(-12+42*q) if is_calf else 0.
        leg(p,s,rotate_y(-135+angle,ankle),pole=normal+s*(.141 if is_calf else .087)*Y)
    if is_calf:
        stretch=sin(rad(angle))*(.21 if angle>0 else .105)+.09*cos(rad(angle))
        p['sled']=frame(legs.PRESS_BASE+r*(.836+stretch)+normal*(.383 if i==124 else .361))


@scenes(145,160,161)
def sled(i,m,p,t):
    tilt=-69 if i==160 else -40
    up=direction(tilt)
    fwd=direction(tilt+90)
    base=v(.341,0,.355)
    if m is not None:
        for s in SIDES:
            start=base+.389*s*Y-.193*fwd
            end=start+1.587*up
            m.tube('chrome',start,end,.027)
            for a in (start,end):
                m.beam('frame',a,a*v(1,1,0)+.052*Z,.072,.068)
            m.beam('frame',start*v(1,1,0)+.047*Z,end*v(1,1,0)+.047*Z,.086,.086)
        m.beam('rubber',base-.113*up-.211*fwd,base-.113*up+.376*fwd,.784,.049)
        m.attach('slide')
        m.beam('pad',-.148*X-.102*Z,-.148*X+.809*Z,.398,.071)
        for s in SIDES:
            a=v(-.193,.389*s,0)
            m.tube('frame',a-.126*Z,a+.469*Z,.056)
            m.beam('frame',a+.274*Z,v(-.191,0,.274),.061,.059)
            m.tube('chrome',a+.092*Z,a+.092*Z+s*.31*Y,.023)
            m.tube('rubber',a+.092*Z+s*.118*Y,a+.092*Z+s*.194*Y,.173)
            m.beam('pad',v(-.145,.18*s,.613),v(.145,.18*s,.613),.141,.084)
            m.tube('steel',v(.126,.161*s,.625),v(.126,.344*s,.625),.017)
            m.tube('rubber',v(.126,.323*s,.625),v(.126,.323*s,.416),.018)
        return
    q=cycle(t)
    if i==160:q=1-q
    hip=base+up*(.835-.237*q)
    torso(p,hip,tilt,tilt,tilt)
    p['slide']=rotate_y(tilt,hip)
    for s in SIDES:
        width=.077 if i==161 else .158
        leg(p,s,rotate_y(tilt,base+width*s*Y),pole=fwd+.148*s*Y)
        grasp(p,s,at(p['slide'],v(.126,.323*s,.517)),-s*Y,-up,fwd+Y*s*.32-up)


@scenes(194)
def vertical_press(i,m,p,t):
    if m is not None:
        rack(m,-.112,smith=True,height=1.56)
        barbell(m,16)
        return
    hip=.13*Z
    torso(p,hip,-90,-99,-90)
    h=.485+.346*cycle(t)
    p['bar']=frame(hip-.112*X+(h+.105)*Z)
    for s in SIDES:
        leg(p,s,rotate_y(-180,hip+h*Z+s*.151*Y),pole=X+.14*s*Y)
        arm(p,s,v(-.057,.351*s,.037),-Z,-X,s*Y)


@scenes(185,188,191,214,215)
def seated(i,m,p,t):
    squeeze=i in (214,215)
    extension=i==191
    hip=.635*Z
    width=.15 if squeeze else HIPS
    if m is not None:
        bench_pad(m,.516,-.234,.306,.424)
        m.beam('pad',v(-.136,0,.528),v(-.21,0,1.265),.391,.073)
        for s in SIDES:
            a=v(-.052,.28*s,.669)
            m.tube('steel',v(.035,.172*s,.424),a+.118*X,.021)
            m.tube('rubber',a-.097*X,a+.145*X,.018)
            if squeeze:
                m.beam('frame',v(0,s*HIPS,.039),v(0,s*HIPS,.531),.065,.061)
                m.attach('lever'+str(s))
                b=v(.36,(.105 if i==214 else -.055)*s,-.115)
                m.beam('frame',-.135*Z,b,.054,.053)
                m.tube('pad',b,b+.208*Z,.062 if i==214 else .044)
                m.beam('frame',b,v(.372,0,-.488),.046,.043)
                plank(m,v(.422,0,-.531),.17,.387,.028,'rubber')
                m.attach('root')
        if squeeze:return
        if i==185:
            plank(m,v(1.19,0,.061),.412,.179,.122)
            for s in SIDES:
                lead(m,'band'+str(s),.012)
                m.attach('cuff'+str(s))
                m.tube('band',-.035*Z,.035*Z,.045)
            return
        pivot=hip+FEMUR*X
        for s in SIDES:
            a=pivot+.235*s*Y
            m.beam('steel',a,v(.125,.235*s,.465),.056,.052)
            m.tube('frame',a-.038*Y,a+.038*Y,.054)
        if not extension:
            m.tube('pad',v(.26,-.224,.77),v(.26,.224,.77),.069)
        m.attach('lever')
        tip=v(.097 if extension else -.116,0,-.351)
        for s in ((1,) if extension else SIDES):
            a=s*.258*Y
            m.beam('frame',a,a+tip,.044,.039)
            m.tube('accent',a-.044*Y,a+.044*Y,.03)
            m.tube('steel',tip+a,tip,.017)
        m.tube('pad',tip+(.01 if extension else -.194)*Y,tip+.194*Y,.065)
        return
    q=cycle(t*2%1) if extension else cycle(t)
    torso(p,hip,-6,-2,0)
    for s in SIDES:
        y=s*Y
        grasp(p,s,v(-.043,.28*s,.669),-y,Z,-X+.64*y)
        h=hip+y*HIPS
        if squeeze:
            angle=s*((2+39*q) if i==214 else (44-33*q))
            r=yaw(h,angle)
            p['lever'+str(s)]=r
            k=at(r,FEMUR*X)
            a=k-TIBIA*Z
            leg(p,s,yaw(a,angle),k,twist=abs(angle))
        else:
            knee=h+FEMUR*X
            angle=(-84*q if s==side(t) else 0) if extension else -76+92*q
            ankle=knee-TIBIA*direction(angle)
            leg(p,s,rotate_y(angle+6,ankle),knee)
            if i==185:
                a=at(p['shin'+str(s)],-.355*Z)
                p['cuff'+str(s)]=rotate_y(angle,a)
                span(p,'band'+str(s),a,v(1.19,.119*s,.09))
            elif not extension or s==side(t):
                p['lever']=rotate_y(angle,hip+FEMUR*X)
                if extension and s<0:p['lever'][:,1]*=-1


# Multi-stage steps and unilateral loads
OPEN_HANDS.update({154,228,231,232})


def free_balance(p,swing=38):
    for a in SIDES:balance(p,a,swing,.26)


@scenes(114,231)
def lateral_lunge(i,m,p,t):
    if m is not None:
        if i==114:barbell(m,16)
        return
    s=side(t)
    u=t*2%1
    q=cycle(u)
    if i==114:
        near,far=.497,.497
        shift_y=.283*q
        lift=0.
    else:
        step=smooth(u,0,.357)-smooth(u,.637,1)
        near,far=.136+.72*step,.136
        shift_y=.684*q
        lift=.133*sin(pi*step)
    dx=-.186*q
    height=.09+sqrt(.846**2-dx*dx-(shift_y+far-HIPS)**2)
    hip=v(dx,s*shift_y,height)
    torso(p,hip,25*q)
    for a in SIDES:
        pos=v(0,(near if a==s else far)*a,.09+(lift if a==s else 0))
        leg(p,a,yaw(pos,a*21),pole=X+.44*a*Y,twist=19)
    if i==114:high_bar(p)
    else:
        for a in SIDES:
            arm(p,a,at(p['spine'],v(.25,a*.051,.429)),-a*Y,-Z,-X+.61*a*Y-Z)


def constrained_hips(hip,feet):
    for a,f in feet.items():
        d=f[:,3]-hip-HIPS*a*Y
        hip[2]=min(hip[2],f[2,3]+sqrt(max(.001,.849**2-np.dot(d[:2],d[:2]))))
    return hip


@scenes(116,135,228)
def stepping(i,m,p,t):
    if m is not None:
        if i==228:
            platform(m,.05,.179,.322,.466)
        else:
            box(m,.338,.816,.303)
            if i==116:barbell(m,16)
            else:equipment.dumbbells(m)
        return
    s=side(t)
    q=cycle(t*2%1)
    if i==228:
        hip=v(-.151*q,-.021*s,1.069-.194*q)
        torso(p,hip,18*q)
        leg(p,s,frame(v(0,.076*s,.269)),pole=X)
        leg(p,-s,rotate_y(-13,v(.043,-s*.379,.268-.166*q)),pole=X)
        free_balance(p,18+52*q)
    else:
        first=smooth(q,.0,.388)
        last=smooth(q,.384,1)
        first_x=.536*smooth(first,.179,.96)
        last_x=.536*smooth(last,.29,1.)
        feet={
            s:frame(v(first_x,s*.123,.09+.303*smooth(first,0,.44)+.097*sin(pi*first))),
            -s:frame(v(last_x,-s*.123,.09+.303*smooth(last,0,.59)+.107*sin(pi*last)))
        }
        hip=v(.536*smooth(q,.128,.863),0,.935+.303*smooth(q,.35,.894))
        constrained_hips(hip,feet)
        torso(p,hip,12*sin(pi*q))
        for a in SIDES: leg(p,a,feet[a],pole=X+.27*Z)
        if i==116:high_bar(p)
        else:
            for a in SIDES:hang(p,a,load=True)


@scenes(136,158,159,213,232)
def split_work(i,m,p,t):
    if m is not None:
        if i in (136,159):
            if i==136:platform(m,.046,.089,.535,.416)
            else:rack(m,-.049,smith=True)
            barbell(m,16)
        if i==213:
            rail(m,-.825,height=1.914)
            for a in SIDES:lead(m,'strap'+str(a),.014,'band')
            lead(m,'sling',.024,'rubber')
        if i==158:core.bell(m,'bell')
        return
    s=side(t)
    u=t*2%1
    if i==232:
        legs.lunge(p,35,t)
        for h in SIDES:
            p.pop('weight'+str(h))
            balance(p,h,28*s*h*cycle(u))
    if i==136:
        step=smooth(u,.0,.33)-smooth(u,.67,1)
        q=smooth(u,.104,.465)-smooth(u,.535,.902)
        rear=forefoot(v(.209-.878*step,s*.121,.089*(1-step)+.143*sin(pi*step)),63*step)
        feet={s:rear,-s:frame(v(0,-.121*s,.179))}
        hip=constrained_hips(v(-.402*q,0,1.023-.49*q),feet)
        torso(p,hip,6*q)
        for h,f in feet.items():leg(p,h,f,pole=X)
        high_bar(p)
    if i==159:
        legs.lunge(p,36,t)
        guided_rack(p,-.049)
    if i==213:
        legs.lunge(p,37,t)
        rear=p['foot'+str(-s)]
        # The sling swings in an arc without stretching its support straps.
        center=at(rear,v(.126,0,-.081))
        rear[2,3]+=1.91-sqrt(1.586**2-(center[0]+.825)**2-.003**2)-center[2]
        leg(p,-s,rear,pole=X-.33*Z)
        for h in SIDES:
            p.pop('weight'+str(h))
            balance(p,h,52*cycle(u))
            a=at(rear,v(.126,.071*h,-.081))
            span(p,'strap'+str(h),v(-.825,-.117*s+.074*h,1.91),a)
        span(p,'sling',at(rear,v(.126,-.071,-.081)),at(rear,v(.126,.071,-.081)))
    if i==158:
        # Reach from either side of the lead thigh. Transfer the handle only
        # once both wrists have cleared the knee and the bell is below it.
        reach=smooth(u,0,.31)-smooth(u,.69,1)
        dip=smooth(u,.08,.427)-smooth(u,.573,.92)
        feet={s:forefoot(v(.209,.126*s,0),64*reach),
              -s:frame(v(.999*reach,-s*.125,.09+.134*sin(pi*reach)))}
        hip=constrained_hips(v(.575*reach,0,.934-.426*dip),feet)
        torso(p,hip,47*dip,19*dip)
        for h,f in feet.items():leg(p,h,f,pole=X+(.24 if h==-s else -.33)*Z)
        meeting=smooth(u,.351,.488)-smooth(u,.512,.649)
        pass_y=.095*(smooth(u,.341,.49)-smooth(u,.51,.661))
        for a in SIDES:
            start=shoulder(p,a)
            into=(a==s and u<.5) or (a!=s and u>=.5)
            y=.311*a*(1-meeting)-s*pass_y+meeting*.055*a
            goal=hip+v(.092+.176*dip,y,-.148+.010*(1-dip))
            if not into:goal+=.093*(1-meeting)*Z
            wrist=start+unit(goal-start)*min(.579,np.linalg.norm(goal-start))
            arm(p,a,wrist,-X,Z,-X+a*1.87*Y)
            if into:p['bell']=frame(at(p['hand'+str(a)],GRIP)-a*.055*Y)


@scenes(153,190,195)
def single_squat(i,m,p,t):
    if m is not None:
        if i==153:legs.goblet(m)
        if i==190:
            box(m,-.502,-.076,.501)
            rail(m,.825,height=1.82)
            for a in SIDES:lead(m,'strap'+str(a))
        if i==195:
            rack(m,-.068,smith=True)
            barbell(m,16)
        return
    s=side(t)
    q=cycle(t*2%1)
    h,k,a=squat_chain(.117,2+34*q,2+(57 if i==190 else 108)*q,q)
    hip=h
    torso(p,hip,31*q)
    leg(p,s,frame(a*v(1,s,1)),k*v(1,s,1))
    d=direction(-22-(53 if i==190 else 70)*q)
    knee=hip-HIPS*s*Y-FEMUR*d
    leg(p,-s,rotate_y(-22-62*q,knee-TIBIA*d),knee)
    if i==153:
        p['bell']=frame(at(p['spine'],v(.232,0,.349)))
        for a in SIDES:grasp(p,a,at(p['bell'],v(0,a*.087,.091)),-a*Y,-Z,v(.35,a*.18,-1))
    if i==195:guided_rack(p,-.068)
    if i==190:
        for a in SIDES:
            grip=shoulder(p,a)+v(.447,-.072*a,.081)
            grasp(p,a,grip,-a*Y,-Z,-X-Z)
            span(p,'strap'+str(a),v(.825,.118*a,1.818),grip)


@scenes(150,168)
def offset_bar(i,m,p,t):
    if m is not None:return barbell(m,22)
    s=side(t)
    q=cycle(t*2%1 if i==168 else t)
    if i==168:
        legs.hinge(p,22,q)
        hang(p,s,load=False,spread=.163)
        balance(p,-s,5,.74)
        center=at(p['hand'+str(s)],GRIP)
        drop=(.225-center[2])*(1-q)
        if drop<0:
            a=shoulder(p,s)
            wrist=p['hand'+str(s)][:,3]+drop*Z
            if np.linalg.norm(wrist-a)<.581:arm(p,s,wrist,-s*Y,Z)
        p['bar']=yaw(at(p['hand'+str(s)],GRIP),90)
        return
    shoe_pair(p,.256,22,98,43,1-q,turn=39)
    for a in SIDES:
        start=shoulder(p,a)
        d=v(.225*a,-.167*a,0)
        wrist=start+d-sqrt(.581**2-np.dot(d,d))*Z
        arm(p,a,wrist,-a*Y,Z,elbow=start+(wrist-start)*UPPER/.581)
    p['bar']=yaw((at(p['hand1'],GRIP)+at(p['hand-1'],GRIP))/2,90)


@scenes(154,155)
def kneeling(i,m,p,t):
    if m is not None:
        if i==155:barbell(m,16)
        return
    if i==155:
        a=66*cycle(t)
        knee=.057*Z
        hip=knee+FEMUR*direction(-a)
        torso(p,hip,a*.33)
        for s in SIDES:
            k=knee+HIPS*s*Y
            leg(p,s,rotate_y(156,k-TIBIA*X),k)
        high_bar(p)
        return
    # Sit onto heels, drive hips through, swing feet under the hips, catch
    # the squat and finish standing. Cut to a fresh kneel for the next effort.
    t=t*.688
    bend,shin,pitch,lean,swing,raise_knee=phases(t,[
        (0,5,90,163,0,0,0),(.15,63,90,163,27,-51,0),
        (.261,0,90,163,5,81,.008),(.354,47,62,69,21,98,.312),
        (.451,100,34,0,37,65,.389),(.51,110,34,0,37,42,.389),
        (.659,3,3,0,1,0,.462)])
    sole=.09*cos(rad(pitch))+.216*sin(rad(pitch))
    sole=max(sole,.217*sin(rad(pitch))+.046*cos(rad(pitch)))
    z=max(.057+raise_knee,sole+TIBIA*cos(rad(shin)))
    z+=.091*smooth(t,.261,.354)*(1-smooth(t,.354,.451))
    knee=.109*X+z*Z
    if t>=.451:
        knee=(.109-TIBIA*sin(rad(34)))*X+TIBIA*direction(shin)+.09*Z
    hip=knee+FEMUR*direction(-bend)
    torso(p,hip,lean)
    for s in SIDES:
        k=knee+s*HIPS*Y
        leg(p,s,rotate_y(pitch,k-TIBIA*direction(shin)),k)
        swing_arms(p,s,swing,19)


@scenes(157,182)
def carry_frame(i,m,p,t):
    machine=i==157
    if m is not None:
        if machine:
            m.beam('frame',v(1.279,-.506,.058),v(1.279,.506,.058),.11,.102)
            for s in SIDES:
                y=s*.417*Y
                m.tube('steel',v(1.279,0,.04)+y,v(1.279,0,.354)+y,.038)
        m.attach('bar')
        for s in SIDES:
            a=.339*s*Y
            for sign in SIDES:
                b=a+.175*sign*X
                m.tube('steel',b,b+.13*Z,.019)
            m.tube('rubber',a-.175*X+.125*Z,a+.175*X+.125*Z,.017)
            if machine:
                m.beam('frame',a-.235*X,a+1.22*X,.064,.064)
                m.tube('steel',a+1.219*X,a+1.219*X+.134*s*Y,.034)
            else:
                m.beam('frame',a-.388*X,a+.388*X,.062,.063)
                for sign in SIDES:
                    b=a+.355*sign*X
                    m.tube('steel',b,b-.19*Z,.021)
                    plank(m,b-.195*Z,.091,.115,.057)
            m.tube('chrome',a,a+.332*s*Y,.024)
            m.tube('rubber',a+.11*s*Y,a+.18*s*Y,.221)
        if not machine:
            for sign in SIDES:m.beam('frame',v(.353*sign,-.365,0),v(.353*sign,.365,0),.078,.075)
        return
    legs.hinge(p,27,cycle(t))
    if machine:
        # The lever is a rigid link from the front pivot to both grips.
        pivot=v(1.279,0,.225)
        start=shoulder(p,1)
        lo,hi=0.,34.
        for _ in range(16):
            angle=(lo+hi)*.5
            wrist=at(rotate_y(angle,pivot),v(-1.22,.363,.125))+.078*Z
            if np.linalg.norm(wrist-start)>.58098:lo=angle
            else:hi=angle
        p['bar']=rotate_y(hi,at(rotate_y(hi,pivot),-1.22*X))
        for s in SIDES:
            point=at(p['bar'],v(0,.339*s,.125))
            grasp(p,s,point,-s*Y,Z,-X+s*.33*Y)


@scenes(206)
def plate_step(i,m,p,t):
    if m is not None:
        barbell(m,16)
        m.attach('plate')
        m.tube('rubber',O,.032*Z,.178)
        m.tube('steel',.03*Z,.034*Z,.051)
        return
    s=side(t)
    u=t*2%1
    q=smooth(u,.012,.166)-smooth(u,.181,.323)
    # Step around the plate one shoe at a time, slide it with the inner
    # edge of the trailing sole, then step onto the relocated plate.
    across=smooth(u,.337,.474)
    close=smooth(u,.477,.631)
    push=smooth(u,.644,.768)
    onto=smooth(u,.777,.886)
    reset=smooth(u,.891,.995)
    p['plate']=frame(s*.238*(1-2*push)*Y)
    outer=.238+.394*(across-reset)
    inner=-.238+.710*smooth(u,.477,.603)-.476*push-.234*smooth(u,.825,.886)
    feet={s:frame(v(0,s*outer,.09+.034*(1-across)+.086*(sin(pi*across)+sin(pi*reset)))),
          -s:frame(v(0,s*inner,.09+.034*onto+.086*(sin(pi*close)+sin(pi*onto))))}
    hip=v(-.225*q,s*(outer+inner)*.5,.891-.373*q)
    constrained_hips(hip,feet)
    torso(p,hip,28*q)
    for a in SIDES:leg(p,a,feet[a],pole=X+a*.31*Y)
    high_bar(p)


@scenes(217)
def sissy(i,m,p,t):
    if m is not None:
        m.beam('steel',v(.062,.501,0),v(.062,.501,1.68),.065,.067)
        plank(m,v(.062,.501,.046),.152,.62,.082)
        m.attach('spine')
        m.tube('rubber',v(.124,0,.354),v(.185,0,.354),.151)
        return
    q=cycle(t)
    foot=forefoot(.209*X,7+35*q)
    knee=foot[:,3]+TIBIA*direction(8+43*q)
    hip=knee+sqrt(FEMUR**2-.034**2)*direction(-8-37*q)
    torso(p,hip,-8-37*q,pelvis=-8-37*q)
    for s in SIDES:
        f=foot.copy()
        f[:,3]+=.121*s*Y
        leg(p,s,f,knee+.121*s*Y)
    grasp(p,1,v(.062,.501,1.231),Y,Z,-X)
    arm(p,-1,at(p['spine'],v(.207,-.056,.323)),-p['spine'][:,0],-Y,-Y-Z)


# Alternating ground locomotion. The root follows travel only on open ground.
TRAILERS={771,775,807,878,879}
TREADMILL={819,865,904}
WALKERS={771,794,807,861,878,879,904,905,909}
OPEN_HANDS.update({775,777,782,806,819,826,830,831,836,868,870,873,877,
                   900,904,908,910})


def cone(m,center,h=.201):
    plank(m,center+.009*Z,.173,.173,.018,'rubber')
    m.tube('accent',center+.016*Z,center+h*Z,.076,.018)
    m.tube('trim',center+.55*h*Z,center+.66*h*Z,.047,.041)


def running_arms(p,t,amount=1):
    for a in SIDES:
        u=t+(.5 if a>0 else 0)
        swing=-27-amount*46*cos(2*pi*u)
        swing_arms(p,a,swing,68+11*amount*sin(2*pi*u))


def sled_tools(i,m):
    m.attach('root')
    sign=1 if i in (771,879) else -1
    c=1.39*sign*X
    for s in SIDES:
        plank(m,c+.043*Z+.196*s*Y,.066,.749,.084)
    plank(m,c+.076*Z,.461,.497,.044)
    m.tube('chrome',c+.08*Z,c+.516*Z,.028)
    for j in range(4):m.tube('rubber',c+(.095+.054*j)*Z,c+(.147+.054*j)*Z,.159)
    for s in SIDES:
        lead(m,'tether'+str(s),.012,'band')
        if i in (807,879):
            m.attach('grip'+str(s))
            m.tube('rubber',-.085*Y,.085*Y,.016)
    if i in (775,878):
        m.attach('pelvis')
        m.tube('rubber',-.034*Z,.043*Z,.148)


def sled_ties(i,p,t):
    sign=1 if i in (771,879) else -1
    for s in SIDES:
        anchor=at(p['root'],v(sign*1.222,s*.164,.093))
        if i in (775,878):top=at(p['pelvis'],v(-.104,s*.109,0))
        else:
            if i==807:
                d=unit(.94*X-.233*Z+s*.23*Y)*(.298+.277*cycle(t*2%1))
                arm(p,s,shoulder(p,s)+d,-Z,-X,-X-Z+s*.7*Y)
            elif i==879:reaching(p,s,Z+.08*X,X)
            else:reaching(p,s,X-.59*Z,-Z)
            top=at(p['hand'+str(s)],GRIP)
            p['grip'+str(s)]=frame(top)
        span(p,'tether'+str(s),anchor,top)


def treadmill(m):
    m.attach('root')
    plank(m,v(-.08,0,.075),.754,1.783,.15)
    plank(m,v(-.084,0,.15),.603,1.625,.021,'rubber')
    for s in SIDES:
        y=s*.348*Y
        m.beam('steel',v(.722,0,.13)+y,v(.578,0,1.318)+y,.054,.074)
        m.tube('frame',v(.203,0,1.096)+y,v(.606,0,1.098)+y,.031)
        m.tube('frame',v(.6,0,1.291)+y,v(.6,0,1.291),.031)
        m.tube('rubber',v(.224,0,1.096)+y,v(.466,0,1.096)+y,.036)
    m.beam('frame',v(.545,0,1.239),v(.677,0,1.401),.536,.062)
    m.beam('pad',v(.532,0,1.286),v(.612,0,1.388),.346,.04)
    for j in range(6):
        m.attach('tread'+str(j))
        plank(m,O,.515,.014,.002,'trim')


def run_gear(i,m):
    if i in TRAILERS: sled_tools(i,m)
    if i in TREADMILL: treadmill(m)
    if i==856:prowler(m)
    if i==861:carry_frame(182,m,None,0)
    if i in (868,873):
        m.attach('marker')
        cone(m,O,.166)
    if i==830:
        m.attach('line')
        plank(m,O,.81,.049,.006,'trim')
    if i==909:
        m.attach('weight')
        m.tube('chrome',-.154*X,.154*X,.015)
        for h in SIDES:m.tube('rubber',h*.084*X,h*.161*X,.102,steps=8)
    if i==877:
        for s in SIDES:
            m.attach('foot'+str(s))
            plank(m,v(.062,0,-.113),.033,.291,.043,'steel')
            for j in range(4):
                a=v(-.06+.082*j,0,-.139)
                m.tube('rubber',a-.016*Y,a+.016*Y,.041)
                m.tube('chrome',a-.02*Y,a+.02*Y,.019)
    if i==900:
        plank(m,v(0,0,-.031),.7,1.479,.062,'pad')
        for j in range(7):
            m.attach('trail'+str(j))
            m.oval('steel',O,(.048,.024,.017))
    if i==905:
        m.attach('yoke')
        m.tube('pad',-.602*Y,.602*Y,.042)
        for s in SIDES:
            top=.571*s*Y
            lower=top-1.332*Z
            m.beam('frame',top+.203*Z,lower,.063,.071)
            plank(m,lower,.112,.808,.061)
            for a in SIDES:
                pin=lower+.322*a*X
                m.tube('steel',pin,pin+.334*Z,.018)
                for j in range(3):m.tube('rubber',pin+(.031+.054*j)*Z,pin+(.083+.054*j)*Z,.128)
    if i==794:
        m.tube('frame',v(0,.986,0),v(0,.986,1.329),.049)
        m.tube('steel',v(0,.986,0),v(0,.986,.093),.22)
        m.attach('wheel')
        m.tube('steel',-.38*Y,.991*Y,.03)
        m.tube('steel',.62*Y,.62*Y-.589*Z,.031)
        for j in range(4):
            center=.62*Y-(.571-j*.054)*Z
            m.tube('rubber',center,center+.051*Z,.154)


def prowler(m):
    m.attach('root')
    for s in SIDES:
        y=.27*s*Y
        m.beam('frame',v(.947,0,.048)+y,v(1.716,0,.048)+y,.082,.085)
        m.tube('steel',v(1.001,0,.049)+y,v(1.001,0,1.279)+y,.026)
        m.tube('rubber',v(1.001,0,.673)+y,v(1.001,0,1.271)+y,.031)
    plank(m,v(1.326,0,.097),.613,.424,.061)
    m.tube('chrome',v(1.326,0,.064),v(1.326,0,.605),.027)
    for j in range(5):m.tube('rubber',v(1.326,0,.123+.052*j),v(1.326,0,.174+.052*j),.187)


def stride_phase(u,length,contact):
    w=max(0,(u-contact)/(1-contact))
    return length*(contact-2*u+2*w-sin(2*pi*w)/pi),w


def stride(i,p,t):
    walking=i in WALKERS
    backward=i in (771,879)
    turn_angle=360*t
    if i==794:t=(t*8)%1
    length={806:.357,836:.48,830:.453,856:.329,909:.329,794:.272,877:.419}.get(i,.385 if walking else .514)
    contact=.53 if walking else .363
    direction_x=-1 if backward else 1
    dx=2*length*t*direction_x
    deck=.1605 if i in TREADMILL else .09 if i==877 else 0.
    if i in TREADMILL|{794,873,900,910}:dx=0.
    bob=cos(4*pi*(t-.13))
    lean={771:-12,807:22,856:46,877:29,878:26,819:7,865:12,830:25,868:18}.get(i,3)
    c=v(dx,0,.901-.016*bob+deck)
    if i in (856,878,807):c[2]=.781-.013*bob
    if i==877:c[2]=.826-.033*bob
    if i==806:c[2]+=.043*(1-bob)
    if i==830:
        x=smooth(t,.023,.34)
        lean=53-38*x
        c[2]=(.68+.189*x)-.015*bob
    if i==868:
        hop=smooth(t,.003,.129)-smooth(t,.151,.28)
        c+=v(0,.68*hop,.244*sin(pi*hop))
    feet={}
    for s in SIDES:
        u=(t+(.5 if s==1 else 0))%1
        x,w=stride_phase(u,length,contact)
        h=sin(pi*w)**2
        angle=(19 if walking else 43)*h
        z=(.112 if walking else .297)*h
        x-=.074*sin(2*pi*w) if not walking else 0
        if i in (806,910,873):
            x=.278*h-.091*sin(2*pi*w)
            z=(.446 if i!=873 else .345)*h
            angle=16*h
        if i==836:
            z=.417*h
            x-=.243*sin(2*pi*w)
            angle=67*h
        if i in (856,878,807):x-=.188
        if i==830:x-=.148
        lateral=.118*s
        if i==877:lateral+=.345*s*(.5-.5*cos(2*pi*u))
        if i==868:
            angle*=smooth(t,.24,.38)
            x*=smooth(t,.24,.38)
            z=z*smooth(t,.24,.38)+.218*sin(pi*hop)
            lateral+=.68*hop
        a=v(dx+x*direction_x,lateral,.09+deck+z)
        feet[s]=rotate_y(angle,a)
    constrained_hips(c,feet)
    torso(p,c,lean,lean*.5)
    for s,f in feet.items():leg(p,s,f,pole=X+.147*s*Y)
    if walking:
        for a in SIDES:
            swing_arms(p,a,19*a*cos(2*pi*(t+.1))-9,18)
    else:
        running_arms(p,t+(.32 if i in (806,873,910) else .14))
    p['root']=frame(dx*X)
    if i in TREADMILL:
        for j in range(6):
            x=((j/6-t*(2 if i==865 else 1)/3)%1-.5)*1.541
            p['tread'+str(j)]=frame(v(x-.081,0,.161))
    if i==900:
        for j in range(7):
            p['trail'+str(j)]=frame(v(((j/7-t*4/7)%1-.5)*1.349,.278*(-1)**j,.004))
    if i in (868,873):p['marker']=frame(v(.053,.337,0))
    if i==830:p['line']=frame(O)
    if i in TRAILERS:sled_ties(i,p,t)
    if i==856:
        for s in SIDES:
            point=v(dx+1.001,s*.27,1.131)
            grasp(p,s,point,-s*Y,-X,-Z+.24*s*Y)
    if i==861:
        for s in SIDES:hang(p,s,spread=.175)
        p['bar']=frame(at(p['hand1'],GRIP)*v(1,0,1)-.125*Z)
    if i==909:
        s=side(t)
        hang(p,s,spread=.149)
        p['weight']=frame(at(p['hand'+str(s)],GRIP))
    if i==905:
        high_bar(p)
        p['yoke']=p.pop('bar')
    if i==794:
        for s in SIDES:
            a=shoulder(p,s)
            elbow=a+UPPER*unit(v(.71,-s*.079,-1))
            d=unit(v(.423,-s*.55,1))
            arm(p,s,elbow+FORE*d,-s*Y,-d,elbow=elbow)
        p['wheel']=frame(elbow*v(1,0,1)+.057*Z)
        # Rotate the arm and walker together about the fixed vertical axle.
        turn=yaw(O,turn_angle)
        origin=v(elbow[0],.986,0)
        for key,f in list(p.items()):
            if key!='root':
                f[:,3]-=origin
                p[key]=compose(turn,f)
        p['root']=frame(-.986*Y)


@scenes(771,806,807,819,830,836,856,861,865,868,873,877,878,879,
        900,904,905,909,910,794)
def locomotion(i,m,p,t):
    if m is not None:return run_gear(i,m)
    stride(i,p,t)


@scenes(775,908)
def crawl(i,m,p,t):
    if m is not None:
        if i==775:sled_tools(i,m)
        return
    dx=.588*t
    c=v(dx,0,.48+.007*cos(4*pi*t))
    torso(p,c,79,71,73)
    p['root']=frame(dx*X)
    for s in SIDES:
        u=(t+(.5 if s==1 else 0))%1
        x,w=stride_phase(u,.294,.59)
        rear=v(dx-.374+x,s*.146,.218+.089*sin(pi*w)**2)
        leg(p,s,rotate_y(85,rear),pole=X-.6*Z)
        x,w=stride_phase((u+.5)%1,.294,.59)
        wrist=v(dx+.471+x,s*.231,.037+.109*sin(pi*w)**2)
        arm(p,s,wrist,-Z,-X,-X+.303*s*Y)
    if i==775:sled_ties(i,p,t)


@scenes(777,782,826,831,870)
def drills(i,m,p,t):
    if m is not None:
        if i==777:bench_pad(m,.353,.113,.59,.61)
        if i==870:platform(m,.043,.273,.416,.406)
        if i==831:m.beam('frame',v(1.222,0,0),v(1.222,0,1.63),.618,.055)
        return
    if i==826:
        hip=.473*Z
        torso(p,hip,8)
        leg(p,1,frame(v(.441,.125,.09)),pole=Z)
        leg(p,-1,rotate_y(164,v(-.509,-.127,.069)),pole=X-Z)
    elif i==831:
        hip=v(.475,0,.726)
        torso(p,hip,43,28)
        for s in SIDES:
            u=(t+(.5 if s==1 else 0))%1
            q=smooth(u,.25,.47)-smooth(u,.53,.75)
            leg(p,s,rotate_y(68-42*q,v(-.194+.895*q,s*.116,.232+.142*q)),pole=X)
            arm(p,s,v(1.158,s*.26,1.491),X,-Z,-X-Z+.51*s*Y)
        return
    elif i==782:
        seq=[(0,-.308,.308),(.26,.55,.308),(.51,.55,.98),(.76,1.32,.98),(1,1.32,1.936)]
        left,right=phases(t,seq)
        offset=1.628*t
        feet={}
        for s,lat,delay in [(-1,left,0),(1,right,.25)]:
            u=(t-delay)*2%1
            h=sin(2*pi*min(.5,u))**2
            feet[s]=frame(v((.296 if t>.5 else -.239)*h,lat-offset,.09+.211*h))
        torso(p,v(0,0,.798),7)
        for s,f in feet.items():leg(p,s,f,pole=X)
    elif i==870:
        hip_y,yr,yl=phases(t,[(0,-.22,-.432,0),(.25,0,-.095,.098),(.5,.22,0,.432),(.75,0,-.095,.098),(1,-.22,-.432,0)])
        height=.946+.127*sin(2*pi*t)**2
        hip=v(-.09,hip_y,height)
        feet={}
        for s,y in [(-1,yr),(1,yl)]:
            lift=1-smooth(abs(y),.181,.419)
            feet[s]=frame(v(0,y,.09+.273*lift+.129*sin(pi*lift)))
        torso(p,constrained_hips(hip,feet),14)
        for s,f in feet.items():leg(p,s,f,pole=X)
    else:
        feet={}
        for s in SIDES:
            u=(t+(.5 if s==1 else 0))%1
            q=smooth(u,.002,.25)-smooth(u,.75,.998)
            feet[s]=frame(v(-.272+.574*q,s*.135,.09+.353*smooth(q,0,.495)+.179*sin(pi*q)))
        lift=.5-.5*cos(4*pi*t)
        hip=constrained_hips(v(.193*lift,0,.883+.314*lift),feet)
        torso(p,hip,13)
        for s,f in feet.items():leg(p,s,f,pole=X)
    running_arms(p,t,.781 if i!=826 else 1.12)


def hoop(m,c,r,material='rubber',thick=.023):
    # Spokes and rim use the same axle.
    for j in range(24):
        a=c+r*direction(15*j)
        b=c+r*direction(15*j+15)
        m.tube(material,a,b,thick,steps=8)
        if j%3==0:m.tube('steel',a,c,.006,steps=6)
    m.tube('steel',c-.042*Y,c+.042*Y,.043)


@scenes(778,779,859)
def cycle_machine(i,m,p,t):
    road=i==778
    reclined=i==859
    center=v(.743 if reclined else .136,0,.418 if reclined else .307)
    hip=v(0,0,.677 if reclined else 1.064)
    perch=hip-.125*Z
    handle=v(.822 if road else .638,0,1.183 if road else 1.271)
    if m is not None:
        plank(m,perch,.268,.279,.054,'pad')
        if road:
            for x in (-.374,.833):
                hoop(m,v(x,0,.312),.289)
                m.tube('frame',v(x,0,.312),center,.026)
            m.tube('steel',v(-.374,0,.312),perch,.025)
            m.tube('steel',v(.833,0,.312),handle-.107*X,.032)
            m.tube('frame',perch-.064*Z,handle-.052*X-.348*Z,.034)
            m.tube('frame',center,handle-.052*X-.348*Z,.041)
            m.tube('steel',handle-.107*X,handle,.033)
        else:
            front=.869 if reclined else .663
            m.beam('frame',v(-.293,0,.053),v(front,0,.053),.122,.094)
            for x in (-.23,front-.03):
                m.beam('steel',v(x,-.282,.049),v(x,.282,.049),.086,.086)
            m.beam('frame',center,center*v(1,1,0)+.061*Z,.194,.184)
            m.beam('steel',perch,v(0,0,.066),.083,.087)
            m.tube('frame',center-.087*Y,center+.087*Y,.239)
            if reclined:
                m.beam('pad',perch-.118*X,v(-.278,0,1.242),.328,.061)
                m.tube('steel',perch+.12*X-.347*Y,perch+.12*X+.347*Y,.027)
                for s in SIDES:
                    a=perch+.12*X+.317*s*Y
                    m.tube('steel',a,a+.183*Z,.022)
                    m.tube('rubber',a+.183*Z-.118*X,a+.183*Z+.107*X,.017)
            else:
                m.beam('steel',v(.533,0,.064),handle,.073,.089)
                m.beam('pad',handle+.041*Z,handle+.128*X+.161*Z,.291,.046)
        if not reclined:
            m.tube('rubber',handle-.29*Y,handle+.29*Y,.019)
        m.tube('chrome',center-.151*Y,center+.151*Y,.027)
        for s in SIDES:
            m.attach('pedal'+str(s))
            plank(m,O,.109,.168,.029)
            lead(m,'crank'+str(s),.018,'steel')
        return
    torso(p,hip,-12 if reclined else 44 if road else 21,4 if reclined else 13)
    for s in SIDES:
        y=s*Y
        phase=360*t+(180 if s>0 else 0)
        pedal=center+.154*y+.158*direction(phase)
        r=rotate_y(-39 if reclined else 8+11*cos(rad(phase)))
        r[:,3]=pedal-at(r,v(.094,0,-.105))
        leg(p,s,r,pole=X+Z)
        p['pedal'+str(s)]=rotate_y(-39 if reclined else 8+11*cos(rad(phase)),pedal)
        span(p,'crank'+str(s),center+.134*y,pedal)
        if reclined:grasp(p,s,perch+.12*X+.317*y+.183*Z,-y,Z,-X)
        else:grasp(p,s,handle+.211*y,-Z,-X,-X-Z+.43*y)


@scenes(805,890,894)
def upright_cardio(i,m,p,t):
    elliptical=i==805
    stepmill=i==894
    height=.271 if elliptical else .423
    if m is not None:
        plank(m,v(.093,0,.05),.649,1.219 if elliptical else .913,.093)
        m.beam('frame',v(.497,0,.073),v(.678,0,1.647),.079,.068)
        m.beam('pad',v(.566,0,1.517),v(.702,0,1.713),.379,.054)
        m.tube('steel',v(.606,-.337,1.414),v(.606,.337,1.414),.022)
        if elliptical:
            m.tube('frame',v(-.337,-.078,.231),v(-.337,.078,.231),.207)
        elif stepmill:
            for s in SIDES:
                m.beam('frame',v(-.376,s*.337,.077),v(.467,s*.337,.658),.069,.119)
        else:m.tube('frame',v(.262,-.23,.281),v(.262,.23,.281),.12)
        for a in SIDES:
            y=a*.309*Y
            m.attach('root')
            if not elliptical:
                m.tube('steel',v(.604,0,1.41)+y,v(.274,0,1.29)+y,.021)
                m.tube('rubber',v(.274,0,1.29)+y,v(.444,0,1.353)+y,.025)
            m.attach('step'+str(a))
            plank(m,O,.177 if not stepmill else .507,.332,.042,'rubber')
            if stepmill:
                plank(m,v(-.142,0,-.084),.508,.046,.143)
                m.attach('return'+str(a))
                plank(m,O,.507,.332,.042,'rubber')
                plank(m,v(-.142,0,-.084),.508,.046,.143)
            else:lead(m,'link'+str(a),.028,'frame')
            if elliptical:
                lead(m,'grip'+str(a),.022,'rubber')
                lead(m,'rod'+str(a),.019,'chrome')
        return
    feet={}
    for s in SIDES:
        u=(t+(.5 if s==1 else 0))%1
        y=.136*s*Y
        lift=.112*cos(2*pi*u)
        dx=.233*sin(2*pi*u) if elliptical else 0
        if stepmill:
            x,w=stride_phase(u,.345,.56)
            dx=x
            lift=x*.45
        a=v(dx,s*.137,height+lift)
        if stepmill:
            # Moving stair treads stay on a single track. A lifted shoe
            # advances to the next stair while its old tread folds away.
            for tag,phase in (('step',u),('return',u-1 if u>=.5 else u+1)):
                travel=.345*(.56-2*phase)
                x=min(.377,max(-.352,travel))
                z=height+.45*x
                if phase<0:z+=(.163-z)*smooth(-phase,.109,.445)
                elif phase>.713:
                    z+=(.163-z)*smooth(phase,.713,.941)
                    x+=.729*smooth(phase,.956,1.434)
                p[tag+str(s)]=frame(v(x+.059,0,z))
        else:p['step'+str(s)]=frame(a+.049*X)
        feet[s]=frame(a+(.111+(.173*sin(pi*w)**2 if stepmill else 0))*Z)
        if not stepmill:
            center=v(-.337 if elliptical else .256,.129*s,.275)
            span(p,'link'+str(s),center,a+.061*X-.024*Z)
        if elliptical:
            b=v(.523-.168*sin(2*pi*u),.282*s,1.396)
            span(p,'grip'+str(s),b-.189*Z,b+.231*Z)
            span(p,'rod'+str(s),a+.137*X,b-.189*Z)
    hip=constrained_hips(v(0,0,height+.843-.019*cos(4*pi*t)),feet)
    torso(p,hip,14)
    for s,f in feet.items():
        leg(p,s,f)
        if elliptical:
            b=v(.523+.168*s*sin(2*pi*t),.282*s,1.396)
            grasp(p,s,b,-s*Y,-X,-X-Z+s*.25*Y)
        else:grasp(p,s,v(.374,.309*s,1.327),-s*Y,-X,-X-Z+s*.17*Y)


@scenes(864)
def rowing_machine(i,m,p,t):
    if m is not None:
        m.beam('steel',v(-.741,0,.281),v(1.175,0,.281),.129,.086)
        for x in (-.627,1.007):
            plank(m,v(x,0,.048),.657,.086,.079)
            m.beam('frame',v(x,0,.061),v(x,0,.271),.086,.074)
        m.tube('frame',v(1.129,-.099,.458),v(1.129,.099,.458),.262)
        m.tube('steel',v(1.129,-.106,.458),v(1.129,.106,.458),.214)
        m.beam('frame',v(1.171,0,.621),v(1.066,0,.972),.052,.052)
        m.beam('pad',v(1.064,0,.928),v(1.105,0,1.063),.205,.034)
        for s in SIDES:
            a=v(.554,s*.133,.366)
            m.beam('rubber',a-.091*direction(28),a+.246*direction(28),.146,.042)
        m.attach('seat')
        plank(m,O,.309,.243,.074,'pad')
        m.attach('handle')
        m.tube('rubber',-.281*Y,.281*Y,.019)
        lead(m,'rope',.006,'chrome')
        return
    push=smooth(t,.025,.317)-smooth(t,.713,.992)
    lean=smooth(t,.19,.396)-smooth(t,.59,.789)
    pull=smooth(t,.264,.461)-smooth(t,.492,.679)
    hip=v(.067-.452*push,0,.481)
    torso(p,hip,27-42*lean)
    p['seat']=frame(hip-.123*Z)
    center=shoulder(p,1)-.191*Y+v(.634-.39*pull,0,-.123-.063*pull)
    p['handle']=frame(center)
    span(p,'rope',center,v(1.064,0,.702))
    for s in SIDES:
        leg(p,s,rotate_y(-62,v(.436,.137*s,.349)),pole=Z)
        grasp(p,s,center+s*.176*Y,-Z,-X,-X+.47*s*Y-Z)


@scenes(773,774,863,903)
def conditioning(i,m,p,t):
    if m is not None:
        if i==773:
            m.attach('rocker')
            m.oval('frame',-.045*Z,(.146,.146,.106))
            plank(m,O,.672,.432,.043)
        elif i==774:
            plank(m,v(2.078,0,.061),.37,.286,.122)
            for s in SIDES:
                for j in range(23):lead(m,f'rope{s}.{j}',.019,'frame')
        elif i==863:
            for j in range(28):lead(m,'jump'+str(j),.007,'band')
            for s in SIDES:
                m.attach('handle'+str(s))
                m.tube('rubber',-.073*X,.078*X,.017)
        else:
            m.attach('weight')
            m.tube('steel',-.186*Y,.186*Y,.017)
            for s in SIDES:m.tube('rubber',.097*s*Y,.17*s*Y,.091)
        return
    if i==773:
        shoe_pair(p,.194,15,31,11,.58,base=.1725*Z)
        tilt=rad(8*sin(2*pi*t))
        turn=frame(O,X,cos(tilt)*Y+sin(tilt)*Z,cos(tilt)*Z-sin(tilt)*Y)
        axis=.151*Z
        for s in SIDES:
            f=p['foot'+str(s)]
            f=compose(turn,f)
            f[:,3]+=axis-turn[:,:3]@axis
            leg(p,s,f)
            reaching(p,s,s*Y+.258*X+.164*sin(2*pi*t)*Z,-Z)
        p['rocker']=frame(axis,*turn[:,:3].T)
    elif i==774:
        shoe_pair(p,.228,12,51,29,.756)
        for s in SIDES:
            swing_arms(p,s,32+29*s*sin(2*pi*t),16)
            a=at(p['hand'+str(s)],GRIP)
            prev=a
            for j in range(23):
                u=(j+1)/23
                h=(1-u)**3*a[2]+(.084*u+.08*sin(pi*u))+.154*sin(pi*u)*(1+s*sin(2*pi*(t-u*1.53)))
                b=v(a[0]*(1-u)+2.078*u,s*(.254-.165*u),h)
                span(p,f'rope{s}.{j}',prev,b)
                prev=b
    elif i==863:
        lift=sin(pi*t)**4
        shoe_pair(p,.109,19,27,12,.573*(1-lift),.103*lift*Z)
        for s in SIDES:
            b=shoulder(p,s)+v(.114,.172*s,-.485)+.038*direction(360*t)
            arm(p,s,b,-s*Y,-X,-X+s*.18*Y)
            p['handle'+str(s)]=frame(at(p['hand'+str(s)],GRIP))
        mid=p['handle1'][:,3]-.363*Y+.072*X
        ray=direction(360*t)
        # Center the low arc under the feet and keep the rope nearly flat
        # beneath both soles instead of cutting through the trailing heels.
        reach=ray*(1.024+.022*cos(2*pi*t))-.193*lift*X
        pts=[mid+s*.363*Y+reach*sqrt(max(0,1-s**4)) for s in np.linspace(-1,1,29)]
        for j in range(28):span(p,'jump'+str(j),pts[j],pts[j+1])
    else:
        q=cycle(t)
        shoe_pair(p,.263,7,58,67,1-smooth(q,0,.73),turn=19)
        d=unit(v(sin(rad(-41+130*q)),0,-cos(rad(-41+130*q))))
        for s in SIDES:
            a=shoulder(p,s)
            wrist=a+.557*d-.142*s*Y
            arm(p,s,wrist,unit(np.cross(Y,d)),-d,-X+s*.19*Y)
        p['weight']=frame((at(p['hand1'],GRIP)+at(p['hand-1'],GRIP))*.5)


OPEN_HANDS.update({767,776,780,796,801,808,809,810,817,825,827,828,829,832,
                   857,862,867,869,871,872,874,875,876,887,891,893,895,906,907})


def jack_reach(p,s,angle):
    a=rad(angle)
    d=unit(v(.12,s*sin(a),-cos(a)))
    reaching(p,s,d*.5809,X,pole=-X)


def lateral_swing(p,s,swing,raise_arm):
    d=unit(v(.39*sin(rad(swing)),s*.31+sin(rad(swing))*raise_arm,-cos(rad(swing))))
    reaching(p,s,d,X)


def jumping_pair(i,p,t,start=O,end=O,quick=False):
    """Drive from fixed soles. In flight the hip moves on an arc while
    knee flexion brings the shoes up to clear an obstacle or meet the hands.
    """
    shin,thigh,lean,width=30,83,31,.137
    load,deep,tuck,amplitude=.69,.69,.53,.328
    launch,reach=66,86
    if i in (810,817,829):
        load=deep=.419
        width=.087
        tuck=.513 if i==817 else .321
        amplitude=.268 if i==817 else .201
        launch,reach=42,53
    if i==776:tuck,amplitude=.94,.429
    if i==808:deep=load=tuck=.971;amplitude=.189
    if i in (869,891):tuck=.783;amplitude=.273;deep=.912
    if i==825:tuck=1.26;amplitude=.387;launch=65;reach=54;lean=16
    if i in (801,862):amplitude=.428;launch=104;reach=147 if i==862 else 92;tuck=.094
    if i==893:width=.091;tuck=.03
    if i==804:
        load=.97
        lean=19
        launch=reach=0
        amplitude=.414
        tuck=.839
    if i==828:amplitude=.384;tuck=.751
    f=max(0,min(1,(t-.322)/.366))
    spring=4*f*(1-f)
    down=smooth(t,.005,.129)
    push=smooth(t,.029 if quick else .129,.322)
    land=smooth(t,.688,.797)
    stand=smooth(t,.797,.988)
    q=load*(down-push)+.342*smooth(f,.572,1)+(deep-.342)*land-deep*stand
    swing=-43*down+(43+launch)*push+(reach-launch)*smooth(f,0,.43)+(43-reach)*smooth(f,.49,1)-43*stand
    flex=10+13*down+5*push+9*land-27*stand
    if i==804:q=load*(1-push)+.342*smooth(f,.572,1)+(deep-.342)*land-deep*stand
    if quick and quick!='enter':
        q+=load*(1-down)
        swing-=43*(1-down)
        flex+=13*(1-down)
    if quick and quick!='leave':
        q+=deep*stand
        swing-=43*stand
        flex+=13*stand
    heel=21*smooth(push,.58,1)
    pitch=heel*(1-smooth(f,0,.55))
    takeoff=forefoot(.209*X,heel)[:,3]-.09*Z
    base=start+takeoff
    if t>=.688:
        base=end
    elif t>=.322:
        def rest(w,r):
            return squat_chain(w,2+(shin-2)*r,2+(thigh-2)*r,r)[0]
        hip=(start+takeoff+rest(width,0))*(1-f)+(end+rest(width,.342))*f+amplitude*spring*Z
        q=tuck*smooth(f,0,.57)+(.342-tuck)*smooth(f,.57,1)
        if i==893:width+=.405*sin(pi*f)**2
        # Split the two-leg heel kick across thigh and shank. The hip path
        # stays identical to a vertical jump and never follows the shoe.
        if i==801:shin=30+95*sin(pi*f)**2;thigh=83+93*sin(pi*f)**2
        base=hip-rest(width,q)
    shoe_pair(p,width,shin,thigh,lean,q,base)
    for a in SIDES:
        foot=p['foot'+str(a)]
        foot[:,:3]=foot[:,:3]@rotate_y(pitch)[:,:3]
        if i==801 and spring>0:
            knee=p['shin'+str(a)][:,3]
            ankle=foot[:,3]
            kick=sin(pi*f)**2
            phi=2+(shin-2)*q+105*kick
            d=sqrt(TIBIA**2-(knee[1]-ankle[1])**2)
            r=rotate_y(83*kick+pitch,knee-d*direction(phi)+(ankle[1]-knee[1])*Y)
            leg(p,a,r,knee,twist=10)
        if i==808:core.ears(p,a)
        elif i==893:jack_reach(p,a,9+129*smooth(t,.19,.469)-129*smooth(t,.534,.765))
        elif i==869:lateral_swing(p,a,swing,1.)
        elif i==804:
            c=at(p['spine'],v(.198,0,.384))
            p['weight']=frame(c)
            grasp(p,a,c+.053*a*Y,-a*Y,-Z,v(.1,a*.45,-1))
        else:swing_arms(p,a,swing,flex)


@scenes(776,801,808,810,817,825,829,862,867,869,887,891,893,907)
def floor_jumps(i,m,p,t):
    if m is not None:
        if i==776:bench_pad(m,.319,.529,.822,.766)
        if i==829:cone(m,O,.159)
        if i in (810,817):
            for x in (.593,1.469):
                if i==810:cone(m,x*X,.189)
                else:
                    for s in SIDES:
                        b=x*X+.31*s*Y
                        plank(m,b+.013*Z,.059,.281,.026,'rubber')
                        m.tube('frame',b,b+.251*Z,.015)
                    m.tube('accent',v(x,-.343,.251),v(x,.343,.251),.021)
        return
    if i in (867,887):
        lead=side(t)
        u=(t*2)%1
        push=smooth(u,.082,.342)
        lower=smooth(u,.679,.947)
        f=max(0,min(1,(u-.342)/.337))
        switch=smooth(f) if i==867 else 0
        height=4*f*(1-f)
        up=push-lower
        center=v(.017,0,.539+.251*up+.251*height)
        feet={}
        for a in SIDES:
            front=1-switch if a==lead else switch
            toe=v(-.354+.947*front,a*.126,.251*height)
            feet[a]=forefoot(toe,(1-front)*(62-22*up)+11*height)
        torso(p,constrained_hips(center,feet),11-8*up)
        for a,foot in feet.items():
            leg(p,a,foot,pole=X-.182*Z)
            swing_arms(p,a,(-55+86*up) if i==887 else (1 if a!=lead else -1)*46*(1-2*switch)-24,44 if i==887 else 69)
    elif i==907:
        u=t*2%1
        j=smooth(t,.101,.403)-smooth(t,.598,.896)
        lift=sin(pi*max(0,min(1,(u-.2)/.6)))**2
        shoe_pair(p,.079+.329*j,21,25,5,.61-.55*lift,.13*lift*Z)
        for a in SIDES:jack_reach(p,a,7+164*j)
    elif i in (810,817,829):
        if i==829:
            a=(.389 if t>=.5 else -.389)*Y
            b=-a
        else:
            a=(.876 if t>=.5 else 0)*X
            b=a+.876*X
        jumping_pair(i,p,t*2%1,a,b,True)
    else:
        vector={808:.912*X,776:1.142*X,869:.968*Y,891:1.437*X}.get(i,O)
        jumping_pair(i,p,t,O,vector,i==808)
        if i==808:p['root'][0,3]=.912*t


def step_off(p,top,t):
    # First foot clears the edge before the heel drops toward the floor.
    feet={}
    for s in SIDES:
        first=s==(-1 if top[1]>0 else 1)
        u=smooth(t,0 if first else .49,.59 if first else 1.)
        base=(top*v(1,1,0))*(1-smooth(u,.0,.73))
        h=(1-smooth(u,.43,.99))*top[2]+.119*sin(pi*u)
        feet[s]=yaw(base+v(0,.137*s,.09+h),s*12)
    h0=squat_chain(.137,2,2,0)[0]
    hip=h0+top*(1-smooth(t,.17,.891))
    torso(p,constrained_hips(hip,feet),16*sin(pi*t)**2)
    for s in SIDES:
        leg(p,s,feet[s],pole=X+s*.143*Y,twist=12)
        swing_arms(p,s,25*sin(pi*t)**2,10+17*sin(pi*t)**2)


def depth_drop(p,t):
    # Roll the trailing foot off a platform after stepping into space with
    # the other. Land on both feet, absorbing the drop in the squat.
    target=.559*X
    drop=smooth(t,.38,.762)
    weight=smooth(t,.757,1)
    s=.137
    q=.357*drop+.333*weight
    shoe_pair(p,s,30,83,31,q,target)
    hip=p['pelvis'][:,3].copy()
    final={a:p['foot'+str(a)].copy() for a in SIDES}
    hip+=.312*(1-drop)*Z+target*(smooth(t,.073,.793)-1)
    feet={}
    for a in SIDES:
        u=smooth(t,.033 if a<0 else .326,.725 if a<0 else .764)
        foot=final[a]
        foot[:,3]+=target*(u-1)+(.312*(1-smooth(u,.47,1))+.074*sin(pi*u))*Z
        feet[a]=foot
    torso(p,constrained_hips(hip,feet),31*q,pelvis=.52*31*q)
    for a in SIDES:
        leg(p,a,feet[a],pole=X+.173*a*Y,twist=12)
        swing_arms(p,a,-43*smooth(t,.097,1),10+13*smooth(t,.1,1))


@scenes(796,804,809,828,832,857)
def raised_jumps(i,m,p,t):
    lateral=i==828
    top=v(0,.725,.291) if lateral else v(.668,0,.354 if i!=857 else .254)
    if m is not None:
        if i in (796,832):box(m,-.317,.236,.312)
        elif lateral:
            plank(m,v(.071,.725,.1455),.608,.48,.291)
            plank(m,v(.071,.725,.272),.612,.488,.038,'rubber')
        elif i==857:box(m,.491,.943,.254)
        else:box(m,.494,.991,.354)
        if i==804:
            height=squat_chain(.137,29,80,.97)[0][2]-.107
            bench_pad(m,height,-.603,-.129,.48)
            m.attach('weight')
            m.tube('steel',-.178*Y,.178*Y,.016)
            for s in SIDES:m.tube('rubber',s*.094*Y,s*.158*Y,.077)
        return
    if i in (796,832):
        if t<.391:
            depth_drop(p,t/.391)
        else:
            start=.559*X
            end=start+(.573 if i==796 else 1.27)*X
            jumping_pair(i,p,(t-.391)/.609,start,end,'leave')
    elif i==857:
        if t<.5:jumping_pair(i,p,t*2,O,top,'enter')
        else:jumping_pair(i,p,t*2-1,top,top+.879*X-.254*Z,'leave')
    elif i==804:jumping_pair(i,p,t,O,top)
    elif t<.594:jumping_pair(i,p,t/.594,O,top)
    else:step_off(p,top,(t-.594)/.406)


@scenes(767,827,871,874,875)
def one_foot(i,m,p,t):
    if m is not None:return
    s=side(t)
    swap=i in (767,827)
    kick=i==871
    u=(t*2)%1
    if swap:
        start=s*(.49 if i==827 else .354)*Y
        finish=-start
        if i==767:
            if s>0:start+=.774*X
            finish+=(1 if s<0 else 2)*.774*X
    else:
        start=O
        finish={871:O,874:.635*X,875:.626*s*Y}[i]
    bend=smooth(u,.052,.196)
    release=smooth(u,.196,.326)
    f=max(0,min(1,(u-.326)/.349))
    air=4*f*(1-f)
    catch=smooth(u,.675,.774)
    stand=smooth(u,.774,.967)
    q=.244+.551*bend-.795*release+.371*f+.368*catch-.495*stand
    cross=smooth(f,.144,.846) if swap else 0.
    displacement=(1-f)*start+f*finish
    offset=sin(pi*f)**2
    vertical=.374 if kick else .242
    hip=displacement+v(-.131*q,.039*s*(1-2*cross),.929-.308*q+vertical*air)
    feet={}
    for a in SIDES:
        free=cross if a==s else (1-cross)
        # Lead leg folds behind the stance knee in a lateral bound.
        y=a*(.084-.131*free if swap else .129)
        pitch=50*free+18*air
        x=-.318*free
        h=.09+.271*free+(.098+vertical)*air
        if kick and a==s:
            x-=.317*offset
            pitch+=59*offset
            h+=.418*offset
        feet[a]=rotate_y(pitch,displacement+v(x,y,h))
    torso(p,constrained_hips(hip,feet),31*q+5)
    for a in SIDES:
        leg(p,a,feet[a],pole=X+.214*a*Y)
        if swap:
            arm_sign=(1 if a==s else -1)*(1-2*cross)
            swing_arms(p,a,-14+arm_sign*51,49-13*arm_sign)
        else:
            swing_arms(p,a,9-39*smooth(u,.019,.145)+98*smooth(u,.145,.397)-59*stand,19)
    if i==767:p["root"][0,3]=1.548*t
    if i==874:p["root"][0,3]=.635*u


@scenes(780,872,876,895)
def step_bound(i,m,p,t):
    skip=i==780
    across=i==895
    lateral=across or i==876
    h=.197 if skip else .286
    if m is not None:
        if skip:
            for x in (.249,1.011,1.773):platform(m,x,h,.563,.331)
        elif lateral:platform(m,.071,h,.421,.481)
        else:box(m,.127,.633,h)
        return
    s=side(t)
    u=(t*2)%1
    push=smooth(u,.128,.399)
    release=smooth(u,.652,.922)
    lift=push-release
    f=max(0,min(1,(u-.399)/.253))
    air=4*f*(1-f)
    drive=sin(pi*lift)**2
    exchange=smooth(f) if across or skip else 0.
    origin=.762*X if skip and s>0 else O
    feet={}
    for a in SIDES:
        initial_top=a==s
        bottom=exchange if initial_top else (1-exchange)
        if skip:
            # Clear the current box before the trailing foot sweeps past it.
            x0=.198 if initial_top else -.239
            x1=.762+(-.239 if initial_top else .198)
            x=x0+(x1-x0)*(smooth(f) if initial_top else smooth(u,.217,.527))
            y=.133*a
            z=h*(1-bottom)+(.122*air if initial_top else .45*smooth(u,.173,.379)*(1-smooth(u,.452,.655)))
            z+=.234*smooth(f,0,.41)*(1-smooth(f,.593,1))
            pitch=13*air
        elif lateral:
            x=-.109*bottom+.34*lift*bottom
            y=(.047+.392*bottom)*a
            z=h*(1-bottom)+.137*air+.611*lift*bottom
            pitch=13*air+23*bottom*lift
        else:
            x=.307*(1-bottom)+bottom*(-.189+.804*smooth(lift,.154,1))
            y=.129*a
            z=h*(1-bottom)+.159*air+(.628*lift+.228*sin(pi*lift))*bottom
            pitch=17*air+19*bottom*lift
        feet[a]=rotate_y(pitch,origin+v(x,y,.09+z))
    if lateral:base=v(-.107*(1-lift),(-s)*(1-2*exchange)*(.215-.181*lift),0)
    elif skip:base=(.024+.19*lift+.762*smooth(f))*X
    else:base=(.032+.241*lift)*X
    hip=origin+base+(.854+(h+.06)*lift+.157*air)*Z
    torso(p,constrained_hips(hip,feet),23-18*lift)
    for a in SIDES:
        leg(p,a,feet[a],pole=X)
        if i in (780,872):
            sign=(1 if a==s else -1)*(1-2*exchange)
            swing_arms(p,a,sign*(87*lift-51)-25,67)
        else:swing_arms(p,a,-28+109*lift,29)


@scenes(906)
def burpee(i,m,p,t):
    if m is not None:return
    if t>=.562:
        jumping_pair(862,p,(t-.562)/.438)
        return
    fold=smooth(t,.018,.173)-smooth(t,.433,.552)
    plank=smooth(t,.195,.287)-smooth(t,.348,.428)
    # Hinged squat with the palms bearing weight before the feet move.
    hip=v(-.181*fold+.076*plank,0,.941-.522*fold+.072*plank)
    feet={}
    for a in SIDES:
        ankle=v(-.911*plank,.137*a,.09+.131*plank+.103*sin(pi*plank))
        feet[a]=rotate_y(84*plank,ankle)
    torso(p,constrained_hips(hip,feet),73*fold+5*plank,59*fold+11*plank)
    for a in SIDES:
        leg(p,a,feet[a],pole=X-Z*1.2+.74*a*Y*sin(pi*plank))
        root=shoulder(p,a)
        # Match the first and last jump frames at the standing transition.
        upper=unit(v(0,a*.17,-1))
        fore=unit(v(sin(rad(10)),a*.068,-cos(rad(10))))
        neutral=root+UPPER*upper+FORE*fore
        target=v(.389,.238*a,.039)
        wrist=(1-fold)*neutral+fold*target
        if np.linalg.norm(wrist-root)>.58098:wrist=root+.58098*unit(wrist-root)
        axis=unit(-fold*X-(1-fold)*fore)
        arm(p,a,wrist,unit(-(1-fold)*a*Y-fold*Z),axis,-X+a*.58*Y)


OPEN_HANDS.update({769,770,820,866,899})


@scenes(781)
def car_lift(i,m,p,t):
    # Compact car on a rigid cradle. The forward axle stays planted.
    pivot=v(2.529,0,.245)
    if m is not None:
        m.attach('bar')
        for s in SIDES:
            a=.339*s*Y
            for x in (-.175,.175):m.tube('steel',x*X+a,x*X+a+.125*Z,.019)
            m.tube('rubber',a-.175*X+.125*Z,a+.175*X+.125*Z,.017)
            m.beam('frame',a-.241*X,a+2.476*X,.056,.052)
            for x in (.924,2.47):
                b=x*X+s*.573*Y
                m.tube('rubber',b-.086*s*Y,b+.086*s*Y,.244)
                m.tube('steel',b+.081*s*Y,b+.09*s*Y,.17)
                m.tube('frame',b+.094*s*Y,b+.101*s*Y,.116)
        for x in (.924,2.47):m.tube('steel',x*X-.609*Y,x*X+.609*Y,.041)
        plank(m,v(1.65,0,.188),1.093,2.27,.325,'steel')
        plank(m,v(1.52,0,.517),.969,1.295,.377,'frame')
        plank(m,v(1.52,0,.705),.971,1.313,.048,'steel')
        for s in SIDES:
            m.beam('steel',v(1.432,.482*s,.324),v(1.432,.482*s,.712),.05,.049)
            m.beam('steel',v(2.167,.453*s,.679),v(2.418,.48*s,.332),.054,.051)
            plank(m,v(.512,.361*s,.237),.268,.033,.092,'accent')
        return
    legs.hinge(p,27,cycle(t))
    start=shoulder(p,1)
    lo,hi=0.,21.
    for _ in range(18):
        angle=(lo+hi)*.5
        wrist=at(rotate_y(angle,pivot),v(-2.47,.363,.125))+.078*Z
        if np.linalg.norm(wrist-start)>.58099:lo=angle
        else:hi=angle
    p['bar']=rotate_y(hi,at(rotate_y(hi,pivot),-2.47*X))
    for a in SIDES:
        grasp(p,a,at(p['bar'],v(0,.339*a,.125)),-a*Y,Z,-X+a*.33*Y)


def strongman_load(i,m):
    if i in (820,866):platform(m,1.429,.997,.817,.631)
    m.attach('load')
    if i==769:
        m.tube('frame',-.211*Z,.211*Z,.193)
        for h in (-.176,-.081,.018,.117):
            m.tube('rubber',h*Z,(h+.073)*Z,.211)
        m.tube('chrome',.211*Z,.253*Z,.027)
    elif i==770:m.oval('steel',O,(.24,.24,.24),resolution=48)
    elif i==820:
        m.tube('steel',-.259*Z,.259*Z,.194,steps=36)
        for h in (-.26,-.121,.093,.229):
            m.tube('chrome',h*Z,(h+.029)*Z,.203)
        m.tube('frame',.259*Z,.263*Z,.16)
        m.tube('steel',.262*Z,.284*Z,.046)
    elif i==866:
        m.oval('pad',O,(.172,.316,.19))
        for s in SIDES:
            m.tube('frame',.092*s*Y,.142*s*Y,.181)
            m.oval('pad',.225*s*Y,(.133,.09,.139))
    else:
        # Wide openings expose the neutral grip handles on the log.
        m.tube('steel',-.141*Y,.141*Y,.145)
        for s in SIDES:
            y=s*Y
            m.tube('steel',.359*y,.59*y,.145)
            m.tube('steel',.59*y,.803*y,.024)
            m.tube('rubber',.625*y,.701*y,.209)
            m.tube('rubber',.137*y+.119*X,.365*y+.119*X,.027)
            m.tube('chrome',.246*y-.141*X,.246*y+.141*X,.018)


def carry_steps(p,u):
    foot={}
    for a in SIDES:
        if a<0:
            phases_a=((0,0,.276),(.311,.314,.125),(.591,.314,.125),(.887,.901,.126),(1,.901,.126))
        else:
            phases_a=((0,0,.276),(.277,0,.276),(.616,.629,.126),(.831,.629,.126),(1,.901,.126))
        x,width=phases(u,phases_a)
        t0,t1=(0,.311) if a<0 else (.277,.616)
        t2,t3=(.591,.887) if a<0 else (.831,1.)
        lift=sin(pi*smooth(u,t0,t1))+.87*sin(pi*smooth(u,t2,t3))
        foot[a]=yaw(v(x,a*width,.09+.082*lift),a*(18-13*smooth(u,t0,t1)))
    hip=v(.898*u,0,.919-.028*sin(3*pi*u)**2)
    torso(p,constrained_hips(hip,foot),3)
    for a in SIDES:leg(p,a,foot[a],pole=X+.171*a*Y)


@scenes(769,770,820,833,866)
def stone_lift(i,m,p,t):
    if m is not None:
        strongman_load(i,m)
        return
    walking=i in (820,866)
    u=min(1,t/.483) if walking else t if i==833 else cycle(t)
    if i==833:
        q,x,z=phases(u,[(0,1,.227,.21),(.279,.342,.336,.911),(.416,.033,.232,1.39),
                         (.512,.035,.218,1.385),(.606,.314,.236,1.307),(.789,0,.305,1.953),
                         (.912,0,.069,2.042),(1,0,.069,2.042)])
        shoe_pair(p,.257,19,95,66,q,turn=19)
        if u>.388:
            b=smooth(u,.388,.541)*(1-smooth(u,.659,.885))
            torso(p,p['pelvis'][:,3],66*q*(1-b)-6*b,-12*b+23*q*(1-b))
        c=v(x,0,z)
        for a in SIDES:
            axis=direction(180*smooth(u,.176,.417))
            grasp(p,a,c+.246*a*Y,-a*Y,axis,v(-1+1.9*smooth(u,.288,.516),a*.51,-.961))
        p['load']=frame(c)
        return
    h={769:.211,770:.24,820:.26,866:.19}[i]
    q,x,z=phases(u,[(0,1,.282,h),(.267,.829,.322,.517),(.439,.766,.31,.739),
                    (.583,.847,.275,.768),(.75,.546,.331,.939),(1,0,.282,1.224)])
    shoe_pair(p,.276,19,95,66,q,turn=18)
    lap=smooth(u,.254,.566)*(1-smooth(u,.628,.856))
    torso(p,p["pelvis"][:,3],66*q-31*lap)
    c=v(x,0,z)
    if walking and t>.483:
        carry_steps(p,smooth(t,.483,.856))
        place=smooth(t,.856,.979)
        c=p['pelvis'][:,3]+v(.282+.449*place,0,.305+(.997+h-1.224)*place+.145*sin(pi*place))
        if place>0:torso(p,p['pelvis'][:,3],3+43*place)
    p['load']=frame(c)
    grip_up=smooth(u,.28,.61)
    for a in SIDES:
        width={769:.209,770:.199,820:.195,866:.203}[i]
        support={769:-.107,770:-.103,820:-.144,866:-.081}[i]
        front=(.053+.073*grip_up) if i==866 else (.026+.067*grip_up)
        hand=c+v(front,a*width,support+.046*grip_up)
        axis=unit(v(-.113-.782*grip_up,.27*a,.989-.394*grip_up))
        grasp(p,a,hand,-a*Y,axis,v(-1,a*.919,-.542))


@scenes(855)
def stair_lift(i,m,p,t):
    rise=.182
    step=.458
    if m is not None:
        for n in (1,2):platform(m,.318+(n-.5)*step,n*rise,.861,step)
        m.attach('load')
        for h in (.001,.064,.127):
            m.tube('rubber',h*Z,(h+.062)*Z,.143)
        m.tube('chrome',O,.391*Z,.025)
        m.tube('steel',v(0,-.197,.391),v(0,.197,.391),.017)
        return
    u=t*2%1
    base=(X*step+Z*rise)*(0 if t<.5 else 1)
    # Pop the weight first, plant it fully on the stair, then step up on
    # either side and regain the grip before lifting it to the next riser.
    progress=smooth(u,.205,.494)
    lift=smooth(u,.031,.268)
    set_down=smooth(u,.319,.538)
    center=base+v(.141+step*progress,0,.408*lift-(.408-rise)*set_down)
    feet={}
    for a in SIDES:
        r=smooth(u,.408 if a<0 else .683,.681 if a<0 else .947)
        feet[a]=yaw(base+v(step*r,a*.311,.09+rise*smooth(r,0,.376)+.147*sin(pi*r)),a*11)
    x,h,lean=phases(u,[(0,-.156,.576,57),(.261,-.086,.873,35),(.419,.026,.738,56),
                       (.536,.084,.662,57),(.722,.206,.726,58),(.891,.302,.758,57),(1,.302,.758,57)])
    torso(p,constrained_hips(base+v(x,0,h),feet),lean)
    p['load']=frame(center)
    for a in SIDES:
        leg(p,a,feet[a],pole=X+.331*a*Y,twist=11)
        grasp(p,a,center+v(0,.119*a,.391),X,Z,-X+.649*a*Y)


def tire(m,name):
    m.attach(name)
    for n in range(36):
        a=2*pi*n/36
        b=2*pi*(n+1)/36
        r=cos(a)*X+sin(a)*Y
        r2=cos(b)*X+sin(b)*Y
        for offset in (-.041,.041):
            base=offset*Z
            m.tube('rubber',base+.404*r,base+.404*r2,.112,steps=10)
        m.tube('frame',.501*r-.091*Z,.501*r2+.091*Z,.025,steps=8)


@scenes(880)
def hammer(i,m,p,t):
    if m is not None:
        tire(m,'tire')
        m.attach('hammer')
        m.tube('rubber',-.103*Z,.333*Z,.018)
        m.tube('steel',.316*Z,.843*Z,.015)
        m.beam('frame',.847*Z-.117*X,.847*Z+.117*X,.114,.116)
        for a in SIDES:m.tube('steel',.847*Z+.111*a*X,.847*Z+.128*a*X,.069)
        return
    p['tire']=frame(v(1.511,0,.153))
    s=side(t)
    u=t*2%1
    q,theta,x,h,slide=phases(u,[(0,.596,71,.381,.897,.19),(.231,.086,-16,.317,1.387,.398),
                                  (.416,0,-44,.209,1.541,.406),(.519,.04,-12,.233,1.555,.354),
                                  (.724,1,122,.343,.85,.113),(.751,1,122,.343,.85,.113),
                                  (.833,.901,102,.379,.874,.136),(1,.596,71,.381,.897,.19)])
    hip=v(-.081*q,0,.895-.253*q)
    torso(p,hip,57*q,36*q)
    c=v(x,.071*s*(1-q),h)
    p['hammer']=rotate_y(theta,c)
    for a in SIDES:
        leg(p,a,frame(v(-s*a*.172,a*.194,.09)),pole=X+.117*a*Y)
        point=c+direction(theta)*(slide if a==s else 0)
        grasp(p,a,point,-a*Y,unit(v(-.72,a*.439,.454-.661*(1-q))),-.2*X+.4*a*Y-1.6*Z)


@scenes(899)
def tire_roll(i,m,p,t):
    if m is not None:
        tire(m,'tire')
        return
    angle,hip_x,h,lean=phases(t,[(0,0,-.221,.428,68),(.22,32,-.103,.697,51),
                 (.449,63,.251,.821,39),(.653,88,.689,.856,33),(.806,111,.963,.884,27),
                 (.984,180,1.024,.913,12),(1,180,1.024,.913,12)])
    # Roll around the far tread edge, then over its other shoulder. This
    # keeps at least one patch of the tread planted right through the flip.
    axis=rotate_y(angle)
    center=v(1.27,0,0)-.526*axis[:,0]+.153*axis[:,2]
    if angle>90:center+=.306*(X-axis[:,2])
    p['tire']=rotate_y(angle,center)
    feet={}
    for a in SIDES:
        left=a==1
        x=phases(t,[(0,0),(.295 if left else .137,0),(.481 if left else .339,.56 if left else .271),
                    (.613 if left else .444,.56 if left else .271),(.799 if left else .622,1.147 if left else .817),(1,1.147 if left else .817)])[0]
        lift=sum(sin(pi*smooth(t,start,stop)) for start,stop in ([(.295,.481),(.613,.799)] if left else [(.137,.339),(.444,.622)]))
        feet[a]=yaw(v(x,a*(.276-.109*smooth(x,0,.609)),.09+.113*lift),a*14)
    hip=constrained_hips(v(hip_x,0,h),feet)
    torso(p,hip,lean)
    shift=smooth(angle,47,88)
    release=smooth(angle,99,123)
    for a in SIDES:
        leg(p,a,feet[a],pole=X+.149*a*Y,twist=11)
        touch=at(p['tire'],v(-.398,.198*a,-.083-.064*shift))
        point=touch*(1-release)+(shoulder(p,a)+v(.386,.079*a,-.198))*release
        # Roll each grip out through the side, from lifting to pushing.
        # The palm and fingers stay orthogonal through the turnover.
        angle=(.12+1.45*shift)
        palm=sin(angle)*X+cos(angle)*Z
        hand=cos(pi*shift)*(-cos(angle)*X+sin(angle)*Z)+a*sin(pi*shift)*Y
        grasp(p,a,point,palm,hand,-X+a*.723*Y-.139*Z)

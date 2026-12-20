"""Lower-limb strength, balance, mobility and functional training.

Distances in metres. The avatar faces +X. Shared handles and straps are
located from the same joint transforms as the hands and feet that use them.
"""
from math import sin, cos, pi, sqrt
import numpy as np
import body, legs, lower, core, equipment, posture
from geometry import Model, frame, rotate_y, along, v, at, compose, unit, rad, X,Y,Z,O
from motion import HIPS, FEMUR, TIBIA, UPPER, FORE, GRIP, ik, yaw
from legs import (SIDES, swing_arms, leg, arm, torso, grasp, forefoot, smooth,
                  shoulder, hang, balance, direction, bench_pad)
from lower import (side, phases, plank, platform, lead, span, shoe_pair,
                   constrained_hips, reaching, rail, hold_rail, shift)
from posture import rx, freeleg, rotate_pose

MOVES={}
CLOSED=set()
SHINS=set()


def moves(*ids):
    def register(scene):
        for i in ids:
            assert i not in MOVES
            MOVES[i]=scene
        return scene
    return register


def model(i):
    m=Model()
    body.build(m,i not in CLOSED)
    if i in SHINS:
        # Use the anterior shank panel for ankle dorsiflexion. Both compartments
        # share the app's existing lower leg selection.
        for part in m.parts:
            if part.bone.startswith('shin'):
                part.material={'bone':'calves','calves':'suit'}.get(part.material,part.material)
    m.attach('root')
    MOVES[i](i,m,None,0.)
    return m


def pose(i,t):
    p={'root':frame(O)}
    MOVES[i](i,None,p,t%1)
    return p


def rep(u):
    return smooth(u,.042,.438)-smooth(u,.562,.958)


def chair(m,h=.436,arms=False):
    plank(m,v(.041,0,h-.032),.489,.464,.064,'pad')
    m.beam('pad',v(-.158,0,h),v(-.218,0,h+.446),.449,.054)
    for s in SIDES:
        for x in (-.139,.226):
            b=v(x,.202*s,0)
            m.beam('steel',b,b+h*Z,.04,.04)
        if arms:
            for x in (-.096,.21):
                b=v(x,.233*s,h)
                m.tube('steel',b,b+.212*Z,.016)
            m.tube('rubber',v(-.118,.233*s,h+.212),v(.234,.233*s,h+.212),.021)


def lap(p,s):
    anchor=at(p['pelvis'],v(.21,.221*s,.116))
    arm(p,s,anchor,-Z,-X,-X+.706*s*Y)


def cuff(m,tag='cuff',weighted=False):
    m.attach(tag)
    h=.063 if weighted else .029
    m.tube('pad' if weighted else 'band',-h*Z,h*Z,.066 if weighted else .051)
    if weighted:m.tube('steel',-.014*Z,.014*Z,.068)


def on_shin(p,s,tag='cuff',offset=.345):
    k=p['shin'+str(s)]
    p[tag]=compose(k,frame(-offset*Z))
    return p[tag][:,3]


def loop(m,p,points=None,radius=.078,normal=X):
    # Closed exercise loop, tangent spans and a curved cap on either end.
    for a in SIDES:
        if m is not None:
            lead(m,'edge'+str(a),.013)
            m.attach('loop'+str(a))
            for j in range(10):
                d,e=pi*j/10,pi*(j+1)/10
                m.tube('band',radius*v(cos(d),a*sin(d),0),
                       radius*v(cos(e),a*sin(e),0),.012,steps=8)
        else:
            axis=unit(points[1]-points[-1])
            fwd=unit(np.cross(normal,axis) if radius>.06 else np.cross(axis,Z))
            p['loop'+str(a)]=frame(points[a],fwd,axis,np.cross(fwd,axis))
            span(p,'edge'+str(a),points[-1]+a*radius*fwd,points[1]+a*radius*fwd)


def heel(point,angle):
    r=rotate_y(angle)
    r[:,3]=point-at(r,v(-.066,0,-.09))
    return r


def seated_leg(p,s,f,flare=0):
    leg(p,s,f,pole=Z+.306*X+s*flare*Y,twist=flare*37)


SHINS.add(922)
CLOSED.update((935,943))


@moves(*range(911,926))
def chair_work(i,m,p,t):
    if m is not None:
        chair(m)
        if i in (912,913):
            cuff(m,weighted=i==913)
            if i==912:lead(m,'cord')
        if i in (916,917,919):loop(m,None,radius=.046 if i==919 else .081)
        if i==918:
            m.attach('ball')
            m.oval('steel',O,(.079,.079,.079))
        if i==925:
            for a in SIDES:
                plank(m,v(.553,a*.18,.042),.054,.257,.084,'pad')
        return
    active=side(t)
    q=rep(t if i in (917,918,919,920,922) else (t*2)%1)
    if i==920:q=sin(2*pi*t)
    torso(p,.542*Z,3)
    points={}
    for a in SIDES:
        hip=.542*Z+HIPS*a*Y
        w=q if a==active else 0
        ankle=v(.413,.122*a,.09)
        if i in (911,912,913):
            knee=hip+FEMUR*direction(93.04)
            angle=-85*w
            ankle=knee-TIBIA*direction(angle)
            f=rotate_y(angle*.833,ankle)
            leg(p,a,f,knee)
            if a==active and i!=911:
                b=on_shin(p,a)
                if i==912:span(p,'cord',v(.219,.202*a,.115),b)
        elif i in (914,921):
            if i==914:f=forefoot(v(.626-.128*w,.131*a,0),13*w)
            else:f=heel(v(.348+.301*w,.13*a,0),-31*w)
            seated_leg(p,a,f)
        elif i in (915,916):
            knee=hip+FEMUR*direction(93.04-25*w)
            f=rotate_y(6*w,knee-TIBIA*Z)
            leg(p,a,f,knee)
        elif i in (917,918):
            width=.121+.141*q if i==917 else .23-.069*q
            foot=yaw(v(.414,width*a,.09),a*14)
            seated_leg(p,a,foot,(width-.088)*2.36)
        elif i==919:
            # The thigh is still while the foot arcs laterally at the knee.
            knee=hip+v(.416,.072*a,-.022)
            knee=hip+FEMUR*unit(knee-hip)
            angle=rad(4+24*q)
            f=frame(knee+TIBIA*(a*sin(angle)*Y-cos(angle)*Z))
            leg(p,a,f,knee)
        elif i in (920,922):
            if i==922 or q<0:f=heel(v(.345,.123*a,0),-20*abs(q))
            else:f=forefoot(v(.62,.123*a,0),19*q)
            seated_leg(p,a,f)
        elif i in (923,924,925):
            if i==923:
                f=heel(v(.348+.286*w,.133*a,0),-22*w)
                f[:,3]+=.087*sin(pi*w)*Z
                seated_leg(p,a,f)
            else:
                reach=smooth(w,.176,.834) if i==925 else w
                width=.094+(.271 if i==924 else .197)*reach
                foot=yaw(v(.422,width*a,.09+(.164 if i==925 else .061)*sin(pi*w)),a*26*reach)
                seated_leg(p,a,foot,.11+.55*w)
        if i in (916,917,918):points[a]=at(p['thigh'+str(a)],-.32*Z)
        if i==919:points[a]=at(p['shin'+str(a)],-.35*Z)
        if i==921:
            balance(p,a,15+31*w,.37)
        elif i in (915,916,917,918,919,924,925):core.folded(p,a)
        else:lap(p,a)
    if i in (916,917,919):loop(None,p,points,.046 if i==919 else .081)
    if i==918:
        r=frame((points[1]+points[-1])/2+.047*X+.034*Z)
        r[:,1]*=1.12-.32*q
        p['ball']=r


def floor_back(p):
    torso(p,.13*Z,-90,-99.7,-90)
    for a in SIDES:arm(p,a,v(-.057,a*.365,.037),-Z,-X,v(0,a,-.14))


def lying_leg(p,a,angle,bend=0,spread=0):
    h=at(p['pelvis'],a*HIPS*Y)
    rot=yaw(O,spread*a)[:,:3]
    knee=h+FEMUR*(rot@direction(90-angle))
    ankle=knee+TIBIA*(rot@direction(90-angle+bend))
    shoe=rotate_y(-82-angle+bend)
    shoe[:,:3]=rot@shoe[:,:3]
    shoe[:,3]=ankle
    leg(p,a,shoe,knee,twist=spread)


def soft_ball(m):
    m.attach('ball')
    m.oval('steel',O,(.113,.113,.113),resolution=24)


def strap(m,p,foot=None,hands=None):
    if m is not None:
        for tag in ('strap','end1','end-1'):lead(m,tag,.011)
        return
    b=at(foot,v(.125,0,-.091))
    span(p,'strap',b-.059*Y,b+.059*Y)
    for a in SIDES:span(p,'end'+str(a),b+a*.059*Y,hands[a])


@moves(*range(926,937))
def floor_knees(i,m,p,t):
    if m is not None:
        if i in (926,927,928):
            m.attach('roll')
            r=.065 if i==926 else .126
            m.tube('pad',-.124*Y,.124*Y,r)
            for a in SIDES:m.tube('trim',.124*a*Y,.128*a*Y,r*.74)
        if i in (928,930):cuff(m,weighted=True)
        if i==933:soft_ball(m)
        if i==935:strap(m,None)
        if i==936:plank(m,v(.649,0,.518),.857,.048,1.036)
        return
    s=side(t)
    q=rep(t if i in (933,934) else (2*t)%1)
    floor_back(p)
    if i==931:
        for a in SIDES:core.folded(p,a)
    if i==934:lower.supine(120,None,p,q*.255+.026)
    for a in SIDES:
        y=a*Y
        if i==933:
            leg(p,a,frame(v(.408,a*.166,.09)),pole=Z+(.209-.134*q)*y)
        elif i==934:
            leg(p,a,rotate_y(-69,v(.666,a*.165,.094)),pole=Z)
        elif s!=a:
            if i in (931,935):lying_leg(p,a,-2.31,1)
            else:leg(p,a,frame(v(.405,a*.142,.09)),pole=Z)
        elif i==926:
            # Roll compresses under the back of the knee as it straightens.
            k=.13*Z+HIPS*y+FEMUR*direction(83.1+6.61*q)
            ankle=k+v(sqrt(TIBIA**2-(k[2]-.095)**2),0,.095-k[2])
            leg(p,a,rotate_y(-67-18*q,ankle),k)
            height=(k[2]-.054)/2
            p['roll']=frame(k*v(1,1,0)+height*Z,X,Y,Z*height/.065)
        elif i in (927,928):
            k=.13*Z+HIPS*y+FEMUR*direction(65)
            angle=-29+54*q
            ankle=k+TIBIA*direction(90-angle)
            leg(p,a,rotate_y(-64-32*q,ankle),k)
            p['roll']=frame(v(k[0],a*HIPS,.126))
            if i==928:on_shin(p,a)
        elif i in (929,930):
            lying_leg(p,a,-2.5+36*q)
            if i==930:on_shin(p,a)
        elif i==931:lying_leg(p,a,-2.12,.9,34*q)
        elif i==932:
            f=compose(frame(v(.405,.147*a,.09)),rx(23*a*q))
            f[2,3]+=.011*q
            leg(p,a,f,pole=Z*(1-.673*q)+.855*y*q,twist=33*q)
        elif i==935:
            f=heel(v(.897-.527*q,a*.108,0),-78+45*q)
            leg(p,a,f,pole=Z)
            grips={}
            for j in SIDES:
                arm(p,j,v(-.036-.14*q,.155*j+.063*a,.297+.033*q),-j*Y,-X,-X+.315*j*Y)
                grips[j]=at(p['hand'+str(j)],GRIP)
            strap(None,p,f,grips)
        else:
            f=rotate_y(-90,v(.535,.152*a,.731-.48*q))
            leg(p,a,f,pole=Z)
    if i==933:
        k=p['shin1'][:,3]
        p['ball']=frame(v(k[0]-.032,0,k[2]-.044),X,Y*(1.015-.35*q),Z)


@moves(937,938)
def side_hip(i,m,p,t):
    if m is not None:return
    # Build a local supine pose, then roll about the long axis. The active
    # limb is underneath for adduction and on top for internal rotation.
    s=side(t)
    top=s if i==938 else -s
    q=rep(2*t%1)
    center=.207*Z
    posture.chest(p,center,-90,side=top*8,pelvis=-90)
    for a in SIDES:
        h=center+a*HIPS*Y
        if i==937:
            if a==s:
                d=unit(X+(.03-.331*q)*a*Y)
                knee=h+FEMUR*d
                leg(p,a,rotate_y(-73,knee+TIBIA*d),knee)
            else:
                foot=rotate_y(-31,v(.443,-.117*top,.56))
                foot[:,:3]=compose(rx(-90*top),yaw(O,top*56))[:,:3]
                leg(p,a,foot,pole=Z+a*.357*Y)
        else:
            knee=h+FEMUR*direction(53)
            ankle=knee+TIBIA*unit(direction(126)+(.623*q*a*Y if a==s else O))
            leg(p,a,rotate_y(-49,ankle),knee)
        if a==top:
            wrist=v(-.192,-.169*top,.462)
            arm(p,a,wrist,-a*Y,-X,a*Y-X)
        else:reaching(p,a,-X,-a*Y)
    rotate_pose(p,rx(top*90),center)


@moves(939,940)
def prone_knee(i,m,p,t):
    if m is not None:return
    torso(p,.137*Z,90,84,90)
    for a in SIDES:
        active=side(t)==a
        q=rep(t*2%1) if active else 0
        h=at(p['pelvis'],HIPS*a*Y)
        k=h+FEMUR*direction(-94+(14*q if i==940 else 0))
        flex=85+14*q if active and i==940 else 104*q
        ankle=k+TIBIA*direction(-85+flex)
        leg(p,a,rotate_y(15+flex,ankle),k)
        arm(p,a,v(.733,a*.166,.046),-Z,X,a*Y)


SHINS.update({944,947,954})


@moves(941,942,943,944,945,946)
def ankle_control(i,m,p,t):
    if m is not None:
        if i==943:
            strap(m,None)
        if i in (944,945,946):
            m.attach('post')
            plank(m,.04*Z,.23,.248,.08)
            m.tube('steel',O,.39*Z,.024)
            lead(m,'elastic',.009)
            lead(m,'wrap',.012)
        if i in (942,944,945,946):
            m.attach('rest')
            plank(m,O,.141,.168,.162,'pad')
        if i==941:
            plank(m,v(.735,0,.081),.417,.157,.162,'pad')
        return
    s=side(t)
    u=(2*t)%1
    q=rep(t if i==941 else u)
    if i in (941,942):floor_back(p)
    else:
        torso(p,v(0,0,.126),11 if i==943 else -25,pelvis=-12)
        if i!=943:
            for a in SIDES:arm(p,a,v(-.372,.253*a,.037),-Z,X,-X*.4+a*Y)
    for a in SIDES:
        if a!=s and i!=941:
            if i in (942,946):leg(p,a,frame(v(.41,a*.217,.09)),pole=Z+.24*a*Y)
            else:lying_leg(p,a,-2.11,.67,7)
            continue
        if i==943:
            f=rotate_y(-95+39*q,v(.842,.15*a,.105))
            leg(p,a,f,pole=Z)
            hands={}
            for h in SIDES:
                arm(p,h,v(.386,.073*a+.104*h,.302),-h*Y,-X,-Z+.28*h*Y)
                hands[h]=at(p['hand'+str(h)],GRIP)
            strap(None,p,f,hands)
            continue
        ankle=v(.846,a*.147,.205)
        f=rotate_y(-72,ankle)
        if i==941:
            f=rotate_y(-104+55*q,ankle)
        elif i==942:
            # Each short path is traced by the forefoot, pivoting at the ankle.
            side_turn,pitch=phases(u,[(0,-16,11),(.083,0,-13),(.165,16,11),
                (.239,10,1),(.302,-9,1),(.352,-13,12),(.432,-13,-11),
                (.488,8,-11),(.538,13,-5),(.579,-13,0),(.634,12,2),
                (.686,12,9),(.738,-13,12),(.794,12,-11),(.835,-8,-11),
                (.876,-15,1),(.921,-9,12),(.965,11,12),(1,-16,11)])
            f=compose(frame(ankle),compose(rx(-side_turn*a),rotate_y(-78+pitch)))
        elif i==944:
            f=rotate_y(-52-51*q,ankle)
        else:
            turn=(1 if i==945 else -1)*a*(25*q-7)
            f=compose(frame(ankle),compose(rx(turn),rotate_y(-71)))
        leg(p,a,f,pole=Z)
        if i!=941:p['rest']=frame(v(.731,.147*a,.081))
        if i>=944:
            factor=1 if i==945 else -1
            post=v(1.443,.147*a,.263) if i==944 else v(.938,a*(.147+factor*.674),.31)
            p['post']=frame(post*v(1,1,0))
            inner=at(f,v(.147,-.047*a,-.001))
            outer=at(f,v(.147,.047*a,-.001))
            span(p,'wrap',inner,outer)
            span(p,'elastic',post,outer if i!=946 else inner)


@moves(947,948,949,950,951,952,955)
def weight_bearing_ankle(i,m,p,t):
    step=i in (951,952)
    single=i in (948,950,952)
    s=side(t)
    q=rep(t*2%1 if single else t)
    if m is not None:
        if i in (947,948,955):
            x={947:-.312,948:.317,955:-.443}[i]
            plank(m,v(x,0,.754),.7,.052,1.508)
        else:
            rail(m,.451,height=1.233+(.123 if step else 0))
            if step:
                # The rail has its own root, the heels remain clear of the step.
                platform(m,.178,.128,.456,.179)
        return
    if i==947:
        hip=v(-.139,0,.879)
        torso(p,hip,-5)
        for a in SIDES:
            leg(p,a,heel(v(.06,.149*a,0),-22*q))
            balance(p,a,11,.31)
    elif i==948:
        k=v(0,.123*s,.09)+TIBIA*direction(12+22*q)
        center=k-HIPS*s*Y+FEMUR*direction(-46-6*q)
        torso(p,center,14-9*q)
        leg(p,s,frame(v(0,s*.123,.09)),k)
        leg(p,-s,forefoot(v(-.319,-.129*s,0),32+17*q))
        for a in SIDES:
            arm(p,a,v(.253,.261*a,1.202),X,-Z,-X-Z+.29*a*Y)
    elif i==955:
        shoe=forefoot(.209*X,26*q)
        h=v(-.314,0,.779)
        torso(p,h,0)
        for a in SIDES:
            f=shoe.copy()
            f[:,3]+=.139*a*Y
            leg(p,a,f)
            core.folded(p,a)
    else:
        bent=i in (949,952)
        angle=(-12 if step else 0)+(39 if step else 26)*q
        shoe=forefoot(v(.209,0,.128 if step else 0),angle)
        h=shoe[:,3]+v(.031 if bent else 0,.093*s if single else 0,.738 if bent else .837)
        torso(p,h,8 if bent else 3)
        for a in SIDES:
            f=shoe.copy()
            f[:,3]+=.111*a*Y
            if single and a!=s:
                f=rotate_y(44,h+v(-.255,.138*a,-.572))
            leg(p,a,f)
        hold_rail(p,.451,1.233+(.123 if step else 0))


@moves(953,954)
def ankle_walk(i,m,p,t):
    if m is not None:return
    toe=i==953
    dx=.58*t
    feet={}
    for a in SIDES:
        u=(t+(.5 if a==1 else 0))%1
        x,w=lower.stride_phase(u,.29,.573)
        c=v(dx+x,.113*a,.077*sin(pi*w)**2)
        feet[a]=forefoot(c+.209*X,22) if toe else heel(c-.066*X,-18)
    hip=constrained_hips(v(dx,0,(.981 if toe else .915)-.013*cos(4*pi*t)),feet)
    torso(p,hip,3 if toe else -2)
    for a in SIDES:
        leg(p,a,feet[a])
        swing_arms(p,a,18*a*cos(2*pi*t)-5,23)
    p['root']=frame(dx*X)


def stand_on(p,hip,feet,lean=0):
    torso(p,constrained_hips(hip,feet),lean)
    for a in SIDES:leg(p,a,feet[a],pole=X+.113*a*Y)


def spread_arms(p,angle=44):
    d=rad(angle)
    for a in SIDES:
        reaching(p,a,v(.128,a*sin(d),-cos(d)),-Z)


def look(p,turn):
    p['head']=compose(p['head'],yaw(O,turn))


def side_rail(m,y=.506):
    for x in (-.619,.994):
        a=v(x,y,0)
        plank(m,a+.033*Z,.324,.145,.066)
        m.tube('steel',a,a+Z*1.134,.023)
    m.tube('frame',v(-.634,y,1.134),v(1.018,y,1.134),.021)


def hands_hip(p):
    for a in SIDES:
        b=at(p['pelvis'],v(.047,.156*a,.116))
        arm(p,a,b,-a*Y,Z,-X+a*.481*Y)


@moves(956,957,958,959,960,961,966,969)
def balance_base(i,m,p,t):
    supported=i in (956,959,966)
    pad=i in (958,969)
    if m is not None:
        if supported:rail(m,.461,height=1.168)
        if pad:plank(m,v(.059,0,.04),.692,.47,.08,'pad')
        return
    s=side(t)
    q=rep((t*2)%1)
    sn=sin(2*pi*t)
    u=t*2%1
    feet={}
    hip=v(0,0,.921)
    if i in (956,957,958,966):
        h=.08 if pad else 0
        active=-s if i==966 else s
        knee=i in (957,966)
        lift=smooth(u,.064,.271)-smooth(u,.725,.941) if i!=966 else q
        k=lift*(.33 if knee else -.169)
        for a in SIDES:
            raised=lift if a!=active else 0
            feet[a]=rotate_y((8 if knee else 34)*raised,
                              v(k if a!=active else 0,.119*a,.09+h+(.343 if knee else .212)*raised))
        hip+=v(.01,.104*active*(smooth(u,0,.214)-smooth(u,.806,1)),h-.021*lift)
    elif i==959:
        feet={a:frame(v(0,.302*a,.09)) for a in SIDES}
        hip=v(-.04,.206*sn,.871-.036*sn**2)
    elif i==960:
        lean=sin(2*pi*u)
        feet[s]=heel(v(.231,.141*s,0),min(0,14*lean))
        feet[-s]=forefoot(v(-.088,-.141*s,0),max(0,25*lean))
        hip=v(.161*lean,0,.842-.037*lean**2)
    elif i==961:
        for a in SIDES:feet[a]=frame(v(.178*a*s,.017*a,.09))
        hip=v(.021*sin(2*pi*u),0,.898)
    else:
        feet={a:frame(v(0,.139*a,.17)) for a in SIDES}
        hip=v(.087*sn,0,1.005-.018*sn**2)
    stand_on(p,hip,feet,7 if i==959 else 6*sn if i==969 else 1)
    if supported:hold_rail(p,.461,1.168)
    elif i==957:
        spread_arms(p,52)
        look(p,42*sin(2*pi*max(0,min(1,(u-.23)/.54))))
    elif i==961:
        look(p,41*sin(2*pi*u))
        spread_arms(p,36)
    else:spread_arms(p,61 if i==958 else 32)


@moves(962,963,964,965)
def gait_balance(i,m,p,t):
    if m is not None:
        if i in (963,965):side_rail(m)
        if i==965:plank(m,v(.383,0,.048),.616,.088,.096,'pad')
        return
    feet={}
    if i in (962,963):
        reverse=i==963
        step=.301 if i==962 else .294
        sign=-1 if reverse else 1
        dx=sign*2*step*t
        for a in SIDES:
            x,w=lower.stride_phase((t+(.5 if a==1 else 0))%1,step,.579)
            swing=sin(pi*w)**2
            y=.115 if reverse else .014+.114*swing
            feet[a]=frame(v(dx+sign*x,a*y,.09+.092*swing))
        hip=v(dx,0,.899-.026*cos(4*pi*t))
        # Keep the handrail stationary as the palm slides along it.
        if not reverse:p['root']=frame(dx*X)
    elif i==964:
        u=t*2%1
        s=side(t)
        for a in SIDES:
            step=smooth(u,.026,.45) if a==s else smooth(u,.547,.97)
            feet[a]=frame(v(0,.129*a-.411*(step if s<0 else 1-step),.09+.082*sin(pi*step)))
        hip=v(-.044,-.411*rep(t),.877-.023*sin(4*pi*t)**2)
    else:
        q=rep(t)
        for a in SIDES:
            step=smooth(q,.034,.417) if a<0 else smooth(q,.547,.963)
            feet[a]=frame(v(.685*step,.131*a,.09+.254*sin(pi*step)))
        hip=v(.685*smooth(q,.117,.876),0,.889-.057*sin(pi*q))
    stand_on(p,hip,feet,6 if i==965 else 2)
    if i in (963,965):
        grasp(p,1,v(hip[0]+.137,.506,1.134),-Z,-X,-X+Y)
        balance(p,-1,18,.41)
    else:spread_arms(p,63 if i==962 else 27)


@moves(967,968,970)
def balance_reach(i,m,p,t):
    s=side(t)
    if m is not None:
        if i==970:lower.cone(m,.471*X,.34)
        else:
            m.attach('markers')
            for x,y in ([(.464,.231),(0,.538),(-.469,.226)] if i==967
                        else [(.551,.123),(-.414,.497),(-.497,-.107)]):
                m.tube('accent',v(x,y,.001),v(x,y,.007),.066)
        return
    if i==970:
        q=rep(t*2%1)
        feet={s:frame(v(0,.11*s,.09)),
              -s:rotate_y(57*q,v(-.613*q,-.101*s,.09+.445*q))}
        stand_on(p,v(-.173*q,.092*s*q,.93-.197*q),feet,76*q)
        balance(p,s,-41*q,.331)
        b=shoulder(p,-s)
        target=v(.471,0,.529)
        d=unit((1-q)*(-Z-.139*s*Y)+q*unit(target-b))
        wrist=b+.577*d*(1-q)+q*(target-b)
        if np.linalg.norm(wrist-b)>.579:wrist=b+.579*d
        arm(p,-s,wrist,s*Y,unit(-d*(1-q)+Z*q),-X-.29*s*Y)
        return
    u=(t*2)%1
    n=min(2,int(u*3))
    z=u*3-n
    q=rep(z)
    pattern=[(.464,.231),(0,.538),(-.469,.226)] if i==967 else [(.551,.123),(-.414,.497),(-.497,-.107)]
    x,y=pattern[n]
    pitch=32 if i==967 else 41
    reach=smooth(q,.623,1) if i==968 and n==2 else q
    f=forefoot(v(.209*(1-q)+x*q,-s*(.174*(1-reach)+y*reach),.063*(1-q)+.071*sin(pi*q)),pitch*q)
    feet={s:frame(v(0,.091*s,.09)),-s:f}
    hip=v(-(.127 if i==968 else .039)*q,.079*s,.909-(.193 if i==968 else .098)*q)
    stand_on(p,hip,feet,(36 if i==968 else 11)*q)
    p['markers']=frame(O,X,-s*Y,Z)
    if i==968:hands_hip(p)
    else:spread_arms(p,47)


def goblet(m,p):
    if m is not None:core.bell(m,'bell')
    else:
        c=at(p['spine'],v(.226,0,.488))
        p['bell']=frame(c)
        for a in SIDES:grasp(p,a,c+.052*a*Y,-a*Y,-Z,v(.31,.49*a,-1))


CLOSED.add(973)


@moves(971,972,973)
def rise_chair(i,m,p,t):
    if m is not None:
        chair(m,arms=i==971)
        if i==973:goblet(m,None)
        return
    s=side(t)
    q=rep(t*2%1 if i==972 else t)
    lean=5+27*smooth(q,0,.28)-32*smooth(q,.28,1)
    lift=smooth(q,.152,.984)
    slide=smooth(q,.052,.86)
    center=v(.023+.377*slide,.068*s*lift if i==972 else 0,.542+.389*lift)
    feet={}
    for a in SIDES:
        x=.394 if i!=972 else (.356 if a==s else .584)
        feet[a]=yaw(v(x,.147*a,.09),a*8)
    stand_on(p,center,feet,lean)
    if i==973:goblet(None,p)
    else:
        for a in SIDES:
            if i==972:core.folded(p,a)
            else:
                release=smooth(q,.281,.784)
                A=shoulder(p,a)
                neutral=A+v(.044,.119*a,-.556)
                hand=v(.126,.233*a,.695)
                wrist=hand+(neutral-hand)*release
                d=wrist-A
                if np.linalg.norm(d)>.579:wrist=A+.578*unit(d)
                arm(p,a,wrist,unit(-Z*(1-release)-a*Y*release),
                    unit(-X*(1-release)+Z*release),-X+.481*a*Y)


@moves(974,975,976,977,978,979,980)
def supported_work(i,m,p,t):
    x,height=(.56,1.096) if i==976 else (.488,1.146)
    if m is not None:
        if i==980:
            plank(m,v(-.721,0,.857),.809,.05,1.714)
            lower.ball(m,r=.281)
        elif i==975:side_rail(m)
        else:rail(m,x,height=height)
        if i==977:cuff(m,weighted=True)
        if i==978:loop(m,None,radius=.051)
        return
    q=rep(t*2%1 if i in (975,977,978,979) else t)
    s=side(t)
    if i==974:shoe_pair(p,.154,24,54,18,q)
    elif i==975:
        front=frame(v(.351,.133*s,.09))
        rear=forefoot(v(-.303,-.137*s,0),38+22*q)
        hip=v(.012,0,.842-.261*q)
        stand_on(p,hip,{s:front,-s:rear},10)
        grasp(p,1,v(.232,.506,1.134),-Z,-X,-X+Y)
        swing_arms(p,-1,26+22*q,22)
        return
    elif i==976:shoe_pair(p,.146,7,45,63,q)
    elif i==980:
        # The ball stays tangent to the fixed wall as the back descends.
        hip=v(-.047+.017*q,0,.902-.349*q)
        torso(p,hip,0)
        p['ball']=rotate_y(-34*q,v(-.415,0,hip[2]+.223+.174*q))
        for a in SIDES:
            leg(p,a,frame(v(.193,.158*a,.09)))
            core.folded(p,a)
        return
    else:
        dip=i==979
        if dip:s=-s
        center=v(-.063 if dip else 0,-s*.075*q,.791 if dip else .918)
        torso(p,center,11 if dip else 3)
        leg(p,-s,frame(v(0,-s*.147,.09)))
        if i==977:
            freeleg(p,s,9,-23-65*q,66*q,4*s)
            on_shin(p,s)
        elif i==978:
            f=frame(v(.007,s*(.136+.376*q),.09+.176*q))
            leg(p,s,f,pole=X+.38*s*Y)
            loop(None,p,{a:at(p['shin'+str(a)],-.334*Z) for a in SIDES},.051)
        else:
            foot=forefoot(v(.209,s*(.153+.336*q),.069*sin(pi*q)),16*q)
            leg(p,s,foot,pole=X+.38*s*Y)
    hold_rail(p,x,height)


@moves(981,982,983,984,985)
def low_steps(i,m,p,t):
    s=side(t)
    height=.187 if i!=984 else .123
    if m is not None:
        if i==981:
            platform(m,.527,height,.616,.466)
            side_rail(m)
        elif i==982:
            m.attach('step')
            plank(m,.5*height*Z,.671,.472,height)
            plank(m,(height-.01)*Z,.675,.477,.021,'rubber')
        elif i==983:platform(m,.045,height,.579,.424)
        elif i==984:platform(m,.489,height,.553,.339)
        else:platform(m,.049,height,.497,.424)
        return
    q=rep(t*2%1 if i!=985 else t)
    feet={}
    if i in (981,982):
        delta=.473*X if i==981 else .595*s*Y
        for a in SIDES:
            u=smooth(q,0,.443) if s==a else smooth(q,.547,1)
            h=height*smooth(u,0,.489)+.139*sin(pi*u)
            feet[a]=frame(.118*a*Y+(.09+h)*Z+delta*smooth(u,.183,1))
        hip=delta*smooth(q,.147,.879)+(.902+height*smooth(q,.47,.893))*Z
        stand_on(p,hip,feet,12*sin(pi*q)+3)
        if i==982:p['step']=frame(delta+.069*X)
    elif i==983:
        feet[s]=frame(v(0,.132*s,.09+height))
        feet[-s]=heel(v(.288,-.124*s,height*(1-q)),-13)
        hip=v(.089*q,.054*s,1.036-.157*q)
        stand_on(p,hip,feet,14*q)
    elif i==984:
        feet[-s]=frame(v(0,-.133*s,.09))
        feet[s]=forefoot(v(.209+.243*q,.14*s,height*smooth(q,0,.547)+.131*sin(pi*q)),19*q)
        stand_on(p,v(.006,-.078*s*q,.919-.033*q),feet,4)
    else:
        for a in SIDES:
            if a>0:start,middle,end=.0,.252,.515
            else:start,middle,end=.24,.49,.754
            rise=smooth(q,start,middle)
            fall=smooth(q,end,min(1,end+.246))
            h=height*(smooth(rise,0,.476)-smooth(fall,.53,1))
            h+=.118*(sin(pi*rise)+sin(pi*fall))
            feet[a]=frame(v(0,-.574+.114*a+.574*(rise+fall),.09+h))
        hip=v(0,-.574+1.148*q,.883+height*sin(pi*q)**2)
        stand_on(p,hip,feet,9)
    for a in SIDES:
        if i==981 and a==1:
            grasp(p,a,v(p['pelvis'][0,3]+.191,.506,1.134),-Z,-X,-X+Y)
        elif i==983:balance(p,a,22+38*q,.253)
        elif i in (982,985):spread_arms(p,43)
        else:swing_arms(p,a,11+26*sin(pi*q),24)


@moves(*range(986,999))
def hip_lifts(i,m,p,t):
    """Pivot at the shoulder blades. Heel contacts stay fixed except during steps or slides."""
    high=993<=i<=996
    elevated=i in (990,991)
    single=i in (991,996)
    if m is not None:
        if elevated:platform(m,.615,.264,.556,.417)
        if high:bench_pad(m,.407,-.741,-.435,.71)
        if i==986:soft_ball(m)
        if i==992:loop(m,None)
        if i==995:
            m.attach('db')
            m.tube('chrome',-.103*Y,.103*Y,.018)
            for a in SIDES:
                m.tube('rubber',.095*a*Y,.177*a*Y,.091,bevel=.008,steps=10)
                m.tube('steel',.177*a*Y,.183*a*Y,.031)
        if i==998:
            for a in SIDES:
                m.attach('slider'+str(a))
                m.tube('pad',O,.013*Z,.087)
        return
    s=side(t)
    q=rep((2*t)%1 if single or i in (988,993) else t)
    press=smooth(t,.36,.515)-smooth(t,.56,.715)
    if high:
        tilt=-32-58*q
        hip=v(-.435,0,.407)+.111*direction(tilt+90)-.435*direction(tilt)
        torso(p,hip,tilt,-30-36*q,tilt)
    else:
        lift=1-.147*q if i in (997,998) else q
        tilt=-90-(39 if elevated else 22 if i==989 else 26)*lift
        hip=v(-.479,0,.1302-.007*lift)-.479*direction(tilt)
        torso(p,hip,tilt,-99.7+(21.7 if elevated else 14.7)*lift,tilt)
    for a in SIDES:
        y=a*Y
        width=.182 if i==986 else .14
        foot=frame(v(.418 if high else .387,width*a,.09))
        pole=Z
        if single and a!=s:
            knee=hip+HIPS*y+FEMUR*direction(-17+5*q)
            ankle=knee+TIBIA*direction(115-7*q)
            leg(p,a,rotate_y(-67,ankle),knee)
            continue
        if i==986:pole=Z+.177*y
        if i==987:
            foot=compose(frame(v(.401,.09*a,.0587)),rx(-88*a))
            pole=Z+1.25*y
        elif i in (988,993) and a!=s:
            foot=heel(v(.594,.135*a,0),-35)
        elif i==989:foot=rotate_y(-64,v(.734,.124*a,.094))
        elif elevated:foot=rotate_y(-51,v(.588,.135*a,.36))
        elif i==992:pole=Z+(.099+.359*press)*y
        elif i==997:
            x=.398
            h=0
            for step in range(2):
                u=smooth(q,.5*step+(.242 if a==1 else 0),.5*step+(.494 if a==1 else .244))
                x+=.154*u
                h+=.054*sin(pi*u)
            foot=rotate_y(-54,v(x,a*.138,.096+h))
        elif i==998:
            x=.714-.342*q
            foot=rotate_y(-67+29*q,v(x,.148*a,.107))
            p['slider'+str(a)]=frame(v(x-.047,.148*a,0))
        leg(p,a,foot,pole=pole,twist=33 if i==987 else 0)
    if i==986:
        r=at(p['thigh1'],-.367*Z)
        p['ball']=frame(v(r[0],0,r[2]),X,Y*(r[1]-.067)/.113,Z)
    if i==992:loop(None,p,{a:at(p['thigh'+str(a)],-.331*Z) for a in SIDES})
    if i==995:
        k=p['shin1'][:,3]
        normal=direction(tilt+90)
        bisector=unit(normal+unit(np.cross(k-hip,Y)))
        load=hip+.187*bisector/np.dot(normal,bisector)
        p['db']=frame(load)
    for a in SIDES:
        if i==995:grasp(p,a,load+.181*a*Y,-a*Y,-X,-Z+.59*a*Y)
        elif high:core.folded(p,a)
        else:arm(p,a,v(-.057,a*.365,.037),-Z,-X,v(0,a,-.14))


@moves(999,1000)
def on_all_fours(i,m,p,t):
    if m is not None:
        if i==999:loop(m,None)
        else:cuff(m,weighted=True)
        return
    s=side(t)
    q=rep((2*t)%1)
    legs.kick(p,t)
    pivot=at(p['pelvis'],s*HIPS*Y)
    if i==999:
        f=compose(frame(pivot),rx(s*57*q))
        k=at(f,-FEMUR*Z)
        ankle=k-TIBIA*X
        foot=compose(frame(ankle),compose(rx(s*57*q),rotate_y(162)))
        leg(p,s,foot,k)
        points={a:at(p['thigh'+str(a)],-.317*Z) for a in SIDES}
        loop(None,p,points,.074,Z)
    else:
        k=pivot-FEMUR*direction(84*q)
        ankle=k-TIBIA*direction(90+84*q)
        leg(p,s,rotate_y(162+18*q,ankle),k)
        on_shin(p,s)


@moves(*range(1001,1008),1015)
def standing_hips(i,m,p,t):
    cable=i in (1001,1002)
    band=i in (1003,1004,1015)
    if m is not None:
        if cable:
            lower.pulley(m,O)
            cuff(m)
        if i==1004:rail(m,.51,height=1.176)
        if i==1005:rail(m,.647,height=.971)
        if i==1006:platform(m,.066,.163,.245,.428)
        if i==1007:
            m.attach('wall')
            plank(m,.783*Z,.054,.782,1.565)
        if band:loop(m,None,radius=.079 if i==1015 else .051)
        return
    s=side(t)
    q=rep((2*t)%1 if i!=1003 else t)
    if cable:
        torso(p,v(0,-.036*s,.929),2)
        leg(p,-s,frame(v(0,-.136*s,.09)))
        if i==1001:
            anchor=v(.213,-.895*s,0)
            d=unit(v(.261,s*(.069+.709*q),-1))
            p['root']=yaw(anchor,90*s)
        else:
            anchor=v(-.951,.172*s,0)
            d=unit(v(.219+1.322*q,s*.113,-1))
            p['root']=frame(anchor)
        h=at(p['pelvis'],HIPS*s*Y)
        k=h+FEMUR*d
        leg(p,s,rotate_y(-22*q if i==1002 else 0,k+TIBIA*d),k)
        c=on_shin(p,s)
        base=anchor+.145*Z
        span(p,'wire',base,c)
        p['stack']=compose(p['root'],frame(.691*(np.linalg.norm(c-base)-.885)*Z))
        hands_hip(p)
    elif i==1003:
        feet={}
        for a in SIDES:
            x=-.339+a*.139
            z=.09
            for j in range(2):
                start=.5*j+(.245 if a<0 else 0)
                move=smooth(q,start,start+.255)
                x+=.339*move
                z+=.064*sin(pi*move)
            feet[a]=frame(v(0,x,z))
        y=(feet[1][1,3]+feet[-1][1,3])*.5
        stand_on(p,v(-.086,y,.791),feet,16)
        for a in SIDES:core.folded(p,a)
    elif i==1004:
        torso(p,v(0,-.071*s,.911),12)
        leg(p,-s,frame(v(0,-.143*s,.09)))
        f=rotate_y(4+17*q,v(-.124-.325*q,s*(.163+.212*q),.139+.217*q))
        leg(p,s,f)
        hold_rail(p,.51,1.176)
    elif i==1005:
        h=v(-.099,.089*s,.871)
        torso(p,h,67,65,67)
        freeleg(p,-s,-61,-66,63,-11*s)
        rotate_pose(p,rx(s*(16-49*q)),h)
        leg(p,s,frame(v(0,.15*s,.09)))
        grasp(p,-s,v(.647,-.116*s,.971),-Z,-X,-X-s*Y)
        # Roll the straight arm through horizontal without a pole flip.
        reach=unit(p['spine'][:,1]*s-.153*Z)
        start=shoulder(p,s)
        elbow=start+UPPER*reach
        wrist=elbow+FORE*reach
        legs.segment(p,'arm'+str(s),start,elbow,X)
        legs.segment(p,'forearm'+str(s),elbow,wrist,X)
        p['hand'+str(s)]=along(wrist,elbow,-Z)
    elif i==1006:
        # Rotate around the loaded hip, leaving the stance leg at constant length.
        pivot=v(0,.025*s,1.1)
        pelvis=rx(s*(14-29*q))
        h=pivot-s*HIPS*pelvis[:,1]
        torso(p,h,1)
        p['pelvis']=compose(frame(h),pelvis)
        leg(p,s,frame(v(0,.03*s,.253)))
        freeleg(p,-s,6,-8,0,-7*s)
        hands_hip(p)
    elif i==1007:
        torso(p,v(0,-.016*s,.916),3)
        leg(p,s,frame(v(0,.157*s,.09)))
        h=at(p['pelvis'],-s*HIPS*Y)
        k=h+FEMUR*unit(v(.906,-s*(.093+.266*q),-.43))
        leg(p,-s,rotate_y(8,k-TIBIA*direction(13)),k)
        p['wall']=frame(v(.263,-.332*s,0))
        for a in SIDES:core.folded(p,a)
    else:
        torso(p,v(-.097,.069*s,.786),23)
        leg(p,s,frame(v(0,.144*s,.09)))
        leg(p,-s,rotate_y(26,v(-.104,-.126*s,.227)),pole=X-.964*s*q*Y)
        hands_hip(p)
    if band:
        tag,offset,r=('thigh',.323,.079) if i==1015 else ('shin',.334,.051)
        loop(None,p,{a:at(p[tag+str(a)],-offset*Z) for a in SIDES},r)


@moves(1008,1009,1010)
def hip_openers(i,m,p,t):
    if m is not None:return
    s=side(t)
    q=rep(2*t%1)
    if i==1010:
        x=-.272*q
        h=v(x,0,.057+sqrt(FEMUR**2-x*x))
        torso(p,h,74,77,76)
        k=v(0,-.087*s,.057)
        leg(p,-s,rotate_y(161,k-TIBIA*X),k)
        leg(p,s,frame(v(0,.84*s,.09)),pole=X)
        for a in SIDES:arm(p,a,v(.467,.207*a,.037),-Z,-X,-X+.48*a*Y)
        return
    # The two knees stay on the floor. The hip centre follows the circle
    # shared by both femurs as the pelvis lifts out of the 90/90 seat.
    center=v(.205,-.159*s,.057)
    radius=sqrt(FEMUR**2-.205**2-.262**2)
    lean=8+42*q if i==1008 else 17-16*q
    angle=rad(13+(77*q if i==1009 else 0))
    axis=unit(v(-.262,.205*s,0))
    hip=center+radius*(axis*cos(angle)+Z*sin(angle))
    posture.chest(p,hip,lean,turn=s*(19 if i==1008 else 12*(1-q)),head=-lean*.34)
    for a in SIDES:
        forward=a==s
        knee=v(.41,.19*s,.057) if forward else v(0,-.508*s,.057)
        d=unit(v(.237,-.958*s,.045) if forward else v(-.993,-.113*s,.05))
        ankle=knee+TIBIA*d
        f=compose(yaw(ankle,16*s if forward else -79*s),rx(88*s))
        leg(p,a,f,knee,twist=34 if forward else 48)
        if i==1009:balance(p,a,65-41*q,.179)
        else:reaching(p,a,v(.849,.31*s+.467*a,-.63+.389*q),-Z)


@moves(1011)
def knee_supported_adduction(i,m,p,t):
    if m is not None:
        m.attach('support')
        plank(m,v(0,.176,.331),.431,.317,.075,'pad')
        m.beam('frame',v(0,.353,0),v(0,.353,.32),.088,.087)
        plank(m,v(0,.192,.033),.429,.287,.066)
        return
    s=side(t)
    q=rep(2*t%1)
    core.side_bridge(((2*t)%1)*.5+(.5 if s==-1 else 0),p)
    p['support']=frame(.429*s*X)
    for a in SIDES:
        h=at(p['pelvis'],a*HIPS*Y)
        height=.425 if a==s else .136+.104*q
        dy=0 if a==s else -.095
        k=h+v(s*sqrt(FEMUR**2-(height-h[2])**2-dy*dy),dy,height-h[2])
        line=Y if a==s else unit(Y-.676*s*X)
        ankle=k+TIBIA*line
        core.leg(p,a,k,ankle,frame(ankle,np.cross(line,s*Z),s*Z,-line),unit(s*X-Y))
    if s>0:rotate_pose(p,yaw(O,180))


@moves(1012,1013)
def kneeling_strength(i,m,p,t):
    assisted=i==1013
    anchor=v(-.561,0,1.173)
    if m is not None:
        if assisted:
            platform(m,-.368,.026,.498,.324)
            m.beam('steel',v(-.561,0,.039),anchor,.088,.078)
            plank(m,v(-.483,0,.035),.547,.382,.069)
            for a in SIDES:
                b=v(-.364,.187*a,.014)
                m.beam('frame',b,b+.147*Z,.041,.038)
            m.tube('pad',v(-.364,-.211,.157),v(-.364,.211,.157),.061)
            for tag in ('inside','outside','front'):lead(m,tag,.016)
        return
    q=rep(t)
    lean=(56 if assisted else -33)*q
    h=.057*Z+FEMUR*direction(lean)
    torso(p,h,lean,.93*lean,lean)
    for a in SIDES:
        k=v(0,.087*a,.057)
        leg(p,a,rotate_y(157,k-TIBIA*X),k)
        if assisted:balance(p,a,54-15*q,.43)
        else:core.folded(p,a)
    if assisted:
        ends={}
        for a in SIDES:
            ends[a]=at(p['spine'],v(.121,.157*a,.335))
            span(p,'inside' if a==1 else 'outside',anchor,ends[a])
        span(p,'front',ends[1],ends[-1])


@moves(1014)
def quadruped_circle(i,m,p,t):
    if m is not None:return
    s=side(t)
    u=2*t%1
    legs.kick(p,t)
    h=at(p['pelvis'],s*HIPS*Y)
    swing,open_angle=phases(u,[(0,0,0),(.19,-24,16),(.43,3,53),(.704,67,17),(.79,72,0),(1,0,0)])
    bend=compose(rx(open_angle*s),rotate_y(swing))
    k=h-FEMUR*bend[:,2]
    shank=compose(rx(open_angle*s),rotate_y(max(0,swing)))
    ankle=k-TIBIA*shank[:,0]
    f=compose(frame(ankle),compose(shank,rotate_y(161-.723*max(0,swing))))
    leg(p,s,f,k)


CLOSED.update((1016,1017,1018,1019,1020,1022,1023,1024,1025,1026,1029,1030))


def single_db(m):
    m.attach('db')
    m.tube('steel',-.087*Y,.087*Y,.015)
    for a in SIDES:
        m.tube('rubber',.072*a*Y,.14*a*Y,.08,steps=8)
        m.tube('steel',.136*a*Y,.144*a*Y,.021)


def suitcase(p,a,offset=0):
    hang(p,a,spread=.106,offset=offset)
    p['db']=frame(at(p['hand'+str(a)],GRIP),-a*Y,a*X,Z)


def loaded_hands(p,x,width):
    """Two straight arms sharing one grip height."""
    for a in SIDES:
        b=shoulder(p,a)
        d=v(x+.024,a*width,b[2])-b
        d-=Z*sqrt((UPPER+FORE)**2-np.dot(d,d))
        arm(p,a,b+d,-X,Z,elbow=b+d*UPPER/(UPPER+FORE))
    return at(p['hand1'],GRIP)-width*Y


@moves(*range(1016,1023))
def hinge_drills(i,m,p,t):
    if m is not None:
        if i==1016:core.bell(m,'bell')
        elif i==1017:
            for a in SIDES:core.bell(m,'bell'+str(a))
        elif i in (1018,1019):equipment.dumbbells(m)
        elif i==1020:
            m.attach('spine')
            m.tube('steel',v(-.1425,0,-.167),v(-.1062,0,.933),.014)
        elif i==1021:plank(m,v(-.4,0,.829),.699,.053,1.658)
        elif i==1022:single_db(m)
        return
    s=side(t)
    q=rep(2*t%1 if i in (1019,1022) else t)
    if i in (1016,1017):
        double=i==1017
        width=.315 if double else .217
        grip=.132 if double else .044
        x=.117 if double else .091
        h=legs.squat_chain(width,14,78,1)[0]
        # Solve the initial trunk angle so that the bell bases meet the floor.
        lo,hi=25,79
        for _ in range(19):
            angle=.5*(lo+hi)
            d=h+.493*direction(angle)+.191*Y-v(x+.024,grip,.335)
            if np.linalg.norm(d)>UPPER+FORE:lo=angle
            else:hi=angle
        shoe_pair(p,width,14,78,hi,1-q,turn=29 if double else 13)
        grip_center=loaded_hands(p,x+.043*q,grip)
        if double:
            for a in SIDES:p['bell'+str(a)]=frame(grip_center+grip*a*Y)
        else:p['bell']=frame(grip_center)
        return
    if i in (1018,1019):
        shoe_pair(p,.137,4,39,68,q,turn=4)
        if i==1019:
            rear=forefoot(v(-.204,-.132*s,0),39)
            leg(p,-s,rear)
        b=loaded_hands(p,.167+.023*sin(pi*q),.183)
        for a in SIDES:p['weight'+str(a)]=frame(b+.183*a*Y)
    elif i==1020:
        shoe_pair(p,.136,4,42,61,q)
        torso(p,p["pelvis"][:,3],61*q,61*q,61*q)
        spine=p['spine']
        for a in SIDES:
            height=.633 if a==1 else .119
            target=at(spine,v(-.137+.033*height,0,height))
            pole=a*Y+(-spine[:,0]+1.32*a*spine[:,2])
            grasp(p,a,target,spine[:,0],a*Y,pole)
    elif i==1021:
        shoe_pair(p,.142,4,44,54,q)
        for a in SIDES:core.folded(p,a)
    else:
        lower.single_hinge(229,None,p,t)
        suitcase(p,-s)


def plate_grip(m,p,reach=0):
    if m is not None:
        m.attach('plate')
        m.tube('rubber',-.029*X,.029*X,.151,steps=40)
        m.tube('steel',-.031*X,.031*X,.044)
        m.tube('frame',-.033*X,.033*X,.022)
        return
    c=at(p['spine'],v(.194,0,.391))+reach*v(.397,0,.096)
    p['plate']=frame(c)
    for a in SIDES:
        axis=unit(-reach*X-(1-reach)*Z)
        grasp(p,a,c+.145*a*Y,-a*Y,axis,v(.071,.62*a,-1))


def landmine(m,p,hinge=False,offset=0):
    length=2.048
    anchor=v(2.193 if hinge else 1.849+offset,0,.073)
    if m is not None:
        plank(m,anchor-.042*Z,.32,.289,.063)
        m.oval('steel',anchor,(.069,.069,.069))
        m.attach('landmine')
        m.tube('chrome',O,(length+.073)*Z,.016)
        m.tube('steel',(length-.464)*Z,(length+.075)*Z,.028)
        m.tube('rubber',(length-.353)*Z,(length-.261)*Z,.152,steps=36)
        m.tube('frame',(length-.264)*Z,(length-.259)*Z,.08)
        return
    sh=shoulder(p,1)
    if hinge:
        # Intersect the sleeve arc and the reach of the two hands.
        lo,hi=.18,sh[2]-.231
        for _ in range(20):
            z=(lo+hi)/2
            x=anchor[0]-sqrt(length**2-(z-anchor[2])**2)
            if np.linalg.norm(v(x,.056,z+.078)-sh)>.58:lo=z
            else:hi=z
        height=hi
    else:height=sh[2]-.046
    c=v(anchor[0]-sqrt(length**2-(height-anchor[2])**2),0,height)
    p['landmine']=along(anchor,c,Y)
    for a in SIDES:
        grasp(p,a,c+.032*a*Y,-a*Y,Z if hinge else -Z,-X+.5*a*Y if hinge else v(.15,.61*a,-1))


def wedge(m,angle):
    if m is not None:
        length=.347
        rise=length*sin(rad(angle))
        m.beam('pad',v(-.099,0,rise+.009),v(-.099+length*cos(rad(angle)),0,.009),.591,.018)
        plank(m,v(-.074,0,.5*rise),.575,.051,rise)
        plank(m,v(.058,0,.294*rise),.575,.05,.588*rise)
    return .09*cos(rad(angle))+.018+(.347*cos(rad(angle))-.099)*np.tan(rad(angle))


def strap_squat(m,p):
    if m is not None:
        # Secure both overhead anchors to the same freestanding frame.
        rail(m,x=1.12,height=2.011)
    for a in SIDES:
        name=str(a)
        anchor=v(1.12,.145*a,2.011)
        if m is not None:
            m.attach('root')
            m.oval('frame',anchor,(.04,.04,.039))
            lead(m,'strap'+name,.016)
            m.attach('handle'+name)
            m.tube('rubber',-.078*Y,.078*Y,.019)
        else:
            sh=shoulder(p,a)
            # Handle follows a fixed-length strap. Arm flexion accommodates the rise.
            distance=np.linalg.norm(anchor-sh)
            grip=ik(sh,anchor,X-Z,max(.366,distance-1.114),1.138)
            p['handle'+name]=frame(grip)
            span(p,'strap'+name,anchor,grip)
            grasp(p,a,grip,-Z,-X,-X+.541*a*Y-Z)


@moves(*range(1023,1031))
def loaded_squats(i,m,p,t):
    q=rep(t)
    wedge_angle=11 if i==1023 else 17
    if m is not None:
        if i in (1023,1024):wedge(m,wedge_angle)
        if i==1023:goblet(m,None)
        if i in (1024,1029):plate_grip(m,None)
        if i in (1025,1026):landmine(m,None,i==1026)
        if i==1027:
            plank(m,v(.883,0,.029),.549,.39,.058)
            for a in SIDES:
                base=v(.883,.158*a,0)
                m.attach('root')
                m.beam('steel',base,base+.572*Z,.056,.056)
                lead(m,'strap'+str(a),.016)
                m.attach('wrap'+str(a))
                m.tube('band',-.033*Z,.033*Z,.059)
        if i==1028:
            platform(m,.016,.173,.809,.69)
            m.attach('pelvis')
            m.tube('pad',.02*Z,.105*Z,.153)
            for a in SIDES:lead(m,'belt'+str(a),.014,'steel')
            lead(m,'chain',.013,'chrome')
            m.attach('root')
            m.tube('steel',v(.071,-.038,.167),v(.071,.038,.167),.043)
        if i==1030:strap_squat(m,None)
        return
    if i in (1023,1024):
        close=i==1024
        z=wedge(None,wedge_angle)
        shoe_pair(p,.091 if close else .164,42 if close else 39,108,14 if close else 18,q,base=Z*(z-.09),turn=0)
        for a in SIDES:
            f=p['foot'+str(a)]
            p['foot'+str(a)]=rotate_y(wedge_angle,f[:,3])
        if close:plate_grip(None,p)
        else:goblet(None,p)
    elif i in (1025,1026):
        if i==1025:shoe_pair(p,.192,22,91,19,q)
        else:shoe_pair(p,.164,1,44,69,q)
        landmine(None,p,i==1026)
    elif i==1027:
        shoe_pair(p,.158,0,89,1,q,turn=3)
        for a in SIDES:
            c=on_shin(p,a,'wrap'+str(a),.051)
            span(p,'strap'+str(a),c,v(.883,.158*a,.464))
            balance(p,a,34+54*q)
    elif i==1028:
        shoe_pair(p,.213,31,94,23,q,base=.173*Z)
        point=at(p['pelvis'],v(.093,0,-.154))
        for a in SIDES:
            span(p,'belt'+str(a),at(p['pelvis'],v(.067,.128*a,.031)),point)
            core.folded(p,a)
        span(p,'chain',point,v(.071,0,.169))
    elif i==1029:
        shoe_pair(p,.171,28,96,21,q)
        plate_grip(None,p,q)
    elif i==1030:
        shoe_pair(p,.157,22,84,9,q)
        strap_squat(None,p)


CLOSED.update((1037,1038,1041,1042,1043))


def slider(m):
    m.attach('slide')
    m.tube('rubber',O,.016*Z,.111)
    m.tube('steel',O,.011*Z,.117)


@moves(1031,1032,1033,1034)
def lunge_steps(i,m,p,t):
    if m is not None:
        if i==1034:slider(m)
        return
    s=side(t)
    u=(2*t)%1
    if i==1031:
        legs.lunge(p,33,t)
        for a in SIDES:
            p.pop('weight'+str(a))
            swing_arms(p,a,-a*s*32*rep(u),22+18*rep(u))
        return
    if i==1033:
        u=2*u
        reverse=u>=1
        u%=1
    else:reverse=True
    slider_run=i==1034
    if i==1032:
        step=smooth(u,.022,.257)-smooth(u,.445,.721)
        drop=smooth(u,.082,.344)-smooth(u,.421,.686)
        drive=smooth(u,.532,.771)-smooth(u,.81,.994)
    else:
        step=smooth(u,0,.338)-smooth(u,.663,1)
        drop=smooth(u,.091,.451)-smooth(u,.549,.909)
        drive=0
    if slider_run:step=drop
    travel=.819*step
    swing=0 if slider_run else .125*sin(pi*step)
    if reverse:
        front=frame(v(0,s*.124,.09))
        toe=v(.209-travel,-s*.124,swing+(.016 if slider_run else 0))
        rear=forefoot(toe,61*step)
        if drive>0:
            raised=v(.337,-.15*s,.462)
            rear=rotate_y(61*step+8*drive,rear[:,3]*(1-drive)+raised*drive)
        feet={s:front,-s:rear}
        if slider_run:p['slide']=frame(v(toe[0]-.052,toe[1],0))
    else:
        feet={s:forefoot(v(.209,s*.124,0),61*step),-s:frame(v(travel,-s*.124,.09+swing))}
    hip=v((-.397 if reverse else .408)*drop,.068*s*drive,.926-.386*drop)
    stand_on(p,hip,feet,11*drop)
    for a in SIDES:
        if slider_run:balance(p,a,12+56*drop)
        else:swing_arms(p,a,a*s*((-34 if reverse else 34)*drop+41*drive),22+29*(drop+drive))


@moves(1035,1036,1037)
def side_loading(i,m,p,t):
    if m is not None:
        if i==1035:slider(m)
        elif i==1037:single_db(m)
        return
    u=(2*t)%1
    s=side(t)
    q=rep(u)
    if i==1037:
        lower.lateral_lunge(231,None,p,t)
        suitcase(p,-s,.137*q)
        balance(p,s,31*q,.272+.82*q)
        return
    if i==1035:
        d=.605*q
        slide=v(.049,-s*(.143+d),0)
        front=frame(v(0,s*.143,.09))
        rear=frame(v(0,slide[1],.106))
        p['slide']=frame(slide)
        hip=v(-.187*q,.051*s*q,.913-.369*q)
    else:
        front=yaw(v(0,.546*s,.09),s*31)
        rear=heel(v(-.066,-.546*s,0),-61*q)
        hip=v(-.148*q,s*.327*q,.826-.403*q)
    torso(p,constrained_hips(hip,{s:front,-s:rear}),31*q)
    leg(p,s,front,pole=X+.659*s*Y,twist=25)
    leg(p,-s,rear,pole=X-.259*s*Y)
    for a in SIDES:balance(p,a,28+52*q,.221)


@moves(1038,1039,1040,1041,1042)
def split_stance(i,m,p,t):
    if m is not None:
        if i==1038:goblet(m,None)
        if i==1039:platform(m,.474,.104,.568,.481)
        if i==1040:bench_pad(m,.286,-.692,-.416,.512)
        if i==1041:single_db(m)
        if i==1042:landmine(m,None,offset=.162)
        return
    s=side(t)
    q=rep(2*t%1)
    if i==1040:
        legs.lunge(p,37,t)
        for a in SIDES:
            p.pop('weight'+str(a))
            balance(p,a,22+47*q,.233)
        return
    front=frame(v(.398,.135*s,.194 if i==1039 else .09))
    rear=forefoot(v(-.395,-.135*s,0),38+24*q)
    hip=v(.028+.051*q,0,(.868 if i==1039 else .832)-.319*q)
    stand_on(p,hip,{s:front,-s:rear},10*q)
    if i==1038:goblet(None,p)
    if i==1039:
        for a in SIDES:balance(p,a,17+54*q)
    if i==1041:
        suitcase(p,-s)
        balance(p,s,34*q,.49)
    if i==1042:landmine(None,p,offset=.162)


@moves(1043,1044,1045)
def unilateral_squats(i,m,p,t):
    if m is not None:
        if i==1043:strap_squat(m,None)
        if i==1044:plank(m,v(-.391,0,.031),.457,.257,.062,'pad')
        return
    s=side(t)
    q=rep(2*t%1)
    skater=i==1044
    angle=28 if skater else 38
    h=v((-.164 if skater else -.218)*q,.067*s,.917-(.453 if skater else .51)*q)
    torso(p,h,angle*q)
    leg(p,s,frame(v(0,.134*s,.09)))
    if skater:
        hip=h-.087*s*Y
        theta=rad(6+27.2*q)
        knee=hip+FEMUR*v(-sin(theta),0,-cos(theta))
        ankle=knee-TIBIA*direction(67+48*q)
        leg(p,-s,rotate_y(63+56*q,ankle),knee)
    else:
        freeleg(p,-s,28+67*q,22+72*q,-21-50*q,-7*s)
    if i==1043:strap_squat(None,p)
    else:
        for a in SIDES:balance(p,a,28+53*q,.174)


def catch_leg(p,s,drive,depth=0):
    """Fold the free knee as a single-foot landing settles."""
    freeleg(p,-s,19+43*drive+29*depth,-44+29*drive-31*depth,34-19*drive,-9*s)


@moves(1046,1047)
def snap_down(i,m,p,t):
    if m is not None:return
    single=i==1047
    s=side(t)
    u=2*t%1 if single else t
    rise=smooth(u,.04,.279)
    snap=smooth(u,.282,.527)
    stand=smooth(u,.703,.976)
    q=snap-stand
    heel=18*(rise-smooth(u,.292,.413))
    base=forefoot(.209*X,heel)[:,3]-.09*Z
    shoe_pair(p,.122,24,68,26,q,base,turn=0)
    for a in SIDES:
        name='foot'+str(a)
        p[name]=rotate_y(heel,p[name][:,3])
        angle=39+109*rise-146*snap+37*stand
        swing_arms(p,a,angle,16+12*q)
    if single:
        lift=smooth(u,.241,.444)-smooth(u,.797,.982)
        f=p['foot'+str(-s)]
        free=rotate_y(heel+41*lift,f[:,3]+lift*v(-.252,-.086*s,.194))
        leg(p,-s,free)
        lean=.071*s*lift
        p['foot'+str(s)][1,3]-=lean
        leg(p,s,p['foot'+str(s)])
        shift(p,lean*Y)


def reflect_lead(p):
    reflect=np.diag([1.,-1.,1.])
    for name in ('thigh','shin','foot','arm','forearm','hand'):
        for a in SIDES:
            f=p[name+str(a)]
            f[:,:3]=reflect@f[:,:3]@reflect
            f[:,3]=reflect@f[:,3]
        p[name+'1'],p[name+'-1']=p[name+'-1'],p[name+'1']


@moves(1048,1049)
def drop_landing(i,m,p,t):
    if m is not None:
        legs.box(m,-.317,.236,.312)
        return
    s=side(t)
    u=2*t%1
    # A deliberate cut after a stationary catch. The next pass changes lead foot.
    v0=min(1,u/.738)
    lower.depth_drop(p,v0)
    if s==1:reflect_lead(p)
    h=p['pelvis'][:,3]
    lift=smooth(v0,.369,.728)
    if i==1049:
        ankle=p['foot'+str(-s)][:,3]
        raised=h+v(.056,-.135*s,-.382)
        leg(p,-s,rotate_y(22*lift,ankle*(1-lift)+raised*lift))
    for a in SIDES:swing_arms(p,a,8-39*smooth(v0,.013,.364)+74*smooth(v0,.361,.897),17)


def low_hurdle(m,center,lateral=False):
    length=.456*X if lateral else .408*Y
    for a in SIDES:
        b=center+a*length
        plank(m,b+.011*Z,.196 if lateral else .045,.045 if lateral else .196,.022)
        m.tube('steel',b,b+.131*Z,.014)
    m.tube('accent',center-length+.131*Z,center+length+.131*Z,.018)


def clock_jump(u):
    # Align the common leg and arm phases. The final catch is held briefly.
    times=(0,.193,.411,.701,.869,.949,1.)
    phases=(0,.129,.322,.688,.797,.797,.797)
    return float(np.interp(u,times,phases))


@moves(*range(1050,1056))
def landing_drills(i,m,p,t):
    if m is not None:
        if i==1050:legs.box(m,.481,.967,.271)
        if i==1051:low_hurdle(m,.484*X)
        if i==1055:low_hurdle(m,O,True)
        return
    s=side(t)
    u=2*t%1
    j=clock_jump(u)
    if i==1055:
        lower.one_foot(827,None,p,.5*j+(.5 if s>0 else 0))
        return
    target={1050:v(.677,0,.271),1051:.811*X,1052:O,1053:.896*X,1054:.828*X}[i]
    lower.jumping_pair(828 if i==1050 else 891 if i in (1053,1054) else 810,p,j,O,target)
    if i in (1050,1051):
        drive=smooth(j,.186,.528)-.862*smooth(j,.573,.797)
        depth=smooth(j,.0,.129)-smooth(j,.129,.322)+smooth(j,.592,.797)
        catch_leg(p,s,drive,depth)
    elif i==1052:
        rotate_pose(p,yaw(O,s*90*smooth(j,.322,.688)))
    elif i==1053:
        split=smooth(j,.343,.657)
        feet={}
        for a in SIDES:
            f=p['foot'+str(a)].copy()
            if a==s:f[0,3]+=.34*split
            else:
                toe=f[:,3]+v(.209-.311*split,0,-.09)
                f=forefoot(toe,47*split)
            feet[a]=f
        hip=constrained_hips(p['pelvis'][:,3].copy(),feet)
        shift(p,hip-p['pelvis'][:,3])
        for a in SIDES:leg(p,a,feet[a])
    elif i==1054:
        fold=smooth(j,.317,.631)
        f=p['foot'+str(-s)]
        hip=p['pelvis'][:,3]
        target=hip+v(-.313,-.133*s,-.289)
        leg(p,-s,rotate_y(43*fold,f[:,3]*(1-fold)+target*fold))


@moves(1056)
def crossing_step(i,m,p,t):
    if m is not None:
        m.attach('step')
        plank(m,v(.146,0,.092),.546,.568,.184)
        plank(m,v(.146,0,.178),.553,.573,.018,'rubber')
        return
    s=side(t)
    q=rep(2*t%1)
    led=smooth(q,0,.441)
    close=smooth(q,.523,.97)
    p['step']=frame(-.557*s*Y)
    feet={}
    for a in SIDES:
        move=led if a==s else close
        y=(.142*a)*(1-move)-s*(.427 if a==s else .68)*move
        x=(.224*move+.257*sin(pi*move)) if a==s else -.038*move-.177*sin(pi*move)
        height=.187*smooth(move,0,.389 if a==s else .306)+.181*sin(pi*move)
        feet[a]=frame(v(x,y,.09+height))
    h=v(.116*smooth(q,.114,.89),-.554*s*smooth(q,.148,.911),.904+.187*smooth(q,.409,.874))
    stand_on(p,h,feet,4+12*sin(pi*q))
    spread_arms(p,54)


@moves(1057)
def single_pogo(i,m,p,t):
    if m is not None:return
    s=side(t)
    u=4*t%1
    load=smooth(u,.0,.136)
    push=smooth(u,.135,.356)
    flight=max(0,min(1,(u-.356)/.411))
    spring=4*flight*(1-flight)
    catch=smooth(u,.767,1)
    pitch=9-7*load+25*push-18*catch
    foot=forefoot(v(.209,.093*s,.099*spring),pitch)
    ankle=foot[:,3]
    knee=ankle+TIBIA*direction(7+7*load-11*push+4*catch)
    hip=knee+FEMUR*direction(-8-8*load+14*push-6*catch)-.087*s*Y
    torso(p,hip,3)
    leg(p,s,foot,knee)
    catch_leg(p,s,.11)
    for a in SIDES:swing_arms(p,a,-4+23*(push-catch),51)


@moves(1058)
def lateral_drive(i,m,p,t):
    if m is not None:return
    s=side(t)
    u=2*t%1
    reach=smooth(u,.017,.256)-smooth(u,.461,.751)
    drop=smooth(u,.088,.342)-smooth(u,.421,.717)
    drive=smooth(u,.571,.786)-smooth(u,.818,.989)
    hip=v(-.153*drop,s*(.667*drop-.077*drive),.919-.367*drop)
    feet={-s:frame(v(0,-.137*s,.09))}
    lifted=v(.349*drive,(.136+.689*reach)*s,.09+.128*sin(pi*reach)+.405*drive)
    feet[s]=yaw(lifted,s*(11*reach))
    stand_on(p,hip,feet,22*drop)
    for a in SIDES:swing_arms(p,a,-a*s*40*drive+24*drop,26+34*drive)


@moves(1059)
def squat_extension(i,m,p,t):
    if m is not None:return
    q=smooth(t,.026,.287)-smooth(t,.346,.567)
    lift=smooth(t,.5,.686)-smooth(t,.777,.968)
    base=forefoot(.209*X,27*lift)[:,3]-.09*Z
    shoe_pair(p,.158,31,88,26,q,base,turn=0)
    reach=smooth(t,.316,.662)-smooth(t,.782,.987)
    for a in SIDES:
        foot=p['foot'+str(a)]
        p['foot'+str(a)]=rotate_y(27*lift,foot[:,3])
        swing_arms(p,a,21-51*q+137*reach,13)


@moves(1060)
def floor_transfer(i,m,p,t):
    if m is not None:
        plank(m,v(0,0,.009),.589,.396,.018,"pad")
        return
    s=side(t)
    q=rep(2*t%1)
    step=smooth(q,.01,.341)
    rise=smooth(q,.383,.917)
    join=smooth(q,.637,1)
    feet={}
    for a in SIDES:
        u=step if a==s else join
        initial=forefoot(v(-.394,.087*a,0),66)
        final=v(.391,.138*a,.09)
        ankle=initial[:,3]*(1-u)+final*u+.099*sin(pi*u)*Z
        if a==s:ankle+=s*Y*.177*sin(pi*u)
        feet[a]=rotate_y(66*(1-u),ankle)
    hip=v(.391*rise,-.064*s*sin(pi*step),.484+.441*rise)
    stand_on(p,hip,feet,4+19*sin(pi*rise))
    for a in SIDES:balance(p,a,22+37*sin(pi*rise),.316)

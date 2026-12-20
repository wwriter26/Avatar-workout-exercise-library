"""Additional chest, shoulder, pressing and overhead motions in the shared rig."""
from math import asin, atan2, cos, pi, sin, sqrt
import numpy as np
from geometry import Model, X, Y, Z, O, along, at, compose, frame, rad, rotate_y, unit, v
from motion import GRIP, HIPS, FORE, UPPER, FEMUR, TIBIA, ik, phase, yaw
import body
import core
import press
import pull

SIDES = (-1, 1)
SUPINE = {234,235,236,237,238,239,240,246,249,250,251,252,253,254,255,256,257,
          258,259,260,261,262,263,264,270,275,276,277,278,279,284,287,288,289,
          291,294,295,296,302,318,373}
FLOOR = {234,253,254,256,257,270,278}
DECLINE = {249,250,251,288,295,296}
INCLINE = {259,260,261,262,263,264,289,302,318,373}
FLY = {235,250,255,260,262,263,277}
PULLOVER = {240,258,291,296}
SMITH = {251,287,288,289,373,374,375,376,377,881}
CHAINS = {239,246,257}
BENCH_BAR = {236,237,238,239,249,251,256,257,258,275,279,284,287,288,289,294,295,296,302,373}
BENCH_SINGLE = {254,270,276,277,278}
BENCH_CABLE = {255,259,260}
SCAPULAR = {302,318,373}


def cycle(t, peak=.465, hold=.07):
    return phase(t%1,(.032,peak-.032-hold*.5,hold,1-peak-hold*.5))


def arm(p,s,hand,pole):
    press.arm(p,s,hand,pole)
    return at(hand,GRIP)


def grip(p,s,target,pole,palm=X,direction=Z):
    return arm(p,s,press.grasp(target,palm,direction),pole)


def reach(p,s,upper,fore,palm):
    """A fixed elbow angle is easier to read on flyes and raises than a target IK."""
    a=press.shoulder(p,s)
    elbow=a+UPPER*unit(upper)
    d=unit(fore)
    wrist=elbow+FORE*d
    hand=along(wrist,wrist-d,palm)
    press.arm(p,s,hand,None,elbow)
    return at(hand,GRIP)


def free_arm(p,s):
    b=p['spine']
    y=s*Y
    return reach(p,s,-b[:,2]+.26*y,-b[:,2]+.20*y+.15*b[:,0],-y)


def dumbbell(p,s,g,name=None):
    p[name or 'weight'+str(s)]=p['hand'+str(s)].copy()
    p[name or 'weight'+str(s)][:,3]=g


def resting_bell(p,s,g,name='weight',tilt=1.02):
    # Kettlebell rests against the outside of the wrist in rack and overhead.
    wrist=p['hand'+str(s)]
    d=unit(s*Y+tilt*wrist[:,2])
    p[name]=along(g,g-d,wrist[:,2])


def pair(m):
    for s in SIDES:
        pull.dumbbell(m,'weight'+str(s))


def rail(m,x,h=1.58,base=.03,y=.55):
    m.attach('root')
    for s in SIDES:
        a=v(x,s*y,base)
        m.beam('frame',a-X*.40,a+X*.4,.081,.06)
        m.tube('chrome',a,a+h*Z,.018)
        for z in (0,h):
            m.tube('frame',a+z*Z,a+(z+.056)*Z,.042)
    m.beam('frame',v(x,-y,h+base),v(x,y,h+base),.051,.052)


def cord(m,name,band=False):
    m.attach(name)
    if band:
        m.beam('band',O,Z,.026,.007,hint=X)
    else:
        m.tube('chrome',O,Z,.005,steps=10)


def stretch(p,name,a,b):
    p[name]=along(a,b,Y if abs(unit(b-a)[1])<.93 else X)
    p[name][:,2]*=np.linalg.norm(b-a)


def anchor(m,name,a,band=False):
    m.attach('root')
    base=v(a[0],a[1],.036)
    m.beam('frame',base-.20*X,base+.20*X,.09,.069)
    m.beam('steel',base,a+.106*Z,.055,.063)
    if band:
        m.tube('band',a-.026*Z,a+.026*Z,.047)
    else:
        m.tube('rubber',a-.032*Y,a+.032*Y,.062)
        m.tube('chrome',a-.038*Y,a+.038*Y,.025)
    cord(m,name,band)


def chains(m):
    # Stock chain links laid onto the floor as the attachment descends.
    for s in SIDES:
        m.attach('chain'+str(s))
        for k in range(26):
            a=Z*k*.048
            y=.014*(X if k%2 else Y)
            pts=(a-.011*Z,a+y,a+y+.044*Z,a+.055*Z,a-y+.044*Z,a-y)
            for f,g in zip(pts,pts[1:]+pts[:1]):
                m.tube('steel',f,g,.005,steps=6)
        m.attach('tail'+str(s))
        for k in range(12):
            m.oval('steel',v(-.036*k,.022*cos(k*2),0),(.027,.018,.014),resolution=8)


def chain_pose(p,s,g):
    a=v(g[0],g[1],.017)
    stretch(p,'chain'+str(s),a,g)
    p['chain'+str(s)][:,2]/=1.25
    p['tail'+str(s)]=frame(a,X*max(.15,(1.32-g[2])/.7),Y,Z)


def bench_type(i):
    return 48 if i in DECLINE else 47 if i in INCLINE else 45


def bench_incline(i):
    return 30 if i==262 else 34


def bench_anchor(i,s):
    return v(-.63 if i in INCLINE else -.48,1.02*s,.16)


def chain_eye(s):
    # A D-handle with the link offset to clear the elbow and bench feet.
    return -.132*X+.092*s*Y


def bench_model(m,i):
    if i not in FLOOR:
        if i in (240,291):
            press.box(m,-.422,.423,.32,1.01)
        else:
            press.make_bench(bench_type(i),m,bench_incline(i))
    if i in BENCH_BAR:
        press.grip_bar(m)
        if i in SMITH or i==279:
            x=bench_motion(i,{},0,-1,measure=True)
            # The loose bar must rest on the pins clear of the uprights.
            rail(m,x-.089 if i==279 else x)
            for s in SIDES:
                y=.55*s*Y
                if i==279:
                    m.attach('root')
                    a=v(x,0,.888)+y
                    m.tube('chrome',a-.12*X,a+.12*X,.017)
                else:
                    m.attach('bar')
                    m.tube('frame',y-.079*Z,y+.079*Z,.039)
        if i in (238,284):
            if i==284:
                rail(m,-.405,1.57,y=.968)
            for s in SIDES:
                if i==238:
                    m.attach('root')
                    m.beam('frame',v(-.406,0,.052),v(-.406,s*.84,.052),.063,.064)
                cord(m,'band'+str(s),True)
    elif i in BENCH_CABLE:
        for s in SIDES:
            anchor(m,'cable'+str(s),bench_anchor(i,s))
            m.attach('handle'+str(s))
            m.tube('rubber',-.063*Y,.063*Y,.017)
            for j in SIDES:
                m.tube('steel',.059*j*Y,-.087*X,.01)
    elif i==246:
        for s in SIDES:
            m.attach('handle'+str(s))
            m.tube('rubber',-.099*Y,.099*Y,.017)
            for j in SIDES:
                m.tube('steel',.095*j*Y,chain_eye(s),.009)
    elif i in (254,278):
        core.bell(m,'weight')
    elif i in BENCH_SINGLE|{240,291}:
        pull.dumbbell(m,'weight',.094 if i in PULLOVER else .076)
    else:
        pair(m)
    if i in CHAINS:
        chains(m)


def bench_body(i,p):
    if i in FLOOR:
        press.trunk(p,.13*Z,-90,head=-84)
        press.feet(p,.169,.55)
    elif i in (240,291):
        press.trunk(p,.433*Z,-102,head=-88)
        press.feet(p,.21,.436)
    else:
        press.bench_pose(bench_type(i),p,0,bench_incline(i))
        for key in list(p):
            if key.startswith('weight'):
                del p[key]
        if i==237:
            press.feet(p,.248,.26)


def bench_motion(i,p,q,active,measure=False):
    bench_body(i,p)
    if i==270:
        # Working knee crosses the midline. Foot rests on the opposite shin.
        hip=p['pelvis'][:,3]+active*HIPS*Y
        ankle=v(.405,-active*.174,.391)
        knee=ik(hip,ankle,active*Y+.27*Z,FEMUR,TIBIA)
        press.leg(p,active,knee,ankle,-48)
    if i in (261,279):
        q=1-q
    for s in SIDES:
        y=s*Y
        a=press.shoulder(p,s)
        if i in BENCH_SINGLE and s!=active:
            reach(p,s,X+y*.31,X+Z*.147,-y)
            continue
        if i in SCAPULAR:
            a=a+.054*q*Z
            # Both shoulders elevate without bending the elbows.
            hand=press.grasp(a+.024*X+.131*y+Z*.64)
            shifted=p['spine'].copy()
            p['spine'][:,3]+=.054*q*Z
            g=arm(p,s,hand,y+.3*X)
            p['spine']=shifted
        elif i in PULLOVER:
            theta=rad((69-151*q) if i==258 else (7-(93 if i==296 else 86)*q))
            d=cos(theta)*Z+sin(theta)*X
            if i in (240,291):
                dist=.531 if i==240 else .621
                ctr=a-.191*y+dist*d
                g=grip(p,s,ctr+.048*y,y+.52*X-.3*Z,-y,d)
                p['weight']=frame(ctr-.042*Z,X,Z,-Y)
            else:
                u=d+.218*y
                g=reach(p,s,u,d+.107*y-.038*X,cos(theta)*X-sin(theta)*Z)
        elif i in FLY:
            if i==235:
                theta=rad(8+164*q)
                u=cos(theta)*X+sin(theta)*y+.083*Z
                g=reach(p,s,u,u+.177*Z,Z)
            else:
                theta=rad(2+89*q+(4.8*(1-q) if i==263 else 0))
                u=cos(theta)*Z+sin(theta)*y
                palm=-cos(theta)*y+sin(theta)*Z
                twist=(1-q)*pi*.5 if i==263 else 0.
                g=reach(p,s,u,u+.297*palm,palm*cos(twist)-X*sin(twist))
        elif i in FLOOR:
            down=q if i!=234 or s==active else 0.
            span=.362 if i in BENCH_BAR else .287 if i in (254,278) else .358
            beta=rad(4+102.7*down)
            dir=unit(.88*X+y)
            if i in BENCH_BAR:
                # Start the elbow under its grip. An elbow tucked all the way
                # in at lockout makes the arm hyperextend and flip on descent.
                beta=rad(20.8+85.9*down)
                azimuth=rad(12+29.35*down)
                dir=sin(azimuth)*X+cos(azimuth)*y
            b=a+UPPER*(sin(beta)*dir+cos(beta)*Z)
            top_span=span if i in BENCH_BAR else .119 if i==254 else .189
            h=top_span*(1-down)+down*span
            dx=-.024*(1-down) if i in BENCH_BAR else .0
            lateral=dx*X+(h-b[1]*s)*y
            wrist=b+lateral+sqrt(FORE**2-lateral@lateral)*Z
            palm=-y if i in (234,254,278) else X
            hand=frame(wrist,palm,np.cross(-Z,palm),-Z)
            press.arm(p,s,hand,None,b)
            g=at(hand,GRIP)
        elif i in BENCH_BAR:
            width=.474 if i in (294,295) else .431 if i==236 else .408 if i in (275,288) else .38
            z=.164
            loc=.418
            if i in DECLINE:
                loc,z=.361,.14
            elif i in INCLINE:
                loc,z=.451,.148
            elif i in (236,275):
                loc,z=.484,.166
            elif i in (237,284):
                loc,z=.377,.144
            else:
                z=.151
            bottom=at(p['spine'],loc*Z+z*X)+width*y
            if i==279:
                bottom[2]=.92
            x=bottom[0] if i in SMITH or i==279 else a[0]+.024
            dx=x-a[0]-.024
            top=v(x,s*width,a[2]+.078+sqrt(.576**2-(width-.191)**2-dx*dx))
            g=grip(p,s,top+(bottom-top)*q,(1-q)*(.6*X+y)-Z)
        else:
            neutral=i in (252,261,259,246)
            palm=-y if neutral else X
            top=a+.651*Z+.024*palm-.028*y
            if i==246:
                top+=.053*y
            bottom=a+(.13 if neutral else .079)*X+(.197 if neutral else .255)*y+Z*(.114 if i in INCLINE else .205)
            g=grip(p,s,top+(bottom-top)*q,(1-q)*(.69*X+y)-Z,palm)
        if i in BENCH_BAR:
            p['bar']=frame(g-g[1]*Y)
            if measure:
                return g[0]
            if i in (238,284):
                end=v(-.406,s*.831,1.596 if i==284 else .052)
                stretch(p,'band'+str(s),end,p['bar'][:,3]+.83*y)
        elif i in BENCH_CABLE|{246}:
            dumbbell(p,s,g,'handle'+str(s))
            if i in BENCH_CABLE:
                start=at(p['handle'+str(s)],-.087*X)
                stretch(p,'cable'+str(s),start,bench_anchor(i,s))
        elif i in (254,278):
            resting_bell(p,s,g,tilt=.4)
        elif i not in (240,291):
            dumbbell(p,s,g,'weight' if i in BENCH_SINGLE else None)
        if i in CHAINS:
            chain_pose(p,s,p['bar'][:,3]+.81*y if i!=246 else at(p['handle'+str(s)],chain_eye(s)))


def model(i,active=-1):
    m=Model()
    opened=i in PRONE-PUSH_RAIL-{241,292} or i in (268,293,393,334,335,347,348,365,816,845,846) or i in THROW
    body.build(m,{-active} if i in TURKISH else opened)
    if opened:
        flat_hands(m)
    if i in TURKISH:
        for part in m.parts:
            if part.bone=='hand'+str(-active):
                x=part.verts[:,0]
                x[:]=np.minimum(x+.011*np.clip((-part.verts[:,2]-.067)/.088,0,1),.026)
    m.attach('root')
    if i in SUPINE:
        bench_model(m,i)
    else:
        other_model(m,i)
    return m


def pose(i,t):
    t%=1
    p={'root':frame(O)}
    side=-1 if t<.5 else 1
    if i in SUPINE:
        u=t*2%1 if i in BENCH_SINGLE|{234} else t
        if i in (236,275):
            q=phase(u,(.03,.55,.14,.28))
        else:
            q=cycle(u,.545 if i not in (261,279) else .425)
        bench_motion(i,p,q,side)
    else:
        other_pose(i,p,t,side)
    return p

PRONE={241,247,265,266,267,269,280,281,282,283,286,292,331,394,802,818,848,849}
STEP={802,818}
PUSH_RAIL={265,266,267}
HOP={247,848,849}


def flat_hands(m):
    for part in m.parts:
        if part.bone.startswith('hand'):
            x=part.verts[:,0]
            x[:]=np.minimum(x+.011*np.clip((-part.verts[:,2]-.067)/.088,0,1),.026)


def prone_model(m,i):
    if i in PUSH_RAIL:
        press.stand(m,1.006,.456,.602)
        m.tube('chrome',v(1.006,-.632,.456),v(1.006,.632,.456),.019)
    if i in (281,818):
        press.box(m,.047,.373,.444,.848)
    if i==282:
        c=.302*Z
        m.oval('steel',c,(.303,)*3,resolution=36)
        for z in np.arange(-.23,.24,.065):
            r=sqrt(.303**2-z*z)
            m.tube('frame',c+(z-.002)*Z,c+(z+.002)*Z,r+.002,steps=36)
    if i==241:
        for s in SIDES:
            m.attach('roller'+str(s))
            m.tube('chrome',-.17*X,.17*X,.015)
            for j in SIDES:
                m.tube('rubber',j*.106*X,j*.146*X,.091)
                m.tube('frame',j*.146*X,j*.15*X,.066)
    if i==292:
        press.stand(m,1.206,1.487,.616)
        m.tube('steel',v(1.206,-.645,1.487),v(1.206,.645,1.487),.022)
        for s in SIDES:
            g=v(1.206,s*.285,.245)
            m.tube('rubber',g-.088*X,g+.088*X,.017)
            for j in SIDES:
                m.beam('band',g+.082*j*X,g+1.242*Z,.013,.016)
    if i==331:
        m.beam('frame',v(.19,0,.009),v(.19,0,2.015),.736,.032)
    if i in STEP:
        for s in SIDES:
            a=v(1.175,s*.448,.063)
            m.beam('pad',a,a+.413*X,.196,.126)
    if i==848:
        core.bell(m,'bell')


def inverted(p,q):
    c=v(.006,0,.594-.215*q+.493)
    press.trunk(p,c,180,head=170)
    for s in SIDES:
        a=c+HIPS*s*Y
        axis=unit(Z+.111*X)
        press.leg(p,s,a+FEMUR*axis,a+(FEMUR+TIBIA)*axis,180)
        wrist=v(.004,s*.251,.026)
        arm(p,s,frame(wrist,-Z,Y,X),-X+1.12*s*Y)


def prone_motion(i,p,t,side):
    if i==331:
        inverted(p,cycle(t,.56))
        return
    twice=i in {283,286,247,848}
    u=t*2%1 if twice else t
    q=cycle(u,.523)
    base=.373 if i in (281,818) else .592 if i==282 else 0.
    surface=.456 if i in PUSH_RAIL else .245 if i==292 else 0.
    width={280:.408,269:.442,265:.243,266:.215,267:.376,292:.285,394:.222}.get(i,.268)
    x={282:1.246,281:1.298,292:1.206}.get(i,1.006 if i in PUSH_RAIL else 1.304)
    stance=.298 if i==286 else HIPS
    shift=flight=0.
    if i==283:
        width=.13 if side==-1 else .396
    if i in STEP:
        f=core.ease(u,.108,.307)-core.ease(u,.671,.862)
        width=.448-.217*f
        surface=.126*(1-f)
        flight=.112*sin(pi*f)
        q=core.ease(u,.23,.48)-core.ease(u,.51,.726)
    if i in HOP:
        q=core.ease(u,.039,.351)-core.ease(u,.355,.623)
        air=min(1,max(0,(u-.60)/.285))
        flight=.112*4*air*(1-air)
        transfer=press.smooth(air)
        if i==848:
            width=.24
            shift=side*width*(1-2*transfer)
            flight*=1.72
            p['bell']=frame(v(1.395,0,.256))
    if i==269:
        shift=.211*sin(2*pi*t)
    reach_z=sqrt(.572**2-(width-.191)**2)
    high=surface+.026+reach_z
    low=surface+.206
    if i==241:
        width=.262+.452*q
        high=low=.169+sqrt(.538**2-(width-.191)**2)
    if i in PUSH_RAIL|{292}:
        high+=.034
        low+=.008 if i in PUSH_RAIL else -.013
    if i in STEP or i==283:
        low=.257
    if i==848:
        high=.558+.088*sin(pi*transfer)
        low=.389
    if i==269:
        high=low=.258
    if i==394:
        high=.547
        low=.598
    h=high+(low-high)*q+flight
    ankle=(.218+base)*Z
    length=sqrt((FEMUR+TIBIA)**2-(stance-HIPS)**2-shift**2)
    dz=(h-ankle[2])/(length+.493)
    d=v(sqrt(1-dz**2),0,dz)
    angle=90-asin(dz)*180/pi
    center=ankle+length*d+shift*Y
    press.trunk(p,center,angle,head=angle-17)
    for s in SIDES:
        y=s*Y
        foot=ankle+stance*y
        hip=center+HIPS*y
        knee=foot+(hip-foot)*(TIBIA/(FEMUR+TIBIA))
        press.leg(p,s,knee,foot,90)
        if i==286 and s!=side:
            target=at(p['spine'],.25*Z-.155*X+.035*y)
            grip(p,s,target,-X+y+Z,Z,-y)
        elif i in PUSH_RAIL|{292,241}:
            g=v(x,s*width,.091 if i==241 else surface)
            palm=-y if i in (241,292) else -X if i==266 else X
            grip(p,s,g,-X+(.29 if i==266 else .96)*y,palm,-Z)
            if i==241:
                p['roller'+str(s)]=frame(g)
        else:
            z=surface+flight
            if i==848:
                z+=.273*(1-transfer if s==-side else transfer)
            wrist=v(x,shift+s*width,z+.026)
            hand=frame(wrist,-Z,-Y,-X)
            saved=p['spine'].copy()
            if i==394:
                p['spine'][:,3]+=(.598-h)*Z
            arm(p,s,hand,-X+(.23 if i in STEP or i==283 else .84)*y)
            p['spine']=saved
    if i==247:
        turn=-side*(transfer-.5)*30
        for b in p:
            if b!='root':
                p[b]=compose(yaw(O,turn),p[b])


def other_model(m,i):
    if i in PRONE:
        prone_model(m,i)
    elif i in STATION:
        station_model(m,i)
    elif i in OVER:
        overhead_model(m,i)
    elif i in RAISE:
        raise_model(m,i)
    elif i in SPECIAL:
        special_model(m,i)
    elif i in OLY:
        olympic_model(m,i)
    elif i in BELL_LIFT|TURKISH:
        bell_lift_model(m,i)
    else:
        upper_model(m,i)


def other_pose(i,p,t,side):
    if i in PRONE:
        prone_motion(i,p,t,side)
    elif i in STATION:
        station_motion(i,p,t,side)
    elif i in OVER:
        overhead_motion(i,p,t,side)
    elif i in RAISE:
        raise_motion(i,p,t,side)
    elif i in SPECIAL:
        special_motion(i,p,t,side)
    elif i in OLY:
        olympic_motion(i,p,t)
    elif i in BELL_LIFT:
        bell_lift(i,p,t,side)
    elif i in TURKISH:
        getup(i,p,t,side)
    else:
        upper_pose(i,p,t,side)

CHEST_CABLE={243,244,245,248,274,285,290,301,309,372}
LINKAGE={242,271,272,273,314,344,345,351,361}
ROTATION={308,326,332}
ROPE={310,346}
STATION=CHEST_CABLE|LINKAGE|ROTATION|ROPE|{268,293}


def stand(p,tilt=0,stance=.15,stride=0,height=.907,forward=0,head=None):
    press.trunk(p,v(forward,0,height),tilt,head=tilt*.66 if head is None else head,pelvic=.4*tilt)
    for s in SIDES:
        ankle=v(s*stride,s*stance,.09)
        a=p['pelvis'][:,3]+s*HIPS*Y
        knee=ik(a,ankle,X+s*.24*Y,FEMUR,TIBIA)
        press.leg(p,s,knee,ankle,0)


def seated(p,tilt=-7):
    press.trunk(p,.544*Z,tilt,head=0,pelvic=0)
    press.feet(p,.178,.43)


def cable_position(i,s):
    reverse=i in (301,309)
    x=.974 if reverse else -.629
    h={243:.98,244:1.827,245:1.664,248:1.326,274:.19,285:1.612,290:1.337}.get(i,1.431)
    return v(x,s*(.742 if not reverse else -.701),h)


def handle(m,s,band=False):
    m.attach('handle'+str(s))
    m.tube('rubber',-.069*Y,.069*Y,.016)
    for j in SIDES:
        m.tube('band' if band else 'steel',j*.064*Y,.105*X,.008)


def drawn(p,s,g,origin,name='cord'):
    d=unit(origin-g)
    axis=p['hand'+str(s)][:,1]
    # Rotate the D handle about the grip to keep its eye toward the anchor.
    p['handle'+str(s)]=along(g,g+unit(np.cross(d,axis)),d)
    stretch(p,name+str(s),at(p['handle'+str(s)],.105*X),origin)


def fly_machine(m,i):
    if i==242:
        press.seat(m)
    else:
        press.box(m,0,.435,.48,.314)
        press.pad(m,v(.097,0,.725),v(.116,0,1.119),.21)
        m.beam('frame',v(.23,0,.1),v(.19,0,.862),.063,.056)
    dx=-.27 if i==242 else .912
    m.beam('steel',v(dx,0,.05),v(dx,0,1.595),.067,.077)
    m.beam('frame',v(dx,0,.05),v(0,0,.05),.076,.07)
    m.beam('frame',v(dx,0,1.595),v(-.13,0,1.595),.08,.062)
    back=-.06 if i==242 else 0.
    m.beam('frame',v(back,-.23,1.595),v(back,.23,1.595),.086,.06)
    for s in SIDES:
        m.attach('swing'+str(s))
        length=.316 if i==242 else .627
        top=Z*.562
        tip=length*X
        m.tube('chrome',top-.086*Z,top+.041*Z,.023)
        m.beam('frame',top-.066*Z,top-.066*Z+tip,.045,.051)
        m.tube('steel',tip+.435*Z,tip+.514*Z,.033)
        m.tube('chrome',tip-(.067 if i==361 else 0)*Z,tip+.469*Z,.019)
        if i==242:
            m.beam('pad',tip+.056*s*Y,tip+.056*s*Y+.276*Z,.048,.106)
            m.tube('rubber',tip+.282*Z,tip+.396*Z,.023)
        else:
            m.tube('rubber',tip-.069*Z,tip+.071*Z,.022)


def machine_hinge(i):
    if i in (344,351):
        return v(-.783,0,1.424)
    if i==345:
        return v(.656,0,.813)
    return v({271:.421,272:.365,273:.485}[i],0,{271:.19,272:.113,273:.278}[i])


def machine_handle(i,s):
    if i in (344,351):
        return v(.844,s*(.399 if i==344 else .334),0)
    if i==345:
        return v(-.649,.320*s,0)
    return v(0,.295*s,.837)


def lever_machine(m,i):
    standing=i==345
    if not standing:
        press.seat(m)
    hinge=machine_hinge(i)
    m.attach('root')
    for s in SIDES:
        side=s*Y
        pivot=hinge+.506*side
        foot=pivot-(hinge[2]-.038)*Z
        m.beam('frame',foot-X*.41,foot+X*.469,.082,.074)
        m.beam('steel',foot,pivot,.058,.069)
        m.tube('chrome',pivot-.063*side,pivot+.067*side,.032)
        m.attach('lever')
        a=.493*side
        g=machine_handle(i,s)
        b=g+(.493-abs(g[1]))*side
        m.beam('frame',a,b,.056,.067)
        m.tube('steel',b,g-.067*side,.018)
        if standing:
            m.tube('rubber',g-.107*X,g+.107*X,.021)
        else:
            m.tube('rubber',g-.065*side,g+.065*side,.022)
        center=a+.43*(b-a)
        if i in (271,272,273):
            # The horn must rise even when the handle passes vertical.
            mount=center
            center=mount-.181*X
            m.beam('frame',mount,center,.052,.056)
        m.tube('chrome',center,center+.216*side,.019)
        m.tube('rubber',center+.04*side,center+.115*side,.179,steps=32)
        m.tube('frame',center+.115*side,center+.121*side,.127,steps=32)
        m.attach('root')
    # Route the transverse brace ahead of the seated athlete's shoes.
    c=v(hinge[0]+(.397 if i in (271,272,273) else 0.),0,.04)
    m.beam('frame',c-.528*Y,c+.528*Y,.072,.074)
    if not standing:
        m.beam('frame',c,v(0,0,.04),.071,.069)


def plate(m,name,radius=.163,double=False):
    m.attach(name)
    m.tube('rubber',-.023*X,.023*X,radius,steps=32)
    if double:
        m.tube('steel',-.004*X,.004*X,radius+.002,steps=32)
    for j in SIDES:
        m.tube('frame',.023*j*X,.026*j*X,.74*radius,steps=28)
        m.tube('chrome',.026*j*X,.029*j*X,.031)


def station_model(m,i):
    if i in CHEST_CABLE:
        if i==243:
            press.seat(m)
        if i==372:
            m.attach('sled')
            for s in SIDES:
                m.beam('steel',v(-.19,s*.135,.041),v(.32,s*.135,.041),.069,.063)
            m.tube('steel',Z*.021,Z*.356,.023)
            m.tube('rubber',Z*.068,Z*.213,.191)
        for s in SIDES:
            if i==285 and s==1:
                continue
            name='cord'+str(s)
            if i in (285,372):
                cord(m,name,i==372)
                if i==285:
                    m.attach('post')
                    m.beam('steel',Z*.04,Z*1.73,.065,.066)
                    m.beam('frame',-.18*X+.04*Z,.18*X+.04*Z,.076,.078)
                    m.tube('frame',1.612*Z-.032*Y,1.612*Z+.032*Y,.052)
            else:
                anchor(m,name,cable_position(i,s),i in (248,301))
            handle(m,s,i in (248,301,372))
    elif i==293:
        plate(m,'plate',.106,True)
    elif i in (242,361):
        fly_machine(m,i)
    elif i==314:
        m.beam('frame',v(-.273,-.374,.036),v(-.273,.374,.036),.086,.071)
        for s in SIDES:
            a=v(-.273,s*.278,.05)
            m.beam('frame',a-.21*X,a+.417*X,.073,.07)
            m.tube('chrome',a,a+Z*1.84,.023)
            m.attach('pads')
            b=.182*s*Y
            m.beam('pad',b-.121*X,b+.115*X,.115,.078)
            m.beam('frame',b+.04*Z,a-.05*Z+.039*Z,.053,.051)
            m.tube('rubber',b+.09*X,b+.243*X,.019)
            m.tube('steel',a-.15*Z,a+.128*Z,.04)
            m.attach('root')
    elif i in LINKAGE:
        lever_machine(m,i)
    elif i in ROTATION:
        m.attach('post')
        m.beam('steel',Z*.04,Z*1.29,.059,.059)
        m.beam('frame',-.21*X+.041*Z,.21*X+.041*Z,.071,.074)
        m.tube('band' if i==332 else 'rubber',1.09*Z,1.154*Z,.049)
        cord(m,'cord-1',i==332)
        handle(m,-1,i==332)
    elif i in ROPE:
        if i==346:
            press.box(m,.05,.407,.73,.323)
        for s in SIDES:
            cord(m,'rope'+str(s),True)
            m.attach('knob'+str(s))
            m.oval('rubber',O,(.036,)*3)
        anchor(m,'line',v(1.247,0,1.409 if i==310 else .347))


def sled_fly(p,s,q):
    alpha=rad(92-90*q)
    beta=-.33*(1-q)
    u=cos(beta)*(sin(alpha)*X+cos(alpha)*s*Y)+sin(beta)*Z
    palm=cos(alpha)*X-sin(alpha)*s*Y
    g=reach(p,s,u,u+.215*palm,palm)
    # Maintain the pull distance from the hand to the tow eye.
    return g,g[0]+sqrt(1.65**2-g[1]**2-(g[2]-.164)**2)


def sled_reset(p,px):
    # Walk backwards as the arms close. The sled rests on the ground
    # during this phase, since the straps can only pull it toward us.
    _,begin=sled_fly(p.copy(),1,0)
    _,end=sled_fly(p.copy(),1,1)
    stride=(begin-end)/3
    distance=max(0.,min(begin-end,px-end))
    r=distance/stride
    for s in SIDES:
        a,b,c,d=(0,.5,1.5,2.5) if s==-1 else (.5,1.5,2.5,3)
        first=core.ease(r,a,b)
        last=core.ease(r,c,d)
        foot=stride*(first+2*last if s==-1 else 2*first+last)
        ankle=v(distance-foot,s*.173,.09+.077*(sin(pi*first)+sin(pi*last)))
        hip=p['pelvis'][:,3]+s*HIPS*Y
        knee=ik(hip,ankle,X+s*.24*Y,FEMUR,TIBIA)
        press.leg(p,s,knee,ankle,0)
    for bone in p.values():
        bone[:,3]-=distance*X


def station_motion(i,p,t,side):
    q=cycle(2*t%1 if i in ROTATION|{285} else t)
    if i in CHEST_CABLE:
        back=i in {301,309,372}
        pressing=i in (243,290)
        if i==243:
            seated(p)
        else:
            stagger=.152 if i in (244,248,274,285,290) else 0
            stand(p,4 if back else 11,.173,stagger,.884 if stagger or i==372 else .913)
        for s in SIDES:
            a=press.shoulder(p,s)
            y=s*Y
            if i==285 and s!=side:
                free_arm(p,s)
                continue
            if i==372:
                g,px=sled_fly(p,s,q)
                p['sled']=frame(px*X)
                drawn(p,s,g,v(px,0,.164))
                continue
            if pressing:
                g=a+(.204+.414*q)*X+(.185-.273*q)*y-.06*Z
                # Handles press forward and converge.
                grip(p,s,g,-X*.4+y-.65*Z,-Z,X)
            else:
                alpha=rad(4+(92 if i in (245,285) else 89)*q)
                lift={244:-.51,245:-1.04,248:-.12,274:.326,285:-.15}.get(i,.0)
                start={274:-1.08,244:.225,285:.15}.get(i,.0)
                beta=start+(lift-start)*q
                if back:
                    alpha=rad((94 if i==301 else 92)*(1-q)+(5 if i==301 else 2)*q)
                if i==285:
                    alpha+=rad(13*q)
                u=cos(beta)*(sin(alpha)*X+cos(alpha)*y)+sin(beta)*Z
                palm=cos(alpha)*X-sin(alpha)*y
                g=reach(p,s,u,u+.215*palm,palm)
            origin=cable_position(i,s)
            if i==285:
                p['post']=frame(origin-origin[2]*Z)
                drawn(p,s,g,origin)
                if s==1:
                    for k in ('cord','handle'):
                        p[k+'-1']=p.pop(k+'1')
            else:
                drawn(p,s,g,origin)
        if i==372 and t>=.5:
            sled_reset(p,px)
    elif i in (268,293):
        stand(p)
        plate_center=v(.239+(.376 if i==293 else .014)*q,0,1.346)
        # The plate's circular faces and the palms face each other.
        for s in SIDES:
            y=s*Y
            wrist=plate_center-.072*X+y*(.053 if i==293 else .025)
            hand=frame(wrist,-y,s*Z,-X)
            arm(p,s,hand,y-.15*Z)
        if i==293:
            p['plate']=frame(plate_center,Y,-X,Z)
    elif i in (242,361):
        reverse=i==361
        seated(p,0 if reverse else -7)
        for s in SIDES:
            a=press.shoulder(p,s)
            angle=(8+80*q if reverse else 76-91*q)
            p['swing'+str(s)]=yaw(a,s*angle)
            u=p['swing'+str(s)][:,0]
            if reverse:
                g=a+.627*u
                grip(p,s,g,s*Y-Z*.32,-s*p["swing"+str(s)][:,1],u)
            else:
                g=reach(p,s,u,Z,u)
    elif i==314:
        stand(p)
        h=1.514+.047*q
        p['pads']=frame(h*Z)
        saved=p['spine'].copy()
        p['spine'][:,3]+=.047*q*Z
        for s in SIDES:
            grip(p,s,v(.195,s*.182,h),-Z+s*Y,-s*Y,Z)
        p['spine']=saved
    elif i in LINKAGE:
        if i==345:
            stand(p)
            angle=-3.9+4.7*q
        else:
            seated(p)
            angle=23-(36.4 if i==344 else 37.5)*q if i in (344,351) else {271:-15,272:-12,273:-18}[i]+(22.4 if i==273 else 26)*q
        p['lever']=rotate_y(angle,machine_hinge(i))
        for s in SIDES:
            g=at(p['lever'],machine_handle(i,s))
            if i==345:
                saved=p['spine'].copy()
                p['spine'][:,3]+=.052*q*Z
                grip(p,s,g,-X,-s*Y,-Z)
                p['spine']=saved
            elif i in (344,351):
                grip(p,s,g,X*.48+s*Y-Z,X,Z)
            else:
                grip(p,s,g,-X*.26+s*Y-Z*.61,-Z,X)
    elif i in ROTATION:
        stand(p,height=.936)
        free_arm(p,-side)
        y=side*Y
        theta=rad((-31+88*q) if i==326 else 57-91*q)
        d=cos(theta)*X+sin(theta)*y
        g=reach(p,side,-Z+.155*y,d,sin(theta)*X-cos(theta)*y)
        origin=v(.25,side*(-.821 if i==326 else .852),1.124)
        p['post']=frame(origin-1.124*Z)
        drawn(p,side,g,origin)
        if side==1:
            for k in ('cord','handle'):
                p[k+'-1']=p.pop(k+'1')
    elif i in ROPE:
        if i==346:
            press.trunk(p,.516*Z,7-9*q)
            press.feet(p,.152,.709)
        else:
            stand(p)
        hub=v(1.247,0,1.409 if i==310 else .347)
        for s in SIDES:
            a=press.shoulder(p,s)
            g=a+X*(.568-.426*q)+s*Y*(-.114+.276*q)+Z*((-.283 if i==346 else -.064)*(1-q)+.014*q)
            grip(p,s,g,s*Y-X*.4,-s*Y,X)
            c=g-g[1]*Y
            join=c+unit(hub-c)*sqrt(.407**2-g[1]**2)
            stretch(p,'rope'+str(s),join,g)
            p['knob'+str(s)]=frame(g+.04*unit(g-join))
        stretch(p,'line',join,hub)

OVER_BARS={307,336,358,359,362,376,380,381,815,852,883,886,889}
OVER_KB={299,337,339,340,353,354,355,390,798,799,840,842,902}
OVER_LINE={297,312,364,368}
OVER_DB={317,321,367,379,382,387,388}
OVER=OVER_BARS|OVER_KB|OVER_LINE|OVER_DB
OVER_ONE={321,337,339,353,354,355,387,840,842}
ALTERNATE={297,299,340,367,379}
LEGS_DRIVE={336,355,358,359,798,799,815,840,842,852,883,886,889,902}
JERK=LEGS_DRIVE-{355,358,359,799}
RECEIVE_DEEP={815,883,889}
SPLIT={336,842,843,885,886,888}
BACK_RACK={359,380,815,883}
BRADFORD={307,381}


def wave(t,a,b,c,d):
    return core.ease(t,a,b)-core.ease(t,c,d)


def power_stance(p,depth,lean=0,spread=.163,splits=(0.,0.),retreat=0.,tip=0.,split_start=(0.,0.)):
    # Front-foot recovery and back-foot recovery have separate clocks.
    front,rear=splits
    center=v(-retreat,0,min(.934,.09+sqrt(.851**2-(spread-HIPS)**2))-depth)
    press.trunk(p,center,lean,head=lean*.44,pelvic=.36*lean)
    for s in SIDES:
        heel=28*rear if s==1 else 0.
        heel+=tip
        rise=.09*cos(rad(heel))+(.209 if rear else .217)*sin(rad(heel))
        if front or rear:
            start=split_start[0 if s==-1 else 1]
            transfer=((front if s==-1 else rear)-start)/(1-start)
            rise+=.067*sin(pi*transfer)
        ankle=v(-.404*rear if s==1 else .368*front,s*spread,rise)
        hip=center+s*HIPS*Y
        knee=ik(hip,ankle,X+.21*s*Y,FEMUR,TIBIA)
        press.leg(p,s,knee,ankle,heel)


def line_pos(i,s):
    return v(-.039,s*.154,.022) if i==368 else v(-.074,s*.624,.118)


def smith(m,x):
    rail(m,x,2.272)
    m.attach('bar')
    for s in SIDES:
        y=.55*s*Y
        m.tube('frame',y-.069*Z,y+.069*Z,.037)


def overhead_model(m,i):
    if i in (307,362,364,376):
        press.seat(m)
    if i in OVER_BARS:
        press.grip_bar(m)
        if i==376:
            smith(m,.112)
    elif i in OVER_LINE:
        for s in SIDES:
            if i==368:
                cord(m,'cord'+str(s),True)
            else:
                anchor(m,'cord'+str(s),line_pos(i,s))
            handle(m,s,i==368)
    elif i in OVER_KB:
        if i in OVER_ONE:
            core.bell(m,'weight')
        else:
            for s in SIDES:
                core.bell(m,'weight'+str(s))
    elif i in OVER_ONE:
        pull.dumbbell(m,'weight')
    else:
        pair(m)


def bar_overhead(p,s,i,q):
    y=s*Y
    a=press.shoulder(p,s)
    width=.508 if i in (815,883) else .397 if i in BACK_RACK|BRADFORD else .331
    x0=-.146 if i in BACK_RACK else .164
    x=x0*(1-core.ease(q,.43,.95))+.024*core.ease(q,.43,.95)
    h=.105*(1-q)+q*(.078+sqrt(.576**2-(width-.191)**2))
    if i in BRADFORD:
        x=.184*cos(pi*q)
        h=.102+.348*sin(pi*q)
    if i==376:
        x=.112-a[0]
        h=.134+.467*q
    if i==380:
        h+=.057*(1-q)
    g=a+v(x,s*(width-.191),h)
    grip(p,s,g,X*(.27 if i in BACK_RACK else .75)+y-Z,X,Z)
    p['bar']=frame(g-width*y)


def db_overhead(p,s,i,q,arnold_spread=-.061):
    y=s*Y
    a=press.shoulder(p,s)
    kb=i in OVER_KB
    neutral=i in (387,388)
    palm=-y if neutral else X
    x=.088
    spread=.231
    high_y=.012
    if kb:
        x=.161
        spread=.029
        palm=unit(cos(pi*.41*(1-q))*X-sin(pi*.41*(1-q))*y)
    if i in (353,354):
        x=.105
        spread=.196
        high_y=.255 if i==353 else .191
    if i==337:
        angle=pi*core.ease(q,0,.87)
        palm=-cos(angle)*X-sin(angle)*y
        x=.283
        spread=arnold_spread
    if neutral:
        x=.169
        spread=.139
    top=a+.024*palm+high_y*y+Z*(.078+sqrt(.574**2-high_y**2))
    bottom=a+x*X+spread*y+.09*Z
    g=bottom+(top-bottom)*q+y*(.203 if i==337 else .071)*sin(pi*q)
    pole=X*(.99 if kb else .424)+y*(.883 if not kb else .378+.345*q)-Z
    grip(p,s,g,pole,palm,Z)
    return g


def cuban(p,s,q):
    upper=core.ease(q,.57,.995)
    rot=pi*core.ease(q,0,.57)
    y=s*Y
    u=(1-upper)*y+upper*(Z+.047*y)
    fore=sin(rot)*X-cos(rot)*Z
    # Keep a soft bend at the top to define the elbow axis.
    d=fore-.078*upper*y
    g=reach(p,s,u,d,-cos(rot)*X-sin(rot)*Z)
    dumbbell(p,s,g)


def overhead_motion(i,p,t,side):
    paired=i in OVER_ONE|ALTERNATE
    u=t*2%1 if paired else t
    q=cycle(u,.435)
    if i in (307,362,364,376):
        seated(p)
    elif i==339:
        press.trunk(p,.106*Z,0)
        for s in SIDES:
            hip=.106*Z+s*HIPS*Y
            d=unit(X+.49*s*Y-.04*Z)
            press.leg(p,s,hip+FEMUR*d,hip+(FEMUR+TIBIA)*d,-90)
    elif i in LEGS_DRIVE:
        dip=wave(u,.04,.195,.195,.335)
        catch=wave(u,.309,.452,.525,.723) if i in JERK else 0.
        front=wave(u,.30,.458,.51,.617) if i in SPLIT else 0.
        rear=wave(u,.30,.458,.619,.728) if i in SPLIT else 0.
        low=.452 if i in RECEIVE_DEEP else .175 if i in SPLIT else .105
        deep=catch if i in RECEIVE_DEEP else 0.
        stance=.217 if i==815 else .248 if i in RECEIVE_DEEP else .194 if i==902 else .149
        if i==336:
            front=.36+.64*front
            rear=.41+.59*rear
        depth=(.142 if i==815 else .104)*dip+low*catch+.075*max(rear,front)
        power_stance(p,depth,17*deep,stance,(front,rear),.178*deep,.0,
                     (.36,.41) if i==336 else (0.,0.))
        q=wave(u,.217,.414,.76,.968)
    else:
        stand(p,height=.936)
    if i==353:
        # Follow the bell to the side and upward while keeping the trunk tall.
        p['neck']=compose(p['neck'],yaw(O,side*(16+6*q)))
        p['head']=compose(p['neck'],compose(yaw(.115*Z+.012*X,side*(32+7*q)),
                                          rotate_y(5-22*q)))
    if i in (340,367):
        move=.5-.5*cos(2*pi*t)
        if i==367:
            theta=rad(9*(1-2*move))
            tilt=frame(O,X,cos(theta)*Y+sin(theta)*Z,-sin(theta)*Y+cos(theta)*Z)
            for bone in ('spine','neck','head'):
                p[bone]=compose(tilt,p[bone])
                p[bone][:,3]+=p['pelvis'][:,3]-at(tilt,p['pelvis'][:,3])
    for s in SIDES:
        if i in OVER_ONE and s!=side:
            if i==339:
                # Rest the unweighted hand on the thigh in the floor seat.
                grip(p,s,v(.28,.223*s,.218),-X+s*Y,-Z,X)
            else:
                free_arm(p,s)
            continue
        f=q if i not in ALTERNATE or side==s else 0.
        if i in (340,367):
            f=move if s==-1 else 1-move
        if i in OVER_BARS:
            bar_overhead(p,s,i,1-q if i==362 else f)
        elif i==317:
            cuban(p,s,q)
        else:
            g=db_overhead(p,s,i,f)
            if i in OVER_KB:
                resting_bell(p,s,g,'weight' if i in OVER_ONE else 'weight'+str(s))
            elif i in OVER_LINE:
                drawn(p,s,g,line_pos(i,s))
            else:
                dumbbell(p,s,g,'weight' if i in OVER_ONE else None)

SHRUG={304,313,316,374,378}
UPRIGHT={322,323,375,377,384,391,392}
FRONT={315,327,328,329,330,370,383,385}
SIDE_RAISE={298,324,333,343,356,357,366,369,386,795}
SUPPORTED_RAISE={300,319,320,349,350,360,389,393}
REAR={303,305,306,311,363}|SUPPORTED_RAISE
SIDE_LIE={325,352}
RAISE=SHRUG|UPRIGHT|FRONT|SIDE_RAISE|REAR|SIDE_LIE
RAISE_BAR={300,303,304,313,316,374,375,377,378,385,389,391}
RAISE_LINE={306,311,327,343,386,392}
RAISE_ONE={306,319,322,325,327,349,352,356,375,386}


def prone_tilt(i):
    return {300:53,319:75,320:75,349:90,350:90,360:61,389:58,393:90}.get(i,77)


def row_origin(i):
    tilt=prone_tilt(i)
    if i==393:
        return .1354*Z
    if tilt==90:
        return .791*Z
    return v(-.131,0,.786)


def head_rest(m):
    press.box(m,.659,.885,.298,.349)


def side_origin(i):
    return v(0,0,.732 if i==352 else .638)


FRONT_RAISE_INCLINE = -34


def raise_model(m,i):
    if i==328:
        r=rotate_y(FRONT_RAISE_INCLINE)
        start=.544*Z-.119*r[:,0]
        rear=start-.09*r[:,0]+.386*r[:,2]
        press.base(m,rear[0],.259,rear[2]+.068,.426)
        press.pad(m,v(.316,0,.436),v(-.106,0,.436),.308)
        press.pad(m,start,start+.706*r[:,2],.283)
    if i in (311,363,366):
        press.box(m,-.052,.432,.459,.336)
    if i==305:
        head_rest(m)
    if i in SIDE_LIE:
        n=unit(v(.88,0,.475 if i==352 else 0))
        h=side_origin(i)-.176*v(-n[2],0,n[0])
        a,b=h+.363*n,h-.582*n
        press.pad(m,a,b,.461)
        press.base(m,b[0]+.053,a[0]-.052,b[2]+.017,a[2]-.024)
    if i in SUPPORTED_RAISE-{393}:
        tilt=rotate_y(prone_tilt(i))
        c=row_origin(i)+.128*tilt[:,0]
        a,b=c+.507*tilt[:,2],c-.174*tilt[:,2]
        press.pad(m,a,b,.312)
        # Leave room for the bar to hang in front of the support post.
        mount=a-.163*tilt[:,2] if i==389 else a
        press.base(m,b[0]+.062,mount[0]-.068,b[2]+.021,mount[2]-.039)
    if i in RAISE_BAR:
        press.grip_bar(m,width=.826 if i not in (313,391) else .436,loaded=i not in (313,391))
        if i in (313,391):
            anchor(m,'cable',v(.466,0,.105))
        if i in SMITH:
            smith(m,-.204 if i==374 else .191)
    elif i in RAISE_LINE:
        if i in (343,392):
            for s in SIDES:
                cord(m,'cord'+str(s),True)
                handle(m,s,True)
        else:
            for s in SIDES if i==311 else [-1]:
                m.attach('post'+str(s))
                m.beam('frame',-.17*X+.037*Z,.17*X+.037*Z,.074,.074)
                m.tube('steel',.046*Z,Z*(1.269 if i==386 else .296),.029)
                m.tube('rubber',Z*.14-.024*Y,Z*.14+.024*Y,.062)
                cord(m,'cord'+str(s))
                handle(m,s)
    elif i in (315,329):
        plate(m,'plate',.206)
    elif i in RAISE_ONE|{370}:
        pull.dumbbell(m,'weight',.096 if i==370 else .063)
        if i==356:
            m.attach('post')
            m.tube('steel',.036*Z,1.53*Z,.027)
            m.beam('frame',-.206*X+.04*Z,.206*X+.04*Z,.091,.072)
    elif i!=393:
        pair(m)


def lying_side(i,p,q,s):
    y=s*Y
    c=side_origin(i)
    n=unit(v(.88,0,.475 if i==352 else 0))
    front=s*Y
    up=unit(np.cross(n,front))
    spine=frame(c,front,up,n)
    p['pelvis']=spine.copy()
    p['spine']=spine
    p['neck']=compose(spine,frame(.516*Z))
    p['head']=compose(p['neck'],frame(.115*Z+.012*X))
    for j in SIDES:
        hip=at(spine,j*HIPS*Y)
        knee=hip-FEMUR*n
        ankle=knee-TIBIA*n
        for bone,a,b in [('thigh',hip,knee),('shin',knee,ankle)]:
            p[bone+str(j)]=along(a,a+(a-b),front)
        p['foot'+str(j)]=frame(ankle,front,up,n)
    armrest=at(spine,v(.31,-s*.026,.688))
    grip(p,-s,armrest,front+n,front,n)
    if i==325:
        beta=rad(-24+94*q)
        u=-n+.113*s*up
        d=front*cos(beta)+sin(beta)*s*up
        g=reach(p,s,u,d,-n)
    else:
        alpha=rad(-18+108*q)
        u=cos(alpha)*front+sin(alpha)*Z
        g=reach(p,s,u-.113*n,u+.04*n,-n)
    dumbbell(p,s,g,'weight')


def raised_body(i,p,q):
    if i in SUPPORTED_RAISE:
        c=row_origin(i)
        tilt=prone_tilt(i)
        press.trunk(p,c,tilt,head=tilt-5)
        if tilt==90:
            for s in SIDES:
                a=c+s*HIPS*Y
                press.leg(p,s,a-FEMUR*X,a-(FEMUR+TIBIA)*X,14 if i==393 else 69)
        else:
            press.feet(p,.201,-.534)
            # Point the knees down toward the floor, away from the pad.
            for s in SIDES:
                a=c+s*HIPS*Y
                ankle=v(-.534,s*.201,.09)
                knee=ik(a,ankle,X-Z,FEMUR,TIBIA)
                press.leg(p,s,knee,ankle,0)
    elif i in (311,363,366):
        seated(p,0 if i==366 else 63)
    elif i==328:
        press.trunk(p,.544*Z,FRONT_RAISE_INCLINE,head=-20,pelvic=-9)
        press.feet(p,.16,.441)
    elif i in (305,306,303):
        stand(p,71 if i==305 else 68,stance=.216,height=.81,forward=-.123,head=85 if i==305 else 58)
    elif i==333:
        power_stance(p,.423*q,28*q,.203,retreat=.186*q)
    elif i in (316,378):
        power_stance(p,.074*(1-q),15*(1-q),retreat=.044*(1-q),tip=12*q)
    else:
        stand(p,height=.93)


def ytw(p,s,t):
    y=s*Y
    section=int(3*t)
    vtime=3*t-section
    q=wave(vtime,.09,.324,.46,.694)
    # Finish each raised letter before sliding into the next setup.
    theta=rad((42,88,127)[section])
    target=rad((88,127,42)[section])
    r=core.ease(vtime,.694,1)
    theta+=(target-theta)*r
    height=-.122+.24*q
    upper=cos(theta)*X+sin(theta)*y+Z*height
    bend=(1-r if section==2 else r if section==1 else 0.)
    phi=theta-rad(6)-(theta-rad(30))*bend
    lower=cos(phi)*X+sin(phi)*y+Z*(height+.15*bend*q)
    reach(p,s,upper,lower,-y+.55*X)


def row_raise(i,p,s,q):
    y=s*Y
    a=press.shoulder(p,s)
    if i in UPRIGHT:
        h=(.831+.505*q if i==323 else .812+.524*q)
        width={322:.261,323:.335,375:.143,377:.228,384:.217,391:.235,392:.236}[i]
        x=.191 if i in SMITH else .204-.014*q
        if i==384:
            x+=.016
        beta=rad(7+34*q)
        g=v(x,s*width,h)
        grip(p,s,g,y+.121*Z,-cos(beta)*X-sin(beta)*Z,sin(beta)*X-cos(beta)*Z)
        return g
    if i in SHRUG:
        backward=i in (304,374)
        saved=p['spine'].copy()
        p['spine'][:,3]+=.052*q*Z
        if backward:
            g=grip(p,s,v(-.204,s*.287,.835+.052*q),-X+y,X,-Z)
        else:
            width=.893 if i==378 else .215
            g=reach(p,s,-Z+.295*X+width*y,-Z+.328*X+.64*width*y,-X)
        p['spine']=saved
        return g
    if i==303:
        g=a+(.008-.063*q)*X+(.226+.008*q)*y+(-.596+.410*q)*Z
        return grip(p,s,g,y-X*.293,-X,-Z)
    if i==300:
        along_body=p['spine'][:,2]
        target=a+(.23+.351*q)*along_body+.172*y-.235*Z
        return grip(p,s,target,y-.548*Z,-Z,X)
    if i in (315,329):
        turn=rad(63*sin(2*pi*q)) if i==315 else 0.
        theta=rad(92 if i==315 else 19+79*q)
        d=sin(theta)*X-cos(theta)*Z
        normal=cos(theta)*X+sin(theta)*Z
        radial=cos(turn)*Y+sin(turn)*normal
        p['plate']=frame(a-.191*y+d*(.539 if i==315 else .638),d,radial,np.cross(d,radial))
        return grip(p,s,at(p['plate'],.185*y),-Z+.269*y,-s*radial,d)
    if i in FRONT|{389}:
        start=4 if i in (328,389) else 19
        end={383:168,385:168,327:112,328:91}.get(i,96)
        beta=rad(start+(end-start)*q)
        d=sin(beta)*X-cos(beta)*Z
        if i==370:
            g=a-.14*y+.627*d
            p['weight']=frame(g-.051*y-.038*Z,X,Z,-Y)
            return grip(p,s,g,-Z+y,-y,d)
        spread=-.052 if i==385 else .031+.15*(1-q) if i==328 else .031
        return reach(p,s,d+spread*y-.061*X,d+.038*Z,-cos(beta)*X-sin(beta)*Z)
    theta=rad(8+82*q)
    side=y
    if i in (324,386):
        side=unit(y+.569*X)
    if i==333:
        u=cos(1.63*q)*y+sin(1.63*q)*X
        return reach(p,s,u,u+.108*Z,-Z)
    if i==795:
        return reach(p,s,y-.069*Z+.024*q*Z,y+.05*X,Z)
    if i in (306,386):
        theta=rad(-19+109*q)
    if i in (363,311):
        theta=rad(5+85*q)
    if i==324:
        theta=rad(9+81*q)
    u=sin(theta)*side-cos(theta)*Z
    if i in (306,386):
        u+=X*.328*(1-q)
    palm=-cos(theta)*side-sin(theta)*Z
    if i in REAR:
        palm=-cos(theta)*side+sin(theta)*X
    if i==324:
        palm=unit(-y+.569*X)
    if i==360:
        palm=unit(palm+q*Z)
    return reach(p,s,u,u+.173*X+.045*Z,palm)


def raise_motion(i,p,t,side):
    u=t*2%1 if i in RAISE_ONE|{298,369} else t
    q=cycle(u,hold=.189 if i in SHRUG else .075)
    if i in SIDE_LIE:
        lying_side(i,p,q,side)
        return
    raised_body(i,p,q)
    if i==356:
        # Lean away from the support under the stable top hand.
        a=rad(-side*9)
        tilt=frame(O,X,cos(a)*Y+sin(a)*Z,-sin(a)*Y+cos(a)*Z)
        for key in ('spine','neck','head'):
            p[key]=compose(tilt,p[key])
            p[key][:,3]+=p['pelvis'][:,3]-at(tilt,p['pelvis'][:,3])
    for s in SIDES:
        if i in RAISE_ONE and s!=side:
            if i in (356,386):
                atpost=v(.191,.655*s,1.25)
                grip(p,s,atpost,-Z,X,s*Y)
                if i==356:
                    p['post']=frame(atpost-1.25*Z)
            elif i==306:
                g=p['shin'+str(s)][:,3]+.063*Z
                grip(p,s,g,-X+s*Y,-Z,X)
            elif i in (319,349):
                reach(p,s,-Z,-Z+.11*X,-s*Y)
            else:
                free_arm(p,s)
            continue
        if i==393:
            ytw(p,s,t)
            continue
        if i==369:
            progress=u if side==-1 else 1-u
            alpha=rad(9+81*wave(progress,.02,.321,.673,.974))
            rot=rad(90*core.ease(progress,.344,.658))
            d=sin(rot)*X+cos(rot)*s*Y
            vel=sin(alpha)*d-cos(alpha)*Z
            g=reach(p,s,vel,vel+.144*(X-sin(rot)*s*Y),-sin(alpha)*Z-cos(alpha)*d)
        else:
            g=row_raise(330 if i==298 and side==-1 else i,p,s,t if i==315 else q)
        if i in RAISE_BAR:
            p['bar']=frame(g-g[1]*Y)
            if i in (313,391):
                stretch(p,'cable',p['bar'][:,3],v(.466,0,.105))
        elif i in RAISE_LINE:
            if i in (343,392):
                origin=v(.019,s*.147,.022)
            else:
                origin={306:v(.613,-.735*s,.14),311:v(.693,-.601*s,.14),327:v(-.28,.234*s,.14),386:v(.191,-.655*s,.14)}[i]
                k=-1 if i!=311 else s
                p['post'+str(k)]=frame(origin-.14*Z)
            drawn(p,s,g,origin)
            if i not in (343,392,311) and s==1:
                for key in ('cord','handle'):
                    p[key+'-1']=p.pop(key+'1')
        elif i not in (315,329,370):
            dumbbell(p,s,g,'weight' if i in RAISE_ONE else None)

NECK={334,335,347,348,365}
JAMMER={342,371}
HALO={395,396}
SPECIAL=NECK|JAMMER|HALO|{338,341,816}


def jammer_base(i,s):
    return v(1.688,s*(.248 if i==342 else .184),.057)


def special_model(m,i):
    if i in (347,348):
        press.box(m,.055 if i==347 else -.055,.474,.814,.343)
        plate(m,'plate',.119)
    elif i==365:
        press.box(m,-.016,.435,.468,.354)
        m.attach('head')
        m.tube('frame',.088*Z,.124*Z,.114)
        m.tube('accent',.12*Z,.126*Z,.115)
        for s in SIDES:
            cord(m,'chain'+str(s))
        plate(m,'plate',.121)
    elif i in JAMMER:
        if i==342:
            m.beam('frame',v(1.688,-.47,.043),v(1.688,.47,.043),.162,.081)
        for s in SIDES if i==342 else [-1]:
            m.attach('pivot'+str(s))
            m.tube('chrome',O,2.075*Z,.023)
            m.tube('rubber',2.005*Z,2.102*Z,.032)
            m.tube('rubber',1.687*Z,1.754*Z,.177,steps=32)
            m.tube('frame',1.755*Z,1.781*Z,.105)
            m.oval('frame',O,(.073,.071,.056))
            if i==371:
                m.attach('mount')
                m.beam('frame',-.217*Y,.217*Y,.16,.081)
    elif i==816:
        m.attach('bag')
        m.tube('rubber',-.947*Z,-.164*Z,.186,steps=32)
        for h in (.861,.242):
            m.tube('frame',-h*Z,-(h+.047)*Z,.19,steps=32)
        m.tube('steel',O,-.177*Z,.017)
        m.attach('root')
        m.beam('frame',v(1.165,-.28,.04),v(1.165,.28,.04),.134,.08)
        m.beam('steel',v(1.165,0,.04),v(1.165,0,1.94),.068,.063)
        m.beam('frame',v(1.165,0,1.92),v(.492,0,1.92),.073,.062)
    elif i in HALO|{338,341}:
        core.bell(m,'bell')


def neck_motion(i,p,t,side):
    q=cycle(2*t%1 if i in (334,335) else t)
    if i in (334,335):
        stand(p)
        for s in SIDES:
            if i==335 and s!=side:
                free_arm(p,s)
                continue
            normal=-side*X if i==334 else side*Y
            c=p['head'][:,3]+.103*Z+(.111 if i==334 else .086)*normal
            if i==334:
                c+=.039*s*Y
            wrist=c+.022*normal-.085*Z
            arm(p,s,along(wrist,wrist-Z,-normal),s*Y-(.746-.084*q)*Z)
    elif i in (347,348):
        face=i==348
        tilt=-90 if face else 90
        n=1 if face else -1
        c=(.602 if face else .606)*Z
        neck=tilt+(33*q-16 if face else 27*(1-q))
        press.trunk(p,c,tilt,head=neck,neck=neck)
        if face:
            press.feet(p,.196,.384)
        else:
            for s in SIDES:
                a=c+s*HIPS*Y
                press.leg(p,s,a-FEMUR*X,a-(FEMUR+TIBIA)*X,48)
        b=p['head']
        ctr=at(b,.102*Z+n*(.136 if face else .132)*X)
        normal=n*b[:,0]
        p['plate']=frame(ctr,normal,Y,n*b[:,2])
        for s in SIDES:
            wrist=ctr+.128*s*Y+.048*normal-.099*b[:,2]
            arm(p,s,along(wrist,wrist-b[:,2],-normal),s*Y+.13*Z)
    elif i==365:
        press.trunk(p,.544*Z,44,head=44+32*q,neck=44+24*q,pelvic=14)
        press.feet(p,.277,.373)
        c=p['head'][:,3]+.075*X-.539*Z
        p['plate']=frame(c)
        for s in SIDES:
            a=at(p['head'],.107*Z+.106*s*Y)
            stretch(p,'chain'+str(s),a,c+s*.111*Y)
            g=p['shin'+str(s)][:,3]+.082*Z
            grip(p,s,g,-X+s*Y,-Z,X)


def special_motion(i,p,t,side):
    if i in NECK:
        neck_motion(i,p,t,side)
        return
    u=2*t%1 if i in HALO|{371,816,338} else t
    q=cycle(u)
    if i in JAMMER:
        dip=wave(u,.014,.187,.193,.339)
        power_stance(p,.115*dip,4+5*dip,.212)
        f=wave(u,.175,.48,.561,.973)
        for s in SIDES:
            if i==371 and s!=side:
                free_arm(p,s)
                continue
            pivot=jammer_base(i,s)
            r=rotate_y(-46.4+13.1*f,pivot)
            g=at(r,2.058*Z)
            grip(p,s,g,-Z+.53*s*Y,-s*Y,r[:,0])
            p['pivot'+str(-1 if i==371 else s)]=r
            if i==371:
                p['mount']=frame(pivot-.015*Z)
    elif i in HALO:
        stand(p)
        if i==395:
            angle=2*pi*press.smooth(u)
            extension=0.
        else:
            angle=pi*(core.ease(u,.02,.274)+core.ease(u,.722,.972))
            extension=wave(u,.304,.487,.531,.707)
        a=side*angle
        center=.037*X+v(.259*cos(a),.256*sin(a),1.239+.128*(1-cos(a))+.093*sin(a)**2)
        center+=(.139*X+.386*Z)*extension
        p['bell']=frame(center,X,-Y,-Z)
        for s in SIDES:
            g=center+.075*s*Y+.044*Z
            grip(p,s,g,s*Y+.18*X-1.05*Z,-s*Y,Z)
    elif i==338:
        stand(p)
        a=rad(108*q)
        d=cos(rad(46))*X+sin(rad(46))*side*Y
        line=sin(a)*d-cos(a)*Z
        center=v(.169+.066*cos(a)**2,0,1.399)+.394*line
        # Tip the handle with the swing, keeping both grips on the steel.
        palm=unit(np.cross(Y,line))
        p['bell']=along(center,center-line,palm)
        for s in SIDES:
            grip(p,s,at(p['bell'],-.046*s*Y),s*Y-Z,palm,line)
    elif i==341:
        power_stance(p,.386*(1-q),39*(1-q),.369,retreat=.151*(1-q))
        a=press.shoulder(p,1)
        g=a-.191*Y+v(.026+.251*q,0,-.605+.469*core.ease(q,.50,1))
        p['bell']=frame(g)
        for s in SIDES:
            grip(p,s,g+.046*s*Y,s*Y+.19*Z,-X,-Z)
    elif i==816:
        stand(p,11,.174,.196,.836)
        direction=-side
        b=p['spine']
        p['spine']=compose(b,yaw(O,direction*(-17+48*q)))
        p['bag']=rotate_y(-38*q,v(.525,0,1.92))
        g=at(p['bag'],v(-.182,.01*side,-.534))
        arm(p,side,along(g-.022*X-.071*Z,g-.022*X-.071*Z-Z,X),side*Y-Z)
        grip(p,-side,at(p['spine'],.263*X-.188*side*Y+.425*Z),-Z-side*Y,side*Y,Z)

SNATCH={813,814,837,853,854,882,884,888}
CLEAN={789,790,791,792,793,811,812,850,851,858,881,885}
OLY=CLEAN|SNATCH
HIGH_HANG={811,813}
LOW_HANG={812,814,881}
BLOCKS={792,851,854,884}
POWER={850,851,853,854,881}
OVER_FINISH={790,791}


def start_lift(i):
    angle=19 if i in HIGH_HANG else 43 if i in LOW_HANG|BLOCKS else 48
    retreat=.131 if i in HIGH_HANG else .203 if i in BLOCKS|LOW_HANG else .259
    width=.459 if i in SNATCH else .276
    bottom=.612 if i in HIGH_HANG else .407 if i in LOW_HANG else .475 if i in BLOCKS else .193
    x=.269 if i in LOW_HANG else .232 if i in BLOCKS else .218 if i in HIGH_HANG else .228
    if i==881:
        x=.257
    return angle,retreat,width,bottom,x


def olympic_model(m,i):
    press.grip_bar(m)
    if i in BLOCKS:
        m.attach('root')
        z=start_lift(i)[3]-.192
        for s in SIDES:
            a=v(-.037,.668*s,.5*z)
            m.beam('frame',a,a+.527*X,.38,z)
            m.beam('rubber',a+(.5*z-.013)*Z,a+(.5*z-.013)*Z+.527*X,.391,.027)
    if i==881:
        smith(m,.257)


def olympic_motion(i,p,t):
    # Each phase uses the same world-space bar for both hands. The catch is
    # deliberately faster than the recovery, especially in the full lifts.
    snatch=i in SNATCH
    finish=i in OVER_FINISH
    factor=.731 if finish else 1.
    u=t/factor
    drive=core.ease(u,.033,.337)-core.ease(t,.84,.986)
    turnover=core.ease(u,.251,.469)-core.ease(t,.642 if not finish else .792,.855 if not finish else .939)
    if i==793:
        turnover=0.
        drive=wave(t,.062,.454,.543,.96)
    if i==858:
        drive=1.
        turnover=cycle(t)
    caught=wave(u,.337,.495,.529,.727) if i not in (793,837,858) else 0.
    front=wave(u,.33,.485,.522,.628) if i in SPLIT else 0.
    rear=wave(u,.33,.485,.630,.735) if i in SPLIT else 0.
    finish_q=wave(t,.561,.677,.723,.807) if finish else 0.
    jerk_dip=wave(t,.526,.561,.561,.628) if i==790 else 0.
    jerk_catch=wave(t,.618,.68,.702,.753) if i==790 else 0.
    angle,retreat,width,bottom,startx=start_lift(i)
    stance=.191 if snatch else .16
    # Initial hip height solves the distance from shoulder to bar, including
    # the palm offset and width of the snatch grip.
    dx=startx+.024+retreat-.493*sin(rad(angle))
    clearance=sqrt(.574**2-(width-.191)**2-dx*dx)
    start_depth=.934+.493*cos(rad(angle))-.078-clearance-bottom
    full=i not in POWER|SPLIT|{793,837,858}
    depth=start_depth*(1-drive)+(.447 if full else .267 if i in SPLIT else .135)*caught
    tip=(wave(u,.248,.329,.329,.387) if i not in (793,858) else drive if i==793 else 0.)
    lean=angle*(1-drive)+(20 if full else 4)*caught
    back=retreat*(1-drive)+(.183 if full else .032)*caught+(.096 if i not in HIGH_HANG|LOW_HANG|BLOCKS else .019)*sin(pi*drive)
    power_stance(p,depth+.095*jerk_dip+.084*jerk_catch,lean,stance,(front,rear),back,tip*11)
    a=press.shoulder(p,1)
    if i==858:
        start_g=v(.202,0,a[2]-.117)
    else:
        start_g=v(startx+( .182-startx)*drive,0,bottom+(.810-bottom)*drive+.045*tip)
    if snatch and i in HIGH_HANG:
        start_g[2]+=.116*drive
    if i==793:
        start_g[2]+=.046*drive
    if snatch:
        target=v(a[0]+.025,0,a[2]+.078+sqrt(.573**2-(width-.191)**2))
    else:
        target=v(a[0]+.169,0,a[2]+.102)
    g=(1-turnover)*start_g+turnover*target+(.054 if snatch else .039)*sin(pi*turnover)*X
    if snatch:
        g[0]=start_g[0]+.035*sin(pi*turnover)+(target[0]-start_g[0])*core.ease(turnover,.797,1)
    if finish:
        g+=finish_q*.558*Z-.133*core.ease(finish_q,.57,.965)*X
    if i==881:
        g[0]=.257
    if i==793:
        p['spine'][:,3]+=.047*drive*Z
    for s in SIDES:
        y=s*Y
        if i==858:
            turn=rad(51+129*turnover)
        else:
            turn=pi*core.ease(turnover,.169,.918)
        if not snatch:
            turn=rad((44+48*turnover) if i==858 else 92*core.ease(turnover,.076,.79)+88*finish_q)
        d=sin(turn)*X-cos(turn)*Z
        palm=-cos(turn)*X-sin(turn)*Z
        # Solve the lowest reachable point as the knees and shoulders extend.
        # With the pull complete, both elbows rotate under the same bar.
        origin=press.shoulder(p,s)
        w=g+width*y-.024*palm-.078*d-origin
        edge=sqrt(.576**2-w[0]**2-w[1]**2)
        g[2]+=np.clip(w[2],-edge,edge)-w[2]
        w[2]=np.clip(w[2],-edge,edge)
        unit_w=unit(w)
        outer=unit(y-np.dot(y,unit_w)*unit_w)
        tangent=unit(np.cross(unit_w,Y))
        phi=rad(-11-75*core.ease(w[2],-.118,.119) if not snatch else -15-21*turnover)
        pole=outer*cos(phi)+tangent*sin(phi)
        grip(p,s,g+width*y,pole,palm,d)
    if i==793:
        p['spine'][:,3]-=.047*drive*Z
    p['bar']=frame(g)

BELL_LIFT={768,788,797,800,803,821,822,838,839,841,843,845,846,901}
BELL_PAIR={768,797,800,803,901}
BELL_ALT={768,797}
BELL_SNATCH={800,841,843}
BELL_FLIP={845,846}
TURKISH={823,824}


def palm_pose(g,palm,d):
    hand=along(g,g-unit(d),palm)
    hand[:,3]-=hand[:,:3]@GRIP
    return hand


def tracked_grip(p,s,g,palm,d,pole):
    """The load follows the hand through the transition at full arm reach."""
    hand=palm_pose(g,palm,d)
    a=press.shoulder(p,s)
    to=hand[:,3]-a
    hand[:,3]=a+unit(to)*np.clip(np.linalg.norm(to),.108,.577)
    return arm(p,s,hand,pole)


def bell_lift_model(m,i):
    if i==803:
        pair(m)
    elif i==788:
        m.attach('weight')
        m.tube('chrome',-.209*Y,.209*Y,.024)
        for s in SIDES:
            m.oval('rubber',.206*s*Y,(.132,.109,.132),resolution=28)
            m.tube('frame',.302*s*Y,.321*s*Y,.061)
    elif i in BELL_PAIR:
        for s in SIDES:
            core.bell(m,'bell'+str(s))
    else:
        core.bell(m,'bell')


def rolling_bell(p,name,s,g,roll,direction):
    axis=unit((1-roll)*(-Z)+roll*(s*Y-.184*Z)+sin(pi*roll)*.679*X)
    p[name]=along(g,g-axis,np.cross(s*X,-axis))


def bell_lift(i,p,t,side):
    double=i in BELL_PAIR
    alter=i in BELL_ALT
    paired=i not in (800,803,846,901)
    snatch=i in BELL_SNATCH
    u=t*2%1 if paired else t
    full=i in (788,839)
    top=wave(u,.16,.379,.766,.972)
    rack=wave(u,.255,.50 if not full else .421,.778,.924)
    dip=wave(u,.444,.524,.54,.648) if i not in (788,839) else wave(u,.422,.511,.519,.594)
    finish=wave(u,.50,.647,.728,.838) if full else 0.
    start_depth,start_angle=(.464,51) if i==788 else (.46,62) if i==803 else (.368,51)
    if i in (768,797,822,838,841):
        start_depth,start_angle=(.215 if i==838 else .161 if i!=768 else .12),45
    spread=.337 if i in BELL_PAIR-{803} else .259
    if i==803:
        spread=.148
    if i==843:
        spread=.184
    preload=wave(u,.023,.158,.168,.299) if i in (800,841) else 0.
    low=.215 if i==843 else .073
    front=wave(u,.347,.494,.552,.651) if i==843 else 0.
    rear=wave(u,.347,.494,.653,.753) if i==843 else 0.
    power_stance(p,start_depth*(1-top)+low*dip+.112*max(front,rear),start_angle*(1-top)+preload*9,spread,
                 (front,rear),.172*(1-top)+.081*preload)
    center_grip=None
    for s in (side,-side):
        y=s*Y
        a=press.shoulder(p,s)
        if not double and s!=side and i not in (788,846):
            reach(p,s,-Z+y*.471-X*.232*(1-top),-Z+y*.68-.338*(1-top)*X,-y)
            continue
        r=rack if s==side or not alter else 0.
        if i==788 and s!=side:
            letgo=core.ease(r,.008,.79)
            g=center_grip+.081*y
            grip_point=(1-letgo)*g+letgo*(a+.371*y-.281*Z+.18*X)
            tracked_grip(p,s,grip_point,-X,-Z,-X+y)
            continue
        lowx=.228 if i not in (800,901,803) else .318
        if i in (768,797,822,838,841):
            lowx=.209 if i in BELL_ALT else .131 if i!=841 else .058
        margin=.108 if double else .041 if i in (788,846) else .003
        if i==803:
            margin=.319
        floor=.134 if i==788 else .077 if i==803 else .259
        hang=i in (768,797,822,838,841)
        lowz=a[2]-.608 if hang else floor
        low_g=v(lowx-.26*preload,s*margin,lowz+.083*preload)
        hang_g=a+(.352 if double else .257)*X-.591*Z+y*(.136 if double else -.157)
        g=(1-top)*low_g+top*hang_g
        if i==788:
            g[1]=s*.045
        if i==846:
            g[1]=s*.061
        end_g=a+.184*X+.046*y+.072*Z
        if i==846:
            end_g=a+.31*X-.113*y-.086*Z
        if i==845:
            end_g=a+.264*X+.026*y-.087*Z
        if i==803:
            end_g+=.096*y
        if snatch:
            end_g=a+.037*X+.022*y+.644*Z
        if full:
            end_g+=finish*(.566*Z-.148*X)
        g=(1-r)*g+r*end_g+sin(pi*r)*(.186 if snatch else .111)*X
        theta=pi*core.ease(r,.204,.936)
        d=sin(theta)*X-cos(theta)*Z
        pole=y*(.58+.54*sin(theta))+.581*r*X-Z*(.34+.557*r)
        palm=-y
        if i==788:
            palm=-cos(theta)*X-sin(theta)*Z
        if i in BELL_FLIP:
            d=unit((1-r)*d+r*X)
            palm=unit(-y*(1-r)+r*Z)
        g=tracked_grip(p,s,g,palm,d,pole)
        if i==788:
            center_grip=g-y*.044*(1-core.ease(r,.319,.75))
            dumbbell(p,s,center_grip,'weight')
        elif i==803:
            dumbbell(p,s,g)
        elif i in BELL_FLIP:
            center=g-g[1]*Y if i==846 else g
            spin=core.ease(r,.30,.878)
            radius=.166
            # The two-palm catch supports the sides of the spherical body.
            # The one-palm catch supports it directly underneath.
            seat=.066 if i==846 else .086
            mass=center+Z*(-radius+(radius+seat)*spin+.176*sin(pi*spin))+.123*X*sin(pi*spin)
            rotation=rotate_y(360*spin)
            rotation[:,3]=mass+rotation[:,2]*radius
            p['bell']=rotation
        else:
            rolling_bell(p,'bell'+str(s) if double else 'bell',s,g,r,d)


def getup(i,p,t,s):
    # The planted foot, support hand and vertical load define the three contacts.
    u=2*t%1
    r=min(1.,min(u,1-u)/.464)
    lunge=i==823
    sit=core.ease(r,.02,.303)
    bridge=core.ease(r,.298,.483)
    sweep=core.ease(r,.423,.617)
    tall=core.ease(r,.584,.734)
    rise=core.ease(r,.747,.987)
    recover=core.ease(r,.824,.979)
    hand_off=core.ease(r,.558,.755)
    lean=-90+68*sit+22*tall
    bend=18*sit+32*bridge-50*tall
    if lunge:
        x=.04*sweep+.39*rise
        z=.13+.052*sit+.16*bridge+.109*sweep+.022*tall+.453*rise
    else:
        x=.035*bridge+.237*tall+.158*rise
        z=.13+.052*sit+.08*bridge+.181*tall+.483*rise
        bend=18*sit+14*bridge-32*tall
        lean+=31*(tall-rise)
    c=v(x,0,z)
    press.trunk(p,c,lean,head=lean-18*sit,pelvic=-90+90*tall)
    theta=rad(s*bend)
    rotate=frame(O,X,cos(theta)*Y+sin(theta)*Z,-sin(theta)*Y+cos(theta)*Z)
    for bone in ('spine','neck','head'):
        m=p[bone]
        m[:,3]-=c
        p[bone]=compose(rotate,m)
        p[bone][:,3]+=c
    for j in SIDES:
        y=j*Y
        hip=c+HIPS*y
        if j==s:
            ankle=v(.43,j*.192,.09)
            pole=X+Z+y*.25
            foot=0
        elif lunge:
            x=(1-sweep)*sqrt(.849**2-.282**2-(min(.41,z)-.075)**2)-.361*sweep+.791*recover
            dy=.369-.164*sweep+.285*sin(pi*sweep)
            ankle=v(x,j*dy,.075+.155*sweep+.074*sin(pi*sweep)-.14*recover+.113*sin(pi*recover))
            pole=unit(np.cross(ankle-hip,Y))+.24*y
            foot=-90+167*sweep-77*recover
        else:
            ankle=v(.795-.365*sweep,j*(.369-.164*sweep),.075+.015*sweep+.071*sin(pi*sweep))
            pole=Z+X*(.1+.93*sweep)+.333*y
            foot=-90*(1-sweep)
        knee=ik(hip,ankle,pole,FEMUR,TIBIA)
        press.leg(p,j,knee,ankle,foot)
    g=reach(p,s,Z+.086*s*Y,Z-.079*s*Y,-s*Y)
    resting_bell(p,s,g,'bell',tilt=.294)
    a=press.shoulder(p,-s)
    wrist=v(-.138,-s*.546,.026)
    free=a+.311*X-.336*s*Y-.211*Z
    d=unit(X-.41*s*Y)
    hand=along(wrist,wrist-d,-Z)
    hand[:,3]=wrist+(free-wrist)*hand_off
    arm(p,-s,hand,-X-s*Y-.30*Z)

THROW={772,783,784,785,786,787,834,835,844,847,860,892,896,897,898}
THROW_ONE={844,897}
TOSS_BACK={772,835}
SLAM={844,847}
SITUP_THROW={897,898}
KNEEL_THROW={784,785}
CHEST_THROW={784,785,786,787,834,860,896}


def upper_model(m,i):
    if i not in THROW:
        raise KeyError(i)
    m.attach('ball')
    radius=.102 if i in THROW_ONE else .132
    m.oval('rubber',O,(radius,)*3,resolution=32)
    for z in (-.043,.043):
        r=sqrt(radius**2-z*z)
        m.tube('accent',Z*(z-.003),Z*(z+.003),r+.002,steps=28)
    m.tube('steel',-.003*Y,.003*Y,radius+.001,steps=32)
    if i not in SLAM|{896}:
        # A visible rebound surface explains the change in ball direction
        # without introducing an extra person or an off-screen cut.
        m.attach('root')
        direction=-X if i in TOSS_BACK else X
        c=ball_flight(i,.5245,-1)+direction*(radius+.029)
        m.beam('pad',c-.335*Z,c+.335*Z,.559,.058)
        foot=c+.067*direction-(c[2]-.039)*Z
        m.beam('steel',foot,c+.067*direction+.309*Z,.083,.081)
        m.beam('frame',foot-.237*Y,foot+.237*Y,.283,.077)


def kneeling(p,force):
    tilt=rad(32*(1-force))
    knee=v(0,0,.057)
    axis=-sin(tilt)*X+cos(tilt)*Z
    c=knee+FEMUR*axis
    press.trunk(p,c,19*(1-force)+5*force,head=5)
    for s in SIDES:
        k=knee+s*.141*Y
        k+=axis*(FEMUR-sqrt(FEMUR**2-(.141-HIPS)**2))
        ankle=k+TIBIA*unit(-X+.096*Z)
        press.leg(p,s,k,ankle,0)


def throw_stride(i,p,u,f):
    # A throw with a run release has two foot strikes before the reset.
    sprint=i==787
    start=i==786
    front=wave(u,.133,.326,.827,.985) if sprint else wave(u,.139,.352,.704,.952)
    forward=.395*front
    step=wave(u,.329,.568,.628,.824) if sprint else 0.
    x=.176*front+.251*step
    z=.863-.061*front-.027*step
    tilt=7+5*f+11*step
    if start:
        fold=1-wave(u,.023,.284,.792,.979)
        # Get low enough for a third point of support on the floor.
        z-=.428*fold
        tilt+=69*fold
        x-=.126*fold
    c=v(x,0,z)
    press.trunk(p,c,tilt,head=tilt*.64,pelvic=tilt*.45)
    for s in SIDES:
        footx=forward if s==-1 else .711*step
        if start:
            footx=footx+.189*(1-front) if s==-1 else -.189
        lift=.103*sin(pi*(front if s==-1 else step))
        ankle=v(footx,s*.164,.09+lift)
        hip=c+s*HIPS*Y
        knee=ik(hip,ankle,X+.24*s*Y,FEMUR,TIBIA)
        press.leg(p,s,knee,ankle,0)


def throw_kinematics(i,p,u):
    # Create the body and virtual centre between the palms. The free ball
    # follows this centre before release and again after the catch.
    f=wave(u,.193,.375,.682,.913)
    if i in KNEEL_THROW:
        kneeling(p,wave(u,.076,.347,.734,.983))
    elif i in (786,787,834):
        throw_stride(i,p,u,f)
    elif i in SITUP_THROW|{896}:
        sit=wave(u,.091,.379,.681,.958) if i in SITUP_THROW else 0.
        press.trunk(p,.13*Z,-90+88*sit,head=-85+89*sit,pelvic=-90+56*sit)
        press.feet(p,.198,.583)
    elif i==860:
        power_stance(p,.15-.047*f,18-8*f,.19,retreat=.069)
        f=1-wave(u,.0,.173,.213,.375)
    elif i in TOSS_BACK:
        squat=wave(u,.008,.183,.183,.355)
        depth=.135*(1-f)+.249*squat
        tilt=23*(1-f)+23*squat-10*f
        power_stance(p,depth,tilt,.283,retreat=.194*depth/.4,tip=16*f)
        if i==835:
            jump=wave(u,.31,.422,.429,.569)*.113
            for key in list(p):
                if key!='root':
                    p[key][:,3]+=jump*Z
    elif i in SLAM:
        fold=wave(u,.246,.443,.666,.962)
        power_stance(p,.362*fold,52*fold,.236,retreat=.123*fold,tip=7*(1-fold))
        f=fold
    else:
        stand(p,tilt=-9+22*f,stance=.19,stride=.147 if i==892 else 0.,height=.882)
    a=press.shoulder(p,1)-.191*Y
    if i in TOSS_BACK:
        theta=rad(6+193*f)
        d=sin(theta)*X-cos(theta)*Z
        ctr=a+.606*d+.112*X*(1-f)
    elif i in SLAM:
        theta=rad(176-145*f)
        d=sin(theta)*X-cos(theta)*Z
        ctr=a+.614*d
    elif i in CHEST_THROW:
        d=Z if i==896 else X
        ctr=a+(.277+.371*f)*d
        if i!=896:
            ctr+=(-.088+.125*f)*Z
        if i in (786,787):
            windup=1-wave(u,.012,.183,.853,.973)
            ctr+=windup*((-.067*X-.334*Z) if i==786 else (.053*X-.149*Z))
    else:
        if i in SITUP_THROW:
            angle=rad(168-134*f)
            d=cos(angle)*X+sin(angle)*Z
            ctr=a+.606*d
        else:
            pullback=wave(u,.0,.157,.836,.988) if i==783 else 1.
            angle=rad((87+53*pullback)*(1-f)+11*f)
            d=cos(angle)*X+sin(angle)*Z
            ctr=a+(.534+.094*f)*d
    return ctr,d


def ball_flight(i,u,side):
    release,catch=(.399,.642) if i in SLAM else (.368,.681)
    if not release<u<catch:
        return None
    a=throw_kinematics(i,{},release)[0]
    b=throw_kinematics(i,{},catch)[0]
    k=(u-release)/(catch-release)
    path=(1-k)*a+k*b
    arc=4*k*(1-k)
    if i in SLAM:
        floor=.102 if i in THROW_ONE else .132
        path[2]=floor+(path[2]-floor)*(1-2*min(k,1-k))**.76
        path[0]+=.067*arc
    elif i==896:
        path[2]+=.874*arc
    elif i in TOSS_BACK:
        path[0]-=.916*(1-abs(2*k-1))
        path[2]+=.547*arc
    else:
        path[0]+=(.951 if i==785 else .771)*(1-abs(2*k-1))
        path[2]+=(.208 if i in CHEST_THROW else .102)*arc
    return path


def upper_pose(i,p,t,side):
    if i not in THROW:
        raise KeyError(i)
    u=2*t%1 if i in THROW_ONE|{784} else t
    center,d=throw_kinematics(i,p,u)
    offset=side*.154*Y if i in THROW_ONE else O
    flight=ball_flight(i,u,side)
    p['ball']=rotate_y(337*press.smooth((u-.369)/.311),offset+(center if flight is None else flight))
    for s in SIDES:
        y=s*Y
        if i in THROW_ONE and s!=side:
            b=p['spine']
            reach(p,s,-b[:,2]+.797*y+.21*b[:,0],-b[:,2]+.954*y+.28*b[:,0],-y)
            continue
        a=press.shoulder(p,s)
        if i in THROW_ONE:
            palm=d
            finger=unit(np.cross(Y,d))
            wrist=center+offset-.122*d-.079*finger
            hand=along(wrist,wrist-finger,palm)
        else:
            wrist=center+.152*y-.093*d
            hand=along(wrist,wrist-d,-y)
        if i==786 and s==1:
            lift=wave(u,.024,.149,.842,.978)
            palm=v(.469,.226,.026)
            wrist=(1-lift)*palm+lift*wrist
            hand=along(wrist,wrist-unit(X*(1-lift)+d*lift),-Z*(1-lift)-y*lift)
        if i==787:
            waveoff=wave(u,.407,.527,.552,.669)
            wrist+=waveoff*(s*.256*X-.265*Z)
        diff=wrist-a
        hand[:,3]=a+unit(diff)*np.clip(np.linalg.norm(diff),.079,.577)
        arm(p,s,hand,y-.713*Z-.122*X)

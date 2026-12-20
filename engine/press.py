"""Press, support and overhead scenes. Rigid grips use the same targets as the loads."""
from math import asin, cos, pi, sin, sqrt
import numpy as np
import body
from equipment import dumbbells
from geometry import X, Y, Z, O, Model, along, at, frame, rad, rotate_y, unit, v
from motion import GRIP, HIPS, FEMUR, TIBIA, FORE, UPPER, ik

BENCH = {6, 45, 46, 47, 48, 49, 53}
FLOOR = {14, 15, 50, 51}
HANG = {12, 13, 59, 99}
DIP = {54, 89}
DB = {45, 47, 48, 49, 68, 69, 70}
BAR = {6, 46, 53, 66, 67}
SUPPORTED = {52, 66, 68, 69, 70}
BOTH = (-1, 1)
BAR_HEIGHT = 2.31
ROW_BAR = v(-1.09, 0, .89)
MACHINE_HINGE = v(.421, 0, .19)
DIP_HEIGHT = 1.245
HAND_HEIGHT = .026
PAD_HALF = .033


def smooth(t):
    return .5 - .5*cos(pi*min(1., max(0., t)))


def cycle(i, t):
    # Presses from lockout lead with the eccentric, pulls lead with the concentric.
    peak = .552 if i in BENCH | DIP | FLOOR | {88} else .434
    t %= 1
    if t < peak:
        return smooth((t-.022)/(peak-.055))
    return 1-smooth((t-peak-.029)/(1-peak-.061))


def trunk(p, center, angle, head=None, pelvic=None, neck=None):
    p['spine'] = rotate_y(angle, center)
    p['pelvis'] = rotate_y(angle if pelvic is None else pelvic, center)
    if head is None:
        head = angle
    if neck is None:
        neck = (angle+head)*.5
    p['neck'] = rotate_y(neck, at(p['spine'], .516*Z))
    p['head'] = rotate_y(head, at(p['neck'], .115*Z+.012*X))


def shoulder(p, s):
    return at(p['spine'], .493*Z+s*.191*Y)


def links(p, s, a, b, c, u, w):
    p[u+str(s)] = along(b, a, np.cross(Y, a-b))
    p[w+str(s)] = along(c, b, np.cross(Y, b-c))
    p[u+str(s)][:,3] = a
    p[w+str(s)][:,3] = b


def leg(p, s, knee, ankle, foot):
    hip = p['pelvis'][:,3] + s*HIPS*Y
    links(p, s, hip, knee, ankle, 'thigh', 'shin')
    p['foot'+str(s)] = rotate_y(foot, ankle)


def feet(p, stance=.168, offset=.41):
    for s in BOTH:
        hip = p['pelvis'][:,3] + s*HIPS*Y
        ankle = v(offset, s*stance, .09)
        knee = ik(hip, ankle, X+.18*s*Y+Z*.19, FEMUR, TIBIA)
        leg(p, s, knee, ankle, 0)


def arm(p, s, hand, pole, elbow=None):
    # Direct the biceps into the elbow crease while the forearm and hand rotate.
    a = shoulder(p, s)
    c = hand[:,3]
    b = ik(a, c, pole, UPPER, FORE) if elbow is None else elbow
    u, w = unit(b-a), unit(c-b)
    outer = unit(np.cross(w, u))
    arm_frame = along(b, a, w)
    fore_frame = along(c, b, np.cross(outer, -w))
    arm_frame[:,3], fore_frame[:,3] = a,b
    p['arm'+str(s)] = arm_frame
    p['forearm'+str(s)] = fore_frame
    p['hand'+str(s)] = hand


def grasp(grip, palm=X, distal=Z):
    h = frame(grip, palm, np.cross(-distal,palm), -distal)
    h[:,3] = grip - h[:,:3] @ GRIP
    return h


def load(p,s,grip,hand):
    p['weight'+str(s)] = hand.copy()
    p['weight'+str(s)][:,3] = grip


def grip_bar(m, anchor='bar', width=.917, loaded=True):
    m.attach(anchor)
    m.tube('chrome', -Y*width, Y*width, .015)
    for s in BOTH:
        y = s*Y
        if loaded:
            m.tube('steel', y*.585, y*width, .025)
            m.tube('frame', y*.57, y*.609, .046)
            for inner,outer,r in [(.612,.67,.192),(.675,.724,.162)]:
                m.tube('rubber', y*inner, y*outer, r, steps=36)
                m.tube('frame',y*outer,y*(outer+.004),r*.79,steps=36)
            m.tube('chrome', y*.72, y*.755, .045)
            m.tube('accent',y*.745,y*.75,.048)
        else:
            m.tube('rubber',y*.143,y*.408,.018)
            m.tube('steel',y*(width-.04),y*width,.023)


def stand(m,x,height,half_width):
    m.attach('root')
    m.beam('frame',v(x,-half_width,.06),v(x,half_width,.06),.07,.07)
    for s in BOTH:
        base=v(x,s*half_width,.044)
        m.beam('frame',base-X*.31,base+X*.31,.071,.07)
        m.beam('steel',base,base+Z*(height-.044),.054,.054)
        for sign in BOTH:
            tip=base+sign*.31*X
            m.beam('rubber',tip-.036*X,tip+.036*X,.086,.085)
        m.tube('frame',base+Z*(height-.168),base+Z*(height-.067),.045)


def pad(m,a,b,width=.306):
    # a and b lie on the contact surface, ordered from seat toward head.
    n = unit(np.cross(Y,b-a))
    m.beam('pad',a-PAD_HALF*n,b-PAD_HALF*n,width,2*PAD_HALF,corner=.3)
    m.beam('rubber',a-.069*n,b-.069*n,width*.96,.012)
    m.beam('frame',a-.09*n,b-.09*n,.068,.049)


def base(m,x1,x2,h1,h2):
    m.attach('root')
    m.beam('frame',v(x1,0,.057),v(x2,0,.057),.076,.076)
    for x,h in [(x1,h1),(x2,h2)]:
        m.beam('frame',v(x,-.25,.045),v(x,.25,.045),.071,.071)
        for s in BOTH:
            m.beam('rubber',v(x,s*.204,.044),v(x,s*.274,.044),.088,.086)
        m.beam('steel',v(x,0,.071),v(x,0,h-.068),.061,.062)


def bench_config(i, incline=34):
    if i in (46,47):
        return incline-90, .542
    if i==48:
        return -108, .711
    return -90, .549


def make_bench(i,m,incline=34):
    angle,h = bench_config(i,incline)
    origin=Z*h
    r=rotate_y(angle)
    start=origin-r[:,0]*.119
    end=start+r[:,2]*.951
    # Intersect each upright with the pad plane at its own x coordinate.
    # Incline benches have a separate, nearly flat seat over the front post.
    rear,front=-.666,.17
    slope=r[2,2]/r[0,2]
    back_height=start[2]+(rear-start[0])*slope
    front_height=start[2]+(front-start[0])*slope if i==48 else h-.119
    base(m,rear,front,back_height,front_height)
    if i in (46,47):
        pad(m,start+.087*r[:,2],end)
        pad(m,v(.293,0,h-.096),v(-.104,0,h-.119),.331)
    else:
        pad(m,start-.246*r[:,2],end)
    if i==48:
        m.beam('frame',v(.177,0,.598),v(.263,0,.527),.07,.069)
        m.beam('frame',v(.263,0,.527),v(.486,0,.443),.063,.068)
        for x,z in [(.263,.527),(.486,.443)]:
            m.tube('steel',v(x,-.267,z),v(x,.267,z),.021)
            for s in BOTH:
                m.tube('pad',v(x,s*.05,z),v(x,s*.246,z),.06)


def bench_pose(i,p,q,incline=34):
    angle,h=bench_config(i,incline)
    trunk(p,h*Z,angle,head=angle+5,pelvic=-90 if i in (46,47) else angle)
    if i==48:
        for s in BOTH:
            hip=Z*h+s*HIPS*Y
            knee=hip+v(.392,s*.054,sqrt(FEMUR**2-.392**2-.054**2))
            ankle=knee+v(-.013,0,-sqrt(TIBIA**2-.013**2))
            leg(p,s,knee,ankle,-7)
    else:
        feet(p,.218,.386)
    chest=at(p['spine'], .416*Z+.164*X)
    if i==53:
        chest=at(p['spine'],.315*Z+.139*X)
    if i==46:
        chest=at(p['spine'],.462*Z+.163*X)
    if i in BAR:
        offset={6:.013, 46:.018, 53:.017}[i]
        chest-=p['spine'][:,0]*offset
    for s in BOTH:
        y=s*Y
        a=shoulder(p,s)
        if i==49:
            # The same small elbow bend travels out with the upper arm.
            alpha=rad(4+90*q)
            reach=cos(alpha)*Z+sin(alpha)*y
            lateral=cos(alpha)*y-sin(alpha)*Z
            b=a+UPPER*reach
            fore=cos(rad(18))*reach-sin(rad(18))*lateral
            wrist=b+FORE*fore
            hand=frame(wrist,-unit(np.cross(fore,X))*s,-s*X,-fore)
            grip=at(hand,GRIP)
            load(p,s,grip,hand)
            arm(p,s,hand,None,elbow=b)
            continue
        if i in BAR:
            span=.198 if i==53 else .385
            rise=sqrt(.578**2-(span-.191)**2)
            top=v(a[0]+.024,s*span,a[2]+.078+rise)
            grip=top+(chest+span*y-top)*q
            p['bar']=frame(grip-y*span)
            hand=grasp(grip)
            pole=(.86*X+.235*y-.87*Z) if i==53 else (.6*X+.95*y-.99*Z)
        else:
            neutral=i==47
            palm=-y if neutral else X
            top=a+.654*Z+.024*palm-.032*y
            bottom=chest+(.41 if neutral else .449)*y+Z*(.035 if neutral else .083)
            grip=top+(bottom-top)*q
            hand=grasp(grip,palm)
            load(p,s,grip,hand)
            pole=.52*X+.96*y-.85*Z
        bottom_pole=-Z+.165*y if i==53 else -Z
        arm(p,s,hand,(1-q)*pole+q*bottom_pole)


def box(m, x, top, length, width):
    m.attach('root')
    a,b=v(x-length/2,0,top-.035),v(x+length/2,0,top-.035)
    m.beam('pad',a,b,width,.07)
    m.beam('frame',a-.048*Z,b-.048*Z,width-.015,.028)
    for s in BOTH:
        foot=v(x,s*(width/2-.065),.042)
        m.beam('rubber', foot-length*.46*X,foot+length*.46*X,.072,.082)
        for sign in BOTH:
            edge=foot+sign*length*.365*X
            m.beam('steel',edge,edge+(top-.101)*Z,.051,.055)


def prone(i,p,q):
    # Pivot a single braced body around the toes. Hands or elbows are fixed.
    ground=.319 if i==51 else 0.
    surface=.425 if i==50 else 0.
    ankle=v(0,0,.218+ground)
    height=.371+.003*q if i==14 else surface+.594-.388*q
    delta=(height-ankle[2])/(FEMUR+TIBIA+.493)
    direction=v(sqrt(1-delta**2),0,delta)
    angle=90-asin(delta)*180/pi
    trunk(p,ankle+(FEMUR+TIBIA)*direction,angle,head=angle-19)
    for s in BOTH:
        y=s*Y
        foot=ankle+HIPS*y
        leg(p,s,foot+TIBIA*direction,foot,90)
        if i==14:
            a=shoulder(p,s)
            elbow=a+v(-.026,0,-sqrt(UPPER**2-.026**2))
            drop=elbow[2]-HAND_HEIGHT
            wrist=elbow+v(sqrt(FORE**2-drop**2),0,-drop)
            arm(p,s,frame(wrist,-Z,-Y,-X),None,elbow)
        else:
            offset={15:1.306,50:1.108,51:1.308}[i]
            wrist=v(offset,s*.258,surface+HAND_HEIGHT)
            arm(p,s,frame(wrist,-Z,-Y,-X),-X+.90*y)


def hang_pose(i,p,q):
    u=0 if i==99 else q
    angle=-3-12*u
    # Set the chest just behind the fixed bar, allowing the chin to clear.
    span={12:.366,13:.324,59:.201,99:.267}[i]
    palm=-X if i==59 else X
    off=.132+.027*u
    top=sqrt(.578**2-(span-.191)**2-(off-.024*palm[0])**2)
    center=v(-off,0,BAR_HEIGHT-.078-top+(top+.075)*u)-rotate_y(angle)[:,2]*.493
    trunk(p,center,angle,head=angle+3,pelvic=angle-12*q if i==99 else angle)
    for s in BOTH:
        y=s*Y
        hand=grasp(v(0,s*span,BAR_HEIGHT),palm)
        path=unit(np.cross(Y,hand[:,3]-shoulder(p,s)))
        arm(p,s,hand,(path+.19*y) if i==59 else (.65*path+y-.47*Z))
        hip=center+HIPS*y
        if i==99:
            bend=rad(3+92*q)
            lower=rad(2+88*q)
        elif i==13:
            bend=rad(39 if s==-1 else 17)
            lower=rad(-56 if s==-1 else -32)
        else:
            bend=rad(4+7*u)
            lower=rad(-23-13*u)
        knee=hip+FEMUR*(sin(bend)*X-cos(bend)*Z)
        ankle=knee+TIBIA*(sin(lower)*X-cos(lower)*Z)
        leg(p,s,knee,ankle,-lower*180/pi+20)
        if i==13 and s==-1:
            for sign in BOTH:
                a=v(0,-.148+sign*.012,BAR_HEIGHT)
                b=knee+v(-.01,sign*.074,-.065)
                p['band'+str(sign)]=along(a,b,Y)
                p['band'+str(sign)][:,2]*=np.linalg.norm(b-a)
            p['loop']=frame(knee)


def overhead(i,p,q):
    if i==67:
        h=.938
        trunk(p,v(-.017,0,h),0,head=-4+4*q)
        feet(p,.153,0)
    else:
        trunk(p,Z*.544,-7,head=-2,pelvic=0)
        feet(p,.183,.45)
    for s in BOTH:
        y=s*Y
        a=shoulder(p,s)
        palm=X
        if i in BAR:
            span=.347
            high=sqrt(.578**2-(span-.191)**2)
            x=.184-.158*smooth((q-.43)/.57)
            grip=a+v(x,0,.083*(1-q)+(.078+high)*q)+y*(span-.191)
            p['bar']=frame(grip-span*y)
            pole=X*.37+y*.722-Z
        else:
            top=a+.654*Z+.024*X-.041*y
            if i==70:
                theta=pi*smooth(q/.78)
                palm=-cos(theta)*X-sin(theta)*y
                grip=a+(1-q)*v(.308,-.015*s,.056)+q*(top-a)
                grip+=y*.219*sin(pi*q)
                pole=X*(1.07-.631*q)+y*(.254+.701*q)-Z
            else:
                grip=a+(1-q)*v(.112 if i==68 else .084,s*(.226 if i==68 else .244),.103 if i==68 else .135)+q*(top-a)
                grip+=y*.048*sin(pi*q)
                pole=X*.4+y*.83-Z
            load(p,s,grip,grasp(grip,palm))
        arm(p,s,grasp(grip,palm),pole)


def machine_pose(p,q):
    trunk(p,.544*Z,-7,head=0,pelvic=0)
    feet(p,.177,.431)
    # Single circular arc for lever, handles and the load horns.
    angle=-15+26*q
    p['lever']=rotate_y(angle,MACHINE_HINGE)
    for s in BOTH:
        grip=at(p['lever'],v(0,s*.291,.837))
        arm(p,s,grasp(grip,-Z,X),-X*.28+s*Y-Z*.62)


def inverted_pose(p,q):
    # Pivot the torso and both legs as a single line around the heels.
    a=rad(9.92+21.39*q)
    axis=-cos(a)*X+sin(a)*Z
    feet_center=v(0,0,.075)
    center=feet_center+axis*(FEMUR+TIBIA)
    trunk(p,center,-90+a*180/pi,head=-78+a*180/pi)
    for s in BOTH:
        y=s*Y
        ankle=feet_center+HIPS*y
        leg(p,s,ankle+TIBIA*axis,ankle,-90)
        grip=ROW_BAR+.332*y
        arm(p,s,grasp(grip),.75*X+y-Z)


def dip_pose(i,p,q):
    angle=(6+25*q) if i==54 else (2+6*q)
    anchor=v(.03 if i==54 else .005,0,DIP_HEIGHT)
    a=anchor+v(.079 if i==54 else .056,0,.629)+v(.153 if i==54 else .105,0,-.308)*q
    center=a-.493*rotate_y(angle)[:,2]
    trunk(p,center,angle,head=angle*.49)
    for s in BOTH:
        y=s*Y
        span=.321 if i==54 else .269
        grip=anchor+y*span
        arm(p,s,grasp(grip,-y,-Z),-X+y*(.356 if i==54 else .082))
        hip=center+HIPS*y
        knee=hip+FEMUR*unit(-Z+.07*X)
        ankle=knee+TIBIA*unit(-X-.39*Z)
        leg(p,s,knee,ankle,78)


def bench_dip(p,q):
    ankle_x=.768
    height=.465-.210*q
    dx=sqrt((FEMUR+TIBIA)**2-(height-.075)**2)
    center=v(ankle_x-dx,0,height)
    trunk(p,center,-3+5*q,head=0,pelvic=-23)
    for s in BOTH:
        ankle=v(ankle_x,HIPS*s,.075)
        knee=ankle+unit(center+HIPS*s*Y-ankle)*TIBIA
        leg(p,s,knee,ankle,-90)
        wrist=v(-.279,s*.236,.424+HAND_HEIGHT)
        arm(p,s,frame(wrist,-Z,-Y,-X),-X+.166*s*Y)


def pose(i,t):
    p={'root':frame(O)}
    q=cycle(i,t)
    if i in BENCH:
        bench_pose(i,p,q)
    elif i in FLOOR:
        prone(i,p,q)
    elif i in HANG:
        hang_pose(i,p,q)
    elif i in SUPPORTED-{52} or i==67:
        overhead(i,p,q)
    elif i==52:
        machine_pose(p,q)
    elif i==60:
        inverted_pose(p,q)
    elif i in DIP:
        dip_pose(i,p,q)
    elif i==88:
        bench_dip(p,q)
    else:
        raise KeyError(i)
    return p


def seat(m):
    base(m,-.119,.262,.413,.44)
    pad(m,v(.326,0,.435),v(-.138,0,.435),.322)
    r=rotate_y(-7)
    a=Z*.554-.115*r[:,0]
    pad(m,a,a+r[:,2]*.675,.294)
    m.beam('frame',v(-.117,0,.15),a-.09*r[:,0]+.27*r[:,2],.069,.05)


def chest_machine(m):
    m.beam('frame',v(-.118,0,.059),v(.708,0,.059),.074,.066)
    m.beam('steel',v(.708,-.493,.059),v(.708,.493,.059),.065,.075)
    for s in BOTH:
        y=s*Y
        m.beam('frame',v(.344,s*.463,.056),v(.748,s*.463,.056),.07,.07)
        m.beam('frame',v(.421,s*.463,.053),MACHINE_HINGE+.463*y,.062,.073)
        m.tube('chrome',MACHINE_HINGE+.38*y,MACHINE_HINGE+.51*y,.019)
    m.attach('lever')
    for s in BOTH:
        y=s*Y
        a=.437*y
        b=a+.837*Z
        m.tube('steel',a-.035*y,a+.031*y,.054)
        m.tube('accent',a+.031*y,a+.041*y,.039)
        m.beam('frame',a,b,.047,.064)
        m.tube('chrome',b,b-.224*y,.014)
        m.tube('rubber',b-.078*y,b-.218*y,.02)
        # Keep the loaded horn behind the hinge even at full extension,
        # so gravity resists the press through the whole arc.
        mount=a+Z*.326
        c=mount-X*.178
        m.beam('frame',mount,c,.049,.052)
        m.tube('steel',c,c+.215*y,.016)
        m.tube('rubber',c+.042*y,c+.119*y,.162,steps=36)
        m.tube('frame',c+.119*y,c+.126*y,.118,steps=36)


def model(i):
    m=Model()
    body.build(m, i in FLOOR or i==88)
    if i in FLOOR or i==88:
        # Flat palms spread the thumb and extend the fingertips onto the support.
        for part in m.parts:
            if part.bone.startswith('hand'):
                x=part.verts[:,0]
                far=np.clip((-part.verts[:,2]-.067)/.088,0,1)
                x[:]=np.minimum(x+.011*far,HAND_HEIGHT)
    m.attach('root')
    if i in BENCH:
        make_bench(i,m)
    if i in SUPPORTED:
        seat(m)
    if i==52:
        chest_machine(m)
    if i in BAR:
        grip_bar(m)
    if i in DB:
        dumbbells(m)
    if i in HANG or i==60:
        bar=ROW_BAR if i==60 else BAR_HEIGHT*Z
        stand(m,bar[0],bar[2],.69)
        grip_bar(m,'rail',.736,False)
        # The fixed bar belongs to the frame, independent of animated loads.
        for part in m.parts:
            if part.bone=='rail':
                part.verts+=bar
                part.bone='root'
        if i==13:
            m.attach('root')
            m.tube('band',bar-.178*Y,bar-.123*Y,.028)
            m.attach('loop')
            m.beam('band',v(-.01,-.074,-.065),v(-.01,.074,-.065),.047,.008,hint=X)
            for side in BOTH:
                m.attach('band'+str(side))
                m.beam('band',O,Z,.006,.042,hint=X)
    if i in DIP:
        for s in BOTH:
            y=s*(.321 if i==54 else .269)*Y
            a=y+.048*Z
            b=y+DIP_HEIGHT*Z
            m.beam('steel',a-.404*X,a+.433*X,.081,.069)
            for j in BOTH:
                dx=j*.329*X
                m.beam('frame',a+dx,b+dx,.047,.052)
                m.beam('rubber',a+dx-.071*X,a+dx+.071*X,.109,.092)
            m.tube('chrome',b-.336*X,b+.336*X,.018)
            m.tube('rubber',b-.161*X,b+.175*X,.024)
        m.beam('frame',v(.33,-.34,.045),v(.33,.34,.045),.066,.07)
    if i==50:
        box(m,1.315,.425,.535,.834)
    if i==51:
        box(m,.048,.319,.394,.58)
    if i==88:
        box(m,-.448,.424,.458,.83)
    return m

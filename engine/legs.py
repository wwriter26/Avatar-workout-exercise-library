"""Lower-body library. Distances in meters, cycle time in [0,1)."""
from math import pi, cos, sin, sqrt
import numpy as np

import body
from equipment import dumbbells
from geometry import X, Y, Z, O, Model, at, frame, along, rotate_y, unit, v, rad
from motion import FEMUR, TIBIA, UPPER, FORE, HIPS, GRIP, ik, yaw

SIDES = (1,-1)
DB = (18,25,33,35,37)
BACK = (16,20,32,41)
HINGES = (22,23,24,25,26,27,41)
OPEN = (11,21,30,31,34,36,38,44,106)
BARS = BACK + (19,22,23,24,26,27,28,29,43)


def smooth(t,a=0.,b=1.):
    return .5-.5*cos(pi*max(0,min(1,(t-a)/(b-a))))


def cycle(t):
    return smooth(t,.026,.48)-smooth(t,.53,.984)


def direction(angle):
    return v(sin(rad(angle)),0,cos(rad(angle)))


def segment(p, bone, a, b, forward):
    transform = along(b,a,forward)
    transform[:,3] = a
    p[bone] = transform


def torso(p, hip, lean, head=None, pelvis=None):
    if head is None: head = .6*lean
    p['pelvis'] = rotate_y(.4*lean if pelvis is None else pelvis,hip)
    p['spine'] = spine = rotate_y(lean,hip)
    p['neck'] = neck = rotate_y(.5*(lean+head),at(spine,Z*.516))
    p['head'] = rotate_y(head,at(neck,Z*.115+X*.012))


def leg(p, s, foot, knee=None, pole=X, twist=0):
    hip = at(p['pelvis'],s*HIPS*Y)
    ankle = foot[:,3]
    if knee is None:
        knee = ik(hip,ankle,pole,FEMUR,TIBIA)
    axis = yaw(O,s*twist)[:,1]
    segment(p,'thigh'+str(s),hip,knee,np.cross(axis,hip-knee))
    segment(p,'shin'+str(s),knee,ankle,np.cross(axis,knee-ankle))
    p['foot'+str(s)] = foot


def shoulder(p,s):
    return at(p['spine'],.493*Z+.191*s*Y)


def arm(p,s,wrist,palm=-Z,axis=Z,pole=-X,elbow=None):
    start = shoulder(p,s)
    if elbow is None:
        elbow = ik(start,wrist,pole,UPPER,FORE)
    facing = unit(palm-axis*np.dot(palm,axis))
    bend = wrist-elbow
    normal = unit(np.cross(elbow-start,bend))
    fallback = np.cross(bend,Y)
    hint = bend if np.linalg.norm(normal)>.01 else fallback
    segment(p,'arm'+str(s),start,elbow,hint)
    segment(p,'forearm'+str(s),elbow,wrist,np.cross(normal,bend) if np.linalg.norm(normal)>.01 else fallback)
    p['hand'+str(s)] = frame(wrist,facing,np.cross(axis,facing),axis)


def grasp(p,s,point,palm,axis,pole):
    wrist = point-.024*palm+.078*axis
    arm(p,s,wrist,palm,axis,pole)


def hang(p,s,offset=0,load=False,spread=.117):
    """Two straight arms, optionally holding neutral-grip weights."""
    axis = unit(v(-offset,-s*spread,.57))
    start = shoulder(p,s)
    wrist = start-(UPPER+FORE)*axis
    arm(p,s,wrist,-s*Y,axis,elbow=start-UPPER*axis)
    hand = p['hand'+str(s)]
    if load: p['weight'+str(s)] = frame(at(hand,GRIP),-s*Y,s*X,Z)


def balance(p,s,swing=0,spread=.18):
    d = unit(v(sin(rad(swing)),s*spread,-cos(rad(swing))))
    start = shoulder(p,s)
    arm(p,s,start+(UPPER+FORE)*d,-s*Y,-d,elbow=start+UPPER*d)


def high_bar(p):
    pos=at(p['spine'],v(-.094,0,.543))
    p['bar']=frame(pos)
    for s in SIDES:
        grasp(p,s,pos+s*.385*Y,X,-Z,v(-1,s*.35,-1))


def squat_chain(width,shin,thigh,flare,base=O):
    d=width*.23*(1-flare)-.014*flare
    ankle=base+v(0,width,.09)
    knee=ankle-d*Y+sqrt(TIBIA**2-d*d)*direction(shin)
    hip=knee-(knee[1]-HIPS)*Y+sqrt(FEMUR**2-(knee[1]-HIPS)**2)*direction(-thigh)
    return hip-HIPS*Y,knee,ankle


def squat(p,i,q,base=O):
    # Different stances and knee travel for a back rack, a box and a goblet.
    stance,shin,thigh,lean={
        16:(.17,29,95,34),17:(.206,33,101,23),18:(.142,26,90,29),
        19:(.17,33,94,19),20:(.215,9,86,34),21:(.164,24,88,28),
        44:(.161,31,89,27),106:(.14,30,86,32),
    }[i]
    hip,knee,ankle=squat_chain(stance,2+(shin-2)*q,2+(thigh-2)*q,q,base)
    torso(p,hip,lean*q)
    for s in SIDES:
        leg(p,s,yaw(ankle*v(1,s,1),s*12),knee*v(1,s,1),twist=10)
    if i in BACK:
        high_bar(p)
    if i==19:
        bar=at(p['spine'],v(.097,0,.545))
        p['bar']=frame(bar)
        for s in SIDES:
            grasp(p,s,bar+s*.027*Y,-Z,s*Y,v(1,s*.27,.2))
    if i==17:
        p['bell']=frame(at(p['spine'],v(.236,0,.323)))
        for s in SIDES:
            grasp(p,s,at(p['bell'],v(0,s*.087,.091)),-s*Y,-Z,v(.23,s*.18,-1))
    if i==18:
        for s in SIDES: hang(p,s,load=True,spread=.147)
    if i==21:
        for s in SIDES:
            a=shoulder(p,s)
            arm(p,s,a+(UPPER+FORE)*X,-Z,-X,elbow=a+UPPER*X)
    if i==44:
        for s in SIDES:
            target=at(p['spine'],v(.154,-.046*s,.405+s*.035))
            arm(p,s,target,-p['spine'][:,0],s*Y,v(.15,s*.22,-1))


def hinge(p,i,q):
    if i in (22,26,27): q=1-q
    stance,shin,thigh,lean,bar_x,bar_y= {
        22:(.139,14,70,58,.141,.26),
        23:(.136,3,40,69,.142,.25),
        24:(.134,-3,17,78,.152,.249),
        25:(.141,-3,17,78,.158,.196),
        26:(.35,10,72,45,.143,.165),
        27:(.133,25,81,41,.059,.339),
        41:(.14,0,31,75,0,0),
    }[i]
    hip,knee,ankle=squat_chain(stance,2+(shin-2)*q,2+(thigh-2)*q,q)
    # Keep straight-arm reach to the floor bar rather than floating its plates.
    def bottom(ang):
        a=hip+.493*direction(ang)+Y*.191
        wrist=v(bar_x+.024,bar_y,.225+.078)
        if i==27: wrist=v(bar_x,bar_y+.024,.225+.125+.078)
        return a[2]-wrist[2]-sqrt((UPPER+FORE)**2-((a-wrist)[:2]**2).sum())
    if i in (22,26,27):
        # Solve bottom torso angle once for this stance.
        bottom_hip,_,_=squat_chain(stance,shin,thigh,1.)
        normal=hip
        hip=bottom_hip
        lo,hi=1.,89.
        for _ in range(20):
            mid=(lo+hi)/2
            if bottom(mid)>0: lo=mid
            else: hi=mid
        lean=(lo+hi)*.5
        hip=normal
    torso(p,hip,lean*q,pelvis=lean*q*.72)
    for s in SIDES:
        twist=37 if i==26 else 8
        leg(p,s,yaw(ankle*v(1,s,1),s*twist),knee*v(1,s,1),twist=twist)
        if i==41: continue
        # Clear the front of the knee during transition.
        x=bar_x + (.043 if i in (22,26) else 0)*sin(pi*q)
        a=shoulder(p,s)
        d=v(x+.024,bar_y*s,0)-a*v(1,1,0)
        if i==27: d=v(x,(bar_y+.024)*s,0)-a*v(1,1,0)
        if i==25: d+=.056*X
        wrist=a+d-Z*sqrt((UPPER+FORE)**2-np.dot(d,d))
        elbow=a+(wrist-a)*UPPER/(UPPER+FORE)
        arm(p,s,wrist,(-s*Y if i==27 else -X),Z,elbow=elbow)
        grip=at(p['hand'+str(s)],GRIP)
        if i==25: p['weight'+str(s)]=frame(grip)
        else: p['bar']=frame(grip-s*bar_y*Y-(.125*Z if i==27 else O))
    if i==41: high_bar(p)


def barbell(m,i):
    m.attach('bar')
    if i==27:
        for s in SIDES:
            for sign in SIDES:
                m.tube('steel',v(.268*sign,0,0),v(.268*sign,.226*s,0),.017)
                m.tube('steel',v(.268*sign,.226*s,0),v(.122*sign,.339*s,0),.017)
                m.tube('steel',v(.122*sign,.339*s,0),v(.122*sign,.339*s,.125),.017)
            m.tube('chrome',v(-.122,.339*s,.125),v(.122,.339*s,.125),.015)
            m.tube('steel',v(-.122,.339*s,0),v(.122,.339*s,0),.017)
            m.tube('steel',v(0,.339*s,0),v(0,.75*s,0),.018)
    else:
        m.tube('chrome',-.825*Y,.825*Y,.015)
        if i in (28,29,43): m.tube('pad',-Y*.208,Y*.208,.051)
    for s in SIDES:
        axis=Y*s
        r=.225 if i in (22,26,27) else .157 if i in (28,29,43) else .186
        m.tube('steel',axis*.52,axis*.873,.024)
        m.tube('frame',axis*.485,axis*.531,.044)
        m.tube('rubber',axis*.53,axis*.597,r,steps=48)
        m.tube('frame',axis*.596,axis*.61,r*.867,steps=48)
        m.tube('rubber',axis*.609,axis*.618,r*.723,steps=48)
        m.tube('steel',axis*.617,axis*.644,.055)
        m.tube('accent',axis*.643,axis*.655,.036)


def goblet(m):
    m.attach('bell')
    m.oval('rubber',-.053*Z,(.091,.104,.096))
    for s in SIDES:
        m.tube('frame',v(0,s*.063,0),v(0,s*.087,.045),.015)
        m.tube('steel',v(0,s*.087,.04),v(0,s*.087,.146),.015)
        m.tube('steel',v(0,s*.087,.142),v(0,s*.058,.168),.015)
    m.tube('steel',v(0,-.064,.166),v(0,.064,.166),.015)


def forefoot(toe,angle):
    """Heel rotation about the forward edge of the sole."""
    r=rotate_y(angle)
    x=.2135 if angle>=0 else .095
    r[:,3]=toe-at(r,x*X-.09*Z)+(x-.209)*X
    return r


def lunge(p,i,t):
    s = -1 if t<.5 else 1
    u=(t*2)%1
    if i in (36,37):
        # Split stance keeps its rear support through the whole repetition.
        q=cycle(u)
        front=frame(v(.425,.117*s,.09))
        rear=forefoot(v(-.49 if i==37 else -.389,-.117*s,.286 if i==37 else 0),39+23*q)
        hip=v(.039-.025*q,0,.815-.297*q)
    else:
        # Step out, load the lead leg, then recover. A walking lunge
        # advances the trailing foot rather than stepping back.
        q=smooth(u,.10,.47)-smooth(u,.54,.9)
        step=smooth(u,0,.32)
        back=smooth(u,.68,1)
        span=step-back
        if i==35:
            s=-s
            front=frame(v(0,.117*s,.09))
            rear=forefoot(v(.209-.85*span,-.117*s,.086*sin(pi*span)),64*span)
            hip=v(-.421*q,0,.936-.418*q)
        else:
            advance=.85*back if i==34 else 0.
            toe=v(.209+advance,-.117*s,.116*sin(pi*back) if i==34 else 0.)
            rear=forefoot(toe,64*span)
            reach=step if i==34 else span
            front=frame(v(.85*reach,s*.117,.09+.127*sin(pi*reach)))
            hip=v(.425*(reach+(back if i==34 else 0)),0,.934-.418*q)
        # During swing let the stance leg constrain the hip path.
        for foot in (front,rear):
            d=foot[:,3]
            hip[2]=min(hip[2], d[2]+sqrt(max(.001,.851**2-(hip[0]-d[0])**2-.03**2)))
    torso(p,hip,6*q)
    leg(p,s,front,pole=X+.24*Z)
    leg(p,-s,rear,pole=X-.33*Z)
    if i==32: high_bar(p)
    for h in SIDES:
        if i in DB: hang(p,h,load=True)
        if i==34:
            wrist=hip+v(.036,.189*h,.113)
            arm(p,h,wrist,-Y*h,Z,v(-1,h*.6,0))
        if i==36: balance(p,h,25*q,.13+.7*q)
    if i==34:
        p['root'][0,3]=hip[0]
        for transform in p.values():
            transform[:,3] += X*(.85 if t>=.5 else 0.)


def step_up(p,t):
    s=-1 if t<.5 else 1
    q=cycle(t*2%1)
    # Start with the active foot on the step. The trailing foot rises after
    # the hips have moved over the box, then swings forward.
    hip=v(-.419+.419*smooth(q,.26,.88),0,.9404+.3496*q)
    torso(p,hip,12*(1-q))
    leg(p,s,frame(v(0,s*.111,.442)),pole=X+.3*Z)
    thigh=direction(5-95*q)
    knee=hip-HIPS*s*Y-FEMUR*thigh
    ankle=knee-TIBIA*direction(4+42*sin(pi*q))
    leg(p,-s,rotate_y(12*sin(pi*q),ankle),knee)
    for h in SIDES: balance(p,h,42*s*h*q)


def kick(p,t):
    q=cycle(t*2%1)
    active=-1 if t<.5 else 1
    hip=.479*Z
    torso(p,hip,74.6,82,76)
    for s in SIDES:
        a=86*q if s==active else 0
        knee=hip+s*.104*Y-sqrt(FEMUR**2-.017**2)*direction(a)
        ankle=knee-TIBIA*direction(90+a)
        leg(p,s,rotate_y(162+18*(a/86),ankle),knee)
        wrist=v(.555,.21*s,.037)
        arm(p,s,wrist,-Z,-X,v(-1,s*.15,0))


def bridge(p,i,t):
    q=cycle(t*2%1) if i==30 else cycle(t)
    s_active=-1 if t<.5 else 1
    # Shoulder blade contact is fixed on the bench or mat.
    if i==28:
        lean=-32-58*q
        contact=v(-.435,0,.407)+.111*direction(lean+90)
        hip=contact-.435*direction(lean)
        feet=.418
    else:
        lean=-90-26*q
        contact=v(-.479,0,.1302-.007*q)
        hip=contact-.479*direction(lean)
        feet=.387
    torso(p,hip,lean,-30-36*q if i==28 else -99.7+14.7*q,lean)
    if i!=30:
        # Seat the padded bar between the trunk and thigh. Both surfaces
        # support the pad as the hip angle opens.
        knee=ik(hip+HIPS*Y,v(feet,.128,.09),Z,FEMUR,TIBIA)
        normal=direction(lean+90)
        thigh_normal=unit(np.cross(knee-hip,Y))
        bisector=unit(normal+thigh_normal)
        bar=hip+.15*bisector/np.dot(normal,bisector)
        p['bar']=frame(bar)
    for s in SIDES:
        if i==30 and s!=s_active:
            knee=hip+HIPS*s*Y+FEMUR*direction(-22+7*q)
            ankle=knee+TIBIA*direction(113-7*q)
            leg(p,s,rotate_y(-60,ankle),knee)
        else: leg(p,s,frame(v(feet,s*.128,.09)),pole=Z)
        if i!=30: grasp(p,s,bar+.261*s*Y,-Z,-X,v(0,s*1.,-.45))
        else: arm(p,s,v(-.057,s*.365,.037),-Z,-X,v(0,s,-.14))


def monster(p,t):
    # Two diagonals forward and two back. The band follows both distal shins.
    phase=t*4
    feet=[]
    for s in SIDES:
        a=phase-(1 if s==1 else 0)
        f=(smooth(a)-smooth(a,2,3))
        feet.append(frame(v(.28*f,s*(.157+.115*sin(pi*f)),.09+.057*sin(pi*f))))
    hip=v(-.091+(feet[0][0,3]+feet[1][0,3])*.5,.041*sin(phase*pi),.791)
    torso(p,hip,22)
    for s,foot in zip(SIDES,feet):
        leg(p,s,foot,pole=X+.375*s*Y)
        arm(p,s,at(p['spine'],v(.226,.059*s,.372)),-s*Y,-Z,v(-.23,s*.24,-1))
    a,b=[at(p['shin'+str(s)],-.333*Z) for s in SIDES]
    y=unit(a-b)
    x=unit(np.cross(y,Z))
    z=np.cross(x,y)
    for s,end in zip(SIDES,(a,b)):
        p['loop'+str(s)]=frame(end,x,y,z)
    p['band']=frame((a+b)*.5,x,(a-b)*.5,z)


def swing_arms(p,s,angle,flex):
    """Elbow flexion leads the hand through a countermovement jump."""
    outward=.17*s
    upper=unit(v(sin(rad(angle)),outward,-cos(rad(angle))))
    fore=unit(v(sin(rad(angle+flex)),outward*.4,-cos(rad(angle+flex))))
    elbow=shoulder(p,s)+UPPER*upper
    arm(p,s,elbow+FORE*fore,-s*Y,-fore,elbow=elbow)


def box_jump(p,t):
    # Each phase owns the knee bend, arm reach and elbow angle together.
    # In flight the hips follow a parabola independent of knee tuck.
    def blend(a,b,u):
        return a+(b-a)*u

    def takeoff(air):
        pitch=23*smooth(air,.55,1)
        ankle=forefoot(.209*X,pitch)
        return ankle[:,3]-.09*Z,pitch

    def airborne(f,start,end,landing,peak,lift):
        offset,pitch=takeoff(1)
        begin=squat_chain(.14,2,2,0)[0]+start+offset
        finish=squat_chain(.14,2+28*landing,2+84*landing,landing)[0]+end
        hip=blend(begin,finish,f)+4*lift*f*(1-f)*Z
        q=peak*smooth(f,0,.58)-(peak-landing)*smooth(f,.58,1)
        feet=hip-squat_chain(.14,2+28*q,2+84*q,q)[0]
        return q,feet,pitch*(1-smooth(f,.04,.54))

    # Leaves the floor at 28%, catches on the box at 46%, then resets.
    top=v(.65,0,.377)
    pitch=0
    if t<.121:
        u=smooth(t,.008,.121)
        q,pos,angle,flex=.76*u,O,-44*u,8+16*u
    elif t<.28:
        u=smooth(t,.121,.28)
        q=.76*(1-u)
        pos,pitch=takeoff(u)
        angle,flex=-44+126*u,24+4*u
    elif t<.46:
        f=(t-.28)/.18
        q,pos,pitch=airborne(f,O,top,.45,.78,.315)
        u=smooth(f,.05,1)
        angle,flex=82-33*u,28+8*u
    elif t<.63:
        load=smooth(t,.46,.515)
        stand=smooth(t,.515,.63)
        q,pos=.45+.29*load-.74*stand,top
        angle,flex=49-9*load-40*stand,36+4*load-32*stand
    elif t<.752:
        dip=smooth(t,.63,.675)
        launch=smooth(t,.675,.752)
        offset,pitch=takeoff(launch)
        q,pos=.43*(dip-launch),top+offset
        angle,flex=-24*dip+57*launch,8+14*dip
    elif t<.9:
        f=(t-.752)/.148
        q,pos,pitch=airborne(f,top,O,.42,.65,.20)
        u=smooth(f)
        angle,flex=33+8*u,22+10*u
    else:
        load=smooth(t,.9,.937)
        stand=smooth(t,.937,.988)
        q,pos=.42+.27*load-.69*stand,O
        angle,flex=41-6*load-35*stand,32+6*load-30*stand

    squat(p,106,q,pos)
    for s in SIDES:
        foot=p['foot'+str(s)]
        foot[:,:3]=foot[:,:3]@rotate_y(pitch)[:,:3]
        swing_arms(p,s,angle,flex)


def jump(p,i,t):
    if i==106:
        return box_jump(p,t)
    q=1-smooth(t,.05,.32)+smooth(t,.68,.95)
    f=max(0,min(1,(t-.32)/.36))
    height=.812*f*(1-f)
    squat(p,i,q,Z*height)
    for s in SIDES:
        foot=p['foot'+str(s)]
        foot[:,:3]=foot[:,:3]@rotate_y(18*smooth(height,0,.19))[:,:3]


PRESS_BASE=v(0,0,.42)
RAIL=unit(X+Z)
PLANE=unit(Z-X)


def press(p,q):
    torso(p,PRESS_BASE,-48,-40,-32)
    ankle=PRESS_BASE+RAIL*(.836-.226*q)
    p['sled']=frame(ankle+.09*RAIL)
    for s in SIDES:
        leg(p,s,rotate_y(-135,ankle+s*.154*Y),pole=PLANE+.24*s*Y)
        grasp(p,s,v(-.157,s*.278,.347),-s*Y,Z,v(-1,s*.5,-.2))


def legpress(m):
    m.attach('root')
    m.beam('frame',v(-.645,0,.043),v(1.04,0,.043),.589,.085)
    m.beam('pad',v(-.093,0,.316),v(.193,0,.318),.431,.066)
    m.beam('steel',v(-.252,0,.057),v(-.252,0,.384),.117,.1)
    m.beam('frame',v(-.012,0,.086),v(.007,0,.307),.22,.105)
    back=PRESS_BASE-.151*direction(42)
    m.beam('frame',back-.051*direction(42),back+.765*direction(-48)-.051*direction(42),.175,.05)
    m.beam('pad',back,back+.75*direction(-48),.395,.084)
    for s in SIDES:
        a=v(-.157,s*.278,.347)
        m.tube('frame',v(-.064,s*.163,.3),a-.095*X,.022)
        m.tube('rubber',a-.094*X,a+.085*X,.016)
        rail=PRESS_BASE-.453*PLANE+s*.363*Y
        m.tube('chrome',rail+.022*RAIL,rail+1.123*RAIL,.026)
        m.beam('steel',rail+1.12*RAIL,v(.981,s*.329,.048),.064,.057)
        m.beam('frame',rail+.299*RAIL,rail+.04*RAIL,.061,.067)
        m.beam('frame',rail+.038*RAIL,v(.259,s*.233,.05),.058,.059)
        m.tube('rubber',rail+1.1*RAIL,rail+1.143*RAIL,.044)
    m.attach('sled')
    m.beam('frame',-.293*PLANE+.023*RAIL,.357*PLANE+.023*RAIL,.74,.05)
    m.beam('rubber',-.25*PLANE,.337*PLANE,.565,.012)
    for j in range(-5,8):
        a=PLANE*(j*.044)
        m.tube('trim',a-.276*Y,a+.276*Y,.008)
    for s in SIDES:
        support=-.453*PLANE+s*.363*Y
        m.tube('steel',support-.15*RAIL,support+.07*RAIL,.055)
        m.beam('steel',support,v(0,s*.33,0),.06,.058)
        stem=-.194*PLANE+s*.291*Y+.03*RAIL
        m.tube('chrome',stem,stem+s*.293*Y,.022)
        m.tube('rubber',stem+s*.112*Y,stem+s*.196*Y,.165,steps=40)
        m.tube('steel',stem+s*.194*Y,stem+s*.212*Y,.066)


def knee_flexion(p,i,t):
    if i==39:
        hip=.728*Z
        torso(p,hip,90,83,90)
        active=0
        q=cycle(t)
    else:
        hip=.943*Z
        torso(p,hip,32,23)
        active=-1 if t<.5 else 1
        q=cycle(t*2%1)
    for s in SIDES:
        if i==39:
            knee=hip+s*Y*HIPS-X*FEMUR
            a=90+107*q
            grasp(p,s,v(.738,s*.222,.391),-s*Y,-X,v(.72,s*.31,1))
        else:
            knee=hip+s*.087*Y-FEMUR*Z
            a=2+104*q if s==active else 0
            grasp(p,s,v(.618,s*.219,1.014),-s*Y,Z,v(-.63,s*.7,-1))
        ankle=knee-TIBIA*direction(a)
        leg(p,s,rotate_y(a+3 if i==39 else max(0,a-26),ankle),knee)
        if i==39 or s==active:
            p['lever']=rotate_y(a,knee-HIPS*s*Y)



def legcurl(m,i):
    m.attach('root')
    if i==39:
        pivot=v(-FEMUR,0,.728)
        bench_pad(m,.594,-.371,.578,.369)
        m.beam('pad',v(-.371,0,.590),v(.037,0,.590),.369,.053)
        for s in SIDES:
            a=v(.738,s*.222,.391)
            m.beam('steel',v(.451,s*.162,.537),a+.091*X,.036,.04)
            m.tube('rubber',a-.095*X,a+.105*X,.016)
            m.beam('frame',v(-.136,.216*s,.55),pivot+.216*s*Y,.043,.038)
            m.tube('steel',pivot+.182*s*Y,pivot+.263*s*Y,.049)
    else:
        pivot=v(0,0,.52)
        m.beam('frame',v(.238,0,.04),v(.671,0,.04),.475,.08)
        m.beam('steel',v(.248,0,.06),v(.221,0,.774),.067,.062)
        m.beam('pad',v(.118,0,.575),v(.144,0,.828),.346,.065)
        m.beam('frame',v(.209,0,.751),v(.593,0,.082),.061,.061)
        m.beam('steel',v(.587,0,.066),v(.631,0,.945),.061,.061)
        m.beam('steel',v(.584,-.22,.942),v(.584,.22,.942),.045,.04)
        for s in SIDES:
            a=v(.618,s*.219,1.014)
            m.tube('rubber',a-.1*Z,a+.084*Z,.016)
            m.beam('frame',v(.204,s*.199,.604),pivot+.199*s*Y,.04,.04)
            m.tube('steel',pivot+.173*s*Y,pivot+.232*s*Y,.045)
    m.attach('lever')
    roller=v(-.122,0,-.347)
    for sign in (SIDES if i==39 else (1,)):
        out=Y*sign*.242
        m.beam('frame',out,out+roller,.047,.045)
        m.tube('steel',out-.027*Y,out+.027*Y,.042)
        m.tube('accent',out-.032*Y,out+.032*Y,.021)
        m.tube('steel',roller+out,roller+Y*.014*sign,.017)
    m.tube('pad',roller+(.015 if i==40 else -.191)*Y,roller+Y*.191,.065)


def calf(p,i,q):
    angle=-12+45*q
    foot=forefoot(v(.209,0,.133),angle)
    if i==42:
        hip=.018*X+(foot[2,3]+.846)*Z
        torso(p,hip,2)
        p['yoke']=frame(hip-.018*X)
    else:
        hip=v(-.464,0,.635)
        torso(p,hip,12)
    for s in SIDES:
        d=foot.copy()
        d[:,3]+=s*(.122 if i==42 else .117)*Y
        leg(p,s,d,pole=X+.66*Z if i==43 else X)
        if i==42:
            grasp(p,s,hip+v(.226,s*.244,.446),-s*Y,-Z,v(0,s*.71,-1))
        else:
            knee=p['shin'+str(s)][:,3]
            bar=hip+.85*(knee-hip)-knee[1]*.85*Y+.12*Z
            p['bar']=frame(bar)
            grasp(p,s,bar+s*.257*Y,-Z,-X,v(-1,s*.34,-.2))


def calf_gear(m,i):
    m.attach('root')
    m.beam('frame',v(.09,0,.064),v(.271,0,.064),.468,.123)
    m.beam('rubber',v(.09,0,.127),v(.271,0,.127),.466,.012)
    if i==43:
        bench_pad(m,.516,-.665,-.223,.365)
    else:
        m.beam('frame',v(.437,0,.041),v(-.264,0,.041),.092,.076)
        m.beam('frame',v(.437,-.363,.041),v(.437,.363,.041),.063,.076)
        for s in SIDES:
            a=v(.431,.308*s,0)
            m.tube('chrome',a,a+Z*1.961,.026)
        m.attach('yoke')
        for s in SIDES:
            a=v(.431,.308*s,0)
            m.tube('steel',a+Z*.457,a+Z*.737,.053)
            m.beam('frame',a+Z*.632,v(-.105,s*.173,.632),.067,.061)
            m.beam('pad',v(-.102,s*.173,.603),v(.133,s*.173,.603),.139,.079)
            b=v(.244,s*.244,.446)
            m.tube('steel',v(.244,s*.261,.62),b-.08*Z,.014)
            m.tube('rubber',b+.073*Z,b-.093*Z,.019)


def bench_pad(m,height,x0,x1,width):
    m.attach('root')
    m.beam('pad',v(x0,0,height-.037),v(x1,0,height-.037),width,.074)
    m.beam('frame',v(x0,0,height-.091),v(x1,0,height-.091),width*.85,.045)
    for x in (x0+.076,x1-.076):
        m.beam('steel',v(x,0,.044),v(x,0,height-.093),.082,.07)
        m.beam('frame',v(x,-.245,.044),v(x,.245,.044),.094,.078)


def box(m,left,right,height):
    m.beam('frame',v(left,0,height*.5),v(right,0,height*.5),.615,height)
    m.beam('rubber',v(left,0,height-.02),v(right,0,height-.02),.62,.04)
    for s in SIDES:
        x=(left+right)/2
        m.beam('pad',v(x-.064,.308*s,.209),v(x+.064,.308*s,.209),.011,.028)
        m.beam('accent',v(left+.024,.308*s,height-.087),v(left+.082,.308*s,height-.087),.009,.009)


def model(i):
    m=Model()
    body.build(m,i in OPEN)
    m.attach('root')
    if i in BARS: barbell(m,i)
    if i in DB: dumbbells(m)
    if i==17: goblet(m)
    if i==20:
        m.attach('root')
        box(m,-.589,-.14,.418)
    if i==21:
        bench_pad(m,.375,-.548,-.116,.446)
        m.beam('frame',v(-.524,0,.333),v(-.604,0,.844),.394,.057)
    if i==28: bench_pad(m,.407,-.741,-.435,.71)
    if i==37: bench_pad(m,.286,-.692,-.416,.512)
    if i==38: box(m,-.157,.324,.352)
    if i==106: box(m,.493,.924,.377)
    if i==9: legpress(m)
    if i in (39,40): legcurl(m,i)
    if i in (42,43): calf_gear(m,i)
    if i==11:
        m.attach('band')
        for h in SIDES:
            m.beam('band',v(.059*h,-1,0),v(.059*h,1,0),.046,.005,hint=Z)
        for s in SIDES:
            m.attach('loop'+str(s))
            for a in range(0,180,18):
                def arc(d): return .059*v(cos(rad(d)),s*sin(rad(d)),0.)
                m.beam('band',arc(a),arc(a+18),.046,.005,hint=Z)
    return m


def pose(i,t):
    t=t%1.
    p={'root':frame(O)}
    q=cycle(t)
    if i in (16,17,18,19,20,21): squat(p,i,q)
    elif i in HINGES: hinge(p,i,q)
    elif 32<=i<=37: lunge(p,i,t)
    elif i==38: step_up(p,t)
    elif i==31: kick(p,t)
    elif i in (28,29,30): bridge(p,i,t)
    elif i==11: monster(p,t)
    elif i in (44,106): jump(p,i,t)
    elif i==9: press(p,q)
    elif i in (39,40):
        knee_flexion(p,i,t)
        if i==40 and t<.5:
            p['lever'][:,1]*=-1

    elif i in (42,43): calf(p,i,q)
    else: raise ValueError(i)
    return p

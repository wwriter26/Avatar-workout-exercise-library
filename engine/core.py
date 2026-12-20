"""Core, spinal extension, carry and conditioning motions. SI units, Z up."""
from math import cos, sin, pi, sqrt
import numpy as np
import body
from geometry import Model, X,Y,Z,O,at,along,compose,frame,rad,rotate_y,unit,v
from motion import UPPER,FORE,FEMUR,TIBIA,HIPS,GRIP,ik,lower_body,yaw

BOTH=(-1,1)
PULLEY=v(.81,0,1.77)


def wave(u):
    return .5-.5*cos(2*pi*u)


def ease(t,a,b):
    return .5-.5*cos(pi*min(1,max(0,(t-a)/(b-a))))


def support(m,x,h,length,width=.33):
    m.attach('root')
    m.beam('pad',v(x-length/2,0,h-.035),v(x+length/2,0,h-.035),width,.07,corner=.24)
    for s in BOTH:
        base=v(x+s*length*.36,0,.033)
        m.beam('steel',base,base+Z*(h-.07),.062,.06)
        m.beam('frame',base-.21*Y,base+.21*Y,.071,.062)
        for d in BOTH:
            tip=base+d*.215*Y
            m.beam('rubber',tip,tip-d*.045*Y,.088,.066)


def bell(m,name):
    m.attach(name)
    # Grip centered on origin, hanging mass behind the handle along local -Z.
    m.tube('steel',-Y*.081,Y*.081,.017)
    for s in BOTH:
        a=.078*s*Y
        b=.088*s*Y-.061*Z
        m.tube('frame',a,b,.018)
        m.oval('frame',a,(.018,.018,.018))
        m.oval('frame',b,(.018,.018,.018))
        m.tube('frame',b,.045*s*Y-.112*Z,.018)
    m.oval('rubber',-Z*.166,(.094,.094,.091),resolution=32)
    m.tube('accent',-Z*.25,-Z*.24,.055)
    m.tube('frame',-Z*.256,-Z*.248,.056)


def line(p,name,a,b):
    p[name]=along(a,b,Y)
    p[name][:,2]*=np.linalg.norm(b-a)


def model(i):
    m=Model()
    body.build(m,i not in (8,95,101,103,104,105))
    m.attach('root')
    if i==92:
        # Keep the open thumb in the plane of the palm and fingertips.
        for part in m.parts:
            if part.bone.startswith('hand'):
                x=part.verts[:,0]
                np.minimum(x,.022+.044*part.verts[:,2],out=x)
    if i==8:
        bell(m,'bell')
    if i==64:
        base=v(-.52,0,.035)
        m.beam('frame',base-.22*X,base+.71*X,.079,.07)
        for w in (-.69,.145):
            m.beam('rubber',v(w,-.29,.04),v(w,.29,.04),.093,.08)
        m.beam('steel',base,base+.51*Z,.073,.065)
        m.beam('frame',base+.639*X,base+.495*Z,.078,.075)
        m.beam('frame',base+.24*Z,base+.36*X+.521*Z,.072,.079)
        axis=rotate_y(45)
        hip=v(0,0,.878)
        for s in BOTH:
            a=hip+.087*s*Y-.114*axis[:,0]
            # Under the thighs, ventral side is forward and down.
            a+=.255*axis[:,0]
            m.beam('pad',a-.34*axis[:,2],a-.079*axis[:,2],.167,.087,corner=.32)
        ankle=hip-axis[:,2]*(FEMUR+TIBIA)
        b=ankle-axis[:,2]*.11
        m.beam('frame',b-axis[:,0]*.103,b+axis[:,0]*.249,.41,.04)
        a=ankle+.088*axis[:,2]-.113*axis[:,0]
        m.tube('rubber',a-.218*Y,a+.218*Y,.068)
        m.beam('steel',a,b,.049,.049)
        m.beam('frame',b,base,.074,.055)
    elif i==92:
        support(m,.249,.441,.402,.44)
    elif i==94:
        c=v(-.119,0,.299)
        m.oval('steel',c,(.30,.30,.30),resolution=64)
        for z in np.arange(-.225,.24,.047):
            r=sqrt(.3**2-z*z)+.001
            m.tube('frame',c+Z*(z-.0014),c+Z*(z+.0014),r,steps=64)
    elif i==95:
        b=v(1.04,0,.044)
        m.beam('frame',b-.34*Y,b+.34*Y,.19,.088)
        for s in BOTH:
            a=b+s*.14*Y
            m.beam('steel',a,a+1.78*Z,.047,.055)
        m.beam('frame',b+1.76*Z,PULLEY,.328,.081)
        m.tube('rubber',PULLEY-.038*Y,PULLEY+.038*Y,.063)
        m.tube('steel',PULLEY-.042*Y,PULLEY+.042*Y,.044)
        for k in range(6):
            a=b+(.068+.027*k)*Z
            m.beam('frame',a-.119*Y,a+.119*Y,.15,.025)
        m.attach('load')
        for k in range(4):
            a=b+(.232+.027*k)*Z
            m.beam('pad',a-.119*Y,a+.119*Y,.152,.025)
        m.attach('wire')
        m.tube('chrome',O,Z,.004)
        for sign in BOTH:
            m.attach('rope'+str(sign))
            m.tube('rubber',O,Z,.015)
            m.tube('steel',-.047*Z,.037*Z,.025)
    elif i==100:
        support(m,-.272,.414,1.16,.304)
    elif i==101:
        support(m,.04,.497,.477,.385)
        hub=.602*Z
        m.attach('root')
        m.tube('steel',hub-.319*Y,hub+.319*Y,.042)
        for s in BOTH:
            a=hub+.293*s*Y
            m.beam('frame',a,a-.561*Z,.052,.053)
            m.beam('steel',a-.56*Z,a-.56*Z+.526*X,.054,.058)
            m.tube('accent',a-.032*Y,a+.032*Y,.062)
            m.beam('frame',a+.423*X,a+.423*X-.56*Z,.057,.057)
            m.tube('steel',a+.423*X-.035*Y,a+.423*X+.035*Y,.046)
            m.attach('roller')
            tip=.096*X-.345*Z
            m.beam('frame',s*.293*Y,s*.293*Y+tip,.037,.042)
            m.attach('arms')
            b=v(.172,.293*s,.205)
            pad=b-.071*Z
            m.beam('frame',s*.293*Y,pad-.04*Z,.048,.05)
            m.beam('pad',pad-.105*X,pad+.075*X,.127,.059,corner=.31)
            m.beam('steel',pad+.084*X-.037*Z,b+.103*X+.246*Z,.042,.038)
            h=b+.103*X+.246*Z
            m.tube('rubber',h-.088*s*Y,h+.047*s*Y,.019)
            m.attach('root')
            b=v(.48,0,.045)
            m.beam('frame',b-.35*Y,b+.35*Y,.085,.082)
        m.attach('roller')
        m.tube('pad',tip-.223*Y,tip+.223*Y,.073)
        m.tube('steel',tip-.303*Y,tip+.303*Y,.021)
    elif i==103:
        for s in BOTH:
            bell(m,'weight'+str(s))
    elif i==104:
        for s in BOTH:
            m.attach('weight'+str(s))
            m.tube('chrome',-.119*X,.119*X,.016)
            m.beam('frame',-.327*X-.166*Z,.327*X-.166*Z,.046,.06)
            for d in BOTH:
                a=d*.109*X
                m.beam('steel',a,a-.17*Z,.032,.03)
                b=.28*d*X-.166*Z
                m.tube('rubber',b-.056*X,b+.056*X,.121)
                m.tube('chrome',b-.07*X,b+.07*X,.024)
    elif i==105:
        m.attach('root')
        b=v(.985,0,.042)
        for s in BOTH:
            a=b+s*.262*Y
            m.beam('frame',a-.33*X,a+.51*X,.072,.084)
            m.beam('steel',a+.51*X,a+.606*X+.066*Z,.072,.064)
            m.tube('frame',a-.274*X,a-.274*X+1.137*Z,.027)
            m.tube('rubber',a-.274*X+.775*Z,a-.274*X+1.151*Z,.032)
        for delta in (-.156,.385):
            m.beam('frame',b+delta*X-.262*Y,b+delta*X+.262*Y,.078,.063)
        a=b+.118*X
        m.beam('frame',a-.275*X,a+.275*X,.076,.076)
        m.tube('chrome',a,a+.63*Z,.025)
        for h in range(4):
            m.tube('rubber',a+(.045+.048*h)*Z,a+(.09+.048*h)*Z,.196,steps=40)
    return m

def limb(a,b,hint):
    return along(a,a+unit(a-b),hint)


def torso(p,c,lean,roll=0,chin=0,pelvis=None):
    p['pelvis']=rotate_y(lean if pelvis is None else pelvis,c)
    back=compose(rotate_y(lean,c),yaw(O,roll))
    p['spine']=back
    p['neck']=compose(back,rotate_y(chin,Z*.516))
    p['head']=compose(p['neck'],rotate_y(chin*.4,Z*.115+X*.012))


def leg(p,s,knee,ankle,foot,hint=None):
    hip=at(p['pelvis'],s*HIPS*Y)
    for name,a,b in [('thigh',hip,knee),('shin',knee,ankle)]:
        forward=np.cross(Y,a-b) if hint is None else hint
        p[name+str(s)]=limb(a,b,forward)
    p['foot'+str(s)]=foot.copy()
    p['foot'+str(s)][:,3]=ankle


def planted(p,s,ankle,foot,pole=Z):
    h=at(p['pelvis'],HIPS*s*Y)
    leg(p,s,ik(h,ankle,pole,FEMUR,TIBIA),ankle,foot)


def step(p,s,thigh,shin,shoe):
    h=at(p['pelvis'],HIPS*s*Y)
    k=h-FEMUR*rotate_y(thigh)[:,2]
    a=k-TIBIA*rotate_y(shin)[:,2]
    leg(p,s,k,a,rotate_y(shoe))


def arm(p,s,wrist,pole,handdir=None,palm=None):
    b=p['spine']
    shoulder=at(b,.493*Z+.191*s*Y)
    elbow=ik(shoulder,wrist,pole,UPPER,FORE)
    ext=unit(wrist-elbow)
    upper=unit(elbow-shoulder)
    normal=unit(np.cross(upper,ext))
    p['arm'+str(s)]=limb(shoulder,elbow,np.cross(normal,upper))
    p['forearm'+str(s)]=limb(elbow,wrist,np.cross(normal,ext))
    fwd=ext if handdir is None else handdir
    hand=along(wrist,wrist-unit(fwd),palm if palm is not None else -s*Y)
    p['hand'+str(s)]=hand
    return at(hand,GRIP)


def reach(p,s,d,pole,**kw):
    return arm(p,s,at(p['spine'],Z*.493+s*.191*Y)+.580*unit(d),pole,**kw)


def folded(p,s):
    b=p['spine']
    arm(p,s,at(b,v(.175,-s*.085,.42+.032*s)), b[:,0]-.74*b[:,2]+s*.31*b[:,1],
        handdir=-s*b[:,1],palm=-b[:,0])


def ears(p,s,curl=0):
    b=p['spine']
    target=at(p['neck'],v(.081,s*.119,.103))
    pole=(1-curl)*(.69*b[:,0]+s*b[:,1]+.12*b[:,2])+curl*(b[:,0]+s*.15*b[:,1]-b[:,2])
    return arm(p,s,target,pole,
               handdir=b[:,2]-.42*b[:,0],palm=-s*b[:,1])


def floor_core(i,t,p):
    s1=-1 if t<.5 else 1
    q=wave(t*2) if i in (92,93,97,102) else wave(t)
    lean=-90+q*23
    twist=0
    h=.12
    origin=O
    if i==94:
        # Roll a short distance along the curved support and keep the feet fixed.
        h=0
        origin=v(-.119,0,.299)+.431*rotate_y(16+21*q)[:,2]
        lean=-99+35*q
    if i==96:
        h=.100
        lean=-43
        twist=-56*sin(t*2*pi)
    if i in (92,93,102):
        lean=-90+(31*q if i!=102 else 19+14*q)
        twist=-s1*36*q
    if i==97:
        lean=-90
    if i==100:
        lean=-90
        h=.53
    base=-26 if i==96 else (-82+21*q if i==94 else -82)
    torso(p,origin+h*Z,lean,twist,10+q*7 if i not in (97,100) else 7,pelvis=base)
    b=p['spine']
    for s in BOTH:
        side=s*Y
        if i==92:
            step(p,s,-169,-89,-77)
        elif i==93 and s==-s1:
            a=v(.52-.29*q,.119*s,.09+.315*q)
            planted(p,s,a,rotate_y(-23*q))
        elif i in (97,102):
            k=q if s==-s1 else 0
            if i==97:
                step(p,s,-177+78*k,-91-2*k,-11-52*k)
            else:
                far=q if s==s1 else 0
                step(p,s,-177-23*k+75*far,-91+49*k-2*far,-19-44*far)
        elif i==100:
            step(p,s,-95-85*q,-91-85*q,-27-58*q)
        else:
            a=v(.46 if i==94 else .63 if i==96 else .521,.119*s,.09)
            planted(p,s,a,rotate_y(0),X if i==94 else Z)

        if i==92 and s!=s1:
            arm(p,s,v(-.012,s*.333,.022),side+.26*Z,handdir=X-.044*Z,palm=-Z)
        elif i in (91,92,93,102):
            ears(p,s,q if i!=91 and s==s1 else 0)
        elif i==94:
            folded(p,s)
        elif i==96:
            arm(p,s,at(b,.408*Z+.521*X+.042*s*Y),side-Z,
                handdir=b[:,0],palm=-side)
        elif i==97:
            theta=rad(86*q if s==s1 else 0)
            reach(p,s,Z*cos(theta)-X*sin(theta),-Z-.45*X+s*.22*Y,palm=-side)
        elif i==100:
            arm(p,s,v(-.011,s*.113,h-.069),side+Z*.111,handdir=X,palm=Z)


def back_extension(i,t,p):
    if i==64:
        q=wave(t)
        torso(p,.878*Z,98-53*q,pelvis=45)
        for s in BOTH:
            step(p,s,45,45,45)
            folded(p,s)
    else:
        q=ease(t,.025,.29)-ease(t,.69,.975)
        # Shift the contact from the chest to the front of the pelvis.
        h=max(.09923, .13542-.088*q, .11184-.0215*q)
        torso(p,h*Z,90-12*q,chin=-3,pelvis=90)
        for s in BOTH:
            step(p,s,90+10*q,90+13*q,13.2+11.8*q)
            reach(p,s,X+.12*Y*s+(.402*q-.157)*Z,-Y*s-.3*Z,palm=-Z)


def side_bridge(t,p):
    s=-1 if t<.5 else 1
    q=ease((2*t)%1,.045,.395)-ease((2*t)%1,.59,.948)
    # Rib cage and pelvis share a longitudinal plane. The outer edge
    # of the lower shoe and the supporting elbow define the two ends.
    right=-Y
    up=-s*Z
    long=s*X
    h=.201+.187*q
    distance=sqrt((FEMUR+TIBIA)**2-(h-HIPS-.056)**2)
    c=Z*h+s*X*(distance-.76)
    elbow=.57*long+.048*Z
    delta=ik(c,elbow,Z,sqrt(.493**2+.191**2),UPPER)-c
    tilt=np.arctan2(delta[2],np.dot(delta,long))+np.arctan2(.191,.493)
    spine=frame(c,right,up*cos(tilt)+s*long*sin(tilt),long*cos(tilt)+Z*sin(tilt))
    p.update(spine=spine,pelvis=frame(c,right,up,long))
    p['neck']=compose(spine,rotate_y(-4,Z*.516))
    p['head']=compose(p['neck'],rotate_y(0,Z*.115+.012*X))
    for k in BOTH:
        hip=at(p['pelvis'],Y*k*HIPS)
        a=-.76*long+Z*(.056 if k==s else .168)
        a[0]=hip[0]-s*sqrt((FEMUR+TIBIA)**2-(hip[2]-a[2])**2)
        d=unit(a-hip)
        leg(p,k,hip+FEMUR*d,a,frame(a,right,up,long),right)
        if k==s:
            shoulder=at(spine,.493*Z+.191*k*Y)
            elbow=.57*long+.048*Z
            # Solve the upper-body pitch exactly for a level forearm.
            r=unit(elbow-shoulder)
            elbow=shoulder+r*UPPER
            wrist=elbow-Y*FORE
            p['arm'+str(k)]=limb(shoulder,elbow,-Y)
            p['forearm'+str(k)]=limb(elbow,wrist,Z)
            p['hand'+str(k)]=along(wrist,wrist+Y,-Z)
        else:
            arm(p,k,c+Z*.186-.04*Y,long*.33+Z,handdir=-long,palm=-Z)


def machine(i,t,p):
    q=wave(t)
    if i==95:
        c=v(-.118,0,.472)
        torso(p,c,27+42*q,chin=9+8*q,pelvis=11)
        grips=[]
        for s in BOTH:
            step(p,s,-10,90,164)
            # The rope splits in front of the forehead. Keep the grips outside
            # the temples even when the head turns down at full flexion.
            head=p['head']
            g=at(head,.106*Z)+v(.135,.138*s,.005)
            direction=unit(PULLEY-g+.138*s*Y)
            palm=-s*Y
            wrist=g-GRIP[0]*palm+GRIP[2]*direction
            grips.append(arm(p,s,wrist,p['spine'][:,0]-.62*p['spine'][:,2]+s*.32*Y,
                             handdir=direction,palm=palm))
        center=np.mean(grips,axis=0)
        end=center+sqrt(.38**2-.138**2)*unit(PULLEY-center)
        for s,g in zip(BOTH,grips):
            line(p,'rope'+str(s),g,end)
        line(p,'wire',end,PULLEY)
        p['load']=frame(Z*(np.linalg.norm(end-PULLEY)-.426)*.47)
    else:
        c=Z*.602
        torso(p,c,-6+43*q,pelvis=-4)
        p['roller']=rotate_y(4-39*q,c+X*FEMUR)
        p['arms']=p['spine']
        b=p['spine']
        for s in BOTH:
            step(p,s,-90,4-39*q,7-39*q)
            g=at(b,v(.275,.264*s,.451))
            d=unit(.37*b[:,0]+b[:,2])
            palm=unit(b[:,0]-.37*b[:,2])
            wrist=g-.078*d-.024*palm
            arm(p,s,wrist,-b[:,2]+s*.24*Y,d,palm)

def swing(t,p):
    u=(2*t)%1
    s1=-1 if t<.5 else 1
    a=ease(u,.038,.375)-ease(u,.56,.98)
    bell=ease(u,.072,.458)-ease(u,.529,.956)
    c=v(-.265*(1-a),0,.827+.102*a)
    torso(p,c,56*(1-a),chin=-22*(1-a),pelvis=21*(1-a))
    for s in BOTH:
        side=s*Y
        planted(p,s,v(0,.233*s,.09),yaw(O,14*s),X+side*.35)
        if s==s1:
            arc=rad(-27+113*bell)
            d=unit(v(sin(arc),-s*.279,-cos(arc)))
            g=reach(p,s,d,-X-Z*.25,handdir=d,palm=unit(X*cos(arc)+Z*sin(arc)))
            p['bell']=along(g,g-unit(d-Z*.12),X*cos(arc)+Z*sin(arc))
        else:
            reach(p,s,v(-.77+.97*a,s*.43,-.72),-X,palm=-side)


def thruster(t,p):
    load=1-ease(t,.03,.34)+ease(t,.665,.97)
    lift=ease(t,.228,.447)-ease(t,.525,.718)
    c=lower_body('squat',load,p)
    torso(p,c,load*27,chin=-8*load,pelvis=load*8)
    b=p['spine']
    for s in BOTH:
        side=s*Y
        shoulder=at(b,.493*Z+side*.191)
        target=shoulder+(.156-.146*lift)*X+(.035+.015*lift)*side+(.051+.525*lift)*Z
        d=unit(Z+.11*X)
        palm=-side
        g=arm(p,s,target,X*.34+side*.45-Z,d,palm)
        # Handle runs fore-aft. Each bell rests along the outer forearm.
        vertical=unit(Z-.81*side)
        p['weight'+str(s)]=frame(g,unit(np.cross(X,vertical)),X,vertical)


def moving(i,t,p):
    sled=i==105
    stride=.395 if sled else .421
    dx=2*stride*t
    p['root']=frame(dx*X)
    c=v(dx,0,(.799 if sled else .908)-(.009 if sled else .033)*cos(t*4*pi))
    torso(p,c,45 if sled else 3,chin=-13 if sled else 0,pelvis=22 if sled else 0)
    for s in BOTH:
        u=(t+(.5 if s==1 else 0))%1
        # Constant horizontal speed during stance, swing path with continuous return.
        w=max(0,u-.5)*2
        step_x=stride*(.5-2*u+(2*w-sin(w*2*pi)/pi))
        height=.09+(.165 if sled else .097)*sin(w*pi)**2
        a=v(dx+step_x-(.157 if sled else 0),s*.123,height)
        planted(p,s,a,rotate_y(16*sin(w*pi)**2),X)
        if sled:
            g=v(.711+dx,.262*s,1.046)
            arm(p,s,g-X*.078+.024*s*Y,-Z+s*.21*Y,X,-s*Y)
        else:
            g=reach(p,s,v(-.052*sin(2*pi*u),.216*s,-1),-X,palm=-s*Y)
            p['weight'+str(s)]=frame(g)


def climber(t,p):
    # Fixed palms under shoulders. Alternating knee drives stay clear of the floor.
    c=v(0,0,.532)
    torso(p,c,81,chin=-12,pelvis=72)
    for s in BOTH:
        phase=t+(.5 if s==1 else 0)
        # Short toe contact at the extended leg; rapid switch under the torso.
        q=ease(abs((phase%1)-.5),.132,.49)
        side=s*Y
        a=v(-.759+.735*q,.125*s,.224+.148*q)
        planted(p,s,a,rotate_y(82-44*q),X-Z*.9)
        arm(p,s,v(.477,.208*s,.043),-X+side*.2,X,-Z)


def pose(i,t):
    p={'root':frame(O)}
    if i in (64,65):
        back_extension(i,t,p)
    elif i==90:
        side_bridge(t,p)
    elif i in (95,101):
        machine(i,t,p)
    elif i==8:
        swing(t,p)
    elif i==103:
        thruster(t,p)
    elif i in (104,105):
        moving(i,t,p)
    elif i==98:
        climber(t,p)
    else:
        floor_core(i,t,p)
    return p

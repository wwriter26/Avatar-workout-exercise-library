"""Trunk flexion, anti-rotation, rotation, rollout and suspension variations."""
from posture import *
import core,press
from equipment import dumbbells

ROLL={568,571,572,573}
HANG={596,597,639}
PULL={593,627,633,640}
BELLS={569,575,590,600,601,602}
PLATES={611,614,637}
DECLINE={587,588,589}
TOWER={577:v(-1.1,0,1.42),580:v(-.68,.38,1.91),581:v(1.25,0,.16),582:v(-.42,1.19,.98),
       583:v(-.57,0,1.85),610:v(0,-.98,1.89),612:v(.28,-1.16,1.24),613:v(.28,-1.16,1.24),
       628:v(0,-1.06,.14),629:v(0,-1.06,1.986),630:v(1.04,0,2.18),638:v(-1.19,0,.11)}
SIDE={609,623,636,641}


def model(i):
    if i in HANG:return press.model(59 if i==596 else 99)
    if i in (604,618):return core.model(95)
    if i==616:return press.model(15)
    m=Model()
    body.build(m,i==581 or i not in ROLL|BELLS|set(TOWER)|PLATES|{574,589,591,594,605,615,620,621,622,626,632,636})
    m.attach('root')
    if i in ROLL:
        bar(m,'wheel',.48 if i==568 else 1.17,.102 if i==568 else .19)
        if i==573:support(m,-.08,.32,.731,.49)
    if i in TOWER:
        pulley(m,TOWER[i])
        cable(m)
        if i in (577,580,583,630,638):
            for s in BOTH:cable(m,'rope'+str(s),'band' if i==638 else 'rubber',.014)
    if i==581:
        for s in BOTH:
            m.attach('shin'+str(s))
            m.tube('pad',-.403*Z,-.35*Z,.052)
            m.attach('root')
            cable(m,'link'+str(s))
    if i==577:
        from geometry import grid
        m.attach('ball')
        m.tube('rubber',-.025*Z,O,.309,steps=48)
        u,t=np.meshgrid(np.arange(48)*2*pi/48,np.linspace(0,pi/2,24))
        dome=np.stack((np.cos(t)*np.cos(u),np.cos(t)*np.sin(u),np.sin(t)),axis=-1)
        m.surface('steel',grid(dome*v(.294,.294,.212),dome,True))
    elif i in (582,586,593,636):ball(m,.242 if i==586 else .295)
    if i in (583,594,620,621,622):support(m,-.235,.414,.99)
    if i in (594,621,622):
        for s in BOTH:
            front=.028 if i==594 else -.122
            m.tube('rubber',v(front-.118,.212*s,.405),v(front+.118,.212*s,.405),.019)
            for k in BOTH:
                a=v(front+.118*k,.212*s,.405)
                m.tube('steel',a,a-.082*s*Y-.042*Z,.014)
    if i==641:support(m,.57,.253,.32,.45)
    if i in DECLINE:
        m.attach('root')
        d=rotate_y(-19)[:,0]
        a=Z*.475
        m.beam('pad',a-.854*d,a+.798*d,.344,.075,corner=.2)
        for s in BOTH:
            b=a+.55*s*d
            m.beam('frame',b,v(b[0],0,.033),.052,.056)
            b=v(b[0],0,.033)
            m.beam('frame',b-.245*Y,b+.245*Y,.067,.061)
        b=a+.628*d+.194*Z if i!=589 else at(rotate_y(-19,.513*Z),v(-.859,0,.14))
        m.tube('rubber',b-.29*Y,b+.29*Y,.049 if i!=589 else .019)
        m.beam('steel',b,a-.81*d if i==589 else b-.216*Z,.038,.045)
    if i in (574,615,620,625):bar(m,r=.091 if i!=625 else .159)
    if i==625:
        m.attach('root')
        for s in BOTH:
            a=v(.18,.445*s,.035)
            m.beam('frame',a-.29*X,a+.29*X,.081,.067)
            m.tube('chrome',a,a+1.43*Z,.019)
    if i in PLATES:
        m.attach('plate')
        m.tube('rubber',-.024*X,.024*X,.15)
        m.tube('steel',-.028*X,.028*X,.05)
    if i in BELLS:
        core.bell(m,'bell')
        if i==590:core.bell(m,'low')
    if i==608:
        ball(m,.113)
        helper=Model()
        body.build(helper,True)
        for part in helper.parts:
            part.bone='partner'+part.bone
            if part.material not in ('shoe','sole','skin','face'):part.material='suit'
        m.parts.extend(helper.parts)
    if i==626:dumbbells(m)
    if i in (591,636):
        m.attach('db')
        m.tube('chrome',-.107*Y,.107*Y,.015)
        for s in BOTH:m.tube('rubber',.065*s*Y,.126*s*Y,.072)
    if i==605:
        m.attach('root')
        m.tube('rubber',v(1.57,-.21,.044),v(1.57,.21,.044),.045)
        m.attach('lever')
        m.tube('chrome',O,2.018*Z,.017)
        m.tube('rubber',1.66*Z,1.73*Z,.14)
    if i in (632,633):
        m.attach('root')
        a=2.13*Z+(.993 if i==632 else -.74)*X
        m.tube('frame',a-.69*Y,a+.69*Y,.026)
        for s in BOTH:
            b=a+.65*s*Y
            m.tube('steel',b,b-2.13*Z,.027)
            cable(m,'strap'+str(s),'band',.012)
            m.attach('root')
    if i==642:
        for s in BOTH:cable(m,'loop'+str(s),'band',.016)
    if i==603:
        m.attach('root')
        m.beam('pad',v(-.149,0,.96),v(-.149,0,1.55),.328,.079)
        for s in BOTH:
            a=v(-.1,s*.216,.038)
            m.beam('frame',a-.16*X,a+.587*X,.067,.067)
            m.beam('frame',a,a+1.24*Z,.05,.052)
            b=v(0,s*.216,1.239)
            m.beam('pad',b-.084*X,b+.33*X,.122,.067)
            m.tube('steel',b+.28*X,b+.28*X+.192*Z,.019)
    return m


def roller(i,q,p):
    h=.32 if i==573 else 0
    r=.102 if i==568 else .19
    width=.096 if i==568 else .233
    if i==571:
        angle=36+35*q
        c=v(-.7,0,.211)+.851*rotate_y(angle)[:,2]
    else:
        angle=14+59*q
        c=Z*(h+.05)+FEMUR*rotate_y(angle)[:,2]
    lean=118-32*q if i==571 else 108-10*q if i==573 else 82+3*q
    chest(p,c,lean,head=-9,pelvis=angle)
    for s in BOTH:
        if i==571:freeleg(p,s,-angle,-angle,77)
        else:step(p,s,angle,90,165)
    a=joint(p,1)
    delta=r+.058-a[2]
    span=sqrt(max(.005,.578**2-(width-.191)**2-delta**2))
    x=a[0]+span+.052
    p['wheel']=rotate_y(x*57.296/r,v(x,0,r))
    for s in BOTH:grip(p,s,v(x,s*width,r),X-Z,-X-Z,-X+Z)


def raised(i,t,q,p,active):
    if i in HANG:
        press.hang_pose(59 if i==596 else 99,p,q if i!=639 else 0)
        for s in BOTH:
            if i==596: freeleg(p,s,8+117*q,-79+108*q,7)
            elif i==597: freeleg(p,s,15+138*q,-30+174*q,-28-79*q)
            else:
                k=wave(2*t) if s==active else 0
                freeleg(p,s,5+104*k,-9+20*k,24)
        return
    if i==603:
        chest(p,Z*(1.13+.035*q),-5,pelvis=-16*q)
        for s in BOTH:
            freeleg(p,s,4+111*q,-19+31*q,8)
            wrist(p,s,v(.249,.216*s,1.316),-X-.24*Z,X,-s*Y)
    elif i==642:
        standing(p)
        for s in BOTH:
            if s==active:plant(p,s,v(.39*q,s*.135,.09+.406*q),3*q)
            extend(p,s,-Z+.14*s*Y+X*(.19*s*active*q))
        a,b=[at(p['foot'+str(s)],v(.124,0,-.04)) for s in BOTH]
        for s in BOTH:
            loop=along(a+s*.039*X,b+s*.039*X,X)
            loop[:,2]*=np.linalg.norm(b-a)
            p['loop'+str(s)]=loop


def support_work(i,t,q,p,active):
    if i==640:
        hip=v(0,0,.474)
        chest(p,hip,81,head=-17,pelvis=80)
        for s in BOTH:
            k=q if s==active else 0
            freeleg(p,s,-88*k,-90-3*k,163-77*k)
            a=joint(p,s)
            if s==-active:
                ang=rad(87*q)
                wrist(p,s,a+(.494+.086*q)*(sin(ang)*X-cos(ang)*Z),-X+.22*s*Y,X,-Z)
            else:wrist(p,s,v(.49,.191*s,.025),-X,X,-Z)
        return
    if i==627:
        chest(p,.316*Z,84,head=-9,pelvis=83)
        for s in BOTH:
            k=wave(t*2) if s==active else 0
            elbow=v(.477,.203*s,.052)
            wrist(p,s,elbow+FORE*X,-Z-X,X,-Z)
            h=joint(p,s,'leg')
            a=v(-.836+.845*k,s*(.131+.259*k),.226+.062*k)
            knee=ik(h,a,X+.96*s*Y-.57*Z,FEMUR,TIBIA)
            leg(p,s,knee,a,rotate_y(83-47*k),-Z)
        return
    if i==616:
        press.prone(15,p,wave(min(t*2,1)))
        a=90*wave(max(0,2*t-1))
        if not a:return
        # Keep the toes and loaded palm in the same coordinates as the push-up.
        start=p['hand1']
        delta=start[:,3]-joint(p,1)
        c=p['pelvis'][:,3].copy()+Z*.129*sin(rad(a))
        lean=np.degrees(np.arccos(p['spine'][2,2]))
        chest(p,c,lean,turn=a,head=-9.5,pelvis=lean)
        p["pelvis"]=compose(p["pelvis"],yaw(O,a))
        for s in BOTH:
            roll=sin(rad(a))
            plant(p,s,v(.094*roll,-.087 if s==-1 else .087-.174*roll,.218-.017*roll*roll-.157*(1-cos(rad(a)))+.116*roll*(s==1)),90)
            p['foot'+str(s)]=compose(frame(p['foot'+str(s)][:,3]),compose(rx(-a),rotate_y(90)))
            if s==-1:press.arm(p,s,p['hand-1'],-X-.9*Y)
            else:
                # Pivot from the exact push-up wrist and palm. Match position
                # and orientation at both ends of the side-plank transition.
                turn=rx(2*a)
                palm=compose(turn,compose(rotate_y(a),start))
                palm[:,3]=joint(p,s)+turn[:,:3]@delta
                press.arm(p,s,palm,-X+.9*turn[:,1])
        return
    if i==593:
        # Solve hip height from a tangent to the ball under the shins.
        x=-.631+.165*q
        thigh=90-80*q**1.71
        tilt=44*q
        h=.295+(.321+.013*sin(pi*q))/cos(rad(tilt))+(x+FEMUR*sin(rad(thigh)))*np.tan(rad(tilt))+FEMUR*cos(rad(thigh))
        chest(p,Z*h,90+np.degrees(np.arcsin((h-.59)/.493)),head=-10,pelvis=90)
        p['ball']=rotate_y((x+.631)*57.296/.295,v(x,0,.295))
    else:chest(p,Z*(.559+.05*q),90+23*q,head=-11,pelvis=90)
    for s in BOTH:
        wrist(p,s,v(.499,.215*s,.027),-X,X,-Z)
        if i==593:
            freeleg(p,s,-thigh,-90-tilt,110+tilt)
        elif i==633:
            base=v(-.74,.138*s,2.13)
            angle=rad(-2+15*q)
            a=plant(p,s,base+1.81*v(sin(angle),0,-cos(angle)),81,X-Z)
            line(p,'strap'+str(s),base,a)


def lateral(i,t,q,p):
    if i==641:
        core.side_bridge(.07+.17*q,p)
        # Keep the upper leg supported while the underside leg remains free.
        s=-1
        plant(p,1,v(.701,0,.311),0,pole=-Y)
        return
    h=.711 if i==636 else .178
    c=v(0,0,h)
    if i==636:p['ball']=frame(v(-.13,0,.295))
    chest(p,c,-90,turn=0,side=-26*q if i==636 else -11-21*q,head=3,pelvis=-90)
    for s in BOTH:
        freeleg(p,s,55 if i==609 else 90,-7 if i==609 else 87,0,
                (-30*q if i==623 and s==-1 else 0)+(44 if i==636 else 0))
        if s==-1:
            if i==636:
                g=ears(p,s)
                p['db']=frame(g)
            else:ears(p,s)
        else:extend(p,s,.7*X+.25*Y+Z,-X,X)
    rotate_pose(p,rx(-90),c,exclude=('root','ball'))
    if i in (609,623):
        # The lower hand stays planted in front as the torso curls sideways.
        wrist(p,1,v(-.154,.297,.037),-X+.18*Z,X,-Z)


def floor(i,t,q,p,active):
    tuck=i in (576,578,581,584,589,594,606,617,621,622)
    seated=i in (621,622)
    h=.54 if i in (594,621,622) else .12
    lean=-90+29*q
    twist=0
    if i in (567,595,599,611,615,624,638):
        lean=(-67 if i==567 else -90)+(64 if i==567 else 78)*q
    if tuck:lean=(-53+34*q if seated else -90+(38*q if i==584 else 4))
    if i in (598,644):lean=-90+(57 if i==598 else 68)*q
    if i in (570,619,625,643):lean={570:-76,619:-79,625:-90,643:-70+2*q}[i]
    if i==570:twist=16*sin(t*pi*2)
    if i in (588,592):twist=-active*32*q
    if i==577:
        lean=-94+32*q
        twist=27*sin(t*2*pi)
        h=.337
        p['ball']=frame(v(-.127,0,.025))
    if i in (576,578,581,589,617,625):
        h+=q*(.113 if i==625 else .085)
        lean-=11*q
    if i==584:h+=.006*q
    if i==586:p['ball']=frame(v(.258,0,.241))
    if i==607:
        core.back_extension(65,t,p)
        for s in BOTH:extend(p,s,v(.12,s,.16*q),-X,-Z)
        return
    chest(p,h*Z,lean,twist,side=17*sin(t*pi*2) if i==570 else 0,head=7,pelvis=-82)
    b=p['spine']
    if i in PLATES:p['plate']=compose(b,frame(v(.166,0,.335)))
    if i==615:p['bar']=frame(at(b,.209*X+.327*Z)+.682*q*Z)
    if i==625:p['bar']=frame(v(.18,0,h+FEMUR*cos(rad(15))+TIBIA*cos(rad(20))+.106))
    if i in (577,638):
        center=at(p["head"],v(.044,0,.058)) if i==577 else at(b,v(.112,0,.464))
        hook=center+.336*unit(TOWER[i]-center) if i==577 else v(-1.088,0,.14)
        line(p,'cable',TOWER[i],hook)
    for s in BOTH:
        if i in (621,622,594,606,584):
            freeleg(p,s,95+(49 if i!=622 else 41)*q,88-(51 if i!=594 else 58)*q,-35*q)
        elif i in (576,578,581,589,617):
            a=(164 if i==617 else 152 if i==576 else 124)+42*q
            z=(80 if i==617 else 71 if i==576 else 55)+55*q
            if i==578:
                kick=ease(q,.55,1)
                a+=12*kick
                z+=65*kick
            foot=freeleg(p,s,a,z,-47*q)
            if i==581 and s==-1:
                center=at(p['shin-1'],-.376*Z)+HIPS*Y
                link=center+.109*unit(TOWER[i]-center)
                for k in BOTH:
                    line(p,'link'+str(k),center+k*HIPS*Y,link)
                line(p,'cable',TOWER[i],link)
        elif i in (598,644):freeleg(p,s,91+70*q,90+70*q,-72+9*q)
        elif i==595:
            foot=compose(rotate_y(-35),rx(-88*s))
            planted(p,s,v(.436,.092*s,.058),foot,pole=.193*Z+s*Y)
        elif i in (586,635):freeleg(p,s,174,89+8*s if i==635 else 89,-58,0,-18*s if i==635 else 0)
        elif i==592 and s==-active:freeleg(p,s,150,94,-53,45*s,-61*s)
        elif i==625:freeleg(p,s,165,160,180)
        elif i==634:freeleg(p,s,177,176,0)
        elif i in (619,643):
            a=105+(10*s*sin(t*2*pi) if i==619 else 1.6*q)
            freeleg(p,s,a,a,-56)
        elif i==599:
            # Both soles stay planted. Set the thigh and shin at a right angle.
            hip=joint(p,s,'leg')
            ankle=v(0,s*.128,.09)
            offset=ankle-hip
            ankle[0]=hip[0]+sqrt(FEMUR**2+TIBIA**2-offset[1:]@offset[1:])
            plant(p,s,ankle,pole=Z)
        else:
            plant(p,s,v(.313 if i==570 else .437 if i!=577 else .655,s*.128,.09),pole=Z)
        if i in PLATES:grip(p,s,at(p['plate'],s*.131*Y),b[:,2],-s*Y,-b[:,2]+s*Y)
        elif i==615:grip(p,s,at(p['bar'],s*.293*Y),X,Z,-Z+s*Y)
        elif i in (577,638):
            hand=center+.208*s*b[:,1]
            g=grip(p,s,hand,hook-hand,-s*b[:,1],b[:,0]+s*b[:,1])
            line(p,'rope'+str(s),g,hook)
        elif i==585:
            extend(p,s,b[:,2]-.305*s*b[:,1]+(.103+.057*s)*b[:,0],Y*s+.1*X,b[:,0])
        elif i==570:wrist(p,s,v(.051+.085*s*sin(t*pi*2),s*.179,.071),s*Y,X,-Z)
        elif i in (598,644,584):
            a=rad(-86+({598:136,644:137,584:162}[i])*q)
            extend(p,s,sin(a)*X+cos(a)*Z-.105*q*s*Y,Y*s)
        elif i==599:folded(p,s)
        elif i==634:extend(p,s,p["foot"+str(s)][:,3]-joint(p,s)+.085*X,Y*s)
        elif i==643:extend(p,s,-X+.317*Z,Y*s)
        elif i==589:grip(p,s,v(-.859,s*.236,.14),-X,-Z,-X+Y*s)
        elif i in (594,621,622):
            grip(p,s,v(.028 if i==594 else -.122,.212*s,.405),-Z,-s*Y,s*Y-X)
        elif tuck or i in (619,625):
            wrist(p,s,v(-.122 if seated else .028,s*.209,.032+(.414 if h>.5 else 0)),s*Y-Z*.12,X,-Z)
        else:ears(p,s,q if i in (588,592) and s==active else 0)
    if i in DECLINE:
        rotate_pose(p,rotate_y(-19))
        move(p,Z*.513)


def upright(i,t,q,p,active):
    swing=sin(t*2*pi)
    if i in (604,618):
        core.machine(95,t*2%1 if i==604 else t,p)
        if i==604:
            base=p['spine']
            rotation=base[:,:3]@yaw(O,active*23*q)[:,:3]@base[:,:3].T
            for name,b in p.items():
                if name in ['head','neck','spine'] or name.startswith(('arm','hand','forearm')):
                    b[:,3]=rotation@(b[:,3]-base[:,3])+base[:,3]
                    b[:,:3]=rotation@b[:,:3]
            for s in BOTH:
                g=at(p['hand'+str(s)],GRIP)
                line(p,'rope'+str(s),g,p['wire'][:,3])
        return
    if i in (574,620,591,610,631):
        standing(p,side=32*swing if i==574 else -34*q if i in (591,610) else 0,
                 lean=2*q if i==631 else 0,width=.173)
        if i==620:
            chest(p,Z*.524,turn=54*swing)
            for s in BOTH:plant(p,s,v(.42,s*.174,.09))
        b=p['spine']
        if i in (574,620):
            p['bar']=compose(b,frame(-X*.094+Z*.52))
        for s in BOTH:
            if i in (574,620):grip(p,s,at(p['bar'],s*.422*Y),b[:,2],b[:,0],s*Y-Z)
            elif i==631:wrist(p,s,v(.049,.167*s,1.083),-X+s*Y,-Z,-s*Y)
            elif s==1:ears(p,s)
            elif i==591:
                g=extend(p,s,-Z-.12*Y,-X)
                p['db']=yaw(g,90)
            else:line(p,'cable',TOWER[i],ears(p,s))
        return
    if i in (569,575,590,602):
        if i==575:q=ease(t,.04,.4)-ease(t,.47,.786)
        standing(p,.901-.09*q,.245,lean=(44 if i==569 else 34)*q,turn=-39*q,side=43*q,y=-.115*q)
        for s in BOTH:
            if s==-1:
                # The forearm stays upright as the rack opens. Finish
                # standing tall before returning the load to the shoulder.
                k=1 if i!=575 else ease(t,.04,.4)-ease(t,.819,.995)
                theta=rad(124-118*k)
                g=wrist(p,s,joint(p,s)+UPPER*v(sin(theta),0,cos(theta))+FORE*Z,X-Z,Z,Y)
                p['bell']=compose(yaw(g,-90),rotate_y(-62))
                b=p['spine']
                axis=b[:,:3].T@(g-at(b,.516*Z))
                turn=np.clip(np.degrees(np.arctan2(axis[1],axis[0])),-69,69)
                pitch=-min(49,np.degrees(np.arctan2(axis[2],np.linalg.norm(axis[:2]))))
                p['neck']=compose(b,compose(yaw(.516*Z,.64*turn),rotate_y(.64*pitch)))
                p['head']=compose(p['neck'],compose(yaw(.115*Z+.012*X,.36*turn),rotate_y(.36*pitch)))
            else:
                g=extend(p,s,-Z+.21*Y,-Y)
                if i==590:p['low']=yaw(g,90)
        return
    if i in (600,601):
        # Each hand takes a different side of the handle at the exchange.
        # The free hand waits forward while the loaded hand rounds the leg.
        phase=sin(t*4*pi)
        lift=cos(t*4*pi)
        sweep=-phase-.246*lift
        standing(p,.678+.012*lift,.342,lean=53-6*sweep,x=-.212+.102*sweep)
        height=.515+.016*lift if i==600 else .55+.058*cos(t*8*pi)
        center=v(.1+.366*sweep,(.281+.224*abs(swing))*swing,height)
        p['bell']=frame(center)
        for s in BOTH:
            release=ease(-s*swing,.04,.64)
            handle=center+.044*s*Y
            wait=v(.36,.269*s,.584)
            g=handle*(1-release)+wait*release
            grip(p,s,g,-Z,X,-X+.28*s*Y)
        return
    if i==632:
        lean=17+36*q
        axis=rotate_y(lean)[:,2]
        chest(p,v(-.15,0,.124)+.83*axis,lean,pelvis=lean)
        for s in BOTH:
            plant(p,s,v(-.148,s*.126,.125),17)
            base=v(.993,s*.209,2.13)
            shoulder=joint(p,s)
            target=ik(shoulder,base,X-Z,.648,1.125)
            g=grip(p,s,target,target-shoulder,-Y*s,-Z)
            line(p,'strap'+str(s),base,g)
        return
    if i in (577,583,630,580):
        if i==583:
            chest(p,.523*Z,3+51*q,head=8)
            for s in BOTH:plant(p,s,v(.413,s*.138,.09))
        elif i==580:
            standing(p,.87,.286,lean=11+44*q,turn=-54*q,head=6)
            p['pelvis']=yaw(p['pelvis'][:,3],-22*ease(q,0,.81))
            for s in BOTH:
                plant(p,s,v(0,s*.286,.09),pole=X+.28*s*Y)
        else:standing(p,.884,.192,lean=11+44*q,head=6)
        b=p['spine']
        if i==580:
            center=at(b,v(.197,.146,.556))
        elif i==630:center=at(b,v(.258,0,.563))
        else:center=at(p['head'],v(.023,0,.068))
        join=center+.313*unit(TOWER[i]-center)
        line(p,'cable',join,TOWER[i])
        for s in BOTH:
            if i==630:g=grip(p,s,at(b,v(.258,s*.165,.563)),b[:,2],-s*Y,b[:,0]-.45*b[:,2])
            elif i==580:
                hand=center+.074*s*b[:,1]
                g=grip(p,s,hand,join-hand,-s*b[:,1],b[:,0]+s*b[:,1])
            else:
                hand=at(p['head'],v(.023,.226*s,.068))
                g=grip(p,s,hand,join-hand,-s*b[:,1],b[:,0]+s*b[:,1])
            line(p,'rope'+str(s),join,g)
        return
    twist={582:70*q-34,605:57*swing,608:76*swing,612:0,613:68*ease(q,.37,1),
           614:61*swing,626:69*swing,628:114*q-57,629:114*q-57}[i]
    standing(p,.909,.213,turn=twist)
    if i in (605,608,628,629):
        p['pelvis']=yaw(p['pelvis'][:,3],.54*twist)
        for s in BOTH:
            a=p['foot'+str(s)][:,3]
            pivot=max(0,-s*twist)
            ankle=a+.0009*pivot*Z
            plant(p,s,ankle,pivot*.3,pole=X+.42*s*Y)
            p['foot'+str(s)]=compose(yaw(ankle,.65*twist),rotate_y(.3*pivot))
    if i==614:
        chest(p,Z*.1,-41,turn=twist,pelvis=-25)
        for s in BOTH:freeleg(p,s,124,67,-16)
    if i==582:
        chest(p,Z*.671,-86,turn=twist,pelvis=-81)
        for s in BOTH:plant(p,s,v(.47,s*.12,.09),pole=X)
        p['ball']=frame(v(-.273,0,.296))
    b=p['spine']
    center=at(b,v(.601,0,.479))
    if i==605:
        pivot=v(1.57,0,.045)
        direction=unit(v(-1.06-.17*swing*swing,.478*swing,1.52-.27*swing*swing))
        p['lever']=along(pivot,pivot+direction,Y)
        center=pivot+1.93*direction
        for s in BOTH:
            target=center+.039*s*direction
            d=target-joint(p,s)
            grip(p,s,target,d,-s*b[:,1],-Z+s*Y)
        return
    if i in (612,613):center=at(b,v(.201+.386*min(q*(1 if i==612 else 2),1),0,.443))
    if i in (628,629):
        theta=rad((q-.5)*(121 if i==628 else -121))
        center=at(b,.572*cos(theta)*X+(.439+.56*sin(theta))*Z)
    if i==614:
        center=at(b,.469*X+.188*Z)
        center[2]+=(.166-center[2])*swing**2
        p['plate']=b.copy()
        p['plate'][:,3]=center
    if i==608:
        # Back-to-back partners exchange the ball at each side.
        partner={}
        standing(partner,.909,.212,turn=-twist)
        rotate_pose(partner,yaw(O,180))
        move(partner,-.406*X)
        center=v(-.203+.609*cos(2*pi*t),.428*swing,1.273)
        p['ball']=frame(center)
        for who,sign in ((p,1),(partner,-1)):
            receive=ease(sign*cos(2*pi*t),-.4,0)
            ready=at(who['spine'],v(.385,0,.331))
            for s in BOTH:
                g=ready+(center-ready)*receive+s*.104*who["spine"][:,1]+sign*(.046+.092*sin(pi*receive))*Z
                d=g-joint(who,s)
                grip(who,s,g,d,-s*who['spine'][:,1],-Z+s*Y)
        p.update({'partner'+k:v for k,v in partner.items()})
        return
    if i==626:center=at(b,.346*X+.102*Z)
    if i in TOWER:line(p,'cable',center,TOWER[i])
    for s in BOTH:
        y=.129 if i in (608,614) else .137 if i==626 else .037
        g=grip(p,s,center+s*y*b[:,1],b[:,0],-s*b[:,1],-Z+s*.49*Y)
        if i==626:p['weight'+str(s)]=yaw(g,twist)


def pose(i,t):
    p={'root':frame(O)}
    active=-1 if t<.5 else 1
    q=wave(2*t if i in (588,592,604,627,639,640,642) else t)
    if i in ROLL:roller(i,q,p)
    elif i in HANG|{603,642}:raised(i,t,q,p,active)
    elif i in PULL|{616}:support_work(i,t,q,p,active)
    elif i in SIDE:lateral(i,t,q,p)
    elif i==579:
        # Hips rise between the fixed toes and planted forearms.
        angle=rad(7+21*q)
        c=v(.851*cos(angle),0,.218+.851*sin(angle))
        elbow=v(1.29,0,.044)
        shoulder=ik(c,elbow,Z,.493,UPPER)
        lean=np.degrees(np.arctan2(shoulder[0]-c[0],shoulder[2]-c[2]))
        chest(p,c,lean,head=-15,pelvis=76-16*q)
        for s in BOTH:
            plant(p,s,v(0,s*.102,.218),90)
            wrist(p,s,elbow+FORE*X+.191*s*Y,-Z-X,X,-Z)
    elif i in BELLS|{574,580,582,583,591,604,605,608,610,612,613,614,618,620,626,628,629,630,631,632}:
        upright(i,t,q,p,active)
    else:floor(i,t,q,p,active)
    return p

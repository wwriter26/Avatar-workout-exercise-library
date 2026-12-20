"""Mobility scenes use held end ranges, explicit supports and paired poses."""
from posture import *
import core,legs
from motion import yaw
from functools import lru_cache

SMR={646,651,654,657,672,677,681,691,694,701,713,714,718,719,764}
STAND={649,652,655,656,662,666,668,669,670,671,673,688,700,704,706,708,709,710,720,721,
       730,731,732,734,735,738,739,740,741,742,743,744,745,746,747,749,750,751,752,754,757,758,765}
SIT={653,659,660,661,665,667,674,712,715,722,723,724,725,726,727,728,729,737,748,753}
BACK={645,647,650,676,680,683,686,687,692,695,696,697,698,703,707,711,755,760}
SIDE={702,717,733,736,766}
PARTNER={653,695,696,697,698,699,708,710,722,725,727}
STRAP={676,683,684,686,712,715,717,723,728,741,759}
CHAIR={659,660,661}
WALL={655:.584,656:.746,704:.464,746:.695,758:-.133,763:-.288,765:.226}
CIRCLES={649,652,670,678,688,730,742,757}
BALLS={663:.294,679:.314,716:.304,749:.118}


def model(i):
    m=Model()
    body.build(m,i not in STRAP|{662,706,720})
    m.attach('root')
    if i in PARTNER:
        helper=Model()
        body.build(helper,True)
        for part in helper.parts:
            part.bone='helper'+part.bone
            if part.material not in ('face','sole','shoe','skin'):part.material='suit'
        m.parts.extend(helper.parts)
    if i in CHAIR:
        support(m,-.063,.435,.46,.413)
        m.beam('pad',v(-.261,0,.44),v(-.261,0,.966),.408,.062)
    if i in WALL:
        if i==765:
            for s in BOTH:
                a=v(.226,.448*s,0)
                m.beam('frame',a,a+2.044*Z,.074,.09)
            m.beam('steel',v(.226,-.48,2.033),v(.226,.48,2.033),.081,.085)
        else: wall(m,WALL[i],1.928 if i!=763 else .67,1.11 if i in (758,704) else .527)
    if i in (673,742,649):
        a=v(.288,.411,.028)
        m.beam('frame',a-.167*X,a+.174*X,.072,.054)
        m.tube('steel',a,a+1.23*Z,.029)
        m.tube('rubber',a+1.19*Z,a+1.28*Z,.035)
    if i==706:
        for s in BOTH:
            p=v(.128,s*.659,.04)
            m.beam('frame',p-.277*X,p+.277*X,.075,.076)
            m.tube('steel',p,p+2.014*Z,.025)
        m.tube('chrome',v(.128,-.714,2.054),v(.128,.714,2.054),.017)
    if i==703:support(m,-.376,.592,.916,.378)
    if i==739:support(m,-.546,.398,.373,.47)
    if i==740:support(m,.536,.171,.304,.493)
    if i in BALLS:ball(m,BALLS[i])
    if i in SMR:
        m.attach('roller')
        r=.044 if i in (672,701) else .079
        w=.067 if i==701 else .137 if i==672 else .261
        m.tube('pad',-w*Y,w*Y,r)
        for s in BOTH:
            m.tube('steel',s*Y*(w-.015),s*Y*(w+.002),r+.001)
            m.tube('rubber',s*Y*(w+.002),s*Y*(w+.005),r*.661)
    if i in (662,720):
        m.attach('stick')
        m.tube('steel',-.751*Y,.751*Y,.016)
        for s in BOTH:m.tube('rubber',s*.526*Y,s*.651*Y,.021)
    if i in STRAP:
        for s in BOTH:cable(m,'band'+str(s),'band',.011)
        cable(m,'strap','band',.012)
        if i==759:
            m.attach('root')
            m.beam('frame',v(-.512,-.516,.043),v(-.512,-.516,.61),.056,.054)
            m.beam('frame',v(-.512,-.707,.043),v(-.512,-.325,.043),.089,.086)
    return m


def helper(i,p):
    # Partner parts use the neutral suit and never receive the client's targets.
    other={}
    if i==696:
        c=v(-.198,.62,.46)
        chest(other,c,40,head=15)
        for s in BOTH:freeleg(other,s,8,-90,166)
        rotate_pose(other,yaw(O,-90),c)
    elif i==699:
        # Kneel beside the working thigh so one hand can stabilize the knee.
        c=v(-.323,-.534,.386)
        chest(other,c,61,head=3)
        for s in BOTH:step(other,s,-38,90,166)
        rotate_pose(other,yaw(O,90),c)
    elif i in (708,710):
        active=-1 if p['forearm-1'][2,3]>.75 else 1
        chest(other,v(-.566,.125*active,.477),11,head=9)
        for s in BOTH:step(other,s,0,90,166)
    else:
        pos={653:(-.42,0),695:(.716,0),696:(-.155,.538),697:(.524,-.359),
             698:(.396,-.41),699:(-.745,-.447),722:(-.86,0),725:(-.457,0),727:(-.415,0)}
        x,y=pos[i]
        chest(other,v(x,y,.472),18 if x<0 else 34,head=7)
        for s in BOTH:freeleg(other,s,0,-90,166)
        if x>0:rotate_pose(other,yaw(O,180),v(x,y,.472))
    for s in BOTH:
        if i==653:target=p['forearm'+str(s)][:,3]-.05*X+.044*s*Y
        elif i in (708,710):
            if s==active:
                elbow=p['forearm'+str(active)][:,3]
                target=elbow-(.154 if i==708 else .034)*Z-.053*X+.039*s*Y
            else:
                target=p['hand'+str(active)][:,3]-.041*X+.026*s*Y
        elif i==695:target=p['shin'+str(-s)][:,3]+.051*Z
        elif i==696:target=joint(p,1)+.061*Z if s==-1 else p['shin-1'][:,3]+.071*Z
        elif i==699:target=p['foot-1' if s==-1 else 'shin-1'][:,3]-.058*Y+.024*Z
        elif i in (697,698):target=p['foot-1' if s==-1 else 'shin-1'][:,3]+.05*s*Y
        elif i==727:target=joint(p,s)-.056*X
        else:target=p['hand'+str(s)][:,3]-.022*X
        d=unit(target-joint(other,s))
        wrist(other,s,target-d*.071,-Z+.38*s*Y,d,-s*Y)
    p.update({'helper'+k:b for k,b in other.items()})


def band(p,foot,grips):
    a=at(foot,v(.142,0,-.088))
    p['strap']=frame(a-.057*Y,X,-Z,.114*Y)
    for s in BOTH:line(p,'band'+str(s),a+s*.057*Y,grips[s])


def hips(p,s):
    return wrist(p,s,at(p['pelvis'],v(.072,s*.142,.122)),-X+Y*s,-Z,-s*Y)


def sole_height(pitch):
    # Measure the sole relative to the ankle, including the toe and heel bevels.
    return -float((surfaces()['foot1'] @ rotate_y(pitch)[2,:3]).min())


def stand(i,p,t,q):
    a=2*pi*t
    sn,cs=sin(a),cos(a)
    height=.917
    lean=0
    turn=side=head=0
    width=.148
    x=y=0
    if i in (655,656,746,743,721,666):
        lean={655:18,656:12,746:12,743:1,721:37,666:5}[i]+(26 if i==721 else 9)*q
        x=.057+.099*q
        height=.816-(.176 if i==666 else .068)*q
        turn=-47*q if i==666 else 0
    if i==721:
        x=-.052-.043*q
        height=.09+sqrt(.842**2-(.365-x)**2-(.154-HIPS)**2)
    if i in (655,656):
        height=.09+sqrt(.847**2-(.306+x)**2-(.135-HIPS)**2)
    if i==706:
        height=.938-.021*q
        side=(-1 if t<.5 else 1)*4*q
    if i==739:
        height=.909-.041*q
        x=.052*q
        lean=5+6*q
    if i==688:
        y=.055*sn
        x=-.097+.044*cs
        lean=23
        width=.087
        height=.824+.018*cs
    if i in (749,700,704,765):turn=56*sn if i in (749,700) else 9+33*q
    if i in (668,752):lean=11*q
    if i==744:side=29*q
    if i==745:lean=6-10*q
    if i in (747,741):
        lean=54+48*q if i==747 else 17+35*q
        height=.911-.053*q
        x=-.143*q
        head=12*q
    if i in (730,731):
        height=.92+.016*q if i==731 else .92
        lean=2*sn if i==730 else 0
    if i==740:height,lean,head=.935,9+32*q,-7*q
    standing(p,height,width,lean,turn,side,head,x,y)
    if i in (655,656,746,743,721,666):
        plant(p,-1,v(.365,-.154,.09))
        plant(p,1,v(-.306 if i!=666 else -.069-.327*q,.135 if i!=666 else .149-.395*q,
                    sole_height(42) if i in (666,743) else .09),42 if i in (666,743) else 0)
    if i==740:
        plant(p,-1,v(.53,-.119,.27),-29)
    if i in (649,673,742):
        if i==649:
            ankle=freeleg(p,-1,51,-14,11+26*cs)
            p['foot-1']=compose(p['foot-1'],rx(25*sn))
        elif i==673:
            swing=rad(-12+105*q)
            pitch=7-24*q
            lift=sole_height(pitch)+.042
            ankle=joint(p,-1,'leg')+.849*(X*sin(swing)-Z*cos(swing))
            # Soften the knee as the leg passes under the hip.
            ankle[2]=.5*(lift+ankle[2]+sqrt((lift-ankle[2])**2+.0005))
            plant(p,-1,ankle,pitch,pole=cos(swing)*X+sin(swing)*Z)
        else:freeleg(p,-1,72+27*cs,-9+18*cs,9,-28-26*sn,0)
    if i==739:plant(p,-1,v(-.528,-.167,.496),108,X-Z)
    if i==741:plant(p,-1,v(.433,-.151,.151),-39,X)
    if i==745:
        p['pelvis']=rotate_y(13-24*q,p['pelvis'][:,3])
        for s in BOTH:plant(p,s,v(0,s*.15,.09))
    if i==734:
        p['neck']=compose(p['neck'],rx(28*q))
        p['head']=compose(p['neck'],rotate_y(0,.115*Z+.012*X))
    b=p['spine']
    if i==749:p['ball']=frame(at(b,.552*X+.433*Z))
    if i in (662,720):
        theta=rad((-18-42*q) if i==662 else -14-313*q)
        if i==662:
            direction=unit(.516*down(-18-42*q)+.391*Y)
            target=joint(p,1)+.58*direction
            handle=wrist(p,1,target,-Z,direction,Z)
            p['stick']=frame(handle-Y*handle[1])
        else:p['stick']=frame(v(.46*sin(theta),0,1.406-.46*cos(theta)))
    if i in (730,731):
        p['spine'][:,3]+=(.032*q if i==731 else .024*cs)*Z
    grips={}
    for s in BOTH:
        y=s*Y
        a=joint(p,s)
        if i in (652,757):
            d=unit(.31*sn*X+y+.31*cs*Z) if i==652 else y
            hand=d if i==652 else unit(d+.546*sn*X+.546*cs*Z)
            wrist(p,s,a+.58*d,-Z,hand,-Z)
        elif i in (655,656,746):
            if i==655:wrist(p,s,v(.547,s*.195,1.562),X-Z,Z,X)
            else:wrist(p,s,v(WALL[i]-.023,s*.199,1.361),-Z+y,Z,X)
        elif i in (649,673,742) and s==1:wrist(p,s,v(.268,.406,1.257),-X+Y,-Z,Y)
        elif i==662:
            d=unit(.516*down(-18-42*q)+.391*y)
            wrist(p,s,a+.58*d,-Z,d,Z)
        elif i==720:grip(p,s,p['stick'][:,3]+.582*y,p['stick'][:,3]-a,Z,-Z+y)
        elif i in (666,700):folded(p,s) if i==666 else hips(p,s)
        elif i==668:extend(p,s,down(23+139*q),y)
        elif i==669:extend(p,s,unit(X*(1-1.33*q)+y*(-.206+1.39*q)),-Z)
        elif i==670:
            arc=sn*Z+cs*X
            d=.090*y+.125*(cs*Z-sn*X)
            wrist(p,s,a+d,arc+.95*y,-d,-y)
        elif i==671:wrist(p,s,v(-.106,s*.093,1.188),-X*(.26+q)+y,-Z,X)
        elif i in (688,721,739,743,745):hips(p,s)
        elif i in (704,765) and s==-1:wrist(p,s,v(WALL[i]-.025,-.438,1.637),-Z-Y,Z,X)
        elif i==706 and s==(-1 if t<.5 else 1):grip(p,s,v(.128,s*.212,2.054),Z,X,-X)
        elif i in (708,710,751):
            if s==-1:wrist(p,s,at(b,v(-.105-.077*q,-.119 if i!=708 else -.03,.663)),Z-.15*Y,-Z,X)
            elif i==751:wrist(p,s,p['forearm-1'][:,3]+v(.017,.046,0),X+Z,-Y,-Z)
            else:hips(p,s)
        elif i==709:wrist(p,s,v(.154-.105*q,s*.037,1.865+.083*q),y,-s*Y,Z)
        elif i==754:wrist(p,s,v(.137-.128*q,s*(.103-.076*q),1.894+.071*q),y,Z,-y)
        elif i in (730,731):extend(p,s,-Z+.141*y+(.13*sn if i==730 else 0)*X,-X)
        elif i==734 and s==-1:
            w=at(p['head'],v(.018,-.042,.245))
            wrist(p,s,w,-Y+.15*X,p['head'][:,1],-p['head'][:,2])
        elif i in (732,750,735):
            z=1.411 if i==732 else 1.304 if i==750 else 1.007+.403*q
            if s==-1:wrist(p,s,v(.286-.088*q,.174+.116*q,z),X,-Y,-Z)
            else:wrist(p,s,p['forearm-1' if i!=735 else 'hand-1'][:,3]+.064*X,-Z+Y,Z if i!=735 else -Z,-X)
        elif i==738:wrist(p,s,v(-.219-.195*q,s*.038,.921+.126*q),-X+y,-Z,-y)
        elif i==741:grips[s]=wrist(p,s,at(b,v(.236,.114*s,.236)),s*Y,-Z,-y)
        elif i==744:extend(p,s,b[:,2]-.301*y,y)
        elif i==747:extend(p,s,-Z+.228*X,-X)
        elif i==749:grip(p,s,p['ball'][:,3]+.111*s*b[:,1],b[:,0],-s*b[:,1],-Z)
        elif i==752:wrist(p,s,v(.409+.127*q,.058*s,1.366),y,X,-y)
        elif i==758:wrist(p,s,v(-.102,s*(.483-.089*q),1.652+.258*q),y-Z,Z,-X)
        else:extend(p,s,-Z+.146*y,-X)
    if i==741:band(p,p['foot-1'],grips)


def seated(i,p,t,q):
    height=.544 if i in CHAIR else .127 if i in (653,674,729,724,748) else .106
    lean={724:11+41*q,727:12+31*q,728:14+24*q,748:10+42*q,753:26+33*q,674:13+23*q,
          722:-3-8*q,725:-4*q,726:4+11*q,729:2-6*q,661:25+12*q}.get(i,0)
    chest(p,Z*height,lean if i!=737 else 23*q,turn=43*q if i==667 else 0,
          side=27*q if i==660 else -28*q if i==729 else 0,head=29*q if i in (665,737) else 0,pelvis=-12)
    b=p['spine']
    grips={}
    for s in BOTH:
        y=s*Y
        if i in CHAIR:
            if i==659 and s==-1:freeleg(p,s,90,6+82*q,-34)
            else:plant(p,s,v(.431,s*.141,.09))
        elif i in (674,729,653):
            freeleg(p,s,90,87,-44,49*s,-49*s)
        elif i==667 and s==-1:plant(p,s,v(.394,.188,.09),pole=Z)
        elif i==726 and s==-1:freeleg(p,s,139,85,-57,-45,69)
        elif i in (737,753,726):plant(p,s,v(.521,s*.128,.09),pole=Z)
        elif i==724 and s==1:freeleg(p,s,96,92,-41,56,-53)
        elif i==748:freeleg(p,s,92,88,-65,52*s,52*s)
        else:
            freeleg(p,s,93,85,-68 if i!=723 else -69-28*q)
            if i in (712,715) and s==-1:
                p['foot-1']=compose(p['foot-1'],rx((1 if i==712 else -1)*(6+33*q)))
        if i==653:ears(p,s,.33-.33*q)
        elif i==659:wrist(p,s,v(.061,.223*s,.48),-X,-Z,-y)
        elif i==660 and s==-1:extend(p,s,b[:,2]+.22*Y,y)
        elif i==661:
            wrist(p,s,v(-.237,.231*s,.718),y,-X,-y)
        elif i==665:
            head=p['head']
            palm=head[:,0]
            fingers=head[:,:3] @ v(.07,-s,.27)
            wrist(p,s,at(head,v(-.096,.189*s,.092)),X+y,fingers,palm)
        elif i in (712,715,723,728):
            hold=at(b,v(.283+.058*q,.104*s,.254))
            if i==728:hold+=.168*q*Z
            grips[s]=wrist(p,s,hold,y-Z,X,-y)
        elif i in (722,725):extend(p,s,(-X-.75*Z+.13*y if i==722 else y-.42*q*X),-Z,Z if i==725 else y)
        elif i==729:
            if s==-1:wrist(p,s,v(.062,-.39,.032),-X,-Y,-Z)
            else:wrist(p,s,at(b,v(.035,-.072,.719)),Y+Z,-Y,-Z)
        elif i in (724,727,748):extend(p,s,unit(.896*X-.574*Z+(y*.965 if i==748 else 0)),Z)
        elif i==737:ears(p,s,.23)
        elif i==667:wrist(p,s,v(.246 if s==1 else -.3,.223*s,.11 if s==-1 else .44),s*Y,-Z if s==1 else -X,X if s==1 else -Z)
        elif i==753:wrist(p,s,v(.211,s*.114,.222),s*Y,-s*Y,Z)
        elif i==726:wrist(p,s,v(.192,s*.179,.256),y,-Z,-y)
        elif i==674:wrist(p,s,v(.467,s*.108,.142),y,X-.33*Z,-Z)
        else:wrist(p,s,v(.072,s*.217,height+.016),y,-Z,X)
    if i in STRAP:band(p,p['foot-1'],grips)


def pose(i,t):
    q=wave(t) if i in CIRCLES else ease(t,.024,.397)-ease(t,.623,.986)
    if i==706:q=wave(2*t)
    p={'root':frame(O)}
    fn=stand if i in STAND else seated if i in SIT else supine if i in BACK else roll if i in SMR else side_lying if i in SIDE else floor
    if i in (708,710):
        # Seated partner drills switch sides at the halfway point.
        active=-1 if t<.5 else 1
        u=wave(2*t)
        chest(p,.127*Z,3,head=-1)
        for s in BOTH:
            freeleg(p,s,90,87,-44,49*s,-49*s)
            if s!=active:
                wrist(p,s,v(.247,.286*s,.197),-X+s*Y,X,-Z)
                continue
            shoulder=joint(p,s)
            elbow=shoulder+UPPER*unit(v(.23-.34*u if i==708 else .06,.16*s,1))
            direction=unit(v(-.514,-.38*s if i==708 else -s*(.23+.33*u),-.867))
            wrist(p,s,elbow+FORE*direction,elbow-shoulder,direction,X)
    else:fn(i,p,t,q)
    if i in PARTNER:helper(i,p)
    if i in SMR and i!=672:rest_on_roller(i,p)
    return p


def supine(i,p,t,q):
    if i==711:
        # Keep both feet and the shoulder blades in contact.
        lean=-90-24*q
        c=v(-.479,0,.136-.003*q)-.479*rotate_y(lean)[:,2]
        chest(p,c,lean,head=-4+19*q,pelvis=lean)
    else:
        chest(p,Z*(.706 if i==703 else .123),-90,head=4,pelvis=-84)
    grips={}
    if i==687:
        # The crossing knee travels toward +Y. Turn the gaze the other way.
        p['head']=compose(p['head'],yaw(O,-52*q))
    if i==650:freeleg(p,1,151+21*q,69,-22)
    for s in BOTH:
        y=s*Y
        if i==645 and s==-1:freeleg(p,s,177,92+76*q,-44)
        elif i==647:freeleg(p,s,173,171,-55,(13+36*q)*s)
        elif i==695:
            # Touch the soles along the midline and rotate the knees about fixed ankles.
            planted(p,s,v(.382,.09*s,.057),rx(-90*s),rx(-s*(39+23*q))[:,2])
        elif i in (650,697) and s==-1:freeleg(p,s,152+9*q,104,-63,-38,61)
        elif i in (650,697) and s==1:freeleg(p,s,151+21*q,69,-22)
        elif i in (676,683,686,692,698) and s==-1:
            spread=-38*q if i==683 else 43*q if i==686 else 0
            shin=136+32*q
            ankle=freeleg(p,s,143+31*q,shin,-shin,spread)
            p['foot-1']=compose(rotate_y(-shin,ankle),rx(spread))
        elif i in (687,696) and s==-1:
            freeleg(p,s,156,68,-53,12+52*q,3+48*q)
        elif i==703 and s==-1:freeleg(p,s,75-3*q,-56-16*q,52+12*q,-12,-5)
        elif i==703:freeleg(p,s,175,73,-47)
        elif i in (680,707) and (s==-1 or i==680):
            freeleg(p,s,177+35*q,75+21*q,-52)
        elif i==755:
            reach=wave(t*2) if s==(-1 if t<.5 else 1) else 0.
            spread=-s*72*reach
            freeleg(p,s,94+129*reach,86+132*reach,-58+94*reach,spread,spread)
        elif i==760 and s==-1:plant(p,s,v(.832-.413*q,s*.116,sole_height(-52*(1-q))),-52*(1-q),Z)
        elif i in (645,676,683,686,687,696,698,707,760):
            freeleg(p,s,94,83.38,-64)
        else:plant(p,s,v(.43 if i!=711 else .389,s*.137,.09),pole=Z)
        if i==703:
            if s==-1:
                target=p['foot-1'][:,3]-.047*Y
                d=unit(target-joint(p,s))
                wrist(p,s,target-.096*d,-Y-Z,d,Y)
            else:wrist(p,s,p['shin1'][:,3]+.044*Y-Z*.097,Y,Z,-Y)
        elif i in (680,707,645,692,650):
            target=p['shin'+str(s if i==680 else 1 if i==650 else -1)][:,3]
            if i in (645,692):target=target-.156*Z
            if i==650:
                thigh=p['thigh1']
                # Reach around the supported thigh from either side.
                contact=at(thigh,v(0,.084*s,-.273))
                d=unit(contact-joint(p,s))
                wrist(p,s,contact-.103*d,y-Z,d,-y)
            else:wrist(p,s,target+.048*y+.04*X,y-Z,Z,-y)
        elif i in STRAP:grips[s]=wrist(p,s,v(-.19,.133*s,.387),y-Z,Z,-y)
        elif i in (696,687,755):extend(p,s,y-.065*Z,X,-Z)
        else:wrist(p,s,v(.055,.225*s,.029),y,X,-Z)
    if i in STRAP:
        # Follow the ball of the foot as the raised leg opens or crosses.
        foot=p['foot-1']
        a=at(foot,v(.142,0,-.093))
        width=.061*foot[:,1]
        p['strap']=frame(a-width,foot[:,0],-foot[:,2],2*width)
        for s in BOTH:line(p,'band'+str(s),a+s*width,grips[s])


def side_lying(i,p,t,q):
    height=.169
    c=Z*height
    chest(p,c,-90,side=-13.25,head=7,pelvis=-90)
    for s in BOTH:
        if s==1:freeleg(p,s,124 if i!=766 else 99,61 if i!=766 else 87,-43)
        elif i in (702,717):freeleg(p,s,98-17*q,-52-25*q if i==702 else -12-36*q,47)
        elif i==733:freeleg(p,s,94,92,-54,-18-32*q)
        else:freeleg(p,s,87,87,-21)
        if s==1 and i!=766:extend(p,s,-X+.132*Z,Y,Z)
        if s==-1 and i in (702,717):
            ankle=p['foot-1'][:,3]
            wrist(p,s,ankle if i==717 else ankle-.092*X-.063*Z,-Z,X,Y)
        if i==733 and s==-1:hips(p,s)
        if i==736 and s==-1:extend(p,s,-X-.23*q*Y,Z,-Y)
        if i==766:
            a=joint(p,1)
            elbow=a+UPPER*unit(.98*Z-.19*Y)
            forearm=sin(rad(57*q))*X-cos(rad(57*q))*Y
            w=elbow+FORE*forearm
            if s==1:
                wrist(p,s,w,elbow-a,forearm,Z)
            else:
                wrist(p,s,w-.053*X-.033*Y,Z-X,X,Y)
    if i==717:
        grips={s:at(p['hand-1'],GRIP)+.016*s*Y for s in BOTH}
        band(p,p['foot-1'],grips)
    rotate_pose(p,rx(-90),c)


@lru_cache(maxsize=1)
def surfaces():
    mesh=Model()
    body.build(mesh,True)
    return {bone:np.concatenate([part.verts for part in mesh.parts if part.bone==bone])
            for bone in {part.bone for part in mesh.parts}}


def rest_on_roller(i,p):
    # Offset the body to the upper envelope of the cylinder at actual mesh
    # vertices. The foam yields 4 mm. Preserve the hands and planted feet.
    roller=p['roller']
    radius=.044 if i==701 else .079
    half=.067 if i==701 else .261
    parts={646:['thigh-1'],651:['shin-1'],654:['arm-1'],657:['shin1'],
           677:['thigh1'],681:['thigh1'],691:['spine'],694:['spine','pelvis'],
           701:['neck','head','spine'],713:['shin1'],714:['pelvis','thigh1'],
           718:['thigh1'],719:['spine'],764:['spine']}[i]
    center=roller[:,3]
    normal=np.cross(roller[:,1],Z)
    offset=-np.inf
    for name in parts:
        a=p[name]
        points=surfaces()[name]@a[:,:3].T+(a[:,3]-center)
        dx=points@normal
        use=(abs(dx)<radius)&(abs(points@roller[:,1])<half)
        if use.any():
            offset=max(offset,float((np.sqrt(radius**2-dx[use]**2)-points[use,2]).max()))
    assert -.14<offset<.14,(i,offset)
    if i==701:
        offset=max(offset,.004-(surfaces()['pelvis']@p['pelvis'][2,:3]).min()-p['pelvis'][2,3])
    shift=(offset-.004)*Z
    for name,f in p.items():
        if name not in ('roller','root'):f[:,3]+=shift
    for s in BOTH:
        if (i in (646,651,657,677,714,718,681,654) and
            p['hand'+str(s)][2,3]-shift[2]<.08):
            h=p['hand'+str(s)]
            wrist(p,s,h[:,3]-shift,p['forearm'+str(s)][:,3]-joint(p,s),-h[:,2],h[:,0])
        if i==701:
            wrist(p,s,v(.081,.243*s,.036),s*Y+.55*Z,X,-Z)
        if i==713 and s==1:
            wrist(p,s,v(-.077,-.159,.042),v(1.2,.9,-.4),X,-Z)
        if i in (694,701,719,764) or (i==714 and s==1) or (i in (681,691) and s==-1):
            plant(p,s,p['foot'+str(s)][:,3]-shift,pole=Z+Y if i in (681,691) else Z)


def roll(i,p,t,q):
    if i==672:
        standing(p)
        for s in BOTH:hips(p,s)
        x=-.081+.18*q
        plant(p,-1,v(x,-.136,.172),4)
        p['roller']=frame(v(.045,-.136,.044))
        return
    prone=i in (646,651,654,718)
    lateral=i in (681,691,713)
    if i in (657,677,714):
        h=.261 if i==714 else .227
        chest(p,Z*h,-52-3*q if i==714 else -26-8*q,pelvis=-28)
        for s in BOTH:
            if i==714 and s==-1:freeleg(p,s,148,96,-63,-44,61)
            elif i==714:plant(p,s,v(.533,.14,.09),pole=Z)
            else:freeleg(p,s,89 if i==677 else 94,83,-49)
            wrist(p,s,v(-.474,.236*s,.026),-X,-X,-Z)
        x={657:.604,677:.216,714:-.015}[i]
    elif prone:
        h={646:.268,651:.602,654:.204,718:.265}[i]
        chest(p,Z*h,88,head=-14,pelvis=88)
        for s in BOTH:
            if i==646 and s==-1:freeleg(p,s,-77,-103,154,-71,-7)
            elif i==651:freeleg(p,s,-12,-91,162)
            else:freeleg(p,s,-86,-88,161)
            if i==654 and s==-1:extend(p,s,X-.061*Z,Y,-Z)
            else:wrist(p,s,v(.57 if i==651 else .991 if i in (646,654) else .809,s*.206,.031),-X+s*Y,X,-Z)
        x={646:-.12,651:-.336,654:.684,718:-.244}[i]
    else:
        h={681:.335,691:.316,701:.174,713:.326}.get(i,.266)
        chest(p,Z*h,-89 if i!=764 else -103+26*q,turn={719:20,694:-36,701:-14}.get(i,0),head=7,pelvis=-86)
        for s in BOTH:
            if lateral:freeleg(p,s,90,88,-39,s*3)
            else:plant(p,s,v(.506,s*.151,.09),pole=Z)
            if i==691:extend(p,s,-X+.16*Z,Y*s,Z)
            elif i==719:folded(p,s)
            elif i==694:folded(p,s)
            elif i==764:ears(p,s)
            else:wrist(p,s,v(.073,s*.246,.052),s*Y,X,-Z)
        if lateral:rotate_pose(p,rx(-69 if i==691 else -88),h*Z)
        if i in (681,691):
            plant(p,-1,v(.346+.178*(q-.5),.335,.091),pole=Z+Y)
            if i==681:wrist(p,-1,v(-.266,.413,.029),-X,X,-Z)
        x={681:.229,691:-.304,694:-.184,701:-.618,713:.622,719:-.332,764:-.336}[i]
    r=.044 if i==701 else .079
    dx=(q-.5)*(.043 if i==701 else .068 if i in (714,764) else .094 if i==691 else .178)
    if i==646:
        d=unit(-.336*X-Y)
        move(p,-dx*d)
        p['roller']=compose(yaw(v(-.081,-.34,.079),-109),rotate_y(-dx*57.296/r))
        return
    move(p,-dx*X)
    p['roller']=rotate_y(-dx*57.296/r,v(x+dx*.13,{654:-.193,701:.073,694:.124}.get(i,0),r))


def floor(i,p,t,q):
    if i in (690,756,759,763):
        h=.056+FEMUR*cos(rad(19+12*q))
        c=v(.114+.108*q,0,h)
        if i==763:c=v(.039+.064*q,0,.462)
        lean={690:5,756:61,759:14,763:8}[i]
        chest(p,c,lean,turn=-78*q if i==756 else 0,head=-6)
        plant(p,-1,v(.62 if i==756 else .572,-.189,.09),pole=Z)
        if i==763:freeleg(p,1,-29,-166,233)
        else:freeleg(p,1,-19-12*q,-90,163)
        for s in BOTH:
            if i==756:
                a=joint(p,s)
                if s==1:wrist(p,s,v(.692,.176,.031),-X,X,-Z)
                else:extend(p,s,down(26+142*q,-46*sin(pi*q)),-X,X)
            elif i==759:wrist(p,s,v(.56,-.146+.073*s,.513),s*Y,-Z,X)
            else:hips(p,s)
        if i==759:
            grips={s:v(-.512,-.516+.024*s,.142) for s in BOTH}
            a=v(.544,-.182,.141)
            line(p,'strap',a-.045*X,a+.045*X)
            for s in BOTH:line(p,'band'+str(s),a+s*.045*X,grips[s])
        return
    if i in (684,685,699,705):
        chest(p,.136*Z,90-19*q if i==705 else 90,head=-3,pelvis=90)
        grips={}
        for s in BOTH:
            if i==685 and s==-1:freeleg(p,s,-90-21*q,-108-47*q,171,16+48*q,52*q)
            elif i==705 and s==-1:freeleg(p,s,-92-18*q,-226-8*q,219)
            elif i in (684,699) and s==-1:freeleg(p,s,-92,-173-49*q,203)
            else:freeleg(p,s,-90,-90,13)
            if i==685:extend(p,s,s*Y-.102*Z,X,-Z)
            elif i==684:grips[s]=wrist(p,s,v(.162,.133*s,.237),s*Y,-X,-s*Y)
            elif i==705 and s==-1:
                target=p['foot-1'][:,3]-.041*Y
                d=unit(target-joint(p,s))
                wrist(p,s,target-.092*d,-Y,d,Y)
            elif i==705:wrist(p,s,v(.048,.119*s,.032),s*Y,-X,-Z)
            else:wrist(p,s,v(.737,.165*s,.026),s*Y,X,-Z)
        if i==684:band(p,p['foot-1'],grips)
        return
    if i==682:
        # Alternate six hand placements, then bring the feet up in eight steps.
        def walking(side,n,u):
            index=max(0,min(n-1,u*n))
            count=int(index)
            phase=min(1,max(0,u*n-count))
            progress=sum((1 if k<count else ease(phase,0,1) if k==count else 0)
                         for k in range(n) if k%2==(side+1)//2)
            lifted=sin(phase*pi)**2 if count%2==(side+1)//2 else 0
            return progress*2/n,lifted
        hands={s:walking(s,6,min(1,t/.49)) for s in BOTH}
        feet={s:walking(s,8,max(0,(t-.51)/.49)) for s in BOTH}
        front=sum(a[0] for a in hands.values())/2
        back=sum(a[0] for a in feet.values())/2
        reach=front-back
        x=back+.766*reach
        pitch=78*reach
        # A planted palm constrains shoulder height during the walkout.
        # Respect the opposite support during each hand or foot swing.
        bend=161-69*reach+9*sin(pi*reach)
        lean=rad(bend)
        h=.934
        for s in BOTH:
            f,lift=hands[s]
            dx=.247+f-x-.493*sin(lean)
            h=min(h,.037+.061*lift+sqrt(.578**2-dx*dx)-.493*cos(lean))
            f,lift=feet[s]
            h=min(h,sole_height(pitch)+.061*lift+sqrt(max(.001,.848**2-(x-f)**2)))
        chest(p,v(x,0,h),bend,head=-9,pelvis=78)
        for s in BOTH:
            f,lift=feet[s]
            plant(p,s,v(f,.126*s,sole_height(pitch)+.061*lift),pitch,X+.2*s*Y-Z)
            f,lift=hands[s]
            wrist(p,s,v(.247+f,.202*s,.037+.061*lift),-X,X,-Z)
        return
    if i==675:
        pitch=80*(1-q)
        chest(p,(.534+.044*q)*Z,89,head=-12,pelvis=73)
        for s in BOTH:
            plant(p,s,v(-.768+.974*q,s*(.13+.187*q),sole_height(pitch)+.102*sin(pi*q)),pitch,X+Y*s-Z)
            wrist(p,s,v(.556,.203*s,.037),-X,X,-Z)
        return
    if i in (679,716):
        r=BALLS[i]
        p['ball']=frame(Z*r)
        if i==679:
            chest(p,v(-.348,0,.462-.012*q),61+14*q,head=4,pelvis=14)
            for s in BOTH:
                plant(p,s,v(.148,.387*s,.091),pole=Z)
                wrist(p,s,v(.244,.176*s,.239),s*Y,-X,-s*Y)
        else:
            chest(p,v(0,0,.72),111+12*q,head=5,pelvis=49)
            for s in BOTH:
                plant(p,s,v(-.58,.158*s,sole_height(58)),58)
                wrist(p,s,v(.576,.217*s,.038),X,X,-Z)
        return
    if i==693:
        rock=50-26*q
        c=v(-FEMUR*sin(rad(rock)),0,.058+FEMUR*cos(rad(rock)))
        chest(p,c,-31-24*q,head=-10-20*q,pelvis=-7)
        for s in BOTH:
            step(p,s,-rock,90,166)
            wrist(p,s,v(-.410,.158*s,.213),-X+.38*s*Y,-Z,-s*Y)
        return
    # Quadruped. The planted knees are the pivot for the rock back.
    if i==762:
        # Keep palms and knees fixed as the pelvis rolls and the neck nods.
        chest(p,.479*Z,74.6+.8*q,head=-28+57*q,pelvis=59+46*q)
        for s in BOTH:
            step(p,s,0,90,166)
            wrist(p,s,v(.493,.198*s,.037),-X+.24*s*Y,X,-Z)
        return
    rock=({664:38+24*q,761:3+49*q,689:12*q}.get(i,0))
    c=v(-FEMUR*sin(rad(rock)),0,.052+FEMUR*cos(rad(rock)))
    bend={658:8*q,762:18*q-10,664:22,761:6*q}.get(i,0)
    if i==663:bend=3+16*q
    if i==648:bend=-4
    chest(p,c,81+bend,head=26*q-12 if i in (658,762) else -11,pelvis=83-15*q)
    for s in BOTH:
        if i==648 and s==-1:freeleg(p,s,12,-141-12*q,158)
        elif i==678 and s==-1:freeleg(p,s,-41+32*sin(t*2*pi),-98,-176,-28-26*cos(t*2*pi),-27)
        else:freeleg(p,s,rock,-90,164)
        if i==663 and s==-1:
            center=v(.492,-.482,.294)
            p['ball']=frame(center)
            a=joint(p,s)
            elbow=ik(a,center,Z,UPPER,.342)
            wrist(p,s,elbow+FORE*X,elbow-a,X,-Z)
        elif i==648 and s==-1:
            target=p['foot-1'][:,3]-.04*Y
            d=unit(target-joint(p,s))
            wrist(p,s,target-.107*d,-Y,d,Y)
        elif i==664:wrist(p,s,v(.535,.204*s,.041),s*Y-X+.48*Z,X,-Z)
        else:wrist(p,s,v(.535,.204*s,.026),s*Y-X,-X if i==689 else X,-Z)

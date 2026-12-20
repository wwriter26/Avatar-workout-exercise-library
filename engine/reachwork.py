"""Upper-limb mobility, supported presses and bodyweight progressions.

Coordinates in metres, with +X forward and +Z upward. Hard supports drive
wrist and ankle targets. Loads follow the reconstructed grip pose.
"""
from math import cos, sin, sqrt, pi, atan2
import numpy as np
from geometry import Model, X, Y, Z, O, frame, along, unit, v, at, compose, rad, rotate_y
from motion import GRIP, HIPS, UPPER, FORE, TIBIA, FEMUR, ik, yaw
from posture import chest, joint, plant, standing, extend, wrist, grip, wall, rx, down
from core import BOTH, ease, wave, support, arm, line, bell
import body
import press
import push
import pull


def rhythm(t, hold=.1):
    return ease(t,.025,.5-hold/2)-ease(t,.5+hold/2,.975)


def chair(m):
    m.attach('root')
    m.beam('pad',-.158*X+.41*Z,.249*X+.41*Z,.39,.05,corner=.25)
    for s in BOTH:
        for x in (-.11,.201):
            a=v(x,s*.166,.024)
            m.beam('steel',a,a+Z*(.807 if x<0 else .367),.031,.031)
            m.tube('rubber',a-.023*Z,a+.013*Z,.025)
        m.beam('frame',v(-.11,.166*s,.19),v(.201,.166*s,.19),.025,.025)
    m.beam('pad',v(-.139,-.184,.788),v(-.139,.184,.788),.049,.143,corner=.2)


def sitting(p,lean=0,turn=0):
    chest(p,.544*Z,lean,turn,head=-.22*lean)
    press.feet(p,.147,.435)


def relaxed(p,s,sit=False):
    if sit:
        return arm(p,s,v(.284,.157*s,.58),-X+.5*s*Y,X,-Z)
    return extend(p,s,-Z+.106*s*Y,-X)


def free(p,s,d,pole,palm):
    d=unit(d)
    return arm(p,s,joint(p,s)+.5795*d,pole,d,palm)


def rod(m,name='rod',length=1.06):
    m.attach(name)
    m.tube('steel',-.5*length*Y,.5*length*Y,.016)
    for s in BOTH:
        m.tube('rubber',s*Y*(length*.5-.043),s*Y*(length*.5+.003),.019)


def supine(p):
    chest(p,.113*Z,-90,head=5,pelvis=-86)
    for s in BOTH:
        plant(p,s,v(.458,.129*s,.09),pole=Z)


def table(m,x,y,z,length,width,bone):
    m.attach(bone)
    m.beam('pad',v(x-length/2,y,z-.022),v(x+length/2,y,z-.022),width,.044)
    for s in BOTH:
        b=v(x+.39*length*s,y,.037)
        m.beam('steel',b,b+(z-.074)*Z,.052,.052)
        m.beam('frame',b-.41*width*Y,b+.41*width*Y,.057,.058)


def wall_frame(m,x=.531):
    # Narrow face strips leave the hand path readable through a side camera.
    wall(m,x+.019,2.012,1.16)
    m.attach('root')
    for y in (-.225,.225):
        m.beam('frame',v(x+.009,y,.924),v(x+.009,y,1.99),.162,.018,hint=Y)


def therapy_model(m,i):
    if i<=1063:
        table(m,.748,0,.802,.527,.343,'counter')
    elif i<=1068:
        chair(m)
        table(m,.754,0,.756,.894,1.21,'root')
        if i!=1067:
            m.attach('cloth')
            w=.586 if i in (1064,1068) else .18
            m.beam('steel',-.115*X,.115*X,w,.012,corner=.2)
        else:
            m.attach('rest')
            m.beam('rubber',-.094*X,.094*X,.196,.025)
    elif i==1069:
        chair(m)
    elif i in (1072,1073):
        rod(m,length=.86 if i==1072 else .77)
    elif i>=1081:
        if i==1082:
            m.attach('sidewall')
            for y in (-.33,.33):
                m.beam('steel',v(y,0,.034),v(y,0,1.971),.031,.031)
            m.beam('frame',v(0,0,.015),v(0,0,1.994),.632,.028,hint=X)
        elif i==1089:
            m.attach('root')
            for y in (-.272,.272):
                m.beam('frame',v(.545,y,.017),v(.545,y,1.847),.155,.028,hint=Y)
            for z in (.028,1.837):
                m.beam('steel',v(.55,-.36,z),v(.55,.36,z),.03,.03)
        elif i in (1083,1084,1085):
            m.attach('root')
            m.beam('frame',v(.544,0,.011),v(.544,0,2.012),1.153,.026,hint=Y)
            for y in (-.58,.58):
                m.beam('steel',v(.548,y,.018),v(.548,y,2.012),.022,.024)
        else:
            wall_frame(m)
        if i in (1083,1084,1085):
            m.attach('cloth')
            m.beam('steel',-.094*Z,.094*Z,.151,.014,hint=Y)


def pendulum(p,i,u,s):
    f=sin(2*pi*u) if i!=1062 else 0
    shared=(cos(2*pi*u) if i==1063 else sin(2*pi*u) if i==1062 else 0)
    side=s*Y
    standing(p,.846,.204,lean=65,head=-4,x=-.113+.045*f,y=.043*s*shared)
    p['counter']=frame(-.337*side)
    arm(p,-s,v(.704,-s*.322,.828),-X-.472*side,X,-Z)
    free(p,s,-Z+.32*f*X+side*(.145+.275*shared),-X,-side)


def seated_mobility(p,i,t,u,s,q):
    if i==1069:
        sitting(p)
        for j in BOTH:
            angle=rad(18+115*q)
            push.reach(p,j,-Z+.24*j*Y,sin(angle)*X-cos(angle)*Z+.24*j*Y,
                       cos(angle)*X+sin(angle)*Z)
        return
    circles=i==1068
    bilateral=i in (1064,1068)
    lean={1064:4+38*q,1065:9+31*q,1066:13,1067:10,1068:17-9*cos(2*pi*t)}[i]
    sitting(p,lean)
    if i==1067:
        relaxed(p,-s,True)
        a=joint(p,s)
        elbow=a+UPPER*unit(X-.801*Z+.151*s*Y)
        theta=rad(6+92*q)
        fore=cos(theta)*X+sin(theta)*Z
        hand=along(elbow+FORE*fore,elbow,cos(theta)*Z-sin(theta)*X)
        press.arm(p,s,hand,None,elbow)
        p['rest']=frame(v(max(.383,elbow[0]),elbow[1],.768))
        return
    for j in BOTH:
        if j!=s and not bilateral:
            relaxed(p,j,True)
            continue
        if circles:
            x=.521-.152*cos(2*pi*t)
            y=.153*j+.11*sin(2*pi*t)
        elif i==1066:
            a=rad(-18+60*q)
            x=.277+.275*cos(a)
            y=s*(.223+.275*sin(a))
        else:
            x=.394+(.423 if bilateral else .334)*q
            y=j*(.164 if bilateral else .143+.308*q)
        g=v(x,y,.795)
        hand=unit(X+(s*(-.28+.947*q)*Y if i==1066 else O))
        # Solve a horizontal elbow slice above the table, avoiding a
        # downward pole that would send the forearm through the surface.
        a=joint(p,j)
        h=.827
        start=a+(h-a[2])*Z
        end=g+(h-g[2])*Z
        r1=sqrt(UPPER**2-(a[2]-h)**2)
        r2=sqrt(FORE**2-(g[2]-h)**2)
        elbow=ik(start,end,j*Y,r1,r2)
        press.arm(p,j,along(g,g-hand,-Z),None,elbow)
        center=g+.074*hand-.033*Z
        p['cloth']=frame(center-Y*y if bilateral else center)


def floor_reach(p,i,s,q,u):
    supine(p)
    for j in BOTH:
        side=j*Y
        a=joint(p,j)
        if i in (1070,1076) and j!=s:
            free(p,j,X+side*.19-.054*Z,Z,-Z)
        elif i==1070:
            theta=rad(8+100*q)
            push.reach(p,j,Z+.051*X,sin(theta)*X+cos(theta)*Z,-side)
        elif i==1071:
            # The shoulder girdle advances with the reaching arms.
            p['spine'][:,3]=Z*(.113+.03*q)
            p['neck'][:,3]=v(-.516,0,.113+.025*q)
            free(p,j,Z-.155*(1-q)*side,-X,-side)
        elif i==1072:
            theta=rad(18+138*q)
            d=cos(theta)*X+sin(theta)*Z
            g=push.reach(p,j,d-.087*Z+.066*side,d+.052*Z+.032*side,
                         sin(theta)*X-cos(theta)*Z)
            p['rod']=frame(g-Y*g[1])
        elif i==1073:
            d=sin(rad(47*q))*s*Y+cos(rad(47*q))*Z
            elbow=joint(p,s)+UPPER*unit(X+.193*s*Y)
            hand=along(elbow+FORE*d,elbow,X)
            g=at(hand,GRIP)
            if j==s:
                press.arm(p,j,hand,None,elbow)
            else:
                grip(p,j,g-.461*s*Y,Z,X,-Z-.2*X+(.22+1.83*q)*j*Y)
            p['rod']=frame(g-.231*s*Y)
        elif i==1074:
            theta=rad(13+144*q)
            d=cos(theta)*X+sin(theta)*side
            free(p,j,d-.079*Z,-Z,Z)
        elif i==1075:
            a=rad(6+63*q)
            push.reach(p,j,cos(a)*side-sin(a)*X-.068*Z,-X+.012*Z,Z)
        elif i==1076:
            free(p,j,Z+.285*(sin(2*pi*u)*X+cos(2*pi*u)*side),-X,-side)


def active_range(p,i,q):
    standing(p)
    for j in BOTH:
        side=j*Y
        theta=rad({1077:8+139*q,1078:7+123*q,1079:6+34*q,1080:10+98*q}[i])
        heading={1077:X,1078:side,1079:-X,1080:unit(.67*X+side)}[i]
        d=sin(theta)*heading-cos(theta)*Z
        if i in (1077,1079): d+=.084*side
        free(p,j,d,-.47*Z-.172*X-.145*side,
             -side if i in (1077,1079) else unit(X-.67*side) if i==1080 else X)


def wall_work(p,i,u,s,q):
    lean={1081:6*q,1082:0,1083:4,1084:7,1085:7,1086:0,1087:0,
          1088:6,1089:5,1090:0}[i]
    sw=.122*sin(2*pi*u) if i==1088 else 0
    if i in (1086,1087,1090):
        beta=rad((8+13*q) if i==1086 else (9-1.05*q) if i==1087 else 9+10*q)
        axis=sin(beta)*X+cos(beta)*Z
        ankle=v(-.242 if i!=1090 else -.188,0,.09)
        chest(p,ankle+.844*axis,np.degrees(beta),head=-4,pelvis=np.degrees(beta))
        for j in BOTH:
            plant(p,j,ankle+.143*j*Y,0)
    else:
        standing(p,.922 if i!=1088 else .894,.183,lean=lean,y=sw)
    for j in BOTH:
        side=j*Y
        if i<=1085 and j!=s:
            relaxed(p,j)
            continue
        if i==1082:
            p['sidewall']=frame(.632*side)
            arm(p,j,v(.038,.592*s,1.254+.544*q),-Z+.156*X,Z,side)
            continue
        if i<=1085:
            y,z={1081:(.21,1.16+.614*q),
                 1083:(.244+.132*sin(2*pi*u),1.384+.132*cos(2*pi*u)),
                 1084:(.053+.401*q,1.379),
                 1085:(.08+.328*q,1.225+.498*q)}[i]
            cloth=i!=1081
            w=v(.505-.014*cloth,y*s,z)
            arm(p,j,w,-Z-.31*X+.24*side,Z,X)
            if cloth:
                p['cloth']=frame(w+.033*X+.079*Z)
        elif i==1089 and j==s:
            start=v(.505,j*.272,1.35)
            finish=joint(p,-s)+.105*X+.051*side
            k=unit((1-q)*Z-q*side)
            arm(p,j,(1-q)*start+q*finish-.095*sin(q*pi)*Z,
                -Z+.302*side+.842*q*X,k,(1-q)*X-q*X-.61*sin(q*pi)*Z-.51*sin(q*pi)*side)
        else:
            w=v(.505,j*(.178 if i==1090 else .272),1.645 if i==1090 else 1.35)
            arm(p,j,w,-Z+.173*side-X if i==1090 else -X+.742*side-.385*Z,Z,X)


def therapy_pose(i,p,t,u,s,q):
    if i<=1063:pendulum(p,i,u,s)
    elif i<=1069:seated_mobility(p,i,t,u,s,q)
    elif i<=1076:floor_reach(p,i,s,q,u)
    elif i<=1080:active_range(p,i,q)
    else:wall_work(p,i,u,s,q)


SINGLE={1061,1062,1063,1065,1066,1067,1070,1073,1076,1081,1082,1083,1084,1085,1089}
CLOSED={1072,1073}
ALTERNATING=set()


def model(i):
    if i==1206:m=press.model(89)
    else:
        m=Model()
        body.build(m,i not in CLOSED)
    m.attach('root')
    if 1061<=i<=1090:therapy_model(m,i)
    elif 1091<=i<=1115:chair_strength_model(m,i)
    elif 1116<=i<=1140:chest_strength_model(m,i)
    elif 1141<=i<=1160:overhead_model(m,i)
    elif 1161<=i<=1180:elbow_model(m,i)
    elif 1181<=i<=1200:horizontal_model(m,i)
    elif 1201<=i<=1210:support_drill_model(m,i)
    else:raise KeyError(i)
    return m


def pose(i,t):
    p={'root':frame(O)}
    u=2*t%1 if i in SINGLE or i in ALTERNATING else t
    s=-1 if t<.5 else 1
    q=rhythm(u,.27 if i==1128 else .1)
    if i<=1090:therapy_pose(i,p,t,u,s,q)
    elif 1091<=i<=1115:chair_strength_pose(i,p,t,u,s,q)
    elif 1116<=i<=1140:chest_strength_pose(i,p,t,u,s,q)
    elif 1141<=i<=1160:overhead_pose(i,p,t,u,s,q)
    elif 1161<=i<=1180:elbow_pose(i,p,t,u,s,q)
    elif 1181<=i<=1200:horizontal_pose(i,p,t,u,s,q)
    elif 1201<=i<=1210:support_drill_pose(i,p,t,u,s,q)
    else:raise KeyError(i)
    return p

def resistance(m,name='band'):
    m.attach(name)
    m.tube('band',O,Z,.009)


def draw_band(p,a,b,name='band'):
    push.stretch(p,name,a,b)


def med_ball(m,r=.124):
    m.attach('ball')
    m.oval('rubber',O,(r,r,r))
    m.tube('frame',-.008*Z,.008*Z,r+.001,steps=36)


def chest_band(m,z):
    m.attach('root')
    m.tube('band',v(-.144,-.171,z),v(-.144,.171,z),.009)
    for j in BOTH:
        m.tube('band',v(-.144,.17*j,z),v(-.006,.217*j,z),.009)
        resistance(m,'band'+str(j))
        m.attach('root')


def chair_strength_model(m,i):
    chair(m)
    if i==1095:rod(m,length=.777)
    elif 1097<=i<=1100:med_ball(m)
    elif i in (1101,1102,1103):chest_band(m,.865)
    elif i in (1104,1105,1106):
        for j in BOTH:
            resistance(m,'band'+str(j))
            if i==1104:resistance(m,'shinband'+str(j))
    elif 1107<=i<=1110:resistance(m)
    elif i>=1111:
        if i==1114:pull.dumbbell(m,'weight')
        else:
            for j in BOTH:pull.dumbbell(m,'weight'+str(j),.059 if i==1115 else .069)


def forward_press(p,j,q,angle=0,chin=False):
    side=j*Y
    a=joint(p,j)
    reach=sin(rad(angle))*Z+cos(rad(angle))*X
    normal=cos(rad(angle))*Z-sin(rad(angle))*X
    return grip(p,j,a+(.163 if not chin else .203)*(1-q)*X+
                (.091*(1-q)+.065*q)*side+(.072 if chin else -.072)*(1-q)*Z+
                .642*q*reach,reach,-normal,-Z+.62*side-.28*X)


def seated_raise(p,j,q,angle):
    # Start outside the seated thighs so a weight never cuts through the seat.
    side=j*Y
    theta=rad(7+84*q)
    front=cos(rad(angle))*X+sin(rad(angle))*side
    d=sin(theta)*front-cos(theta)*Z+.23*(1-q)*side
    palm=-side if angle else -cos(theta)*X-sin(theta)*Z
    return free(p,j,d,-X-Z+.249*side,palm)


def hold_ball(p,center,grip_axis=Y):
    p['ball']=frame(center)
    for j in BOTH:
        g=center+.138*j*grip_axis
        d=g-joint(p,j)
        grip(p,j,g,d,-j*grip_axis,-Z+.42*j*grip_axis)


def chair_strength_pose(i,p,t,u,s,q):
    sitting(p,turn=(-24*s*q if i==1093 else 36*s*q if i==1099 else 0))
    b=p['spine']
    if 1097<=i<=1100:
        if i==1097:
            center=v(.297+.071*q,0,.922)
            p['ball']=frame(center)
            for j in BOTH:
                g=center+(.136-.005*q)*j*Y
                grip(p,j,g,X,-j*Y,-Z+.82*j*Y)
        elif i==1098:hold_ball(p,v(.296+.338*q,0,.944+.083*q))
        elif i==1099:hold_ball(p,at(b,v(.317+.157*q,0,.239+.567*q)),b[:,1])
        else:hold_ball(p,v(.281-.232*q+.128*sin(pi*q),0,.959+.689*q))
        return
    hands={}
    for j in BOTH:
        side=j*Y
        a=joint(p,j)
        k=q if i not in ALTERNATING or s==j else 0
        if i==1091:
            forward_press(p,j,k,4,True)
        elif i==1092:
            push.db_overhead(p,j,387,k)
        elif i==1093:
            target=at(b,v(.225+.383*k,j*(.193-.305*k),.574))
            grip(p,j,target,b[:,0],-Z,-Z+side*.34)
        elif i==1094:
            theta=rad(11+72*q)
            d=cos(theta)*X+sin(theta)*side
            push.reach(p,j,d-.112*Z,Z,cos(theta)*(-side)+sin(theta)*X)
        elif i==1095:
            g=v(.266-.193*q+.066*sin(pi*q),j*.278,.974+.687*q)
            grip(p,j,g,Z,X,-Z+.636*side)
            p['rod']=frame(g-.278*side)
        elif i==1096:
            theta=rad(-43+112*q)
            d=cos(theta)*X+sin(theta)*Z
            g=.493*b[:,2]+b[:,3]+.607*d+j*.035*Y
            grip(p,j,g,d,-side,-Z+.2*side)
        elif i in (1101,1102,1103):
            if i==1103:
                theta=rad(7+98*q)
                d=sin(theta)*X+cos(theta)*side
                g=free(p,j,d-.126*Z,-X-.285*Z,-Z)
            else:
                g=forward_press(p,j,k)
                # Feed the band through the inner edge of the closed hand,
                # clear of the forearm when the elbow extends.
                g=g+.038*j*p['hand'+str(j)][:,1]
            draw_band(p,v(-.006,.217*j,.865),g,'band'+str(j))
        elif i in (1104,1105,1106):
            g=push.db_overhead(p,j,388,k) if i==1104 else seated_raise(p,j,k,48 if i==1105 else 0)
            base=v(.537,.197*j,.013)
            if i==1104:
                knee=v(.383,.222*j,.481)
                draw_band(p,base,knee,'shinband'+str(j))
                base=knee
                g=g-.038*j*p['hand'+str(j)][:,1]
            draw_band(p,base,g,'band'+str(j))
        elif i==1107:
            theta=rad(-12+63*q)
            hands[j]=push.reach(p,j,-Z+.056*X+.113*side,
                                cos(theta)*X+sin(theta)*side,-side)
        elif i==1108:
            if j!=s:hands[j]=grip(p,j,v(.167,-s*.079,1.043),Z,-side,-Z+side)
            else:
                alpha=rad(33+129*q)
                hands[j]=push.reach(p,j,-Z+.283*X+.365*side,
                                    sin(alpha)*((q-.62)*1.66*side+.76*X)+cos(alpha)*Z,-side)
        elif i==1109:
            if j!=s:hands[j]=grip(p,j,v(-.227,.012*j,.932),-X,-side,-Z)
            else:
                alpha=rad(108-102*q)
                hands[j]=push.reach(p,j,Z+.085*side,
                                    -sin(alpha)*X+cos(alpha)*Z,-side)
        elif i==1110:
            if j==s:
                g=v(.211+.118*q,s*(.029+.428*q),.809+.643*q)
                hands[j]=grip(p,j,g,X+.628*Z,-side,-Z+side*.55)
            else:hands[j]=grip(p,j,v(.234,.174*j,.685),X,-Z,-Z)
        elif i==1114 and j!=s:
            relaxed(p,j,True)
        elif i>=1111:
            if i in (1111,1112):g=seated_raise(p,j,k,47 if i==1112 else 0)
            elif i==1115:
                a=rad(12+72*q)
                g=push.reach(p,j,side-.069*Z,cos(a)*X+sin(a)*Z,
                             sin(a)*X-cos(a)*Z)
            elif i==1113:g=push.db_overhead(p,j,337,k,arnold_spread=-.043)
            else:g=push.db_overhead(p,j,387,k)
            push.dumbbell(p,j,g,'weight' if i==1114 else None)
    if hands:draw_band(p,hands[-1],hands[1])


SINGLE.update([1099,1108,1109,1110,1114])
CLOSED.update([1091,1092,1093,1095,1101,1102,1103,1104,1105,1106,1107,1108,1109,1110,1111,1112,1113,1114,1115])
ALTERNATING.update([1091,1092,1093,1102,1113])


# Chest work: the curved path of a fly is driven by elbow angle, whereas
# presses use a grip target and a travelling elbow. Bench contact is shared.
INCLINE={1117,1120,1121,1129,1130}
BRIDGE={1124,1125,1135}
SQUEEZE={1116,1117,1118}
ON_FLOOR={1118,1123,1124,1125,1133,1134,1135,1136,1137}
BAR_BENCH={1127,1128,1129,1130}


def pulley_station(m,band=False):
    m.attach('station')
    a=.036*Z
    m.beam('frame',a-.192*X,a+.192*X,.09,.067)
    m.beam('steel',a,1.73*Z,.06,.05)
    m.attach('wheel')
    m.tube('band' if band else 'rubber',-.027*Y,.027*Y,.056)
    m.tube('steel',-.029*Y,.029*Y,.022)
    push.cord(m,'cord',band)
    push.handle(m,'',band)


def attach_line(p,s,g,anchor,eye=None):
    p['station']=frame(anchor-anchor[2]*Z-.025*X)
    p['wheel']=frame(anchor)
    if eye is None:
        push.drawn(p,s,g,anchor,name='cord')
        p['handle']=p.pop('handle'+str(s))
        p['cord']=p.pop('cord'+str(s))
    else:
        # Tip the connector around the grip so the cable clears the wrist.
        axis=p['hand'+str(s)][:,1]
        p['handle']=along(g,g+np.cross(eye,axis),eye)
        push.stretch(p,'cord',at(p['handle'],.105*X),anchor)


def kneel(p,s=None,lean=0):
    chest(p,.472*Z,lean,head=-lean*.42)
    for j in BOTH:
        if s is not None and s!=j:
            plant(p,j,v(.488,.158*j,.09),pole=Z+.27*X)
        else:
            knee=v(0,j*HIPS,.049)
            press.leg(p,j,knee,knee-TIBIA*X,169)


def hex_press_pair(m):
    # The centers are 152 mm apart. A 76 mm apothem on each head
    # gives two flat faces on the shared contact plane.
    radius=.076/cos(pi/6)
    for j in BOTH:
        m.attach('weight'+str(j))
        m.tube('chrome',-.119*Y,.119*Y,.014)
        for k in BOTH:
            d=k*Y
            m.tube('steel',.056*d,.073*d,.022)
            m.tube('rubber',.069*d,.134*d,radius,steps=6,hint=Z)
            m.tube('frame',.132*d,.136*d,.055)
            m.tube('steel',.133*d,.137*d,.016)


def chest_strength_model(m,i):
    if i>=1138:
        if i==1139:chair(m)
        pulley_station(m,i==1138)
        return
    if i not in ON_FLOOR:
        press.make_bench(47 if i in INCLINE else 48 if i==1122 else 45,m)
    if i in BAR_BENCH:press.grip_bar(m)
    elif i in SQUEEZE:hex_press_pair(m)
    elif i==1123:
        for j in BOTH:bell(m,'weight'+str(j))
    elif i==1136:med_ball(m)
    elif i==1137:
        m.attach('root')
        m.tube('band',v(-.265,-.181,.017),v(-.265,.181,.017),.011)
        for j in BOTH:resistance(m,'band'+str(j))
    elif i in SINGLE and i!=1125:pull.dumbbell(m,'weight')
    else:push.pair(m)


def bench_setup(p,i,s):
    if i in BRIDGE:
        chest(p,.347*Z,-116,head=24,pelvis=-114)
        for j in BOTH:
            if i==1125 and j==-s:
                h=joint(p,j,'leg')
                d=unit(X+.361*Z+.087*j*Y)
                press.leg(p,j,h+FEMUR*d,h+(FEMUR+TIBIA)*d,-31)
            else:
                plant(p,j,v(.474,j*.148,.09),pole=Z)
    elif i in ON_FLOOR:supine(p)
    else:
        style=47 if i in INCLINE else 48 if i==1122 else 45
        press.bench_pose(style,p,0)
        for j in BOTH:
            p.pop('weight'+str(j),None)
            h=joint(p,j,'leg')
            if i==1126:
                press.leg(p,j,h+FEMUR*Z,h+FEMUR*Z+TIBIA*X,-57)
            if i==1127:
                d=unit(X+.114*j*Y-.095*Z)
                press.leg(p,j,h+FEMUR*d,h+(FEMUR+TIBIA)*d,-76)


def floor_press(p,j,q,kettlebell=False,narrow=False):
    a=joint(p,j)
    side=j*Y
    u=rad(8+(94 if not narrow else 90)*q)
    d=unit(.863*X+side) if not narrow else unit(X-.103*side)
    elbow=a+UPPER*(cos(u)*Z+sin(u)*d)
    spread=(.076 if narrow else .203+.171*q)
    goal=a+(.039+.167*q)*X
    delta=spread*side+goal[0]*X-elbow
    delta[2]=0.
    hand=along(elbow+delta+sqrt(FORE**2-delta@delta)*Z,elbow,-side if kettlebell or narrow else X)
    if narrow:
        # Hold two parallel bells flush along their inward faces.
        w=hand[:,3]
        w[1]=.10*j
        hand=along(w,w-Z,-side)
        press.arm(p,j,hand,-Z+.759*X+.487*side)
    else:
        press.arm(p,j,hand,None,elbow)
    return at(hand,GRIP)


def bench_fly(p,j,k):
    side=j*Y
    angle=rad(5+83*k)
    outward=cos(angle)*side-sin(angle)*Z
    d=cos(angle)*Z+sin(angle)*side
    return push.reach(p,j,d,d-.245*outward,-outward)


def chest_strength_pose(i,p,t,u,s,q):
    if i>=1138:
        if i==1139:sitting(p)
        elif i==1140:kneel(p,s,4)
        else:push.stand(p,tilt=6,stride=-.244*s,height=.861)
        relaxed(p,-s,i==1139)
        g=forward_press(p,s,q)
        a=joint(p,s)
        attach_line(p,s,g,v(-.749,.547*s,a[2]-.038),Z-.44*X)
        return
    bench_setup(p,i,s)
    if i==1136:
        a=rad(78*q)
        hold_ball(p,joint(p,1)-.191*Y+.612*(Z*cos(a)-X*sin(a)))
        return
    for j in BOTH:
        if i in SINGLE and j!=s and i!=1125:
            free(p,j,X+.37*j*Y+.065*Z,-Z,-j*Y)
            continue
        side=j*Y
        a=joint(p,j)
        k=q if i not in ALTERNATING or j==s else 0.
        if i in BAR_BENCH:
            width=.211 if i==1130 else .365
            loc=.372 if i==1130 else .451 if i==1129 else .411
            rise=.192 if i==1128 else .153
            low=at(p['spine'],loc*Z+rise*X)+width*side
            high=a+.024*X+(width-.191)*side+Z*(.078+sqrt(.577**2-(width-.191)**2))
            g=push.grip(p,j,high+(low-high)*k,(1-k)*(.71*X+.88*side)-Z,
                        -X if i==1129 else X)
            p['bar']=frame(g-g[1]*Y)
            continue
        if i in (1123,1124,1125,1137,1118):
            g=floor_press(p,j,q,i==1123,i==1118)
        elif i in (1133,1134,1135) or i==1132 and t>=.5:
            g=bench_fly(p,j,k if i!=1132 else rhythm(2*t-1))
        elif i in SQUEEZE:
            drop=.414 if i==1116 else .435
            g=push.grip(p,j,a-.115*side+(.016+.129*q)*X+(.636-drop*q)*Z,.65*X+.71*side-Z,-side)
        else:
            if i==1132:k=rhythm(2*t)
            tilt=rad(90*k if i==1131 else 90 if i==1132 else 0)
            palm=cos(tilt)*X-sin(tilt)*side
            high=a+.654*Z+.024*palm-.025*side
            low=at(p['spine'],(.373 if i==1122 else .419)*Z+.231*X)+(.364 if i in (1131,1132) else .428)*side
            if i==1132:
                # Return to the same wrist frame before changing arcs.
                top=bench_fly(p,j,0)
                start=p['hand'+str(j)]
                h=along(O,unit(start[:,2]*(1-k)-Z*k),-side)
                h[:,3]=top+(low-top)*k-h[:,:3]@GRIP
                g=push.arm(p,j,h,(1-k)*(.76*k*X+side)-Z)
            else:
                g=push.grip(p,j,high+(low-high)*k,(1-k)*(.725*X+.835*side)-Z,palm)
        if i==1137:draw_band(p,v(-.265,j*.181,.017),g-.038*side,'band'+str(j))
        elif i==1123:push.resting_bell(p,j,g,'weight'+str(j),.452)
        else:push.dumbbell(p,j,g,'weight' if i in SINGLE and i!=1125 else None)


SINGLE.update([1121,1122,1125,1134,1138,1139,1140])
CLOSED.update([1116,1117,1118,1119,1120,1121,1122,1123,1124,1125,1126,1127,1128,1129,1130,1131,1132,1133,1134,1135,1137,1138,1139,1140])
ALTERNATING.update([1119,1120])


# Landmine presses use a fixed pivot and a constant radius in the sagittal plane.
def landmine_model(m):
    m.attach('shoe')
    m.beam('frame',-.217*Y-.048*Z,.217*Y-.048*Z,.218,.07)
    m.tube('steel',-.071*Y,.071*Y,.054)
    m.attach('bar')
    m.tube('chrome',O,1.931*Z,.015)
    m.tube('steel',1.521*Z,1.932*Z,.023)
    m.tube('rubber',1.57*Z,1.634*Z,.153,steps=36)
    m.tube('frame',1.568*Z,1.642*Z,.109,steps=36)
    m.tube('accent',1.648*Z,1.671*Z,.036)


def landmine_pose(i,p,s,q):
    if i==1154:
        standing(p,.906,.193,lean=4)
        a=v(1.403,0,.083)
        angle=rad(51+11.3*q)
    else:
        kneel(p,s if i==1153 else None,5)
        a=v(1.827,.211*s,.083)
        angle=rad(32+12.2*q)
        relaxed(p,-s)
    d=-cos(angle)*X+sin(angle)*Z
    g=a+1.866*d
    p['shoe']=frame(a)
    p['bar']=along(a,a+d,Y)
    for j in BOTH:
        if i==1154:
            grip(p,j,g+.044*j*Y,X+1.5*Z,-j*Y,-Z+.42*j*Y)
        elif j==s:
            grip(p,j,g,Z+.282*X,-j*Y,-Z+.35*j*Y)


def overhead_model(m,i):
    if i in (1153,1154,1155):landmine_model(m)
    elif i in (1150,1151,1160):pulley_station(m)
    elif i in (1149,1152,1159):
        for j in BOTH:
            resistance(m,'band'+str(j))
            if i!=1159:
                resistance(m,'lower_band'+str(j))
                resistance(m,'grip_band'+str(j))
        if i!=1159:
            m.attach('root')
            x,w,h=(-.058,.151,.013) if i==1149 else (-.081,.165,.016)
            m.tube('band',v(x,-w,h),v(x,w,h),.009)
    elif i==1147:press.grip_bar(m)
    elif i in (1143,1145):bell(m,'weight')
    elif i==1144:
        for j in BOTH:bell(m,'weight'+str(j))
    elif i in SINGLE:pull.dumbbell(m,'weight')
    else:push.pair(m)


def overhead_pose(i,p,t,u,s,q):
    if i in (1153,1154,1155):
        landmine_pose(i,p,s,q)
        return
    if i in (1141,1143,1151,1158):kneel(p,s)
    elif i in (1142,1144,1152):kneel(p)
    elif 1146<=i<=1149:
        chest(p,.105*Z,pelvis=-9)
        for j in BOTH:
            plant(p,j,v(.795,.329*j,.090),-78,pole=Z)
    elif i in (1156,1157):
        dip=ease(u,.025,.179)-ease(u,.18,.348)
        standing(p,.92-.159*dip,.183,lean=9*dip,x=-.084*dip)
        q=ease(u,.188,.422)-ease(u,.578,.975)
    else:standing(p)
    for j in BOTH:
        y=j*Y
        if i in SINGLE and j!=s:
            if i==1146:free(p,j,X-.32*Z,-Z,-Z)
            else:relaxed(p,j)
            continue
        k=q if i not in ALTERNATING or j==s else 0.
        if i==1147:
            push.bar_overhead(p,j,362,k)
            continue
        if i in (1158,1159,1160):
            alpha=rad(7+90*k)
            d=sin(alpha)*unit(X+y)-cos(alpha)*Z+.117*(1-k)*y
            g=free(p,j,d,-X+.23*y-.4*Z,unit(X-y))
        else:
            kernel=390 if i in (1143,1144) else 387 if i in (1141,1145,1148,1157) else 382
            g=push.db_overhead(p,j,kernel,k)
        if i==1145:p['weight']=frame(g,Y,X,-Z)
        elif i in (1143,1144):push.resting_bell(p,j,g,'weight' if i==1143 else 'weight'+str(j))
        elif i in (1150,1151,1160):
            anchor=v(.633 if i==1160 else -.388,.744*j if i==1160 else .604*j,.116)
            attach_line(p,j,g,anchor,None if i==1160 else -X-.27*Z)
        elif i in (1149,1152,1159):
            base=v(.081,.161*j,.014) if i==1159 else v(.017,.128*j,.025) if i==1152 else v(.008,.144*j,.021)
            if i!=1159:
                base=v(-.058,.151*j,.013) if i==1149 else v(-.081,.165*j,.016)
                guide=joint(p,j)-.098*X+.029*y
                exit_point=p['hand'+str(j)][:,3]+.045*y-.063*X
                draw_band(p,g,exit_point,'grip_band'+str(j))
                g=exit_point
                draw_band(p,base,guide,'lower_band'+str(j))
                base=guide
            draw_band(p,base,g,'band'+str(j))
        else:push.dumbbell(p,j,g,'weight' if i in SINGLE else None)


SINGLE.update([1141,1143,1145,1146,1150,1151,1153,1155,1157,1158,1160])
CLOSED.update([1141,1142,1143,1144,1145,1146,1147,1148,1149,1150,1151,1152,1153,1154,1155,1156,1157,1158,1159,1160])
ALTERNATING.update([1144,1148])


# Triceps work. Drive the elbow directly on isolation paths to avoid
# translating the shoulder as the hand folds toward the upper arm.
def elbow_model(m,i):
    if i in (1167,1169,1176):chair(m)
    elif i in (1170,1173,1174,1175,1179):press.make_bench(47 if i==1170 else 45,m)
    if i in (1161,1163,1164,1165,1168,1169):
        pulley_station(m,i in (1161,1168))
    elif i in (1162,1166,1167):
        if i!=1167:
            a=v(.791,0,1.984) if i==1162 else v(1.022,0,.233)
            push.anchor(m,'band-1',a,True)
        else:resistance(m,'band-1')
        resistance(m,'band1')
    elif i in (1172,1178):
        import posture
        posture.bar(m)
    elif i==1175:
        for j in BOTH:bell(m,'weight'+str(j))
    elif i in SINGLE:
        if i==1180:table(m,.702,0,.495,.453,.678,'root')
        pull.dumbbell(m,'weight',.068)
    else:push.pair(m)


def extension_arc(p,j,i,k,t):
    y=j*Y
    if i==1174:
        # Cross-body free weight runs across the upper chest.
        a=rad(9+88*k)
        return push.reach(p,j,Z+.118*X,cos(a)*Z-sin(a)*y,X)
    if i in (1168,1169,1176,1177,1178):
        base=0.
        travel=115.
        k=1-k if i in (1168,1169) else k
    elif i==1170:
        base=16.
        travel=94.
    else:
        base=4.
        travel=94. if i!=1172 else 92.
    shift=0.
    if i==1173:
        # First lower beside the ears, roll farther back, then extend.
        shift=34*(ease(t,.23,.49)-ease(t,.64,.957))
        k=ease(t,.04,.36)-ease(t,.56,.88)
    upper=rad(base+shift)
    fore=rad(base+shift+10+travel*k)
    d=Z*cos(fore)-X*sin(fore)
    e=Z*cos(upper)-X*sin(upper)
    if i in (1172,1178):
        g=push.reach(p,j,e,d,np.cross(Y,d))
        p['bar']=frame(g-g[1]*Y)
        return g
    return push.reach(p,j,e+.191*y,d,-y)


def elbow_pose(i,p,t,u,s,q):
    if i in (1161,1162,1164):standing(p,.905,.146,lean=8)
    elif i in (1163,1168,1178):kneel(p,s if i!=1178 else None,5 if i==1163 else 0)
    elif i in (1167,1169,1176):sitting(p,44 if i==1167 else 0)
    elif i in (1165,1166,1180):
        standing(p,.798,.196,lean=59,head=-14,x=-.142)
    elif i in (1171,1172):supine(p)
    elif i==1177:standing(p)
    else:bench_setup(p,1117 if i==1170 else 1116,s)
    for j in BOTH:
        y=j*Y
        if i in SINGLE and j!=s:
            if i==1180:arm(p,j,v(.535,.251*j,.619),-X,-Z,-y)
            elif i==1174:free(p,j,X+.31*y,-Z,-Z)
            elif i==1165:arm(p,j,v(.214,.188*j,.578),-X,-Z,-y)
            else:relaxed(p,j,i==1169)
            continue
        k=q if i not in ALTERNATING or j==s else 0.
        if i in (1161,1162,1163,1164):
            cross=i==1164
            a=rad(107-98*k)
            horizontal=unit(.669*X-.96*y) if cross else X
            d=sin(a)*horizontal-cos(a)*Z
            palm=-np.cross(Y,d) if i==1163 else -y
            e=-Z+(.397 if cross else .124)*X+(.284 if cross else .137)*y
            g=push.reach(p,j,e,d,palm)
            if i==1162:draw_band(p,v(.791,0,1.984),g,'band'+str(j))
            else:
                anchor=v(.757,.33*j,1.664) if i==1163 else v(.666,-.505*j,1.688) if cross else v(.719,.348*j,1.713)
                attach_line(p,j,g,anchor)
        elif i in (1165,1166,1167,1180):
            a=rad(85*k)
            e=-X+(.57 if i==1167 else .49 if i==1166 else .25)*y
            d=-cos(a)*Z-sin(a)*X+(.258 if i==1167 else .05)*y
            g=push.reach(p,j,e,d,-y)
            if i==1165:attach_line(p,j,g,v(.891,.354*j,.136))
            elif i in (1166,1167):
                anchor=v(1.022,0,.233) if i==1166 else v(.531,.198*j,.012)
                draw_band(p,anchor,g,'band'+str(j))
            else:push.dumbbell(p,j,g,'weight')
        else:
            g=extension_arc(p,j,i,k,t)
            if i in (1168,1169):attach_line(p,j,g,v(-.692,.375*j,.134))
            elif i==1175:push.resting_bell(p,j,g,'weight'+str(j),.45)
            elif i not in (1172,1178):push.dumbbell(p,j,g,'weight' if i in SINGLE else None)


SINGLE.update([1161,1163,1164,1165,1168,1169,1174,1180])
CLOSED.update([1161,1162,1163,1164,1165,1166,1167,1168,1169,1170,1171,1172,1173,1174,1175,1176,1177,1178,1179,1180])
ALTERNATING.update([1179])


def floor_hands(m):
    for part in m.parts:
        if part.bone.startswith('hand'):
            x=part.verts[:,0]
            tip=np.clip((-part.verts[:,2]-.067)/.088,0,1)
            x[:]=np.minimum(x+.011*tip,.026)


def block(m,x,width,height,depth,bone='root',y=0):
    m.attach(bone)
    a,b=v(x-depth/2,y,.5*height),v(x+depth/2,y,.5*height)
    m.beam('frame',a,b,width,height-.013)
    m.beam('rubber',a-.5*(height-.013)*Z,b-.5*(height-.013)*Z,width,.013)
    m.beam('pad',a+.5*(height-.013)*Z,b+.5*(height-.013)*Z,width,.013)


def horizontal_model(m,i):
    if i!=1195:floor_hands(m)
    if i==1183:block(m,.753,.808,.162,.394)
    elif i==1191:press.box(m,1.241,.328,.454,.822)
    elif i==1192:
        m.attach('spine')
        m.tube('band',v(-.115,-.079,.385),v(-.115,.079,.385),.011)
        for j in BOTH:
            m.tube('band',v(-.115,.079*j,.385),v(-.086,.15*j,.385),.011)
            m.tube('band',v(-.086,.15*j,.385),v(-.044,.197*j,.366),.011)
        for j in BOTH:
            resistance(m,'band'+str(j))
            resistance(m,'side_band'+str(j))
    elif i==1193:med_ball(m,.124)
    elif i==1194:block(m,1.364,.238,.122,.395,'block')
    elif i==1195:
        m.attach('root')
        for j in BOTH:
            h=v(1.261,j*.272,.079)
            m.tube('steel',h-.169*X,h+.169*X,.015)
            for k in BOTH:
                m.tube('rubber',h+.076*k*X,h+.155*k*X,.0912,steps=6,hint=Y)
    elif i==1196:
        for j in BOTH:block(m,1.323,.23,.152,.401,y=.312*j)


def high_plank_height(ankle,x,width):
    # Intersect the shoulder's arc about the planted ankle with the arm's
    # arc about the wrist. Leave a small bend at the elbow.
    r=sqrt(.579**2-(width-.191)**2)
    return ik(ankle,v(x,0,.026),Z,FEMUR+TIBIA+.493,r)[2]


def plank_base(p,h,knees=False,stance=HIPS,base=0.,shift=0.,rock=None):
    # A straight line pivots about the supported knees or toes, preserving
    # bone lengths even with a wide stance and a lateral load transfer.
    foot_angle=90
    ankle=(.218+base)*Z
    if rock is not None:
        import legs
        f=legs.forefoot(-.09*X,rock)
        ankle=f[:,3]+.015*max(0.,(rock-80)/27)*Z
        foot_angle=rock
        h=high_plank_height(ankle,1.19,.232)
    length=sqrt((FEMUR+(0 if knees else TIBIA))**2-(stance-HIPS)**2-shift**2)
    pivot=.068*Z if knees else ankle
    z=(h-pivot[2])/(length+.493)
    d=v(sqrt(1-z*z),0,z)
    angle=atan2(d[0],d[2])*180/pi
    c=pivot+length*d+shift*Y
    press.trunk(p,c,angle,head=angle-15)
    for j in BOTH:
        if knees:
            knee=pivot+stance*j*Y
            press.leg(p,j,knee,knee-TIBIA*X,169)
        else:
            a=ankle+stance*j*Y
            knee=a+(c+HIPS*j*Y-a)*(TIBIA/(FEMUR+TIBIA))
            press.leg(p,j,knee,a,foot_angle)


def touch_shoulder(p,j,w,k):
    side=j*Y
    target=joint(p,-j)+.062*side-.105*Z
    aim=w+(target-w)*k-.135*sin(k*pi)*X
    d=(1-k)*X-k*side
    palm=(2*k-1)*Z-.712*sin(k*pi)*(X+side)
    arm(p,j,aim,-X+(.719-.299*k)*side-.882*k*Z,d,palm)


def horizontal_pose(i,p,t,u,s,q):
    knee=i in (1181,1182,1183,1190)
    stance=.221 if i in (1188,1189,1191) else HIPS
    x=.776 if knee else 1.278
    width={1182:.148,1184:.115,1186:.241,1188:.205,1189:.205,1190:.209,
           1191:.209,1193:.094,1195:.272,1196:.312,1198:.485,1199:.232,1200:.231}.get(i,.263)
    height=0.
    high=.592
    low=.209
    shift=0.
    tip=0.
    tap=0.
    lift=0.
    if i==1183:x,height,high,low=.646,.162,.746,.371
    if i==1185:
        x,width=1.266,.331
        high=high_plank_height(.218*Z,x,width)
        q=ease(t,.028,.38)-ease(t,.633,.975)
        lift=.072*(ease(t,.387,.486)-ease(t,.521,.627))
        low=.131
    if i==1186:high,low=.568,.234
    if i==1187:
        q=ease(t,.03,.329)-ease(t,.37,.713)
        tip=.043*(ease(t,.704,.844)-ease(t,.874,.988))
        high=.598
    if i==1188:
        q=ease(u,.017,.242)-ease(u,.27,.48)
        tap=ease(u,.507,.71)-ease(u,.76,.965)
    if i in (1189,1190,1191):
        tap,q=q,0.
        if i==1191:x,height,high=1.134,.328,.919
    if i==1193:
        height,high,low=.204,.800,.385
        p['ball']=frame(v(1.357,0,.124))
        x=1.233
    if i==1194:
        p['block']=frame(s*.263*Y)
        low=.287
    if i==1195:high,low=.716,.274
    if i==1196:height,high,low=.152,.734,.253
    if i==1197:
        q=ease(t,.014,.306)-.52*ease(t,.313,.484)+.52*ease(t,.49,.662)-ease(t,.68,.983)
    if i==1198:high,low=high_plank_height(.218*Z,x,width),.237
    if i==1199:x=1.19
    if i==1200:x,high,low=1.123,.567,.21
    h=high+(low-high)*q
    if i==1198:
        # Couple sideways travel to depth so the long arm stays extended.
        for _ in range(5):
            reach=sqrt((FEMUR+TIBIA)**2-shift**2)+.493
            dx=sqrt(reach**2-(h-.218)**2)-x
            shift=s*(sqrt(.579**2-dx**2-(h-.026)**2)-(width-.191))
    plank_base(p,h,knee,stance,shift=shift,rock=64+43*q if i==1199 else None)
    if i==1192:
        for j in BOTH:
            a=at(p['spine'],v(-.044,.197*j,.366))
            c=at(p['spine'],v(.059,.186*j,.285))
            draw_band(p,a,c,'side_band'+str(j))
            draw_band(p,c,v(x+.047,(width-.044)*j,.013),'band'+str(j))
    for j in BOTH:
        side=j*Y
        dx=(.074 if j==s else -.131) if i==1186 else 0.
        w=v(x+dx,width*j,height+.026+lift+(.122 if i==1194 and j==s else 0))
        bend=.11 if i in (1182,1184,1193,1200) else 1.33 if i==1198 else .719
        pole=-X+bend*side
        if i==1185:pole=-X+.29*side+.34*Z
        if i in (1188,1189,1190,1191) and j==s:
            touch_shoulder(p,j,w,tap)
        elif i==1195:
            push.grip(p,j,v(1.261,.272*j,.079),pole,-side,-Z)
        else:
            hand=X
            palm=-Z
            if i==1184:hand=unit(X-.527*side)
            if i==1193:palm=unit(-Z-.784*side+.314*X)
            if i in (1199,1200):hand=unit(X+(1.435 if i==1200 else .735)*side)
            if i==1198:hand=unit(X+(1.024)*side)
            arm(p,j,w,pole,hand,palm)
    if i==1187:
        # The straight supporting arms stay in place during protraction.
        for k in ('spine','neck','head'):p[k][:,3]+=tip*Z


SINGLE.update([1186,1194])
CLOSED.update([1195])
ALTERNATING.update([1188,1189,1190,1191,1198])


def support_drill_model(m,i):
    if i==1206:
        for bone in ('band-1','band1','loop'):
            m.attach(bone)
            m.tube('band',O,Z,.015)
        return
    floor_hands(m)
    if i in (1202,1207):press.box(m,0,.337,.405,.627)
    if i==1205:press.box(m,-.317,.431,.406,.832)


def pike_push(p,i,q):
    raised=i==1202
    origin=(.555 if raised else .218)*Z
    h=(1.066-.281*q) if raised else (.936-.216*q)
    angle=165-8*q if raised else 136+9*q
    dx=sqrt((FEMUR+TIBIA)**2-(h-origin[2])**2)
    c=dx*X+h*Z
    press.trunk(p,c,angle,head=angle-7,pelvic=77)
    for j in BOTH:
        ankle=origin+HIPS*j*Y
        press.leg(p,j,ankle+TIBIA*unit(c-origin),ankle,90)
        w=v(.769 if raised else .792,.252*j,.026)
        arm(p,j,w,-X+.522*j*Y,X,-Z)


def assisted_dip(p,q):
    press.dip_pose(89,p,q)
    for j in BOTH:
        b=v(.108,.269*j,press.DIP_HEIGHT)
        k=p['shin'+str(j)][:,3]-.052*Z+.074*j*Y
        draw_band(p,b,k,'band'+str(j))
    draw_band(p,p['shin-1'][:,3]-.052*Z-.074*Y,p['shin1'][:,3]-.052*Z+.074*Y,'loop')


def support_drill_pose(i,p,t,u,s,q):
    if i in (1201,1202):pike_push(p,i,q)
    elif i==1206:assisted_dip(p,q)
    elif i==1205:
        chest(p,v(.006,0,.513-.241*q),head=0,pelvis=-44)
        for j in BOTH:
            plant(p,j,v(.447,.151*j,.09),pole=Z)
            arm(p,j,v(-.172,.232*j,.457),-X+.124*j*Y,X,-Z)
    elif i in (1203,1204,1207,1208):
        if i==1204:
            kneel(p,lean=76)
            x=.477
        else:
            h=.541-.178*q if i==1208 else .598
            plank_base(p,h,i!=1207,.207 if i==1207 else HIPS,base=.337 if i==1207 else 0.)
            x=1.041 if i==1208 else 1.316 if i==1207 else .761
        for j in BOTH:
            w=v(x,.209*j,.026)
            if i in (1204,1207):touch_shoulder(p,j,w,q if j==s else 0.)
            else:arm(p,j,w,-X+.063*j*Y,X,-Z)
        if i==1203:
            for k in ('spine','neck','head'):p[k][:,3]+=Z*(q-.5)*.047
    else:
        if i==1210:
            # Lift before descending and reset both feet between sides.
            q=ease(u,.164,.46)-ease(u,.54,.836)
        plank_base(p,.591-.379*q)
        for j in BOTH:arm(p,j,v(1.281,.257*j,.026),-X+.62*j*Y,X,-Z)
        hip=joint(p,s,'leg')
        back=unit(p['foot'+str(s)][:,3]-hip)
        if i==1210:
            angle=17*(ease(u,.01,.16)-ease(u,.84,.99))
            d=rotate_y(angle)[:,:3]@back
            k=hip+FEMUR*d
            press.leg(p,s,k,k+TIBIA*d,90+angle)
        elif i==1209:
            a=rad(109*q)
            d=back*cos(a)+sin(a)*s*Y
            k=hip+FEMUR*d
            f=k+TIBIA*unit((1-q)*back+q*(-X+.137*Z-.152*s*Y))
            press.leg(p,s,k,f,90+19*q)
            # Avoid a 180 degree roll as the thigh passes through lateral.
            p['thigh'+str(s)]=along(hip,hip-d,np.cross(Y,-back))


SINGLE.update([1210])
CLOSED.update([1206])
ALTERNATING.update([1204,1207,1209])

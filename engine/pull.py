"""Rows, raises, arm isolations and anchored loads. World units are metres.

The barbell and its grip sites move as one rigid body. Cables, band ends
and moving weight carriages follow those contacts in world space.
"""
from math import cos, sin, sqrt, pi
import numpy as np

from geometry import Model, X, Y, Z, O, v, unit, frame, rad, rotate_y, at, along
from motion import GRIP, UPPER, FORE, FEMUR, TIBIA, HIPS, ik, lower_body, yaw, phase
import body

SIDES = (-1, 1)
SEAT = .426
BARBELLS = {55, 74, 75, 77, 79, 82, 85}
EZ = {79, 85}
HIGH = {57, 58, 62, 63, 83, 84}
ROPE = {63, 84}
DUMBBELLS = {56, 71, 72, 73, 76, 78, 80, 87}
T_PIVOT = v(-.94, 0, .089)
PULLEY = {57: v(.106,0,1.906), 58: v(.106,0,1.906), 62: v(1.166,0,2.006),
          63: v(1.340,0,1.728), 83: v(.810,0,2.049), 84: v(.810,0,2.049)}


def dumbbell(m, bone, radius=.075):
    m.attach(bone)
    m.tube('chrome', -.105*Y, .105*Y, .014)
    for s in SIDES:
        a = s*Y
        m.tube('steel', .056*a, .087*a, .022)
        m.tube('rubber', .070*a, .130*a, radius, steps=10)
        m.tube('frame', .129*a, .132*a, radius*.78, steps=10)
        m.tube('rubber', .131*a, .133*a, radius*.61, steps=10)
        m.tube('steel', .132*a, .136*a, .013)


def ez_width(i):
    # Match the bent grip centre to a supinated hand plus elbow spread.
    spread = .194 if i == 79 else 0.
    return .191 + UPPER*spread/sqrt(1+spread**2) - GRIP[0]*.47/sqrt(1+.47**2)


def barbell(m, i):
    m.attach('bar')
    bend = i in EZ
    length = .51 if bend else (.73 if i in (55, 75) else .594)
    radius = .117 if bend else (.181 if i in (55,75) else .149)
    for s in SIDES:
        side = s*Y
        grip = ez_width(i)
        if bend:
            chain = [O, .062*side, (grip-.068)*side+.032*Z, (grip+.068)*side-.032*Z,
                     (length-.068)*side, (length+.023)*side]
            for a,b in zip(chain,chain[1:]):
                m.tube('chrome',a,b,.0155)
                m.oval('chrome',b,(.0155,)*3,resolution=14)
            m.tube('steel', chain[2], chain[3], .016)
        else:
            m.tube('chrome', -.005*side, (length+.032)*side, .015)
            m.tube('steel', .14*side, .308*side, .0155)
            m.tube('bone', .343*side, .362*side, .0157)
        end = side*length
        m.tube('steel', end-.034*side, end+.096*side, .026)
        m.tube('frame', end-.025*side, end, .038)
        m.tube('rubber', end, end+.045*side, radius, steps=38)
        m.tube('frame',end+.044*side,end+.047*side,radius*.82,steps=38)
        m.tube('rubber',end+.046*side,end+.049*side,radius*.76,steps=38)
        m.tube('steel',end+.047*side,end+.062*side,.049)
        m.tube('chrome',end+.053*side,end+.123*side,.024)


def pad(m, a, b, width, thickness=.070):
    m.beam('pad',a,b,width,thickness,corner=.27)
    m.beam('trim',a,b,width+.003,.006)


def bench(m, x0, x1, z, width=.325):
    m.beam('frame',v(x0,0,z-.082),v(x1,0,z-.082),.071,.086)
    for x in (x0+.094,x1-.094):
        y = min(.194,width*.71)
        m.beam('steel',v(x,0,.029),v(x,0,z-.075),.073,.070)
        m.beam('frame',v(x,-y,.033),v(x,y,.033),.086,.060)
        for s in SIDES:
            m.beam('rubber',v(x,s*y,.035),v(x,s*(y+.053),.035),.091,.070)
    pad(m,v(x0,0,z-.035),v(x1,0,z-.035),width)


def incline(m, a, b, angle, depth=.084):
    start = at(rotate_y(angle), v(-depth,0,a))+SEAT*Z
    end = at(rotate_y(angle), v(-depth,0,b))+SEAT*Z
    pad(m,start,end,.298)
    m.beam('frame',start+v(.029,0,-.028),end+v(-.043,0,-.061),.068,.073)
    m.beam('steel',v(.035,0,.28),end-.172*Z,.062,.056)


def span(m, name, material, radius):
    m.attach(name)
    m.tube(material,O,Z,radius,steps=12)


def lat_tower(m, i):
    hub = PULLEY[i]
    stand = hub+(.735 if i in (57,58) else .474)*X
    m.attach('root')
    base = v(stand[0],0,.041)
    m.beam('frame',base-.235*Y,base+.235*Y,.083,.082)
    m.beam('frame',base-.279*X,base+.147*X,.096,.078)
    for s in SIDES:
        m.beam('frame',base+s*.211*Y,stand+s*.211*Y,.064,.064)
        m.tube('steel',base+s*.082*Y,stand+s*.082*Y,.011)
        m.beam('frame',stand+s*.244*Y,stand-s*.018*Y,.065,.082)
    for j in range(9):
        p = base + (.055+j*.027)*Z
        m.beam('rubber',p-.143*Y,p+.143*Y,.135,.024)
    m.beam('frame',hub+Z*.055,stand+Z*.055,.091,.065)
    for p in (stand,hub):
        m.tube('rubber',p-.028*Y,p+.028*Y,.058)
        for s in SIDES:
            m.tube('steel',p+s*.027*Y,p+s*.031*Y,.049)
            m.tube('frame',p+s*.030*Y,p+s*.041*Y,.018)
            m.tube('accent',p+s*.04*Y,p+s*.046*Y,.009)
    m.attach('stack')
    for j in range(4):
        p = base + (.30+j*.029)*Z
        m.beam('pad',p-.143*Y,p+.143*Y,.135,.027)
    m.tube('accent',p-.078*X,p-.056*X,.013)
    m.tube('steel',p,p+.238*Z,.014)
    span(m,'return','chrome',.004)
    span(m,'cable','chrome',.005)
    if i in ROPE:
        for s in SIDES:
            span(m,'rope'+str(s),'rubber',.014)
            m.attach('end'+str(s))
            m.tube('rubber',O,.096*Z,.013)
            m.tube('frame',.059*Z,.092*Z,.032)
            m.tube('accent',.062*Z,.068*Z,.033)
        m.attach('join')
        m.oval('steel',O,(.024,)*3)
        return
    m.attach('handle')
    m.tube('steel',O,Z*.072,.014)
    m.oval('frame',Z*.072,(.021,)*3)
    for s in SIDES:
        side = s*Y
        if i == 58:
            grip = side*.102
            for h in SIDES:
                m.tube('steel',grip+.079*h*X,.026*Z,.013)
            m.tube('rubber',grip-.081*X,grip+.081*X,.017)
        else:
            reach = {57:.515,62:.39,83:.281}[i]
            m.tube('chrome',O,side*reach,.016)
            m.tube('rubber',side*(reach-.15),side*reach,.018)
            m.tube('steel',side*reach,side*(reach+.014),.022)


def model(i, active=-1):
    m = Model()
    body.build(m, {-active} if i == 7 else False)
    m.attach('root')
    if i == 7:
        # Flatten the supporting thumb against the same plane as the fingertips.
        for part in m.parts:
            if part.bone == 'hand'+str(-active):
                x = part.verts[:,0]
                np.minimum(x,.022 + .044*part.verts[:,2],out=x)
        m.attach('bench')
        bench(m,-.242,.867,.389,.31)
    if i == 10:
        m.attach('post')
        m.beam('frame',O,Z*1.295,.057,.055)
        m.beam('steel',v(-.194,0,.031),v(.194,0,.031),.102,.062)
        m.tube('accent',Z*1.083,Z*1.162,.043)
        span(m,'band','band',.012)
    if i in (57,58,80,81,82):
        bench(m,-.206,.235,SEAT)
    if i in (57,58):
        m.tube('pad',v(.232,-.218,.672),v(.232,.218,.672),.058)
        m.beam('steel',v(.237,0,.667),v(.259,0,.315),.039,.044)
        m.beam('frame',v(.135,0,.045),v(.828,0,.045),.072,.072)
    if i in HIGH:
        lat_tower(m,i)
    if i == 61:
        m.tube('frame',T_PIVOT-.085*Y,T_PIVOT+.085*Y,.068)
        m.beam('rubber',v(T_PIVOT[0],-.23,.04),v(T_PIVOT[0],.23,.04),.225,.08)
        m.attach('pivot')
        m.tube('chrome',O,1.855*X,.023)
        m.tube('steel',1.24*X,1.30*X,.041)
        for s in SIDES:
            a = v(1.267,s*.102,.083)
            m.tube('steel',1.27*X,a,.016)
            m.tube('rubber',a-.064*X,a+.067*X,.018)
        for j in range(2):
            x = 1.635 + j*.054
            m.tube('rubber',x*X,(x+.053)*X,.126,steps=32)
            m.tube('frame',(x+.052)*X,(x+.054)*X,.104,steps=32)
        m.tube('steel',(x+.053)*X,(x+.082)*X,.055)
    if i == 73:
        tilt = rotate_y(57)
        origin = v(-.227,0,.829)
        a = at(tilt,v(.161,0,.075))+origin
        b = at(tilt,v(.161,0,.490))+origin
        pad(m,a,b,.264)
        m.beam('frame',v(-.216,0,.036),v(.258,0,.036),.09,.072)
        for x,p in [(-.185,a),(.232,b)]:
            m.beam('frame',v(x,-.225,.036),v(x,.225,.036),.094,.072)
            m.beam('steel',v(x,0,.035),p,.060,.063)
    if i == 80:
        incline(m,.032,.837,-30)
    if i == 82:
        a,b = v(.205,0,.828),v(.421,0,.675)
        pad(m,a,b,.631)
        m.beam('steel',v(.212,0,.302),v(.31,0,.74),.079,.053)
    if i == 85:
        bench(m,-.946,.198,SEAT,.302)
    if i in BARBELLS:
        barbell(m,i)
    if i in DUMBBELLS:
        for s in SIDES:
            dumbbell(m,'weight'+str(s),.064 if i in (71,72,73,87) else .075)
    if i in (7,81,86):
        dumbbell(m,'weight',.073 if i != 86 else .101)
    return m


def segment(p,name,start,end,front):
    p[name] = along(end,start,front)
    p[name][:,3] = start


def connect(a,b,front=Y):
    bone = along(a,b,front)
    bone[:,2] = b-a
    return bone


def trunk(i,p,q,active):
    """Fit the legs to the appropriate floor, seat, or bench contact."""
    tilt = {7:78,55:59,56:67,57:-14,58:-15,61:58,62:22,63:-5,
            73:57,80:-30,81:41,82:10,83:9,84:10,85:-90,87:63}.get(i,0)
    if i in (7,57,58,73,80,81,82,85):
        center = {7:v(0,0,.865),73:v(-.227,0,.829)}.get(i, Z*(SEAT+.106))
        p['pelvis'] = rotate_y(tilt if i in (7,73,85) else tilt*.4,center)
        for s in SIDES:
            side = s*Y
            hip = center+side*HIPS
            if i == 7 and s != active:
                p['bench'] = frame(.124*side)
                knee = hip-Z*FEMUR
                ankle = knee-X*TIBIA
                foot = rotate_y(75,ankle)
            else:
                footx, footy, angle = {
                    7:(-.173,.322,10),73:(-.617,.184,14),81:(.390,.408,39),
                    85:(.267,.243,20),82:(.356,.21,11)}.get(i,(.435,.152,6))
                ankle = v(footx,s*footy,.09)
                foot = yaw(ankle,s*angle)
                knee = ik(hip,ankle,X+Z+side*(.975 if i==81 else .22),FEMUR,TIBIA)
            k = str(s)
            segment(p,'thigh'+k,hip,knee,np.cross(Y,hip-knee))
            segment(p,'shin'+k,knee,ankle,np.cross(Y,knee-ankle))
            p['foot'+k]=foot
    else:
        bend = {55:.28,56:.25,61:.318,62:.18,83:.08,84:.08,87:.239}.get(i,0)
        center = lower_body('squat' if bend else 'master',bend,p)
        p['pelvis'] = rotate_y(tilt*.43,center)
    spine = rotate_y(tilt,center)
    neck = rotate_y(-90 if i == 85 else tilt*.93,at(spine,Z*.516))
    head = rotate_y(-90 if i == 85 else tilt*.81,at(neck,Z*.115+X*.012))
    p.update(spine=spine,neck=neck,head=head)
    return center


def grip_basis(direction,palm):
    z = -unit(direction)
    y = unit(np.cross(z,palm))
    return frame(O,np.cross(y,z),y,z)


def place_arm(p,s,a,e,w,hand,hint=None):
    """Keep both anatomical segments at their exact lengths."""
    k = str(s)
    n = unit(np.cross(e-a,w-e))
    if hint is None:
        hint = unit(np.cross(n,e-a))
    segment(p,'arm'+k,a,e,hint)
    segment(p,'forearm'+k,e,w,unit(np.cross(n,w-e)))
    hand[:,3] = w
    p['hand'+k] = hand
    return at(hand,GRIP)


def reach(p,s,a,g,pole,hand):
    w = g - hand[:,:3] @ GRIP
    e = ik(a,w,pole,UPPER,FORE)
    return place_arm(p,s,a,e,w,hand)


def lift(p,s,a,u,d,palm,hint=None):
    e = a+UPPER*unit(u)
    w = e+FORE*unit(d)
    return place_arm(p,s,a,e,w,grip_basis(d,palm),hint)


def cable_bones(i,p,g):
    """Match rope length and stack travel to pulley-to-attachment distance."""
    hub = PULLEY[i]
    center = (g[1]+g[-1])*.5
    if i in ROPE:
        split = np.linalg.norm(g[1]-center)
        length = .419 if i == 63 else .337
        end = center + unit(hub-center)*sqrt(length**2-split**2)
        p['join'] = frame(end)
        for s in SIDES:
            p['rope'+str(s)] = connect(end,g[s])
            p['end'+str(s)] = along(g[s],2*g[s]-end,Y)
    else:
        p['handle'] = frame(center)
        end = center+.072*Z
    p['cable'] = connect(end,hub)
    distance = np.linalg.norm(hub-end)
    resting = {57:.276,58:.222,62:.59844,63:.34095,83:.86971,84:.61090}[i]
    rise = (distance-resting)*.5
    p['stack'] = frame(rise*Z)
    back = hub+(.735 if i in (57,58) else .474)*X
    p['return'] = connect(back,v(back[0],0,.636+rise))


def pose(i,t):
    """One closed cycle, with a direct edit between mirrored unilateral setups."""
    p = {'root':frame(O)}
    paired = i in (7,10,72,81)
    active = -1 if t < .5 else 1
    q = phase((2*t if paired else t)%1,(.046,.386,.086,.482))
    center = trunk(i,p,q,active)
    spine = p['spine']
    sway = {7:.037-.058*q,55:.026-.05*q,56:.025-.041*q,61:.02-.047*q,
            63:.025-.051*q,73:.024-.055*q}.get(i,0.)
    shrug = .052*q if i in (75,76) else 0.
    grips = {}
    for s in SIDES:
        suffix = str(s)
        side = s*Y
        a = at(spine,.493*Z+.191*side+X*(sway if i!=7 or s==active else 0))+shrug*Z
        if i == 7:
            if s != active:
                # Rest the open palm and fingertips on the bench at z=.389.
                hand = grip_basis(X-.044*Z,-Z)
                wrist = v(.640,s*.191,.411)
                g = wrist + hand[:,:3] @ GRIP
                grip = reach(p,s,a,g,-X+.20*side,hand)
            else:
                grip = reach(p,s,a,v(a[0]-.192*q,s*(.286+.012*q),a[2]-.646+.488*q),
                             -X+.55*side,grip_basis(-Z,-side))
        elif i == 10:
            u = .19*side-Z
            if s == active:
                f = rad(-27+91*q)
                d = cos(f)*X+sin(f)*side
                grip = lift(p,s,a,u,d,sin(f)*X-cos(f)*side)
                anchor = v(.268,-s*.789,1.123)
                p['post'] = frame(anchor* v(1,1,0))
                p['band'] = connect(anchor,grip,Z)
            else:
                grip = lift(p,s,a,u,u+.106*X,-side)
        elif i in (55,56):
            g = v(a[0]-.114*q,s*(.255 if i==55 else .294),a[2]-.643+(.395 if i == 55 else .427)*q)
            grip = reach(p,s,a,g,-X+.123*side,grip_basis(-Z,-X if i==55 else -side))
        elif i in (57,58):
            width = .438 if i==57 else .102
            z = (1.558 if i==57 else 1.612) - (.564 if i==57 else .623)*q
            g = v(.106-(.058 if i==57 else .009)*q,s*width,z)
            hand = grip_basis(Z,X if i==57 else -side)
            grip = reach(p,s,a,g,-.42*X+side*(.64 if i==57 else .75)-1.4*Z,hand)
        elif i == 61:
            p['pivot'] = rotate_y(-16-16.7*q,T_PIVOT)
            g = at(p['pivot'],v(1.267,s*.102,.083))
            grip = reach(p,s,a,g,-X+.55*side,grip_basis(-p['pivot'][:,2],-side))
        elif i == 62:
            theta = rad(108-101*q)
            d = sin(theta)*X-cos(theta)*Z
            u = sin(theta-.125)*X-cos(theta-.125)*Z+.27*side
            grip = lift(p,s,a,u,d,np.cross(Y,d),-np.cross(Y,d))
        elif i == 63:
            g = v(.616-.53*q,s*(.068+.263*q),1.516+.088*q)
            d = unit(X*(1-q)+q*(Z+.24*X))
            grip = reach(p,s,a,g,.99*side-.25*Z-.4*X,grip_basis(d,-side))
        elif i in (71,73):
            theta = rad(8+82*q)
            u = sin(theta)*side-cos(theta)*Z
            d = unit(u+.20*X)
            palm = -cos(theta)*side-sin(theta)*Z
            grip = lift(p,s,a,u,d,palm)
        elif i in (72,75,76):
            theta = rad((21+88*q if s==active else 21) if i==72 else 17 if i==75 else 11)
            if i == 76:
                u = sin(theta)*side-cos(theta)*Z
                grip = lift(p,s,a,u,u+.026*X,-side)
            else:
                d = sin(theta)*X-cos(theta)*Z
                grip = lift(p,s,a,d+(.24 if i==72 else .14)*side-.062*X,d,np.cross(Y,d),-np.cross(Y,d))
        elif i == 74:
            g = v(.166+.031*sin(q*pi),s*.232,.82+.53*q)
            theta = rad(6+33*q)
            grip = reach(p,s,a,g,side+.17*Z,grip_basis(sin(theta)*X-cos(theta)*Z,-X))
        elif i in (77,78,79,80,82):
            base = {77:11,78:0,79:11,80:-4,82:55}[i]
            angle = rad(base+(7 if i not in (78,80) else 8)+(122 if i!=82 else 100)*q)
            start = rad(base)
            spread = {77:.11,78:.188,79:.194,80:.193,82:.050}[i]
            u = sin(start)*X-cos(start)*Z+spread*side
            d = sin(angle)*X-cos(angle)*Z
            palm = -side if i==78 else X*cos(angle)+Z*sin(angle)
            if i==79:
                palm = unit(palm-.47*side)
            if i==78:
                d = unit(d+side*.144*(1-q))
            if i==80:
                d = unit(d+side*.255)
            grip = lift(p,s,a,u,d,palm,X*cos(start)+Z*sin(start))
        elif i == 81:
            if s != active:
                knee = p['shin'+suffix][:,3]
                grip = reach(p,s,a,knee+.087*Z-.064*X,-X+.12*side,grip_basis(-Z,-side))
            else:
                angle = rad(12+115*q)
                d = sin(angle)*X-cos(angle)*Z
                d = unit(d-.361*side*(1-q))
                u = -.095*X+.268*side-Z
                grip = lift(p,s,a,u,d,X*cos(angle)+Z*sin(angle),X-.095*Z)
        elif i in (83,84):
            angle = rad(111-98*q)
            u = .109*X-Z+side*.099
            d = sin(angle)*X-cos(angle)*Z
            if i==84:
                d = unit(d+side*(-.40+.48*q))
            grip = lift(p,s,a,u,d,-side if i==84 else np.cross(Y,d),X+.109*Z-(.4 if i==84 else 0)*side)
        elif i == 85:
            theta = rad(5+112*q)
            d = cos(theta)*Z-sin(theta)*X
            grip = lift(p,s,a,Z,d,np.cross(Y,d)-.47*side,-X)
        elif i == 86:
            theta = rad(13+114*q)
            u = Z-.216*X-.175*side
            d = cos(theta)*Z-sin(theta)*X
            grip = lift(p,s,a,u,d-.158*side,-side,-X-.216*Z-.5*side)
        elif i == 87:
            theta = rad(88*q)
            d = -cos(theta)*Z-sin(theta)*X
            grip = lift(p,s,a,-X+.417*side,d,-side,-Z)
        else:
            raise KeyError(i)
        grips[s] = grip
        if i in DUMBBELLS or (i in (7,81) and s == active):
            bone = 'weight'+suffix if i in DUMBBELLS else 'weight'
            transform = p['hand'+suffix].copy()
            transform[:,3] = grip
            p[bone] = transform
    if i in BARBELLS:
        middle = (grips[1]+grips[-1])*.5
        if i in EZ:
            # The angled sections follow the rotating local palms.
            z = -unit(p['hand1'][:,0]+p['hand-1'][:,0])
            p['bar'] = frame(middle,np.cross(Y,z),Y,z)
        else:
            p['bar'] = frame(middle)
    if i==86:
        p['weight'] = frame((grips[1]+grips[-1])*.5-.029*Z-.055*X,X,Z,-Y)
    if i in HIGH:
        cable_bones(i,p,grips)
    return p

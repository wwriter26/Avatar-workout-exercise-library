"""Exercise variations for back, elbow, wrist and hand.

One entry per exercise controls its motion, equipment and coaching metadata.
Run python3.13 drawwork.py to regenerate drawwork.json. Lengths in meters.
Movement references include AAOS Shoulder Conditioning (standing row and
scapular setting), CUH Active Wrist and Thoracic Spine Exercises, Kent
Community NHS Wrist Strength and East Kent NHS Tendon Glide Exercises.
"""
import json
from math import cos, sin, sqrt, pi
from pathlib import Path

import numpy as np

import body, core, legs, lower, posture, press, pull, upper
from geometry import Model, X, Y, Z, O, at, along, compose, frame, rad, rotate_y, unit, v
from motion import HIPS, FEMUR, TIBIA, UPPER, FORE, GRIP, ik, yaw
from pull import connect, span, reach, lift, grip_basis, dumbbell
from press import shoulder, smooth, trunk

SIDES = (-1, 1)
PROFILES = {}
BUILDERS = {}
OPEN = set()
ONE = set()
ALT = set()
PT = 'Physical therapy'
MOB = 'Mobility'
STRENGTH = 'Strength'
FUNCTION = 'Functional'
BODY = 'body only'
BAND = 'bands'
CABLE = 'cable'
DB = 'dumbbell'
KB = 'kettlebells'
OTHER = 'other'
BACK = 'middle back'
LAT = 'lats'
TRAP = 'traps'
BICEP = 'biceps'
FOREARM = 'forearms'
SHOULDER = 'shoulders'
ABS = 'abdominals'


def add(i, builder, name, family, gear, equipment, primary, secondary,
        start, action, error, *, focus=STRENGTH, level='beginner', finish=None,
        camera=(125, 12), seconds=4., mode=None, opened=False, category='strength'):
    assert i not in PROFILES and 1211 <= i <= 1360
    primary = [primary] if isinstance(primary, str) else list(primary)
    instructions = [start, action] + ([finish] if finish else [])
    spec = dict(name=name, family=family, category=category, level=level, gear=gear,
                equipment=equipment, focus=focus, instructions=instructions,
                mistakes=[error], primary_muscles=primary, secondary_muscles=list(secondary),
                seconds=seconds, camera=[*camera, 0, 0, 0])
    if mode:
        assert mode in ('side', 'alternate')
        if mode == 'side':
            ONE.add(i)
            spec.update(sides=True, follow_side=True)
        else:
            ALT.add(i)
            spec.update(alternating=True)
        spec.update(seconds=round(seconds*1.8, 2), work=.225,
                    unilateral=[m for m in primary+list(secondary) if m != ABS])
    if opened:
        OPEN.add(i)
    PROFILES[i] = spec
    BUILDERS[i] = builder


def model(i):
    m = Model()
    body.build(m, i in OPEN)
    m.attach('root')
    BUILDERS[i][0](i,m)
    return m


def pose(i,t):
    p = {'root':frame(O)}
    s = -1 if t < .5 else 1
    u = (2*t if i in ONE or i in ALT else t)%1
    q = legs.cycle(u)
    BUILDERS[i][1](i,p,q,s,u)
    return p


def chair(m):
    m.attach('root')
    core.support(m,0,.426,.417,.405)
    m.beam('pad',v(-.181,0,.424),v(-.181,0,.827),.348,.056)


def half_kneel(p,active,lean=0):
    posture.chest(p,.473*Z,lean,head=-.45*lean)
    posture.freeleg(p,active,-2,-90,164)
    posture.plant(p,-active,v(.44,-active*.158,.09),pole=X+Z)


def working(i, active):
    return (active,) if i in ONE else SIDES


def band_post(m,anchor):
    m.attach('root')
    x,y,h = anchor
    base = v(x,y,.036)
    m.beam('frame',base-.178*Y,base+.178*Y,.125,.07)
    m.beam('steel',base,anchor+.091*Z,.047,.048)
    m.tube('rubber',anchor-.061*Y,anchor+.061*Y,.032)


# Accessible anchored pulling. The two loads always track the actual grips.
SEATED = {1212,1214,1220,1223,1227,1231,1232}
TALL = {1215,1225,1226}
HALF = {1216,1222,1233}
FACE = {1219,1220,1232}
HIGH = {1215,1221,1231}
DOWN = {1222,1223,1226,1233}
LONG = {1224,1225,1227,1234}
HUB = {
    1211:(1.26,1.18),1212:(1.29,.831),1214:(1.26,.824),1215:(1.24,1.55),
    1216:(1.35,.86),1217:(1.26,1.23),1219:(1.31,1.6),1220:(1.28,1.17),
    1221:(1.31,1.40),1222:(.724,1.99),1223:(.612,1.99),1224:(1.21,2.12),
    1225:(1.17,1.85),1226:(.552,1.96),1227:(1.26,1.28),1228:(1.34,1.21),
    1229:(1.39,1.17),1230:(1.32,2.07),1231:(1.38,.975),1232:(1.35,1.21),
    1233:(.818,2.05),1234:(1.31,2.12),1235:(1.29,1.24),
}


def hub(i,s=0):
    x,z = HUB[i]
    return v(x,s*.359 if i==1235 else 0,z)


def pull_build(i,m):
    if i in SEATED:
        chair(m)
    if i<1228:
        if i in HUB:
            band_post(m,hub(i))
        elif i==1213:
            span(m,'loop','band',.009)
        for k in ([''] if i in ONE else ['1','-1']):
            span(m,'band'+k,'band',.009)
    elif i in (1231,1232):
        upper.pulley(m,hub(i))
        if i==1231:
            upper.cable_bar(m,.495)
        else:
            upper.rope(m)
    else:
        for s in ((0,) if i in ONE else SIDES):
            k=str(s) if s else ''
            # Two independent cable outlets avoid a rope crossing the wrists.
            anchor=hub(i,s) if i==1235 else hub(i)+.248*s*Y
            upper.pulley(m,anchor,k)
            upper.dumb_handle(m,k)


def pull_start(i,p,active):
    if i in SEATED:
        upper.seated(p,tilt=-5 if i in DOWN else 0,spread=.125 if i==1227 else .19)
    elif i in TALL:
        upper.kneel(p,9 if i in LONG else 0)
    elif i in HALF:
        half_kneel(p,active if i in ONE else -1,-5 if i in DOWN else 0)
    elif i==1213:
        trunk(p,.112*Z,-3,pelvic=-68)
        for s in SIDES:
            posture.plant(p,s,v(.837,.136*s,.09),-77,pole=Z)
    elif i==1218:
        upper.stand(p,57,.305)
    elif i==1229:
        upper.stagger(p,active)
    else:
        upper.stand(p,14 if i in LONG else 0,.14 if i in LONG else 0)


def pull_motion(i,p,q,active,t):
    pull_start(i,p,active)
    grips={}
    for s in SIDES:
        if i in ONE and s!=active:
            upper.resting(p,s,i in SEATED or i in HALF)
            continue
        f=0 if i in ALT and s!=active else q
        side=s*Y
        a=shoulder(p,s)+p['spine'][:,0]*(.022-.038*f)
        d=X
        palm=-side
        pole=-X-.82*Z+.31*side
        if i in DOWN:
            g=a+(.167+.014*f)*X+(.057+.037*f)*side+(.594-.681*f)*Z
            d=Z+.112*X
            pole=-.33*X+.734*side-1.28*Z
        elif i in LONG:
            begin={1224:112,1225:121,1227:78,1234:123}[i]
            end=22 if i==1227 else 8
            angle=rad(begin+(end-begin)*f)
            d=sin(angle)*X-cos(angle)*Z+(.15*side if i==1227 else O)
            b=sin(angle-.16)*X-cos(angle-.16)*Z
            g=lift(p,s,a,b+.187*side,d,-side,np.cross(Y,d))
        elif i==1218:
            g=a+v(-.145*f,.103*s,-.643+.376*f)
            d=-Z
            pole=-X+.24*side
        elif i in FACE:
            g=a+v(.623-.521*f,s*(-.059+.13*f),.102+.073*f)
            d=unit(X*(1-.73*f)+Z*(.15+.85*f))
            pole=-.83*X+side*(.735+f)-.19*Z
        elif i in HIGH:
            g=a+v(.578-.379*f,s*(.142+.059*f),(.182 if i==1215 else 0)*(1-f)-.049*f)
            palm=-Z
            pole=-X+1.12*side-.046*Z
        else:
            start_z=.271 if i==1230 else -.144 if i==1213 else -.117
            end_z=-.244 if i in (1216,1229,1230) else -.178
            forward=.553 if i==1230 else .611
            g=a+v(forward+(.126-forward)*f,.039*s,start_z+(end_z-start_z)*f)
            if i==1230:
                d=X+.46*(1-f)*Z
            if i==1213:
                g-=.022*f*Z
        if i not in LONG:
            reach(p,s,a,g,pole,grip_basis(d,palm))
        grips[s]=g
    if i in (1231,1232):
        upper.attach(p,grips,hub(i),.382 if i==1232 else 0)
        return
    ends={}
    for s,g in grips.items():
        k='' if i in ONE else str(s)
        if i<1228:
            if i in (1213,1218):
                foot=p['foot'+str(s)]
                loc=v(.098,s*.05,-.089) if i==1213 else v(.075,s*.047,-.088)
                anchor=at(foot,loc)
                ends[s]=anchor
            else:
                anchor=hub(i)+.032*s*Y
            p['band'+k]=connect(g,anchor)
        else:
            anchor=hub(i,s) if i==1235 else hub(i)+(.248*s*Y if k else O)
            upper.single_cable(p,g,anchor,k,p['hand'+str(s)][:,1])
    if i==1213:
        p['loop']=connect(ends[1],ends[-1],Z)


def anchored(i,name,setup,start,action,error):
    family='Face pull' if i in FACE else 'Pulldown' if i in DOWN|LONG else 'Row'
    prime=LAT if i in DOWN|LONG else BACK
    secondary=[SHOULDER,TRAP] if i in FACE|HIGH else [SHOULDER] if i in LONG else [BICEP,BACK] if i in DOWN else [LAT,BICEP]
    mode='alternate' if i in (1217,1235) else 'side' if i in (1214,1216,1226,1229,1233,1234) else None
    if mode=='side':
        secondary.append(ABS)
    angle=142 if i in FACE|HIGH else 122 if i!=1213 else 111
    add(i,(pull_build,pull_motion),name,family,BAND if i<1228 else CABLE,setup,prime,secondary,
        start,action,error,mode=mode,focus=PT if i in (1211,1212,1214,1220,1227) else STRENGTH,
        level='intermediate' if i in (1218,1229,1230,1233,1234,1235) else 'beginner',camera=(angle,13))


anchored(1211,'Standing Resistance Band Row','Band at lower chest height',
         'Stand facing a secure band anchor with one end in each hand.',
         'Draw your elbows back beside your ribs, then let the arms lengthen slowly.',
         'Leaning back to finish the pull.')
anchored(1212,'Chair Resistance Band Row','Stable chair and chest-height band',
         'Sit tall with both feet flat and a band anchored ahead of you.',
         'Pull both ends toward the lower ribs and ease them forward again.',
         'Pushing your feet down to rock the chair.')
anchored(1213,'Long-Sit Band Row','Band looped around both shoes',
         'Sit with legs long and a band secured around the middle of both soles.',
         'Keep your toes up as you draw the ends to your waist and release them slowly.',
         'Letting the band slip toward the ends of the shoes.')
anchored(1214,'Seated Single-Arm Band Row','Chair and anchored band',
         'Sit square to the anchor and hold the band in one hand.',
         'Bring that elbow past the ribs without turning. Reach forward and switch arms.',
         'Rotating the chest toward the working side.')
anchored(1215,'Tall-Kneeling Band High Row','Band above kneeling head height',
         'Kneel tall facing a high band with both hands wider than your shoulders.',
         'Pull down and apart to chest height, then reach up along the same path.',
         'Sitting back on the heels during the row.')
anchored(1216,'Half-Kneeling Single-Arm Band Row','Band at kneeling chest height',
         'Set the pulling-side knee down and plant the opposite foot ahead.',
         'Row toward the hip, return with control and switch sides.',
         'Letting the front knee drift inward.')
anchored(1217,'Alternating Resistance Band Row','Two ends of an anchored band',
         'Stand facing the band with both arms extended under light tension.',
         'Pull one end toward your ribs and return fully before switching arms.',
         'Following each hand with a turn of the waist.')
anchored(1218,'Bent-Over Resistance Band Row','Long band pinned beneath both shoes',
         'Stand on the band and hinge at the hips with your back long.',
         'Row each end toward the outside of your hips. Lower without standing up.',
         'Straightening the torso to stretch the band.')
anchored(1219,'Standing Band Face Pull','Eye-height band anchor',
         'Face an anchor near eye level, holding the ends with palms inward.',
         'Lead with wide elbows and bring each hand beside a temple. Return slowly.',
         'Shrugging the shoulders toward the ears.')
anchored(1220,'Seated Band Face Pull','Chair and band at seated eye height',
         'Plant both feet on the floor and reach toward a secure high band.',
         'Separate your hands toward either side of the face, then reach forward again.',
         'Moving the head forward to meet the band.')
anchored(1221,'Wide-Elbow Resistance Band Row','Shoulder-height band anchor',
         'Hold both band ends at shoulder height with palms facing down.',
         'Keep your elbows wide as you pull toward the upper chest. Reverse slowly.',
         'Dropping the elbows against the ribs.')
anchored(1222,'Half-Kneeling Band Lat Pulldown','Overhead band anchor',
         'Set one foot forward and the other knee down beneath a high anchor.',
         'Draw both elbows down to your sides and allow your arms to lengthen overhead.',
         'Arching the lower back as the hands rise.')
anchored(1223,'Chair Band Lat Pulldown','Stable chair and high band',
         'Reach up from a chair and take one band end in each hand.',
         'Pull toward your shoulders while staying tall. Guide the band upward again.',
         'Rocking far back against the chair.')
anchored(1224,'Standing Straight-Arm Band Pulldown','Band fixed above head height',
         'Face the band and tip forward slightly from your hips.',
         'Sweep both hands down beside the thighs with soft elbows. Retrace the arc.',
         'Turning the sweep into a bent-arm row.')
anchored(1225,'Tall-Kneeling Straight-Arm Band Pulldown','Overhead band anchor',
         'Kneel on both knees with hips high and arms reaching up toward the band.',
         'Maintain your elbow angle while drawing a long arc toward your hips and back.',
         'Moving the hips toward the heels to finish.')
anchored(1226,'Kneeling Single-Arm Band Pulldown','Single overhead band',
         'With both knees planted, take a high band in one hand.',
         'Bring the elbow down beside your ribs and reach up again. Change arms.',
         'Tilting the trunk toward the working arm.')
anchored(1227,'Seated Band Shoulder Extension','Chair and raised band anchor',
         'Sit facing the anchor with arms reaching forward and a soft bend in the elbows.',
         'Draw the hands down outside the knees, then lift them back under control.',
         'Rounding forward to get the hands lower.')
anchored(1228,'Standing Dual Cable Row','Two chest-height cable handles',
         'Stand between matching pulleys with a handle in each hand.',
         'Keep your weight centered while rowing to the ribs and returning the handles.',
         'Popping the knees straight to start the pull.')
anchored(1229,'Split-Stance Single-Arm Cable Row','Single chest-height cable handle',
         'Step the opposite foot forward and take the handle with your rear-side hand.',
         'Pull toward the back hip while keeping your chest square. Return and switch.',
         'Twisting the hips to move the weight.')
anchored(1230,'Standing High-to-Low Cable Row','Two high cable handles',
         'Stand facing two elevated pulleys and reach up for both handles.',
         'Pull diagonally down to the lower ribs. Follow the cables back up.',
         'Keeping the elbows high through the finish.')
anchored(1231,'Wide-Grip Seated Cable Row','Chair and wide cable bar',
         'Sit facing a chest-height cable with a wide overhand grip.',
         'Bring the bar toward your upper chest with elbows out. Extend the arms again.',
         'Rocking backward against the seat.')
anchored(1232,'Seated Rope Face Pull','Chair and rope at eye height',
         'Sit upright in front of a rope pulley and reach for both ends.',
         'Draw the rope toward eye level and spread the ends apart. Release steadily.',
         'Letting the shoulders roll forward at the end of the pull.')
anchored(1233,'Half-Kneeling Single-Arm Cable Pulldown','High cable and single handle',
         'Kneel on the pulling side with the other foot planted in front.',
         'Drive your elbow toward the hip. Let the handle rise before changing sides.',
         'Side bending to bring the elbow down.')
anchored(1234,'Single-Arm Straight-Arm Cable Pulldown','High cable and D handle',
         'Hinge slightly and reach up to a high cable with one hand.',
         'Trace an arc toward the outside of the thigh, return and switch arms.',
         'Curling the elbow during the downward sweep.')
anchored(1235,'Alternating Standing Cable Row','Independent cable handles',
         'Face two matched pulleys with both handles at lower chest height.',
         'Row one handle at a time while keeping the other arm extended.',
         'Dropping the idle handle or shifting weight from side to side.')


# Scapular control and thoracic mobility
CHAIR_BACK = {1236,1238,1247,1248,1249,1258}
PULLOUT = {1254,1255,1256,1257}


def shoulder_build(i,m):
    if i in CHAIR_BACK:
        chair(m)
    if i in (1244,1245):
        upper.prone(m,True)
    if i in (1244,1245,1258):
        upper.weights(m,i,.049 if i==1244 else .067)
    if i==1253:
        # A center gap leaves the head clear as the chest lowers.
        for s in SIDES:
            y=.223*s*Y
            pull.pad(m,.553*X+y+.379*Z,.807*X+y+.379*Z,.176)
            m.beam('steel',.666*X+y,.666*X+y+.362*Z,.074,.083)
            m.beam('frame',.54*X+y+.026*Z,.837*X+y+.026*Z,.127,.052)
        m.beam('steel',v(.726,-.224,.054),v(.726,.224,.054),.034,.053)
    if i in PULLOUT:
        span(m,'elastic','band',.01)
    if i==1259:
        for s in SIDES:
            span(m,'line'+str(s),'band',.011)
    if i==1260:
        m.attach('hex')
        for s in SIDES:
            y=.354*s*Y
            m.tube('rubber',y-.154*X,y+.154*X,.017)
            for a in SIDES:
                m.tube('steel',y+.154*a*X,.171*s*Y+.321*a*X,.022)
            m.tube('steel',.321*s*X-.171*Y,.321*s*X+.171*Y,.023)
            m.tube('chrome',y,.681*s*Y,.027)
            m.tube('rubber',.466*s*Y,.532*s*Y,.157,steps=34)
            m.tube('steel',.53*s*Y,.552*s*Y,.061)


def plank_arm(p,s,a,d,palm,bend):
    d=unit(d)
    return lift(p,s,a,d+.054*bend,d-.054*bend,palm,-bend)


def prone_shoulder(i,p,q):
    floor=i<=1243
    if floor:
        angle=89-(17*q if i==1241 else 0)
        trunk(p,.129*Z,angle,head=angle,pelvic=90)
        for s in SIDES:
            posture.freeleg(p,s,-87,-89,170)
    else:
        upper.face_down(p,True)
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        if i==1245:
            g=a+v(.006-.065*q,(.085+.134*q)*s,-.627+.394*q)
            reach(p,s,a,g,-X+1.37*side,grip_basis(-Z,-X))
        elif i==1244:
            d=unit((.155+.31*q)*X+(.18+.57*q)*side+(-1+1.46*q)*Z)
            g=plank_arm(p,s,a,d,-side,X)
        elif i==1243:
            d=unit(X+.195*side)
            e=a+UPPER*unit((1-q)*(d+.057*side)+q*(-X+side))
            w=e+FORE*d
            pull.place_arm(p,s,a,e,w,grip_basis(d,-Z),Z)
        elif i==1242:
            r=rad(6+160*q)
            d=cos(r)*X+sin(r)*side+.045*Z
            g=plank_arm(p,s,a,d,-Z,Z)
        else:
            if i==1239:
                a+=(-.018+.048*q)*Z-.026*q*X
                d=-X+(.183-.12*q)*side+(.012-.035*q)*Z
            elif i==1240:
                d=-X+.152*side+(-.11+.448*q)*Z
            else:
                d=-X+.173*side+(-.075-.11*q)*Z
            g=plank_arm(p,s,a,d,-side,Z)
        if not floor:
            upper.weight(p,s,g)


def thoracic(i,p,q,active):
    if i in (1247,1248,1249):
        # The chair fixes the pelvis while the spine moves above the seat.
        posture.chest(p,.532*Z+(.055*q*X if i==1247 else O),{1247:-19*q,1248:0,1249:38*q}[i],
                      turn=active*43*q if i==1248 else 0,
                      head=21*q if i==1249 else 0)
        press.feet(p,.188)
        for s in SIDES:
            if i==1249:
                posture.extend(p,s,-Z+s*.207*Y+.093*X,-X,-s*Y)
            else:
                core.folded(p,s)
        return
    if i==1250:
        # Build the turn supine, then roll onto the non-working shoulder.
        c=.18*Z
        posture.chest(p,c,-90,turn=active*66*q,side=active*11*(1-q),head=4,pelvis=-90)
        for s in SIDES:
            posture.freeleg(p,s,138,54,-39)
        posture.rotate_pose(p,posture.rx(90*active),c)
        for s in SIDES:
            a=shoulder(p,s)
            if s==active:
                r=rad(-38+205*q)
                d=-active*Y*cos(r)+Z*sin(r)
                angle=rad(167*q)
                hand=-active*Y*cos(angle)+Z*sin(angle)
                palm=-active*Y*sin(angle)-Z*cos(angle)
                posture.wrist(p,s,a+.578*d,-X,hand,palm)
            else:
                posture.wrist(p,s,v(-.451,-active*.463,.038),-X+.1*Z,-active*Y,Z)
        return
    if i==1253:
        # Elbows stay on the bench. Move the hips back from a fixed knee line.
        pitch=72+27*q
        offset=.493*rotate_y(pitch)[:,2]
        lo,hi=0.,34.
        for _ in range(19):
            rock=(lo+hi)*.5
            hip=v(-FEMUR*sin(rad(rock)),0,.054+FEMUR*cos(rad(rock)))
            distance=np.linalg.norm(v(.658,.032,.462)-hip-offset)
            if distance<UPPER:lo=rock
            else:hi=rock
        trunk(p,hip,pitch,head=pitch,pelvic=65)
        for s in SIDES:
            posture.freeleg(p,s,rock,-90,161)
            a=shoulder(p,s)
            e=v(.658,s*.223,.462)
            w=e+FORE*unit(-.23*X+Z-.11*s*Y)
            pull.place_arm(p,s,a,e,w,grip_basis(w-e,-s*Y),Z)
        return
    if i==1252:
        # The forward arm is a reference while the other draws the bow.
        half_kneel(p,-active)
        posture.chest(p,.473*Z,turn=active*48*q)
        for s in SIDES:
            if s==active:
                w=shoulder(p,s)+(.568-.403*q)*X+.014*q*Z
                posture.wrist(p,s,w,s*Y-.14*Z,X,-s*Y)
            else:
                posture.extend(p,s,X-.084*s*Y,-Z,-s*Y)
        return
    posture.chest(p,.475*Z,81+17*q,turn=-46*active*q,pelvis=79)
    for s in SIDES:
        posture.freeleg(p,s,0,-90,164)
        if s!=active:
            posture.wrist(p,s,v(.556,.226*s,.026),-X,X,-Z)
        else:
            posture.wrist(p,s,v(.418,active*(.224-.645*q),.027+.067*sin(pi*q)),
                          -X,unit(X*(1-q)-active*Y*q),unit(-Z*cos(pi*q)+X*sin(pi*q)))


def shoulder_motion(i,p,q,active,t):
    if 1239<=i<=1245:
        prone_shoulder(i,p,q)
        return
    if 1247<=i<=1253:
        thoracic(i,p,q,active)
        return
    if i in CHAIR_BACK:
        upper.seated(p)
    elif i==1246:
        angle=-90+18*q
        h=.493*rotate_y(angle)[:,2]
        x=-.22-h[0]-sqrt(UPPER**2-(h[2]+.079)**2-.109**2)
        trunk(p,x*X+.125*Z,angle,head=-87+24*q,pelvic=-79)
        press.feet(p,.147,.431)
    elif i==1256:
        upper.kneel(p,0)
    elif i==1257:
        upper.floor_supine(p)
    else:
        upper.stand(p)
    grips={}
    for s in SIDES:
        a=shoulder(p,s)
        side=s*Y
        if i==1236:
            a+=(.032-.059*q)*X-.018*q*side
            lift(p,s,a,-Z+(.17-.38*q)*X+.12*side,X+.064*Z,-side,X)
        elif i==1237:
            a+=(.028-.049*q)*Z
            plank_arm(p,s,a,-Z+.176*side,-side,X)
        elif i==1238:
            # Four separate reaches for the clock directions.
            n=min(3,int(4*t))
            a+=legs.cycle(4*t%1)*(.041*Z,.04*X,-.03*Z,-.04*X)[n]
            plank_arm(p,s,a,-Z+.209*side,-side,X)
        elif i==1246:
            # Humerus reaches the planted elbow and the forearm points up.
            e=v(-.22,.30*s,.046)
            pull.place_arm(p,s,a,e,e+FORE*Z,grip_basis(Z,-side),Z)
        elif i in PULLOUT:
            r=rad(5+67*q)
            if i==1254:
                d=cos(r)*Z+sin(r)*side+.295*X
                palm=unit(-Z*sin(r)+side*cos(r))
            elif i==1255:
                d=X*cos(r)+(side+.6*active*s*Z)*sin(r)
                palm=-Z
            elif i==1256:
                d=X*cos(r)+side*sin(r)
                palm=Z
            else:
                d=Z*cos(r)+side*sin(r)
                palm=X
            grips[s]=plank_arm(p,s,a,d,palm,Z if i in (1255,1256) else X)
        else:
            a+=.061*q*Z
            if i==1260:
                g=a+.163*side-.627*Z
                reach(p,s,a,g,-X,grip_basis(-Z,-side))
            else:
                g=plank_arm(p,s,a,-Z+(.364 if i==1258 else .181)*side,-side,X)
            grips[s]=g
            if i==1258:
                upper.weight(p,s,g)
            elif i==1259:
                foot=p['foot'+str(s)]
                p['line'+str(s)]=connect(at(foot,v(.072,.052*s,-.089)),g)
    if i in PULLOUT:
        p['elastic']=connect(grips[1],grips[-1],X)
    if i==1260:
        p['hex']=frame(np.mean(list(grips.values()),axis=0))


def control(i,name,start,action,error,gear=BODY,setup='Floor',primary=BACK,
            secondary=(TRAP,),focus=PT,camera=(138,15),level='beginner'):
    mobile=1247<=i<=1253
    add(i,(shoulder_build,shoulder_motion),name,
        'Thoracic mobility' if mobile else 'Shrug' if i>=1258 else 'Scapular control',
        gear,setup,primary,secondary,start,action,error,focus=focus,camera=camera,
        level=level,mode='side' if i in (1248,1250,1251,1252,1255) else None,
        opened=i<1254 and i not in (1244,1245),seconds=6.4 if i==1238 else 4.6,
        category='stretching' if mobile else 'strength')
    if i in (1248,1250,1251,1252,1255):
        PROFILES[i].pop('unilateral')
    if i==1238:
        PROFILES[i]['work']=.125


control(1236,'Seated Shoulder Blade Squeeze','Sit tall with elbows bent and hands facing each other.',
        'Draw both shoulders gently back, then let the shoulder blades glide apart.',
        'Lifting the ribs to force a bigger squeeze.',setup='Stable chair')
control(1237,'Standing Scapular Depression','Stand tall with relaxed hands alongside the thighs.',
        'Slide the shoulders down away from your ears. Ease them back to neutral.',
        'Tilting the head or forcing the shoulders backward.',primary=TRAP,secondary=[BACK])
control(1238,'Seated Shoulder Blade Clock','Sit upright with hands resting outside the chair.',
        'Move the shoulders up, forward, down and back. Return to center between directions.',
        'Rolling the whole torso with each reach.',setup='Stable chair',primary=TRAP,secondary=[BACK])
control(1239,'Prone Scapular Setting','Lie face down with long arms beside your hips.',
        'Ease the shoulders away from your ears and draw the blades toward each other. Release.',
        'Lifting your chin to create movement.',camera=(122,35))
control(1240,'Prone I Raise','Lie on your front with arms resting near the outside of your legs.',
        'Reach toward your heels and lift both arms slightly. Keep the chest still as you lower.',
        'Using a backbend to lift the hands.',primary=TRAP,secondary=[BACK,SHOULDER],camera=(115,25))
control(1241,'Prone Cobra Hold','Lie face down with arms extended along the sides of the body.',
        'Lift the upper chest slightly and reach back through the fingertips. Pause and lower.',
        'Tipping the head back instead of lengthening the neck.',secondary=[TRAP,'lower back'],camera=(118,18))
control(1242,'Reverse Snow Angel','Lie face down with arms hovering in a long overhead reach.',
        'Sweep both arms wide toward the hips and back again without touching down.',
        'Raising the chest each time the arms pass shoulder level.',secondary=[TRAP,SHOULDER],camera=(142,48))
control(1243,'Prone Floor Lat Pulldown','Lie on your front with arms extended overhead and palms down.',
        'Bend the elbows toward your waist and guide the hands back overhead.',
        'Pulling the neck upward along with the arms.',primary=LAT,secondary=[BACK,TRAP],camera=(135,47))
control(1244,'Incline Dumbbell Y Raise','Rest the chest on an incline bench with light dumbbells hanging down.',
        'Reach up and out into a Y with soft elbows, then lower without lifting off the pad.',
        'Shrugging the shoulders into the ears.',DB,'Incline bench and light dumbbells',TRAP,[BACK,SHOULDER],
        STRENGTH,(141,22),'intermediate')
control(1245,'Chest-Supported Dumbbell Rear Delt Row','Lie on an incline bench with palms facing your feet.',
        'Draw the elbows out wide and lift the weights toward the upper ribs. Lower with control.',
        'Tucking the elbows toward the waist.',DB,'Incline bench and dumbbells',BACK,[SHOULDER,BICEP],
        STRENGTH,(125,22),'intermediate')
control(1246,'Supine Elbow Row','Lie back with feet flat and elbows braced against the floor.',
        'Press both elbows down to lift the shoulder blades. Keep your hips down and lower slowly.',
        'Pushing through the head to lift the chest.',secondary=[LAT,BICEP],camera=(118,-11))
control(1247,'Thoracic Extension Over a Chair','Sit with the chair back below the shoulder blades and arms folded.',
        'Lift the breastbone and lean the upper back gently over the chair. Sit tall again.',
        'Letting the chin lead into a neck extension.',setup='Firm chair with a low back',camera=(114,8))
control(1248,'Seated Thoracic Rotation','Sit upright with arms folded and both feet pressing evenly into the floor.',
        'Turn the upper chest to one side, return to center and change direction.',
        'Letting the knees turn with the chest.',setup='Stable chair',secondary=[ABS],camera=(147,25))
control(1249,'Seated Thoracic Flexion','Sit near the front of the chair and let both arms hang.',
        'Nod gently and roll the upper chest toward the lap, then uncurl to upright.',
        'Lifting the heels off the floor.',setup='Stable chair',secondary=['lower back'],camera=(116,10))
control(1250,'Side-Lying Open Book','Lie on one side with knees bent together and both arms reaching forward.',
        'Sweep the top arm open as your chest turns. Bring the hands back together and switch sides.',
        'Separating the knees to gain more rotation.',secondary=[SHOULDER],focus=MOB,camera=(141,42))
control(1251,'Thread the Needle','Start on hands and knees with the supporting palm under your shoulder.',
        'Slide one arm palm up under the other as you turn. Unwind and change sides.',
        'Sending the hips sideways as the arm reaches through.',secondary=[SHOULDER],focus=MOB,camera=(103,16))
control(1252,'Half-Kneeling Archer Rotation','Kneel on one knee and reach both hands straight ahead.',
        'Turn toward the forward knee and draw that elbow back. Reach forward again and change sides.',
        'Turning the hips along with the shoulders.',secondary=[ABS],focus=MOB,camera=(129,23))
control(1253,'Kneeling Lat Stretch on Elbow Pads','Kneel facing two pads, elbows supported and forearms pointing up.',
        'Shift the hips back as your chest sinks between the arms. Ease forward to release.',
        'Forcing a lower back arch to drop farther.',OTHER,'Two low elbow pads',LAT,[BACK],MOB,(120,18))
control(1254,'Overhead Band Pull-Apart','Stand tall with the band above and slightly in front of the head.',
        'Sweep the hands out toward shoulder height and guide the band upward again.',
        'Bending both elbows to shorten the pull.',BAND,'Light resistance band',TRAP,[BACK,SHOULDER],camera=(156,10))
control(1255,'Diagonal Band Pull-Apart','Reach forward with a light band held between your hands.',
        'Draw one hand up and out and the other down and out. Return before changing diagonals.',
        'Rotating the trunk to increase band stretch.',BAND,'Light resistance band',BACK,[TRAP,SHOULDER],camera=(-141,26))
control(1256,'Tall-Kneeling Palms-Up Band Pull-Apart','Kneel tall and extend the band in front of the chest, palms up.',
        'Separate your hands at shoulder level. Guide the band back without dropping the arms.',
        'Letting the lower ribs rise as you separate your hands.',BAND,'Flat resistance band')
control(1257,'Supine Band Pull-Apart','Lie back with knees bent and hold a band above the chest.',
        'Open the arms outward toward the floor. Return the hands above the chest.',
        'Letting the band snap the hands together.',BAND,'Flat resistance band and floor',BACK,[SHOULDER],camera=(143,-12))
control(1258,'Seated Dumbbell Shrug','Sit with dumbbells hanging outside the chair and elbows straight.',
        'Raise both shoulders evenly toward the ears, then let the weights settle slowly.',
        'Rolling the shoulders in a circle.',DB,'Chair and dumbbells',TRAP,[FOREARM],STRENGTH)
control(1259,'Resistance Band Shrug','Pin the middle of a band under both feet and hold the ends beside your thighs.',
        'Keep your arms long as both shoulders lift together. Return against the band.',
        'Bending the elbows to pull the band higher.',BAND,'Long resistance band',TRAP,[FOREARM],STRENGTH)
control(1260,'Trap Bar Shrug','Stand upright inside a lifted trap bar with a neutral grip.',
        'Elevate both shoulders without bending the elbows, then lower the bar slowly.',
        'Using a knee dip to start each shrug.','barbell','Loaded trap bar',TRAP,[FOREARM],
        STRENGTH,(145,15),'intermediate')


# Elbow flexion across resistance directions and support positions.
CURL_CHAIR = {1262,1268,1274}
CURL_CABLE = {1268,1269,1270,1271,1272,1273}
CURL_FREE = {1274,1275,1276,1277}
BAYES = {1265,1269}
RAISED = {1267,1270}
CURL_HUB = {1268:v(1.09,0,.123),1269:v(-.789,0,.119),1270:v(.199,0,1.643),
            1272:v(1.02,0,.116),1273:v(1.036,0,.092)}
CURL_ORIGIN = v(.914,0,1.711)


def curl_build(i,m):
    if i in CURL_CHAIR:
        chair(m)
    if i in (1261,1262,1263,1264,1267):
        for s in SIDES:
            if i==1267:
                band_post(m,v(.143,1.208*s,1.706))
            span(m,'band'+str(s),'band',.01)
    elif i in (1265,1266):
        band_post(m,v(-.746 if i==1265 else 1.007,0,.104))
        span(m,'band','band',.01)
    elif i==1271:
        pull.pad(m,v(-.117,0,.425),v(-.39,0,1.114),.302,.085)
        pull.bench(m,-.165,.265,.43,.331)
        for s in SIDES:
            upper.pulley(m,v(-.929,s*.365,.131),str(s))
            upper.dumb_handle(m,str(s))
    elif i in CURL_CABLE:
        if i==1270:
            # One clip per side, moving the whole cable station at the cut.
            upper.pulley(m,v(.199,0,1.643))
            for part in m.parts:
                if part.bone=='root':
                    part.bone='station'
        else:
            upper.pulley(m,CURL_HUB[i])
        if i in ONE:
            upper.dumb_handle(m)
        elif i==1273:
            upper.rope(m)
        else:
            upper.cable_bar(m,.294)
    elif i in CURL_FREE:
        upper.weights(m,i,.065)
    elif i==1278:
        upper.plate(m,radius=.148)
    elif i==1279:
        core.bell(m,'bell')
    elif i==1280:
        for s in SIDES:
            core.bell(m,'bell'+str(s))
    elif i in (1281,1282,1283):
        if i==1281:
            m.beam('frame',v(-.176,0,.02),v(-.176,0,1.776),.455,.091)
        if i==1283:
            upper.ez_bar(m,.218)
        else:
            pull.barbell(m,77)
    elif i==1284:
        m.tube('steel',CURL_ORIGIN-.309*Y,CURL_ORIGIN+.309*Y,.031)
        for s in SIDES:
            span(m,'line'+str(s),'rubber',.013)
            upper.dumb_handle(m,str(s))
    elif i==1285:
        upper.fixed_bar(m,-.604,1.523)
    if i in BAYES:
        for part in m.parts:
            if part.bone=='root':
                part.bone='station'


def anchored_curl(i,p,q):
    # Fixed ankles, straight trunk. Each strap has a constant working length.
    angle=(-37+18*q) if i==1284 else (-47+18*q)
    d=rotate_y(angle)[:,2]
    ankle=.09*Z
    trunk(p,ankle+(FEMUR+TIBIA)*d,angle,head=angle+5)
    for s in SIDES:
        foot=ankle+HIPS*s*Y
        press.leg(p,s,foot+TIBIA*d,foot,-47+17*q)
        a=shoulder(p,s)
        if i==1284:
            hub=CURL_ORIGIN+s*.247*Y
            z=1.276+.386*q
            g=hub-v(sqrt(1.18**2-(hub[2]-z)**2),0,hub[2]-z)
            r=rad(12+116*q)
            upper.single_cable(p,g,hub,str(s))
        else:
            g=v(-.604,s*.234,1.523)
            r=rad(57+82*q)
        hand=cos(r)*X+sin(r)*Z
        reach(p,s,a,g,X-.36*Z+.19*s*Y,grip_basis(hand,cos(r)*Z-sin(r)*X))


def curl_motion(i,p,q,active,t):
    if i in (1284,1285):
        anchored_curl(i,p,q)
        return
    if i in CURL_CHAIR:
        upper.seated(p)
    elif i in BAYES:
        upper.stagger(p,active)
        p['station']=frame(.36*active*Y)
    elif i==1266:
        half_kneel(p,-active,17)
    elif i==1271:
        upper.seated(p,-22)
    elif i==1273:
        upper.kneel(p,0)
    else:
        upper.stand(p)
    if i==1276:
        q=lower.phases(t,[(0,0),(.355,1),(.513,.53),(.667,1),(1,0)])[0]
    if i==1282:
        q=lower.phases(t,[(0,0),(.142,.538),(.295,0),(.491,1),(.655,.538),(.784,1),(1,0)])[0]
    grips={}
    for s in SIDES:
        side=s*Y
        k=str(s)
        if i in ONE and s!=active:
            upper.resting(p,s,i==1266)
            continue
        f=q if i not in ALT or s==active else 0
        if i==1275:
            # The opposite arm holds halfway while the moving arm curls.
            stages=[(0,0,.54),(.22,1,.54),(.40,0,.54),(.49,.54,0),
                    (.71,.54,1),(.9,.54,0),(1,0,.54)]
            f=lower.phases(t,stages)[int(s>0)]
        a=shoulder(p,s)
        if i in RAISED:
            r=rad(9+120*f)
            d=cos(r)*side+sin(r)*Z+.235*X
            g=lift(p,s,a,side+.146*X,d,cos(r)*Z-sin(r)*side,Z)
        elif i in (1272,1277):
            x=.155+.032*f
            g=v(x,(.222 if i==1272 else .338)*s,.814+.538*f)
            r=rad(9+89*f)
            reach(p,s,a,g,-X+.13*side,grip_basis(sin(r)*X-cos(r)*Z,cos(r)*X+sin(r)*Z))
        else:
            base={1262:7,1265:-22,1266:47,1268:49,1269:-17,1271:-9,
                  1273:22,1278:23,1279:21,1281:7}.get(i,11)
            sweep={1266:78,1268:81,1271:124,1278:107,1279:109,1280:109}.get(i,121)
            u=sin(rad(base))*X-cos(rad(base))*Z
            r=rad(base+9+sweep*f)
            spread={1274:.358,1262:.374,1266:.03,1268:.063,1271:.38,1273:.158,1278:.115,
                    1269:.309,1279:.19,1280:.438,1281:.11,1282:.138,1283:.087}.get(i,.193)
            palm=cos(r)*X+sin(r)*Z
            if i in (1263,1273,1274,1278,1279,1280):
                palm=-side
            if i in (1264,1283):
                palm=-palm
            if i==1283:
                palm-=.47*side
            if i==1278:
                spread=-.171
            if i==1279:
                spread=-.353
            lateral=.19 if i in CURL_FREE|{1262,1271,1280} else -.238 if i==1273 else 0
            d=sin(r)*X-cos(r)*Z+lateral*side
            g=lift(p,s,a,u+spread*side,d,palm,X*cos(rad(base))+Z*sin(rad(base)))
        grips[s]=g
        if i in CURL_FREE:
            upper.weight(p,s,g)
        elif i==1280:
            p['bell'+k]=frame(g,-side,s*X,Z)
        elif i<1268:
            if i==1267:
                b=v(.143,1.208*s,1.706)
            elif i in (1265,1266):
                b=v(-.746 if i==1265 else 1.007,.36*s if i==1265 else 0,.104)
            else:
                b=at(p['foot'+k],v(.073,s*.053,-.089))
            p['band'+('' if i in ONE else k)]=connect(b,g,Z if i==1267 else Y)
        elif i in (1269,1270,1271):
            b=v(-.929,s*.365,.131) if i==1271 else CURL_HUB[i]
            if i==1269:
                b=b+.36*side
            if i==1270:
                p['station']=frame(1.269*side)
                b=b+1.269*side
            upper.single_cable(p,g,b,k if i==1271 else '',p['hand'+k][:,1])
    c=np.mean(list(grips.values()),axis=0)
    if i in (1268,1272,1273):
        upper.attach(p,grips,CURL_HUB[i],.328 if i==1273 else 0)
    if i==1278:
        p['plate']=frame(c,Z,Y,-X)
    if i==1279:
        p['bell']=frame(c+.044*Z)
    if i in (1281,1282):
        p['bar']=frame(c)
    if i==1283:
        z=unit(p['hand1'][:,0]+p['hand-1'][:,0])
        p['bar']=frame(c,np.cross(Y,z),Y,z)


def curl(i,name,setup,start,action,error,level='beginner'):
    gear=(BAND if i<1268 else CABLE if i<1274 else DB if i<1278 else OTHER if i==1278
          else KB if i<1281 else 'barbell' if i in (1281,1282) else 'e-z curl bar' if i==1283 else OTHER)
    mode='side' if i in (1265,1266,1269,1270) else 'alternate' if i==1274 else None
    angle={1261:37,1263:49,1264:27,1275:42,1278:22,1284:77,1285:77}.get(i,32 if i in (1267,1270,1274,1279,1280) else 63)
    add(i,(curl_build,curl_motion),name,'Curl',gear,setup,BICEP,[FOREARM],start,action,error,
        mode=mode,camera=(angle,11),level=level,seconds={1275:7.6,1276:5.8,1282:8.4}.get(i,4.0))
    if i in (1275,1276,1282):
        PROFILES[i]['work']={1275:.22,1276:.355,1282:.491}[i]


curl(1261,'Standing Resistance Band Curl','Band secured under both feet',
     'Pin a long band under the middle of both shoes and turn your palms forward.',
     'Curl the ends toward your shoulders and lower without losing tension.',
     'Moving the elbows far forward to finish the curl.')
curl(1262,'Chair Band Biceps Curl','Chair and long band under both shoes',
     'Sit upright with the band under your feet and one end outside each knee.',
     'Bring the palms toward the shoulders and lower past the outsides of the knees.',
     'Pulling the feet off the floor as the band tightens.')
curl(1263,'Resistance Band Hammer Curl','Long band with neutral grip',
     'Stand on a band and hold both ends with thumbs pointing forward.',
     'Raise your hands toward the shoulders with palms facing in, then lower steadily.',
     'Turning the palms upward at the top.')
curl(1264,'Resistance Band Reverse Curl','Flat band under both feet',
     'Grip both ends of the band overhand with knuckles facing forward.',
     'Lead with the backs of your hands as you bend the elbows. Lower under control.',
     'Folding the wrists toward the floor.')
curl(1265,'Behind-the-Body Band Curl','Low band anchor behind you',
     'Step away from the anchor in a staggered stance with the pulling arm behind you.',
     'Keep that elbow behind your ribs while bending it. Release slowly and switch arms.',
     'Swinging the shoulder forward at the top.','intermediate')
curl(1266,'Half-Kneeling Single-Arm Band Curl','Low band anchor ahead',
     'Place the foot on the working side forward and incline slightly over it.',
     'Curl the band from ahead of the knee toward the shoulder. Return and switch.',
     'Using the torso to rock the band back.')
curl(1267,'High Band Double Biceps Curl','Two high side anchors',
     'Stand between two secure bands with arms extended to either side.',
     'Keep the upper arms high and bend both elbows toward your temples. Reopen steadily.',
     'Lowering the elbows as the band stretches.','intermediate')
curl(1268,'Seated Low Cable Bar Curl','Chair and short straight cable bar',
     'Sit facing a low cable and take an underhand grip just outside the thighs.',
     'Keep your elbows in front of the waist as you curl the bar and lower above the knees.',
     'Pulling the elbows back against the chair.')
curl(1269,'Bayesian Cable Curl','Low cable behind the body',
     'Face away from the low pulley in a split stance, handle in the rear-side hand.',
     'Leave the upper arm slightly behind you and curl forward. Lower and change sides.',
     'Leaning farther forward to finish each rep.','intermediate')
curl(1270,'Single-Arm High Cable Curl','Side pulley and D handle',
     'Stand side on to the pulley with the working arm extended at shoulder level.',
     'Bend the elbow toward your head without lowering the upper arm. Return and switch.',
     'Pulling your torso toward the cable.','intermediate')
curl(1271,'Incline Dual Cable Curl','Incline bench between rear low pulleys',
     'Rest your back on the inclined pad with one cable handle in each hand.',
     'Keep the upper arms hanging and curl toward the shoulders. Allow a slow return.',
     'Peeling the shoulders off the pad to raise the handles.','intermediate')
curl(1272,'Straight-Bar Cable Drag Curl','Low cable and straight bar',
     'Stand facing the cable with an underhand grip and the bar near your thighs.',
     'Move the elbows behind you as the bar travels close to the body. Lower along the same line.',
     'Swinging the bar forward away from your shirt.','intermediate')
curl(1273,'Tall-Kneeling Rope Hammer Curl','Low cable with rope attachment',
     'Kneel facing a low pulley with a rope end in each hand.',
     'Keep your hips tall and palms facing inward as you curl and lower the rope.',
     'Sitting back to start the curl.')
curl(1274,'Seated Alternating Hammer Curl','Chair and two dumbbells',
     'Sit upright holding the dumbbells beside the chair with a neutral grip.',
     'Curl one weight without turning it. Lower completely before raising the other.',
     'Rolling the torso toward each working arm.')
curl(1275,'Dumbbell Curl With Opposite Arm Hold','Two dumbbells',
     'Stand with one elbow bent to a right angle and the opposite arm lowered.',
     'Curl the free weight while keeping the other still. Exchange arm positions with control.',
     'Letting the stationary weight drop as the other arm curls.','intermediate')
curl(1276,'One-and-a-Half Dumbbell Curl','Two dumbbells',
     'Stand with the dumbbells beside your thighs and both palms forward.',
     'Curl fully, lower halfway and curl again before lowering all the way.',
     'Turning the halfway return into a second full rep.','intermediate')
curl(1277,'Dumbbell Drag Curl','Two dumbbells beside the torso',
     'Start tall with the weights close to the fronts of your hips.',
     'Slide both elbows backward as the weights rise close to your shirt. Lower slowly.',
     'Bending the wrists to drag the weights higher.','intermediate')
curl(1278,'Weight Plate Hammer Curl','Single plate held at the sides',
     'Hold opposite edges of an upright plate with both thumbs on top.',
     'Curl the plate toward your chest with elbows close together, then lower.',
     'Tipping the plate toward the face as the elbows rise.')
curl(1279,'Kettlebell Horn Curl','One kettlebell held by the horns',
     'Take the sides of the handle with both hands and let the bell hang below them.',
     'Curl toward the chest with the bell upright. Lower with your elbows near your sides.',
     'Letting the bell swing forward between reps.')
curl(1280,'Double Kettlebell Hammer Curl','Two kettlebells',
     'Stand with one bell outside each thigh and your palms facing in.',
     'Curl both handles while the bells hang beneath your hands. Lower without swinging.',
     'Tipping the bells onto the backs of the wrists.','intermediate')
curl(1281,'Wall-Supported Strict Barbell Curl','Barbell and wall',
     'Set your back against a wall and hold the bar just outside hip width.',
     'Keep the upper back in place while raising the bar toward your shoulders and lowering.',
     'Moving the hips away from the wall to generate momentum.','intermediate')
curl(1282,'Barbell Curl Range Ladder','Straight barbell',
     'Stand tall with a shoulder-width underhand grip.',
     'Start with a lower-half curl, then curl fully. Lower halfway, curl up and return to the thighs.',
     'Rushing through the change in direction at elbow height.','intermediate')
curl(1283,'EZ-Bar Reverse Curl','Angled curl bar',
     'Grip the angled sections overhand with the backs of the hands facing forward.',
     'Bend both elbows while keeping the wrists aligned with the forearms. Lower fully.',
     'Allowing the wrists to fold under the load.')
curl(1284,'Suspension Trainer Biceps Curl','Two fixed-length suspension straps',
     'Lean back from both handles with straight knees and heels planted.',
     'Bend the elbows to bring the handles toward your forehead, then lengthen the arms.',
     'Dropping the hips instead of maintaining a long body line.','intermediate')
curl(1285,'Bodyweight Biceps Curl on a Fixed Bar','Secure horizontal bar',
     'Lean back from a fixed bar with an underhand grip and feet planted forward.',
     'Keep your elbows high and bring your forehead toward the bar. Return slowly.',
     'Drawing the elbows down into a row.','intermediate')


# Vertical pulls. The knee carriage, feet, rings and grips determine the
# reachable shoulder paths. The machine pad rides on the guide uprights.
MACHINE = {1286,1287}
PLANTED = {1289,1296,1298}
HANG_HEIGHT = {1289:1.769,1296:1.901,1298:1.801}
OVERHEAD = upper.BAR


def high_build(i,m):
    h=HANG_HEIGHT.get(i,OVERHEAD)
    if i==1292:
        upper.rings(m,h+.694)
        return
    if i==1294:
        upper.hang_build(563,m)
        return
    if i==1288:
        upper.fixed_bar(m,0,h+.162)
        for s in SIDES:
            grip=h*Z+s*.258*Y
            m.tube('rubber',grip-.12*X,grip+.12*X,.019)
            for j in SIDES:
                m.tube('steel',grip+j*.104*X,grip+.162*Z,.016)
        return
    upper.fixed_bar(m,0,h+(.311 if i==1293 else 0),.613)
    if i in MACHINE:
        m.attach('carriage')
        m.beam('pad',-.21*X-.032*Z,.047*X-.032*Z,.426,.064)
        m.beam('frame',-.117*X-.082*Z,-.612*Y-.082*Z,.055,.053)
        m.beam('frame',-.117*X-.082*Z,.612*Y-.082*Z,.055,.053)
        for s in SIDES:
            m.tube('frame',.612*s*Y-.162*Z,.612*s*Y,.053)
    if i in PLANTED:
        press.box(m,.381 if i in (1289,1296) else .276,.335 if i==1296 else .556,.417,.491)
    if i==1293:
        for s in SIDES:
            g=v(0,.258*s,h)
            m.tube('trim',g+.33*Z,g-.145*Z,.024)
            m.tube('trim',g-.107*Z-.012*X,g-.171*Z-.062*X,.017)
            m.tube('trim',g+.295*Z,g+.325*Z,.04)


def high_motion(i,p,q,active,t):
    h=HANG_HEIGHT.get(i,OVERHEAD)
    under=i in (1287,1294,1297)
    if i==1297:
        q=lower.phases(t,[(0,0),(.227,1),(.672,1),(1,0)])[0]
    if i==1298:
        q=lower.phases(t,[(0,0),(.24,1),(.333,1),(.943,0),(1,0)])[0]
    width={1286:.328,1287:.176,1288:.258,1290:.243,1292:.269,
           1293:.258,1294:.182,1295:.451,1297:.174}.get(i,.303)
    # Compute a near-extended bottom position with the selected grip.
    neutral=i in (1288,1292,1293)
    w0=(.024 if neutral else 0)+width
    dx=.104 if neutral else (.128 if under else .08)
    dz=sqrt(.575**2-(w0-.191)**2-dx*dx)
    if i==1293:
        dz=.48
    end=.062 if i not in (1292,1293) else -.015
    if i==1297:
        end=-.22
    if i==1296:
        end=-.078-dz+.055
    x=-.104-(.081 if i!=1296 else 0)*q
    tilt=-5-(12 if i!=1296 else 0)*q
    z=h-(.078+dz)*(1-q)+end*q
    y=0
    if i==1295:
        # Use the spare arm's horizontal reach to bound each side shift.
        across=sqrt(.575**2-(x+.024)**2-(h-.078-z)**2)
        y=active*(across-width+.191)
    if i in MACHINE:
        x=-.17
        tilt=-3
        z=h-.606+(.665 if under else .663)*q
    c=v(x,y,z)-.493*rotate_y(tilt)[:,2]
    trunk(p,c,tilt,head=tilt*.78,pelvic=tilt*.6)
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        if i in MACHINE:
            knee=c+HIPS*side-FEMUR*Z
            press.leg(p,s,knee,knee-TIBIA*X,132)
            p['carriage']=frame((knee[2]-.069)*Z)
        elif i in PLANTED:
            foot=v(.31 if i in (1289,1296) else .209,s*.137,.425 if i==1296 else .646)
            if i==1298:
                arc=lower.phases(t,[(0,0),(.24,0),(.379,1),(.773,1),(.943,0),(1,0)])[0]
                foot+=arc*(.135*Z-.03*X)
            posture.plant(p,s,foot,pole=X+Z*.47+side*.193)
        elif i==1290:
            posture.freeleg(p,s,90,90,-75)
        elif i==1291:
            posture.freeleg(p,s,24,22,7)
        else:
            posture.freeleg(p,s,8,-29,42)
        if i==1296:
            a-=.055*q*Z
        g=v(0,s*width,h)
        d=Z
        palm=-X if under else X
        if neutral:
            palm=-side
        if i==1292:
            r=rad(79*q)
            palm=-cos(r)*side-sin(r)*X
            p['ring'+str(s)]=frame(g,cos(r)*X-sin(r)*side,-s*palm,Z)
            p['strap'+str(s)]=connect(g+.202*Z,g+.694*Z)
        if i==1293:
            d=X
        pole=-.553*X+side*(.366 if under else 1)-.691*Z
        reach(p,s,a,g,pole,grip_basis(d,palm))
    if i==1294:
        center=c+.243*X-.356*Z
        p['plate']=frame(center,X,-Z,Y)
        for s in SIDES:
            p['belt'+str(s)]=connect(c+.103*X+.132*s*Y,center+.032*s*Y)


def high(i,name,equipment,start,action,error,level='intermediate'):
    gear='machine' if i in MACHINE else OTHER if i in (1292,1293,1294) else BODY
    prime=BACK if i==1296 else LAT
    secondary=[BICEP,FOREARM] if i in (1293,1297) else [BICEP,BACK]
    if i in (1290,1291):
        secondary+=[ABS]
    if i==1296:
        secondary=[LAT,TRAP]
    az={1286:133,1287:126,1288:148,1289:116,1290:116,1291:119,1292:138,1293:141,
        1294:60,1295:169,1296:135,1297:128,1298:105}[i]
    add(i,(high_build,high_motion),name,'Pull-up',gear,equipment,prime,secondary,
        start,action,error,level=level,camera=(az,13 if i==1294 else 8),mode='alternate' if i==1295 else None,
        seconds=6 if i in (1297,1298) else 4.35)


high(1286,'Machine-Assisted Pull-Up','Assisted pull-up machine with a sliding knee pad',
     'Grip the high bar overhand outside shoulder width and kneel on the support.',
     'Pull your elbows down as the pad rises, then lower yourself with the pad.',
     'Pushing off the pad with the feet.','beginner')
high(1287,'Machine-Assisted Chin-Up','Counterweighted knee pad and straight bar',
     'With palms toward you, take a narrow grip and settle both knees on the pad.',
     'Draw the elbows toward the ribs and bring the chin above the bar. Lower with control.',
     'Craning the neck forward to reach the bar.','beginner')
high(1288,'Parallel-Grip Pull-Up','Shoulder-width parallel handles',
     'Hang from separate handles with your palms facing each other.',
     'Drive the elbows down until the handles reach shoulder level. Lower to long arms.',
     'Swinging the knees to start the pull.')
high(1289,'Foot-Assisted Pull-Up','Bar and raised platform for both feet',
     'Rest both feet on a platform in front and lower into a supported hang.',
     'Pull toward the bar, using gentle leg pressure as needed. Bend your knees on the way down.',
     'Shifting all the work to the legs.','beginner')
high(1290,'L-Sit Pull-Up','Overhead bar',
     'Hang overhand and raise both straight legs forward to hip height.',
     'Keep the legs horizontal while pulling the chin above the bar and lowering back down.',
     'Letting the heels drop as the elbows bend.','expert')
high(1291,'Hollow Body Pull-Up','Straight overhead bar',
     'Brace the abdomen and hold the legs straight and slightly forward.',
     'Pull yourself up while keeping the ribs tucked. Descend without losing the hollow shape.',
     'Arching the low back and trailing the feet behind.')
high(1292,'Rotating Ring Chin-Up','High rings on short straps',
     'Hang with the palms facing each other and the rings level.',
     'Pull up as you turn the palms toward you. Let the rings turn back as you descend.',
     'Forcing the rings to twist before the elbows move.')
high(1293,'Double Towel Pull-Up','Two secure towels over a high bar',
     'Take one vertical towel in each hand at the same height.',
     'Keep both grips firm as you pull the shoulders toward the hands. Lower evenly.',
     'Letting one hand slide lower than the other.','expert')
high(1294,'Weighted Chin-Up','Straight bar, dipping belt and plate',
     'Secure the hanging plate and take an underhand grip near shoulder width.',
     'Draw your elbows down until your chin clears the bar. Lower without swinging the plate.',
     'Kicking the legs to move the weight.','expert')
high(1295,'Archer Pull-Up','Wide overhead bar',
     'Take a wide overhand grip with the shoulders engaged.',
     'Pull toward one hand as the opposite arm stays long. Lower to center before switching sides.',
     'Twisting the hips away from the working hand.','expert')
high(1296,'Foot-Supported Scapular Pull-Up','Bar and stable platform for the feet',
     'Rest both feet on the platform with bent knees and take a wide overhand grip.',
     'Keep elbows straight as you draw the shoulder blades down to lift your body slightly. Release slowly.',
     'Bending the elbows to turn the small lift into a full pull-up.','beginner')
high(1297,'Midpoint Chin-Up Hold','Straight overhead bar',
     'Start in an underhand hang with your hands near shoulder width.',
     'Pull halfway up and hold the position with bent elbows. Lower with control.',
     'Drifting downward during the hold.')
high(1298,'Step-Assisted Eccentric Pull-Up','Overhead bar and fixed step',
     'Grip the bar overhand and use the step to bring your chin above it.',
     'Lift your feet clear and lower slowly under arm control. Return your feet to the step.',
     'Dropping straight onto the step after pushing off.')


# Horizontal bodyweight rows pivot about the heels or knees. Straps keep a
# constant length from anchor to grip, even when elbows rise out to the sides.
RAIL={1299:(-.858,.927),1300:(-1.17,.934),1301:(-1.148,.822)}
RING_TOP=1.876
SUSPENSION_TOP=v(0,0,2.123)


def row_build(i,m):
    if i in RAIL:
        upper.fixed_bar(m,*RAIL[i])
        # Remove the cross-foot where a low back passes between the uprights.
        m.parts=[part for part in m.parts if part.bone!='root' or
                 abs(part.verts[:,1].mean())>.45 or part.verts[:,2].min()>.3]
        if i==1300:
            press.box(m,.031,.271,.424,.547)
    elif i==1302:
        upper.rings(m,RING_TOP)
        for part in m.parts:
            if part.bone=='root':
                part.verts[:,0]-=1.154
    elif i in (1303,1304):
        m.tube('frame',SUSPENSION_TOP-.477*Y,SUSPENSION_TOP+.477*Y,.028)
        for s in (SIDES if i==1303 else (0,)):
            k=str(s) if s else ''
            span(m,'strap'+k,'rubber',.014)
            upper.dumb_handle(m,k)
    elif i==1305:
        upper.prone(m,True)
        upper.weights(m,i)
    elif i==1306:
        posture.bar(m,length=1.569,r=.206)
    elif i==1307:
        m.attach('base')
        m.beam('frame',-.156*X-.055*Z,.156*X-.055*Z,.14,.073)
        m.tube('rubber',-.054*X,.054*X,.079)
        m.attach('pivot')
        m.tube('chrome',O,1.667*X,.018)
        m.tube('steel',1.368*X,1.637*X,.028)
        m.tube('rubber',1.379*X,1.443*X,.137,steps=30)
        m.tube('frame',1.442*X,1.46*X,.041)
    elif i==1308:
        for s in SIDES:
            core.bell(m,'bell'+str(s))
    else:
        # One flat facet rests on the mat under each loaded hand.
        for s in SIDES:
            m.attach('weight'+str(s))
            m.tube('chrome',-.132*Y,.132*Y,.014)
            for k in SIDES:
                d=k*Y
                m.tube('steel',.057*d,.074*d,.023)
                m.tube('rubber',.071*d,.132*d,.085/cos(pi/6),steps=6,hint=X)
                m.tube('frame',.132*d,.135*d,.054)
                m.tube('steel',.135*d,.137*d,.016)


def inverted(i,p,q,active):
    if i==1299:
        angle=-103+27*q
        d=rotate_y(angle)[:,2]
        ankle=.09*Z
        knee=ankle+TIBIA*unit(-.21*X+Z)
        c=knee+FEMUR*d
    else:
        angle={1300:-91.4+17.4*q,1301:-84+18*q,1302:-79+21*q,
               1303:-54+2.7*q,1304:-54+16*q}[i]
        d=rotate_y(angle)[:,2]
        ankle=(.35 if i==1300 else .079)*Z
        knee=ankle+TIBIA*d
        c=knee+FEMUR*d
    trunk(p,c,angle,head=angle+5)
    for s in SIDES:
        side=s*Y
        press.leg(p,s,knee+HIPS*side,ankle+HIPS*side,0 if i==1299 else -90)
        a=shoulder(p,s)
        pole=-X-.61*Z+.34*side
        direction=Z
        palm=X
        if i in RAIL:
            g=v(RAIL[i][0],(.206 if i==1301 else .274)*s,RAIL[i][1])
            if i==1301:
                palm=-X
        elif i==1302:
            hub=v(-1.154,s*.363,RING_TOP)
            x=-1.189+.212*q
            g=v(x,s*.363,hub[2]-sqrt(.934**2-(x-hub[0])**2))
            # The ring plane follows the line to the overhead strap.
            direction=unit(hub-g)
            palm=unit(np.cross(Y,direction))
            p['ring'+str(s)]=frame(g,-Y,palm,direction)
            p['strap'+str(s)]=connect(g+.202*direction,hub)
            pole=-.24*X-.42*Z+1.43*side
        else:
            if i==1304 and s!=active:
                # Free hand stays over the sternum throughout.
                g=at(p['spine'],v(.145,.022*s,.393))
                reach(p,s,a,g,X-.92*Z+.38*side,grip_basis(-side,-p['spine'][:,0]))
                continue
            hub=SUSPENSION_TOP+.241*side
            x=-.562+(.077*q if i==1304 else 0)
            g=v(x,.241*s,hub[2]-sqrt(1.049**2-x*x))
            k='' if i==1304 else str(s)
            upper.single_cable(p,g,hub,k,Y)
            p['strap'+k]=p.pop('line'+k)
            direction=unit(hub-g)
            palm=unit(np.cross(Y,direction))
            if i==1303:
                w=g-grip_basis(direction,palm)[:,:3]@GRIP
                a=w+.5795*unit(a-w)
        reach(p,s,a,g,pole,grip_basis(direction,palm))


def weight_row(i,p,q,active,t):
    if i<=1304:
        inverted(i,p,q,active)
        return
    if i==1305:
        upper.face_down(p,True)
    elif i==1306:
        q=lower.phases(t,[(0,0),(.117,0),(.408,1),(.499,1),(.954,0),(1,0)])[0]
        posture.standing(p,.817,.156,87,head=-8,x=-.261)
    elif i==1307:
        trunk(p,v(-.231,0,.793),72,head=64,pelvic=38)
        for s in SIDES:
            posture.plant(p,s,v(-.174 if s==active else .103,.234*s,.09),pole=X+.318*s*Y)
        base=v(.321,1.82*active,.091)
        p['base']=frame(base)
        p['pivot']=compose(yaw(base,-90*active),rotate_y(-(8.6+15.5*q)))
    elif i==1308:
        posture.standing(p,.765,.384,74,head=-7,x=-.236)
    else:
        kneeling=i==1310
        angle=43 if kneeling else 67
        d=rotate_y(angle)[:,2]
        c=(.054*Z+FEMUR*d if kneeling else .218*Z+.82*d)
        trunk(p,c,angle,head=angle+3)
        for s in SIDES:
            hip=c+s*HIPS*Y
            if kneeling:
                knee=hip-FEMUR*d
                foot=knee+TIBIA*unit(-X+.107*Z)
                press.leg(p,s,knee,foot,168)
            else:
                foot=v(0,s*.298,.218)
                press.leg(p,s,ik(hip,foot,Z,FEMUR,TIBIA),foot,90)
    for s in SIDES:
        side=s*Y
        a=shoulder(p,s)
        f=q if i not in ALT or s==active else 0
        pole=-X+.237*side
        palm=-side
        direction=-Z
        if i==1305:
            a+=p['spine'][:,0]*(.025-.046*f)
            g=a+v(-.126*f,.114*s,-.633+.389*f)
        elif i==1306:
            g=v(.239-.146*f,.299*s,.206+.441*f)
            p['bar']=frame(g-.299*side)
            palm=-X
        elif i==1307:
            if s!=active:
                upper.resting(p,s,True)
                continue
            g=at(p['pivot'],1.559*X)
            direction=-p['pivot'][:,2]
            palm=-X
            pole=-X+.739*side
        elif i==1308:
            g=v(.286-.116*f,.151*s+.05*s*f,.256+.369*f)
        else:
            g=v(a[0]+.031-.158*f,.273*s,.085+.387*f)
        reach(p,s,a,g,pole,grip_basis(direction,palm))
        if i in (1305,1309,1310):
            upper.weight(p,s,g)
        elif i==1308:
            p['bell'+str(s)]=frame(g,-side,s*X,Z)


def rows(i,name,equipment,start,action,error,level='intermediate'):
    gear={1302:OTHER,1303:OTHER,1304:OTHER,1305:DB,1306:'barbell',
          1307:'barbell',1308:KB,1309:DB,1310:DB}.get(i,BODY)
    secondary=[LAT,TRAP] if i==1303 else [LAT,BICEP]
    if i in (1304,1308,1309,1310):
        secondary+=[ABS]
    az={1299:114,1300:128,1301:114,1302:127,1303:123,1304:119,1305:145,
        1306:115,1307:132,1308:95,1309:128,1310:135}[i]
    mode='side' if i in (1304,1307) else 'alternate' if i in (1305,1308,1309,1310) else None
    add(i,(row_build,weight_row),name,'Row',gear,equipment,BACK,secondary,
        start,action,error,mode=mode,level=level,camera=(az,23 if i>=1305 else 0 if i in RAIL else 6),
        seconds=3.9 if mode else 4.1)


rows(1299,'Bent-Knee Inverted Row','Secure low bar',
     'Lie under the bar with bent knees and both feet flat. Raise the hips into line with the chest.',
     'Pull the chest toward the bar and lower until the elbows straighten. Keep the hips raised.',
     'Letting the hips sink between pulls.','beginner')
rows(1300,'Feet-Elevated Inverted Row','Secure low bar and heel platform',
     'Set both heels on a stable box and take an overhand grip on the bar.',
     'Pull your chest toward the bar while holding a straight line from ankles to shoulders. Lower slowly.',
     'Leading the pull by lifting the hips.','expert')
rows(1301,'Underhand Inverted Row','Secure low bar',
     'Grip the bar palms toward you with legs straight and heels down.',
     'Draw the lower chest up between your hands. Straighten the elbows under control.',
     'Rolling the shoulders forward at the top.')
rows(1302,'High-Elbow Ring Row','Rings on long straps',
     'Lean back with a wide overhand grip on low rings and plant the heels.',
     'Take the elbows out to the sides as you bring the rings toward your upper chest. Reach back out.',
     'Pulling the rings low toward the hips.')
rows(1303,'Suspension Scapular Row','Suspension straps and handles',
     'Lean back from the handles with the elbows long and heels planted.',
     'Draw the shoulder blades together to bring your chest slightly forward. Let them glide apart.',
     'Curling the arms to increase the movement.','beginner')
rows(1304,'Single-Arm Suspension Row','Single suspension handle',
     'Take one handle, place the other hand at your chest and lean back from the heels.',
     'Drive the working elbow back and pull the ribs toward the handle. Return without turning.',
     'Rotating the free shoulder toward the anchor.','expert')
rows(1305,'Alternating Chest-Supported Dumbbell Row','Incline bench and two dumbbells',
     'Rest the chest against an incline pad with a dumbbell in each hand.',
     'Row one weight to your side as the other stays low. Lower fully before changing arms.',
     'Rolling the chest off the pad to lift the weight.')
rows(1306,'Pendlay Row','Barbell and full-size plates',
     'Hinge until your back is near horizontal and grip the grounded bar outside your knees.',
     'Pull the bar to the lower ribs and set it back on the floor. Let the plates settle before pulling again.',
     'Standing up as the bar leaves the floor.')
rows(1307,'Meadows Row','Landmine barbell with a small plate',
     'Stand across the loaded end of the bar with a staggered stance. Hinge and grip the sleeve overhand.',
     'Draw the outside elbow up and back along the arc of the bar. Lower without turning the trunk.',
     'Twisting the torso to lift the bar higher.')
rows(1308,'Gorilla Row','Two kettlebells on the floor',
     'Take a wide stance over the kettlebells. Hinge and hold both handles between the feet.',
     'Brace against one grounded bell while rowing the other to your side. Set it down and switch.',
     'Lifting the supporting bell off the floor.')
rows(1309,'Dumbbell Renegade Row','Two stable flat-sided dumbbells',
     'Take a high plank on the dumbbell handles with the feet spread for balance.',
     'Row one dumbbell to your side, set it back flat and repeat with the other arm.',
     'Rolling the pelvis open toward the rising weight.','expert')
rows(1310,'Kneeling Dumbbell Plank Row','Two stable flat-sided dumbbells',
     'Support a straight line from knees to shoulders with your hands on the dumbbells.',
     'Pull one weight toward your waist and lower it while keeping the shoulders level. Change sides.',
     'Rocking the hips back over the knees to lift the dumbbell.','beginner')


# Forearm close-ups retain the standard shoulder/elbow/wrist transforms and
# region IDs. Cropping at a rounded sleeve makes small joint motions legible.
HAND_SIDE = -1
SMALL_BANDS = {1316,1317,1318,1319,1324,1325}
HAMMER = {1320,1321,1322,1323}
TURN = {1320,1321,1324,1325}
HANGING = {1322,1323}


def forearm_detail(m,open_palm=False):
    m.parts=[part for part in m.parts if part.bone in ('forearm-1','hand-1')]
    m.attach('forearm-1',HAND_SIDE)
    m.oval('suit',.01*Z,(.041,.036,.031))
    m.tube('frame',.013*Z,-.002*Z,.039,.041,steps=32)
    if open_palm:
        # Keep the master palm shell, then replace static fingers with jointed ones.
        palm=next(part for part in m.parts if part.bone=='hand-1')
        m.parts=[part for part in m.parts if part.bone!='hand-1' or part is palm]


def detail_pose(p,hand,hanging=False):
    upper.seated(p)
    upper.resting(p,1,True)
    a=shoulder(p,-1)
    e=a+UPPER*unit(-Z+.121*X)
    w=e+FORE*(-Z if hanging else X)
    pull.place_arm(p,-1,a,e,w,hand,X)
    return w


def detail_table(m,w):
    # Leave the wrist and any held tool clear of the front edge.
    edge=w-.029*X-.066*Z
    m.beam('pad',edge-.303*X,edge,.152,.036)
    m.beam('frame',edge-.30*X-.026*Z,edge-.003*X-.026*Z,.142,.019)


def band_pin(i,w):
    if i in TURN:
        return w+v(.076,-.214 if i==1324 else .214,.091)
    return w+v(.064,0,-.242 if i!=1319 else .242)


def wrist_build(i,m):
    forearm_detail(m)
    p={}
    w=detail_pose(p,grip_basis(X,Y))
    m.attach('root')
    if i not in HANGING:
        detail_table(m,w)
    if i in SMALL_BANDS:
        base=band_pin(i,w)
        axis=Z if i in TURN else Y
        m.tube('steel',base-.032*axis,base+.032*axis,.012)
        for s in SIDES:
            m.tube('frame',base+.025*s*axis,base+.039*s*axis,.024)
        span(m,'band','band',.005)
        if i in TURN:
            m.attach('tool')
            m.tube('steel',-.063*Z,.106*Z,.013)
            m.tube('rubber',-.057*Z,.058*Z,.016)
            m.tube('frame',.092*Z,.112*Z,.018)
    elif i in HAMMER:
        m.attach('tool')
        m.tube('trim',-.069*Z,.195*Z,.012)
        m.tube('rubber',-.065*Z,.071*Z,.015)
        m.tube('steel',-.044*X+.184*Z,.044*X+.184*Z,.025)
        m.tube('frame',-.047*X+.184*Z,-.029*X+.184*Z,.026)
    elif i==1315:
        m.attach('tool')
        m.tube('trim',-.101*Z,.063*Z,.008)
        m.tube('steel',.061*Z,.086*Z,.008,.001)


def wrist_motion(i,p,q,active,t):
    # Right hand points along +X. Thumb points up in neutral rotation.
    pitch=roll=side=0
    if i in (1311,1312,1313,1317):
        roll=-90
    if i==1311:
        pitch=-56*q
    elif i==1312:
        pitch=55*q
    elif i==1313:
        side=-28+46*q
    elif i==1314:
        roll=-78+156*q
    elif i==1315:
        pitch=19-39*q
        side=-28+49*q
    elif i==1316:
        roll=90
        pitch=-18+55*q
    elif i==1317:
        pitch=-14+55*q
    elif i in (1318,1319):
        pitch=(-11+34*q) if i==1318 else (13-42*q)
    elif i in TURN:
        roll={1320:64*(1-q),1321:-64*(1-q),1324:-54*q,1325:54*q}[i]
    elif i in HANGING:
        pitch=(-16+35*q) if i==1322 else (13-42*q)
    d=unit(X+Y*np.tan(rad(side))+Z*np.tan(rad(pitch)))
    palm=cos(rad(roll))*Y+sin(rad(roll))*Z
    if i in HANGING:
        d=-rotate_y(-pitch)[:,2]
    hand=grip_basis(d,palm)
    w=detail_pose(p,hand,i in HANGING)
    if i in TURN|{1314}:
        # The palm rotates with the radius. Share the turn with the forearm.
        p['forearm-1']=compose(p['forearm-1'],yaw(O,-.62*roll))
    g=at(hand,GRIP)
    if i in TURN|HAMMER or i==1315:
        axis=hand[:,1] if i==1323 else -hand[:,1]
        p['tool']=frame(g,d,-np.cross(d,axis),axis)
    if i in SMALL_BANDS:
        end=at(p['tool'],.103*Z) if i in TURN else g
        p['band']=connect(band_pin(i,w),end,front=X)


def wrist(i,name,start,action,error,az=75,el=16):
    gear=BAND if i in SMALL_BANDS else OTHER if i in HAMMER or i==1315 else BODY
    equipment='Support surface and light hammer' if i in HAMMER else 'Forearm support'
    if i in HANGING:
        equipment='Light hammer or weighted lever'
    if i in SMALL_BANDS:
        equipment='Forearm support and light resistance band'+(' with handle' if i in TURN else '')
    if i==1315:
        equipment='Forearm support and pen'
    add(i,(wrist_build,wrist_motion),name,'Forearm rotation' if i in TURN|{1314} else 'Wrist',
        gear,equipment,FOREARM,[],start,action,error,focus=PT if i<1320 else STRENGTH,
        finish='Return under control and switch hands.',camera=(az,el),
        seconds=4.6 if i==1314 else 3.7,opened=i<=1314,category='stretching' if i<=1315 else 'strength')


wrist(1311,'Supported Active Wrist Flexion',
      'Rest the forearm palm down with the hand beyond the edge.',
      'Let the fingers relax as you bend the hand down at the wrist.',
      'Lifting the forearm from the support.')
wrist(1312,'Supported Active Wrist Extension',
      'Place the forearm palm down and leave the wrist just beyond the edge.',
      'Bring the back of your hand up while the fingers stay relaxed.',
      'Curling the fingers into a tight fist.')
wrist(1313,'Supported Side-to-Side Wrist Glides',
      'Rest the forearm with the palm facing down and fingers long.',
      'Move from the little-finger side toward the thumb side, keeping the palm level.',
      'Turning the whole forearm during the glide.',84,68)
wrist(1314,'Seated Forearm Rotation',
      'Support the elbow at your side with the forearm level and the palm down.',
      'Turn the palm up through a comfortable arc without moving the elbow.',
      'Rolling the shoulder to turn the palm.',41,27)
wrist(1315,'Dart Thrower Wrist Motion',
      'Support the forearm on its little-finger edge and hold a pen lightly.',
      'Tip the hand back toward the thumb, then sweep diagonally forward toward the little finger.',
      'Tracing a straight up-and-down path.',53,28)
wrist(1316,'Band-Resisted Wrist Flexion',
      'Support the forearm palm up and hold a band anchored below the hand.',
      'Bend the wrist to bring the palm upward against the band.',
      'Pulling the elbow back to stretch the band.')
wrist(1317,'Band-Resisted Wrist Extension',
      'Set the forearm palm down and grasp a light band secured below the hand.',
      'Lift the back of the hand against the band while keeping the forearm still.',
      'Lifting the elbow along with the hand.')
wrist(1318,'Band-Resisted Radial Deviation',
      'Keep the thumb up and hold a band secured directly below the hand.',
      'Lift the thumb side toward the forearm to stretch the band.',
      'Rolling the palm upward as you lift.')
wrist(1319,'Band-Resisted Ulnar Deviation',
      'Rest the forearm thumb up and hold a band secured above the hand.',
      'Lower the little-finger side while keeping the thumb pointed up.',
      'Turning the palm down to pull on the band.')
wrist(1320,'Hammer Lever Forearm Pronation',
      'Rest the forearm and hold a light hammer with the head tilted outward and palm angled up.',
      'Rotate the forearm toward palm down until the hammer stands upright.',
      'Bending the wrist to tip the hammer.',42,23)
wrist(1321,'Hammer Lever Forearm Supination',
      'Rest the forearm and hold a light hammer with the head tilted inward and the palm angled down.',
      'Rotate the palm upward until the hammer reaches vertical.',
      'Moving the elbow away from the body.',40,24)
wrist(1322,'Hammer Lever Radial Deviation',
      'Let the arm hang at your side with the hammer head in front of you.',
      'Tip the thumb side up to raise the hammer head in a small arc.',
      'Swinging the arm forward from the shoulder.',78,7)
wrist(1323,'Hammer Lever Ulnar Deviation',
      'Let the arm hang with the hammer head behind you and palm toward your thigh.',
      'Raise the hammer head by bending toward the little-finger side.',
      'Driving the elbow back to move the hammer.',105,7)
wrist(1324,'Band-Resisted Forearm Pronation',
      'Hold a short handle upright with the band pulling its top outward.',
      'Turn the top of the handle inward as the palm rotates toward the floor.',
      'Letting the wrist bend sideways.',38,23)
wrist(1325,'Band-Resisted Forearm Supination',
      'Hold the handle thumb up with the band pulling the top inward.',
      'Turn the palm up against the band, keeping the elbow supported.',
      'Lifting the elbow to tension the band.',35,23)


# Wrist stretches and graded loading with visible contact points.
def support_build(i,m):
    if i<=1329 or i==1335:
        # The two forearms are visible together. Both hands keep the master
        # dimensions so palm contact distances remain the same as in full view.
        m.parts=[part for part in m.parts if part.bone.startswith(('forearm','hand'))]
        for s in SIDES:
            m.attach('forearm'+str(s),s)
            m.oval('suit',.01*Z,(.041,.036,.031))
            m.tube('frame',.013*Z,-.002*Z,.039,.041,steps=32)
        if i==1335:
            m.attach('roll')
            m.tube('trim',-.167*Y,.167*Y,.024,steps=32)
            for k in range(14):
                span(m,'stripe'+str(k),'band',.0029)
    if i==1332:
        press.box(m,.585,.872,.393,.77)
    if i==1333:
        m.beam('pad',v(.671,0,.58),v(.671,0,1.731),.808,.043)
    if i==1334:
        forearm_detail(m)
        p={}
        w=detail_pose(p,grip_basis(X,Y))
        m.attach('root')
        detail_table(m,w)
        hub=w+v(.122,.143,-.179)
        m.tube('frame',hub-.034*Y,hub+.034*Y,.017)
        span(m,'band','band',.005)


def two_palms(i,p,q,active,t):
    upper.seated(p)
    if i in (1326,1327):
        up=1 if i==1326 else -1
        for s in SIDES:
            # Lower the joined palms or raise the backs of the hands.
            w=v(.296,.022*s,1.02+up*(.107-.196*q))
            hand=grip_basis(up*Z,-up*s*Y)
            hand[:,3]=w
            press.arm(p,s,hand,s*Y-.521*up*Z)
    elif i==1335:
        # Towel stripe rotates with each hand and interpolates through the roll.
        c=v(.429,0,.871)
        p['roll']=frame(c)
        r=34*sin(2*pi*t)
        for s in SIDES:
            hand=compose(rotate_y(r*s),grip_basis(X,-Z))
            reach(p,s,shoulder(p,s),c+.099*s*Y,-Z+.41*s*Y,hand)
        points=[c+.022*k*Y+.024*rotate_y(r*np.clip(k/4.5,-1,1))[:,2] for k in range(-7,8)]
        for k in range(len(points)-1):
            p['stripe'+str(k)]=connect(points[k],points[k+1],Z)
    else:
        s=active
        theta=rad(15+43*q)
        d=cos(theta)*X-sin(theta)*Z
        n=sin(theta)*X+cos(theta)*Z
        posture.chest(p,.532*Z,turn=s*26)
        a=shoulder(p,s)
        e=a+UPPER*unit(X-.35*s*Y-.23*Z)
        w=e+FORE*X
        target=grip_basis(d,n if i==1328 else -n)
        pull.place_arm(p,s,a,e,w,target,Z)
        helper=grip_basis(s*Y,-n)
        helper[:,3]=w+.105*d+.038*n-.091*s*Y
        press.arm(p,-s,helper,-Z-.468*s*Y)


def supported(i,p,q,active,t):
    if i<=1329 or i==1335:
        two_palms(i,p,q,active,t)
        return
    if i==1334:
        d=unit(X+(.31-.84*q)*Y+(-.303+.667*q)*Z)
        hand=grip_basis(d,Y)
        w=detail_pose(p,hand)
        p['band']=connect(w+v(.122,.143,-.179),at(hand,GRIP),X)
        return
    if i in (1330,1331):
        x=.035+.139*q if i==1330 else .087
        y=.116*sin(2*pi*t) if i==1331 else 0
        c=v(x,y,.054+sqrt(FEMUR**2-x*x-y*y))
        trunk(p,c,77-3.9*q if i==1330 else 81,head=71)
        for s in SIDES:
            knee=.054*Z+HIPS*s*Y
            press.leg(p,s,knee,knee+TIBIA*unit(-X+.112*Z),168)
    elif i==1332:
        posture.standing(p,.937-.021*q,.133,30-10*q,head=-9,x=.163*q)
    else:
        upper.stand(p,9+12*q)
    for s in SIDES:
        if i==1333:
            wrist=v(.629,s*.218,1.318)
            hand=grip_basis(Z,X)
        else:
            wrist=v(.642 if i==1330 else .591 if i==1331 else .553,
                    (.248 if i==1331 else .211)*s,.894 if i==1332 else .022)
            hand=grip_basis(s*Y if i==1331 else X,-Z)
        hand[:,3]=wrist
        press.arm(p,s,hand,-X-.126*Z+(.94 if i==1332 else .37)*s*Y)


def brace(i,name,start,action,error,az,el=15):
    gear=BAND if i==1334 else OTHER if i==1335 else BODY
    equipment={1330:'Floor mat',1331:'Floor mat',1332:'Sturdy counter',
               1333:'Wall',1334:'Forearm rest and low band anchor',1335:'Rolled towel'}
    add(i,(support_build,supported),name,'Wrist',gear,equipment.get(i,'No equipment'),
        FOREARM,[],start,action,error,focus=MOB if i<=1331 else PT if i<1335 else FUNCTION,
        camera=(az,el),mode='side' if i in (1328,1329) else None,seconds=4.6,
        category='stretching' if i<1334 else 'strength',opened=i<1334)


brace(1326,'Palms-Together Wrist Stretch',
      'Bring both palms together in front of your chest, fingers pointing up.',
      'Lower your joined hands while easing the elbows out. Return to the start.',
      'Letting the heels of the hands separate.',32,12)
brace(1327,'Back-of-Hand Wrist Stretch',
      'Rest the backs of the hands together in front of you with fingers pointing down.',
      'Gently raise both wrists, keeping the backs of the hands together. Lower to release.',
      'Pushing into an uncomfortable bend.',30,9)
brace(1328,'Assisted Palm-Up Wrist Flexor Stretch',
      'Reach one forearm forward, palm up, and rest the opposite hand across the fingers.',
      'Use light support to ease the fingers down until a gentle stretch is felt. Release and switch.',
      'Pulling hard on the fingertips.',66,18)
brace(1329,'Assisted Palm-Down Wrist Extensor Stretch',
      'Extend one hand palm down and place the other hand over the backs of the fingers.',
      'Guide the fingers down while keeping the forearm steady. Ease off and switch hands.',
      'Twisting the wrist as you press.',72,33)
brace(1330,'Quadruped Forward Wrist Rock',
      'Start on hands and knees with fingertips ahead and palms flat.',
      'Shift forward toward the wrists and return without lifting the heels of the hands.',
      'Bending deeply at the elbows instead of moving the trunk.',69,14)
brace(1331,'Quadruped Lateral Wrist Rock',
      'Kneel on all fours with fingers pointing out and palms flat.',
      'Move gently toward one wrist, pass through the center and shift toward the other side.',
      'Rolling the far hand onto its edge.',26,26)
brace(1332,'Countertop Wrist Weight Shift',
      'Plant both palms flat on a solid counter with fingers pointing ahead.',
      'Lean your shoulders forward over the hands and shift back to unload the wrists.',
      'Peeling the heels of the hands off the counter.',71,17)
brace(1333,'Wall-Supported Wrist Extension Lean',
      'Face a wall with palms flat just below the shoulders and fingers pointing up.',
      'Lean in gently while keeping your palms in contact. Press back to the start.',
      'Rolling onto the fingertips as you lean forward.',114,16)
brace(1334,'Band-Resisted Dart Thrower Motion',
      'Support your forearm thumb up and hold a band anchored below and toward the palm side.',
      'Draw your hand diagonally back toward the thumb. Return along the same path and switch hands.',
      'Twisting the forearm instead of moving the wrist.',56,33)
brace(1335,'Towel Wring',
      'Grasp each end of a rolled towel with both palms down.',
      'Twist your wrists in opposite directions and then reverse the twist.',
      'Moving both hands in the same direction.',46,36)

for i in (1331,1335):
    PROFILES[i]['work']=.25

# Articulated hand. Every finger has three rigid links and a tracked tip.
# Joint rotations are expressed in the master hand's local coordinates.
LINKS=((.043,.026,.021),(.048,.028,.022),(.045,.026,.021),
       (.036,.022,.019),(.041,.032,.025))
MCP=(.082,.084,.081,.074)
THUMB_BASE=v(.004,-.029,-.031)
BALL={1351,1352,1353,1354,1355}


def finger_key(j,k):
    return f'finger{j}.{k}'


def finger_build(i,m):
    forearm_detail(m,True)
    for j,lengths in enumerate(LINKS):
        radius=(.0101,.0101,.0097,.0091,.0136)[j]
        for k,length in enumerate(lengths):
            r=radius*(1-.073*k)
            m.attach(finger_key(j,k),HAND_SIDE)
            m.tube('skin',O,length*Z,r,r*.916,steps=16)
            m.oval('skin',O,(r,r,r),resolution=12)
            if k==2:
                m.oval('skin',length*Z,(r*.92,r*.92,r*.92),resolution=12)
    if i==1349:
        for j in range(10):
            span(m,'loop'+str(j),'band',.0026)
    elif i in (1350,1356):
        for j in range(4):
            span(m,'loop'+str(j),'band',.0028)
    if i in BALL:
        m.attach('putty')
        m.oval('band',O,(1,1,1),resolution=30)
    if i==1357:
        m.attach('spring')
        for j in range(24):
            a=2*pi*j/24
            b=2*pi*(j+1)/24
            m.tube('steel',.012*(cos(a)*X+sin(a)*Y),.012*(cos(b)*X+sin(b)*Y),.003,steps=10)
        for j in range(2):
            m.attach('lever'+str(j))
            m.tube('steel',O,.105*Z,.004)
            m.tube('rubber',.021*Z,.114*Z,.009)


def tendon(i,q,j,t):
    # Flexion angles at the knuckle, middle and tip joints, then spread.
    if i==1336:
        return (4*q,93*q,61*q,0)
    if i==1337:
        return (83*q,0,0,0)
    if i==1338:
        return (84*q,85*q,0,0)
    if i==1339:
        return (83*q,93*q,56*q,0)
    if i==1340:
        return lower.phases(t,[(0,0,0,0,0),(.18,5,96,57,0),(.4,83,93,56,0),
                               (.61,83,0,0,0),(.81,84,85,0,0),(1,0,0,0,0)])
    if i==1341:
        f=smooth((t-.089*j)/.191)-smooth((t-.55-.089*(3-j))/.177)
        return (82*f,91*f,51*f,0)
    if i in (1342,1349):
        return (1,3,3,(j-1.5)*(13 if i==1342 else 10)*q)
    if i==1343:
        f=sin(pi*np.clip(t*4-j,0,1))**2
        return (-26*f,0,0,0)
    if i==1344:
        f=sin(pi*np.clip(t*4-j,0,1))**2
        return (55*f,52*f,16*f,0)
    if i==1351:
        return (38+19*q,47+21*q,26+14*q,0)
    if i==1352:
        return (71,73,34,0)
    if i in (1353,1354):
        active=j==0 or (i==1353 and j==1)
        return (49+8*q,54+5*q,17,0) if active else (17,18,8,(j-1)*4)
    if i==1355:
        return (0,0,0,(-1 if j<=1 else 1)*(10-7*q))
    if i==1356:
        return (54*(1-q),34*(1-q),9*(1-q),0) if j==0 else (8,7,2,0)
    if i==1357:
        return (36+35*q,59+22*q,41+9*q,0)
    return (0,0,0,0)


def finger_path(i,j,q,t):
    angles=tendon(i,q,j,t)
    deviation=rad(angles[3])
    p=[v(-.001,(j-1.5)*.0205,-MCP[j])]
    flex=0
    for k,length in enumerate(LINKS[j]):
        flex+=rad(angles[k])
        d=sin(flex)*X+cos(flex)*(sin(deviation)*Y-cos(deviation)*Z)
        p.append(p[-1]+length*d)
    return p


def thumb_default(i,q):
    # Independently control movement within and out of the palm plane.
    spread=18
    lift=8
    mcp=0
    tip=0
    if i in (1345,1350):
        spread=9+50*q
    if i==1346:
        spread=11
        lift=11+51*q
    if i==1347:
        tip=61*q
        spread=33
    if i==1348:
        spread=33-68*q
        lift=13+23*q
        mcp=29*q
        tip=19*q
    if i in (1336,1337,1338,1339,1340,1341,1356):
        spread=25
        lift=17
    if i in (1351,1357):
        lift=54
        spread=19
        mcp=39+8*q
        tip=24+9*q
    pts=[THUMB_BASE]
    for k,length in enumerate(LINKS[4]):
        ang=rad(spread-(mcp if k else 0)-(tip if k==2 else 0))
        theta=rad(lift)
        d=sin(theta)*X-cos(theta)*(sin(ang)*Y+cos(ang)*Z)
        pts.append(pts[-1]+length*d)
    return pts


def thumb_to(target):
    # Solve the thumb chain to the pad contact without scaling the phalanges.
    b=THUMB_BASE
    u=unit(target-b)
    length=np.clip(np.linalg.norm(target-b),.031,.09745)
    tip=b+u*length
    bend=.5*X-.82*Y-.26*Z
    a=ik(b,tip,bend,.041,.0567)
    c=ik(a,tip,bend,.032,.025)
    return [b,a,c,tip]


def pose_digits(p,h,paths):
    for j,path in enumerate(paths):
        for k,(a,b) in enumerate(zip(path,path[1:])):
            hint=Y if abs(unit(b-a)@Y)<.9 else X
            p[finger_key(j,k)]=compose(h,along(a,b,hint))
        p[finger_key(j,3)]=compose(h,frame(path[-1]))


def finger_motion(i,p,q,active,t):
    normal=-Z if i==1343 else Z
    h=grip_basis(X,normal)
    detail_pose(p,h)
    paths=[finger_path(i,j,q,t) for j in range(4)]
    thumb=thumb_default(i,q)
    if i==1344:
        j=min(3,int(t*4))
        u=t*4-j
        target=paths[j][-1]
        f=sin(pi*u)**2
        thumb=thumb_to(thumb[-1]*(1-f)+(target+.018*unit(THUMB_BASE-target))*f)
    if i>=1349:
        thumb=resisted_grip(i,p,h,q,paths,thumb)
    paths.append(thumb)
    pose_digits(p,h,paths)


def digit(i,name,start,action,error,az=52,el=32,seconds=3.5):
    gear=BAND if i in (1349,1350,1356) else OTHER if i in BALL or i==1357 else BODY
    setup='Light elastic loop' if gear==BAND else 'Soft therapy putty' if i in BALL else 'No equipment'
    if i==1351:
        setup='Soft foam ball'
    if i==1357:
        setup='Light spring hand gripper'
    add(i,(finger_build,finger_motion),name,'Grip' if i>=1349 else 'Hand mobility',gear,
        setup,FOREARM,[],start,action,error,focus=PT if i<=1348 else STRENGTH,
        finish='Release gently and repeat on the other hand.',camera=(az,el),seconds=seconds,
        opened=True,category='stretching' if i<1349 else 'strength')


digit(1336,'Hook Fist Tendon Glide',
      'Hold the wrist straight and open the fingers.',
      'Keep the large knuckles long while curling the two smaller joints into a hook.',
      'Bending the large knuckles into a full fist.',43,22)
digit(1337,'Tabletop Finger Glide',
      'Start with the hand open and the wrist in line with the forearm.',
      'Bend the large knuckles to form a tabletop while keeping the smaller joints straight.',
      'Rolling the fingertips inward.',51,18)
digit(1338,'Straight Fist Tendon Glide',
      'Start with long fingers and the thumb resting to the side.',
      'Bend the large and middle knuckles so the fingertips move toward the base of the palm.',
      'Curling the tip joints into a tight fist.',50,17)
digit(1339,'Full Fist Tendon Glide',
      'Open the hand with the thumb comfortably clear of the fingers.',
      'Curl the fingers from all three joints toward the palm. Open them again without forcing.',
      'Folding the thumb under the fingers.',42,29)
digit(1340,'Five-Position Tendon Glide Sequence',
      'Start with the fingers open and wrist steady.',
      'Form a hook, then a full fist. Straighten the smaller joints to form a tabletop.',
      'Skipping the tabletop position when changing fists.',51,17,7.5)
PROFILES[1340]['instructions'].insert(2,'Bend the middle joints for a straight fist, then open the hand.')
digit(1341,'Sequential Finger Curl',
      'Open the hand and keep the thumb to the side.',
      'Curl one finger at a time from index to little finger, then unfold in reverse order.',
      'Closing all four fingers at once.',41,47,5.2)
digit(1342,'Active Finger Spread',
      'Hold the fingers close together with the palm open.',
      'Fan all four fingers outward from the large knuckles. Bring them back side by side.',
      'Extending the wrist to help the fingers spread.',72,68)
digit(1343,'Individual Finger Lifts',
      'Hold the palm down and line up the fingers.',
      'Lift each finger in turn at its large knuckle. Lower it before the next one rises.',
      'Lifting the whole hand for each finger.',31,18,6.4)
digit(1344,'Thumb-to-Fingertip Opposition',
      'Start with the palm open and the thumb slightly away from the hand.',
      'Touch the thumb to each fingertip in turn, opening between contacts.',
      'Moving all the fingers together to meet the thumb.',32,38,7.2)
PROFILES[1344]['work']=.375
digit(1345,'Thumb Radial Abduction',
      'Hold the hand open with the fingers together.',
      'Slide the thumb away from the index finger in the plane of the palm. Bring it back.',
      'Lifting the thumb out of the palm plane.',73,67)
digit(1346,'Thumb Palmar Abduction',
      'Open the hand palm up with the thumb near the index finger.',
      'Lift the thumb away from the palm as if making space for a cup, then lower it.',
      'Sliding the thumb sideways instead of lifting it.',72,21)
digit(1347,'Active Thumb Tip Bend',
      'Hold the base of the thumb steady with the palm open.',
      'Bend just the end joint of the thumb toward the fingers. Straighten it again.',
      'Sweeping the entire thumb across the hand.',67,63)
digit(1348,'Thumb Sweep Across Palm',
      'Begin with the thumb out to the side and fingers extended.',
      'Draw the thumb across the palm toward the base of the little finger. Open it out again.',
      'Clenching the fingers to help the thumb move.',56,64)


def resisted_grip(i,p,h,q,paths,thumb):
    def loop(points):
        for j,a in enumerate(points):
            b=points[(j+1)%len(points)]
            delta=unit(b-a)
            p['loop'+str(j)]=connect(at(h,a),at(h,b),Y if abs(delta@Y)<.8 else X)

    def putty(center,radii):
        p['putty']=compose(h,frame(center,X*radii[0],Y*radii[1],Z*radii[2]))

    if i==1349:
        # Both strands follow the small joints as the fingers fan apart.
        joints=[j[1] for j in paths]
        loop([a+.010*X for a in joints]+[joints[-1]+.011*Y]+
             [a-.010*X for a in reversed(joints)]+[joints[0]-.011*Y])
    elif i==1350:
        a=paths[0][0]*.64+paths[0][1]*.36
        b=thumb[2]
        loop([a+.009*X,a-.01*X,b-.012*X,b+.012*X])
    elif i==1351:
        putty(v(.049-.009*q,0,-.073+.007*q),(.032-.011*q,.038+.006*q,.034-.012*q))
        thumb=thumb_to(v(.062-.009*q,-.035,-.063+.014*q))
    elif i==1352:
        edge=paths[0][1]
        r=.013-.009*q
        putty(edge-(.009+r)*Y,(.015+.002*q,r,.015+.003*q))
        thumb=thumb_to(edge-(.020+2*r)*Y)
    elif i in (1353,1354):
        tip=(paths[0][-1]+paths[1][-1])*.5 if i==1353 else paths[0][-1]
        r=.013-.0075*q
        # A small putty pad remains between the opposing fingertip surfaces.
        axis=unit(THUMB_BASE-tip)
        thumb=thumb_to(tip+(.018+2*r)*axis)
        center=tip+(.008+r)*axis
        surface=along(center,center+axis,Y)
        surface[:,:3]*=np.array([.014+.002*q,.021 if i==1353 else .013,r])
        p['putty']=compose(h,surface)
    elif i==1355:
        a,b=paths[1][1],paths[2][1]
        center=(a+b)*.5
        putty(center,(.012+.003*q,(b[1]-a[1])*.5-.009,.013+.004*q))
    elif i==1356:
        thumb=thumb_to(v(.063,-.054,-.088))
        a=paths[0][2]
        b=thumb[2]
        edge=unit(np.cross(a-b,Y))
        loop([a+.009*edge,a-.009*edge,b-.012*edge,b+.012*edge])
    elif i==1357:
        c=v(.028,.065,-.054)
        axis=unit(.94*X+.4*Z)
        p['spring']=compose(h,along(c,c+axis,Y))
        p['lever0']=compose(h,along(c,c-Y,Z))
        opening=rad(27-15.5*q)
        direction=-cos(opening)*Y+sin(opening)*unit(.4*X-.94*Z)
        p['lever1']=compose(h,along(c,c+direction,Z))
        # Solve the tangent of each phalanx to the moving grip. The lever
        # closes farther at the index finger than next to the hinge.
        for j,path in enumerate(paths):
            center=c+direction*((path[0][1]-c[1])/direction[1])
            theta=0
            for k,length in enumerate(LINKS[j]):
                d=center-path[k]
                tangent=np.arctan2(d[0],-d[2])-np.arcsin(min(.999,.018/np.linalg.norm(d)))
                if tangent<theta-rad(17):
                    tangent+=2*pi
                theta=np.clip(tangent,theta,theta+rad((82,98,66)[k]))
                path[k+1]=path[k]+length*(sin(theta)*X-cos(theta)*Z)
        thumb=thumb_to(v(.064-.015*q,-.011,-.041))
    return thumb


digit(1349,'Elastic Finger Spread',
      'Place a light loop around all four fingers near their middle joints.',
      'Keep the wrist level and spread the fingers apart against the loop. Close slowly.',
      'Letting the loop slide toward the fingertips.',61,57)
digit(1350,'Elastic Thumb Opening',
      'Loop a light band around the thumb and index finger with the hand open.',
      'Move the thumb out to the side while the index finger remains still.',
      'Bending the thumb tip to stretch the band.',58,58)
digit(1351,'Foam Ball Grip Squeeze',
      'Cup a soft ball in the palm with your thumb around its side.',
      'Curl all four fingers to compress the ball. Slowly let it regain its shape.',
      'Folding the wrist as the grip closes.',32,38)
digit(1352,'Therapy Putty Key Pinch',
      'Rest a small ball of putty against the side of your bent index finger.',
      'Press the pad of your thumb into the putty as if holding a key.',
      'Pressing the thumbnail into the putty.',23,68)
digit(1353,'Three-Point Putty Pinch',
      'Hold a small piece of putty between your thumb and the first two fingertips.',
      'Bring the three pads together to flatten the putty and then ease the pressure.',
      'Letting the middle finger come off the putty.',46,38)
digit(1354,'Thumb and Index Putty Pinch',
      'Set a small piece of putty between the tips of your thumb and index finger.',
      'Keep the joints rounded as you press the two tips together.',
      'Straightening the index finger to push with the whole finger.',72,34)
digit(1355,'Putty Finger Adduction',
      'Set a small piece of putty between the middle and ring fingers.',
      'Keep the fingers long and press their sides together to flatten the putty.',
      'Curling the fingers around the putty.',61,69)
digit(1356,'Elastic Index Finger Extension',
      'Place a light loop around your thumb and bent index finger near the tips.',
      'Straighten the index finger against the loop while the thumb holds steady.',
      'Pulling the thumb away to tension the loop.',35,35)
digit(1357,'Spring Hand Gripper Squeeze',
      'Set one handle across the palm and wrap your fingers around the other.',
      'Squeeze the handles toward each other while the wrist stays straight. Control the return.',
      'Letting the spring snap the fingers open.',49,52)


# Timed grip holds. Towel hands stay fixed overhead. Rack loads settle on
# supports placed from their actual bottom-frame plate centers.
def hold_build(i,m):
    if i==1358:
        high_build(1293,m)
        return
    if i==1359:
        shoulder_build(1260,m)
    else:
        press.grip_bar(m)
        for s in SIDES:
            m.tube('rubber',s*.203*Y,s*.341*Y,.023)
    p={}
    hold_motion(i,p,0,-1,0)
    c=p['hex' if i==1359 else 'bar'][:,3]
    for s in SIDES:
        side=s*Y
        top=c+(.498*side-.157*Z if i==1359 else .632*side-.192*Z)
        m.attach('root')
        m.beam('pad',top-.169*X-.026*Z,top+.169*X-.026*Z,.193,.052)
        bottom=top*v(1,1,0)+.038*Z
        m.beam('frame',bottom-.195*X,bottom+.195*X,.201,.076)
        for u in SIDES:
            m.beam('steel',bottom+.11*u*X,top+.11*u*X-.048*Z,.103,.076)


def hold_motion(i,p,q,active,t):
    if i==1358:
        c=v(-.07+.012*q,0,OVERHEAD-.569+.009*q)-.493*Z
        trunk(p,c,0)
        for s in SIDES:
            posture.freeleg(p,s,6,-32+4*q,43)
            g=v(0,.258*s,OVERHEAD)
            reach(p,s,shoulder(p,s),g,-X+.69*s*Y,grip_basis(X,-s*Y))
        return
    f=lower.phases(t,[(0,0),(.216,1),(.711,1),(1,0)])[0]
    upper.stand(p,32*(1-f),.316*(1-f))
    for s in SIDES:
        a=shoulder(p,s)
        if i==1359:
            c=a-.191*s*Y-.621*Z
            g=c+.354*s*Y
            palm=-s*Y
            p['hex']=frame(c)
        else:
            forward=.021+.115*f
            drop=.078+sqrt(.578**2-(forward+.024)**2-.087**2)
            c=a-.191*s*Y-drop*Z+forward*X
            g=c+.278*s*Y
            palm=-X
            p['bar']=frame(c)
        reach(p,s,a,g,-X,grip_basis(-Z,palm))


add(1358,(hold_build,hold_motion),'Double Towel Hang','Grip',OTHER,
    'Two towels securely looped over a pull-up bar',FOREARM,[LAT,SHOULDER],
    'Grip a towel in each hand at the same height and lift both feet clear.',
    'Keep your elbows long and hold the towels securely as the legs settle.',
    'Kicking the feet to stay on the towels.',level='intermediate',camera=(41,8),seconds=4.5)
add(1359,(hold_build,hold_motion),'Trap Bar Grip Hold','Grip','barbell',
    'Trap bar on raised blocks',FOREARM,[TRAP,ABS],
    'Stand inside the raised trap bar and wrap your hands around the side handles.',
    'Stand up with straight arms and pause while holding both handles level. Return the plates to the blocks.',
    'Shrugging the shoulders during the hold.',level='intermediate',camera=(45,12),seconds=5.5)
add(1360,(hold_build,hold_motion),'Thick-Grip Barbell Hold','Grip','barbell',
    'Barbell with thick grip sleeves on two blocks',FOREARM,[TRAP,ABS],
    'Take a double overhand grip on the thick sleeves with the plates supported.',
    'Stand tall and keep both hands closed around the sleeves. Lower the bar back to the supports.',
    'Bending the wrists back as the bar settles.',level='intermediate',camera=(51,13),seconds=5.5)


if __name__ == '__main__':
    path = Path(__file__).with_suffix('.json')
    rows = ['  "'+str(i)+'": '+json.dumps(PROFILES[i],separators=(',',':')) for i in sorted(PROFILES)]
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text('{\n'+',\n'.join(rows)+'\n}\n')
    tmp.replace(path)

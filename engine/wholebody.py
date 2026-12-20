"""Spinal control, mat work, whole-body conditioning and seated options."""
from posture import *

def model(i):
    m=Model()
    closed=i==1372 or 1421<=i<=1435 or i in (1469,1470,1477,1491) or 1493<=i<=1500
    body.build(m,not closed)
    m.attach('root')
    if i in (1363,1371):ball(m,.113)
    if i==1372:bar(m,length=.363,r=.083)
    if 1381<=i<=1460:mat_props(i,m)
    if i>=1461:cardio_props(i,m)
    return m


def pose(i,t):
    p={'root':frame(O)}
    s=-1 if t<.5 else 1
    q=wave(t)
    if i<=1380:supine(p,i,t,q,s)
    elif i<=1400:braced(p,i,t,q,s)
    elif i<=1420:lateral(p,i,t,q,s)
    elif i<=1435:resisted(p,i,t,q,s)
    elif i<=1460:flow(p,i,t,q,s)
    else:cardio(p,i,t,q,s)
    return p


def supine(p,i,t,q,side):
    w=wave(t*2)
    swing=sin(2*pi*t)
    bend={1363:27*q,1373:14*w,1376:21,1377:23,1378:21,1379:25+11*swing}.get(i,0)
    chest(p,Z*(.128 if i==1379 else .123),-90+bend,head=6+min(bend*.42,11),pelvis=-86)
    if i==1361:
        phi=2*pi*w
        p['pelvis']=compose(rotate_y(-87+9*cos(phi),.123*Z),rx(9*sin(phi)))
        chest_move=3*sin(phi)
        p['spine']=compose(p['spine'],yaw(O,chest_move))
    if i==1362:
        # A small pelvis roll, with both feet loaded throughout.
        chest(p,Z*(.122+.021*q),-90-2*q,head=5,pelvis=-81-18*q)
    if i==1363:p['ball']=frame(joint(p,1)-.191*Y+.592*rotate_y(55*q)[:,2])
    if i==1371:p['ball']=frame(v(-.166,0,.485))
    if i==1372:
        axis=rotate_y(-80*q)[:,2]
        p['bar']=frame(v(-.493,0,.123)+.634*axis)
    for s in BOTH:
        y=Y*s
        u=w if s==side else 0
        if i in (1361,1362,1363,1364,1373,1374):
            if i==1373 and s!=side:freeleg(p,s,95,80,-62)
            elif i==1364:freeleg(p,s,146+34*u,35+55*u,-10-44*u)
            else:
                angle=35*swing if i==1374 else 0
                plant(p,s,v(.428,.105*s,.09),pole=rx(-angle)[:,2])
        if i in (1365,1366):
            k=u if i==1365 else q
            freeleg(p,s,180-48*k,90-48*k,-42+29*k)
        if i==1367:plant(p,s,v(.419+.42*u,.118*s,.09+.052*sin(u*pi)),pitch=-47*u,pole=Z)
        if i in (1368,1372,1378):freeleg(p,s,180,90,-40)
        if i in (1369,1370,1371):freeleg(p,s,180-61*u,90+24*u,-34+23*u)
        if i==1375:freeleg(p,s,180,90,-42,35*swing,7*swing)
        if i==1376:
            k=.5+.5*s*swing
            freeleg(p,s,202-79*k,97+23*k,12*k-42)
        if i==1377:freeleg(p,s,208-87*q,88+31*q,-39+34*q)
        if i==1379:freeleg(p,s,112-11*swing,109-11*swing,-7)
        if i==1380:freeleg(p,s,171-58*u,168-58*u,-26)
        if i==1363:
            g=p['ball'][:,3]+.133*y
            d=unit(g-joint(p,s))
            wrist(p,s,g-.081*d,-Z+y,d,-y)
        elif i in (1368,1369,1370):
            arc=(0 if i==1369 else 89*u)
            extend(p,s,rotate_y(-arc)[:,2],X+Z,-y)
        elif i==1371:
            k=w if s!=side else 0
            hand=v(-.274,.055*s,.47)
            if k:
                high=joint(p,s)+.579*rotate_y(-77)[:,2]
                hand=hand+(high-hand)*k+.281*sin(pi*k)*Z
            wrist(p,s,hand,y-Z,(1-k)*Z-k*X,(1-k)*X+k*Z)
        elif i==1372:grip(p,s,p['bar'][:,3]+.048*y,axis,rotate_y(-80*q)[:,0],y)
        elif i==1373:wrist(p,s,v(-.128,.114*s,.04),y,-y,-Z)
        elif i in (1374,1375):extend(p,s,y-.11*Z,X,-Z)
        elif i==1376:
            a=p['shin'+str(s)][:,3]
            k=.5+.5*s*swing
            wrist(p,s,(1-k)*(a+.061*y+.033*Z)+k*v(.03,.21*s,.224),y,X,-y)
        elif i==1377:
            d=rotate_y(79-148*q)[:,2]+.26*y*sin(pi*q)
            extend(p,s,d,Z,-y)
        elif i==1378:extend(p,s,X-(.29+.075*sin(10*pi*t))*Z,y,-Z)
        elif i==1379:extend(p,s,-X+(.27+.19*swing)*Z,y,-y)
        else:wrist(p,s,v(.031,.246*s,.032),y,X,-Z)

def mat_props(i,m):
    if i==1396:
        for s in BOTH:
            m.attach('glide'+str(s))
            m.beam('steel',-.12*X,.12*X,.129,.016)
    if 1421<=i<=1435:resist_props(i,m)
    if 1436<=i<=1460:flow_props(i,m)


def braced(p,i,t,q,active):
    import press
    w=wave(2*t)
    if i<=1390:
        hover=.071*(q if i==1388 else 1) if i>=1388 else 0
        angle=90-7*hover/.071
        if i==1387:
            c=.057*Z+FEMUR*rotate_y(58*q)[:,2]
            chest(p,c,90-17*q,head=-11,pelvis=82-13*q)
            for s in BOTH:
                step(p,s,58*q,90,161)
                wrist(p,s,v(.819,.218*s,.026),-X+.711*s*Y,X,-Z)
            return
        turn=(active*(57*w-14) if i==1386 else 0)
        center=(.48+hover)*Z
        chest(p,center,angle,turn,head=-12,pelvis=81)
        for s in BOTH:
            y=Y*s
            u=w if s==active else 0
            if s==active and i in (1383,1384,1385):
                if i==1383:freeleg(p,s,-72.1-18.9*w,-74.1-18.9*w,73)
                elif i==1384:freeleg(p,s,25-116*w,-110+19*w,146-68*w)
                else:freeleg(p,s,-90,-90,79,s*32*w)
            elif i==1382 and u:
                plant(p,s,v(-.43-.304*u,s*.087,.066+.012*u),160,pole=-Z)
            elif i>=1388:
                k=u if i==1389 else 0
                plant(p,s,v(-.399-.381*k,.087*s,.218+.083*sin(k*pi)),90,pole=-Z+X)
            else:freeleg(p,s,0,-90,156)
            a=joint(p,s)
            palm=v(.497,.21*s,.027)
            if i in (1381,1390) and u:
                wrist(p,s,palm*(1-u)+(a+.579*X)*u,-X+y,X,-Z)
            elif i in (1384,1385) and s==-active:
                if i==1384:
                    hand=a+v(-.392+.971*w,0,-.267*(1-w))
                    wrist(p,s,hand,-Z-.53*X+.72*y,X,-Z)
                else:extend(p,s,X+.611*y*w,-Z,-Z)
            elif i==1386 and s==active:ears(p,s)
            else:wrist(p,s,palm,-X+.48*y,X,-Z)
        return
    if i==1391:
        # Forearms stay planted as the legs pivot at the knees.
        k=v(.451,0,.07)
        elbow=v(1.304,0,.054)
        c=k+FEMUR*rotate_y(80-12*q)[:,2]
        sh=ik(c,elbow,X+Z,.493,UPPER)
        lean=np.degrees(np.arctan2(sh[0]-c[0],sh[2]-c[2]))
        chest(p,c,lean,head=-13,pelvis=lean)
        for s in BOTH:
            step(p,s,80-12*q,90,161)
            a=elbow+s*.191*Y
            press.arm(p,s,frame(a+FORE*X,-Z,-Y,-X),None,a)
        return
    high=i>=1397
    press.prone(15 if high else 14,p,0.)
    c=p['pelvis'][:,3]
    if i in (1392,1395,1396):
        # Keep forearms flat by solving the chain from the shoulders to the elbows.
        if i==1392:
            theta=rad(12-24*q)
            base=v(.206*sin(theta),0,.218*cos(theta))
        else:base=.218*Z
        if i==1395:c=c-.09*q*Z-.083*q*X
        if i==1392:c=c+base-.218*Z
        angle=5+31*q if i==1396 else 0
        anchor=v(1.31+UPPER*sin(rad(angle)),0,.053 if i==1396 else .046)
        tip=ik(c,anchor,X+Z,.493,UPPER)
        lean=np.degrees(np.arctan2(tip[0]-c[0],tip[2]-c[2]))
        chest(p,c,lean,head=-14,pelvis=lean)
        for s in BOTH:
            plant(p,s,base+s*.087*Y,90+12-24*q if i==1392 else 90,-Z)
            elbow=anchor+.191*s*Y
            press.arm(p,s,frame(elbow+FORE*X,-Z,-Y,-X),None,elbow)
            if i==1396:p['glide'+str(s)]=frame(elbow+.135*X-.045*Z)
        return
    for s in BOTH:
        y=s*Y
        k=w if s==active else 0
        a=p['foot'+str(s)][:,3]
        if i==1393:freeleg(p,s,-83.5-18*k,-83.5-18*k,90-19*k)
        elif i==1394:
            legdir=unit(a-joint(p,s,'leg')+.36*k*y+.054*sin(k*pi)*Z)
            ankle=joint(p,s,'leg')+.852*legdir
            plant(p,s,ankle,90,-Z)
        elif i==1397:
            d=unit(a+.131*y-joint(p,s,'leg'))
            d=rotate_y(23*k)[:,:3]@d
            plant(p,s,joint(p,s,'leg')+.852*d,90-21*k,-Z)
            if s!=active:
                b=p['hand'+str(s)]
                d=b[:,3]-joint(p,s)
                hand=joint(p,s)+rotate_y(-104*w)[:,:3]@d
                wrist(p,s,hand,-X+.9*y,X,-Z)
        elif i in (1398,1399):
            x=.841 if i==1398 else .767
            spread=.34 if i==1398 else -.189
            plant(p,s,a+k*v(x,spread*s,.029)+.107*sin(pi*k)*Z,90+26*k,pole=X+y*(.47 if i==1398 else -.42)-Z)
        elif i==1400:
            jump=.104*abs(sin(2*pi*t))
            ankle=a+(.067*q+.031*sin(2*pi*t)**2)*X+.288*q*y+jump*Z
            plant(p,s,ankle,90,-Z)

def lateral(p,i,t,q,active):
    import core
    w=wave(2*t)
    if i<=1408:
        # The lower forearm stays fixed. The pelvis travels on a knee
        # support for the two short-lever variations.
        s=active
        long=s*X
        short=i in (1401,1406)
        u=t if short else (.25 if t<.5 else .75)
        core.side_bridge(u,p)
        top=-s
        if short:
            hip=joint(p,s,'leg')
            knee=v(0,0,.064)
            knee[0]=hip[0]-s*sqrt(FEMUR**2-(hip[2]-.064)**2)
            a=knee+.43*Y
            leg(p,s,knee,a,frame(a,-long,-s*Z,-Y),-Y+.16*Z)
            upper=joint(p,top,'leg')
            foot=a+.105*Z
            k=ik(upper,foot,-long+(.06+(1.17*w if i==1406 else 0))*Z,FEMUR,TIBIA)
            leg(p,top,k,foot,frame(foot,-long,-s*Z,-Y),-Y+.16*Z)
            return
        if i in (1402,1405,1407,1408):
            h=joint(p,top,'leg')
            thigh=unit(-long+.21*-Z)
            if i==1402:thigh=unit(thigh+1.17*w*Z)
            if i in (1405,1407,1408):
                a=rad(w*(59 if i==1407 else 98))
                thigh=unit(-long*cos(a)-Y*sin(a)-.212*Z)
            calf=thigh if i not in (1405,1408) else unit(-long-.205*Z)
            k=h+FEMUR*thigh
            foot=k+TIBIA*calf
            leg(p,top,k,foot,along(foot,foot-calf,-Y+.12*Z),-Y+.14*Z)
        if i==1403:
            # Turn the chest around the loaded forearm. Project the support
            # shoulder into the plank plane to solve its height at each roll.
            roll=rad(57*w)
            c=p['spine'][:,3]
            elbow=p['forearm'+str(s)][:,3]
            rim=.191*cos(roll)
            delta=ik(c,elbow,Z,sqrt(.493**2+rim**2),sqrt(UPPER**2-(.191*sin(roll))**2))-c
            tilt=np.arctan2(delta[2],delta@long)+np.arctan2(rim,.493)
            up=-s*Z
            basis=frame(c,-Y,up*cos(tilt)+s*long*sin(tilt),long*cos(tilt)+Z*sin(tilt))
            p['spine']=compose(basis,yaw(O,s*57*w))
            p['neck']=compose(p['spine'],rotate_y(-4,Z*.516))
            p['head']=compose(p['neck'],rotate_y(0,Z*.115+.012*X))
            shoulder=joint(p,s)
            p['arm'+str(s)]=core.limb(shoulder,elbow,-Y)
            a=rad(218*w)
            direction=unit(Z*cos(a)-sin(a)*Y-.424*w*long)
            target=joint(p,top)+(.577-.196*w)*direction
            wrist(p,top,target,-long+2.4*w*(Y*cos(a)+Z*sin(a)),direction,long)
        if i==1404:extend(p,top,-long*cos(pi*w)+Z*sin(pi*w),Y,-Y)
        if i in (1402,1405):extend(p,top,Z,long,-Y)
        if i==1408:
            wrist(p,top,at(p['head'],v(.015,.129*top,.123)),Z-Y,-long,-Z)
        return
    sn=sin(2*pi*t)
    c=Z*.108
    bend={1409:-36*q,1411:33*w,1412:-29*w,1413:-12-25*q,1414:-37,1415:-37,1419:13}.get(i,0)
    turn={1410:49*sn,1411:58*sn,1412:39*sn,1417:48*sn}.get(i,0)
    chest(p,c,bend,turn,side=33*sn if i==1416 else 0,head=8*q if i==1409 else 0,pelvis=-9)
    b=p['spine']
    for s in BOTH:
        y=s*Y
        if i in (1409,1412):plant(p,s,v(.49,s*.123,.09),pole=Z)
        elif i==1413:freeleg(p,s,145+18*q,36+54*q,-19)
        elif i in (1414,1415):
            u=q if i==1414 else (w if s==active else 0)
            freeleg(p,s,158-18*u,90+47*u,-18)
        elif i==1417:freeleg(p,s,109,85,-58,52*s,-78*s)
        elif i in (1418,1419):
            k=q if i==1419 else w if s==active else 0
            freeleg(p,s,94+13*k,83+15*k,-69)
        elif i==1420:
            plant(p,s,v(.428,s*.282,.088),pole=rx(-62*sn)[:,2])
        else:freeleg(p,s,94,83,-61,s*(34 if i in (1411,1416) else 0))
        if i in (1409,1413,1414,1415):extend(p,s,X-.14*Z,y,-Z)
        elif i==1410:extend(p,s,b[:,1]*s,-X,-Z)
        elif i==1411:
            direction=s*b[:,1]*(1-w)+w*(.66*X-.49*Z-y*.33)*(-1 if s*sn>0 else 1)
            extend(p,s,direction,Z+.2*X,-Z)
        elif i==1412:wrist(p,s,at(b,v(.525,s*.039,.423)),y-Z,b[:,0],-y)
        elif i==1416:
            u=w if s*sn<0 else 0
            start=v(.123,.36*s,.033)
            end=joint(p,s)+.557*unit(Z-.71*y+.15*X)
            hand=(1-u)*start+u*end+.514*y*sin(pi*u)
            wrist(p,s,hand,-X+.65*y,X*(1-u)+u*(Z-.71*y),-Z*(1-u)-u*y)
        elif i==1417:
            # The trailing palm rotates flat to support the turn.
            across=sn*s<0
            start=v(.208,.232*s,.232)
            end=v(.238,-s*.306,.242) if across else v(-.263,s*.255,.037)
            target=(1-w)*start+w*end+.106*sin(pi*w)*Z
            angle=rad(38-70*w if across else 38+101*w)
            wrist(p,s,target,y-.32*X,cos(angle)*X+sin(angle)*y,-Z)
        else:wrist(p,s,v(-.26 if i==1420 else .156,.258*s,.036),-X,-X if i==1420 else X,-Z)


def anchor(i,s):
    height={1421:.87,1422:.865,1423:.937,1428:1.746,1429:.11,1430:.981,1432:1.793,1434:.07,1435:.07}.get(i,1.278)
    return v(.91 if i==1432 else 0,0 if i==1432 else 1.057*s,height)


def resist_props(i,m):
    if i in (1423,1430,1435):support(m,-.066,.431,.409,.612)
    m.attach('anchor')
    a=anchor(i,1)
    base=-Z*(a[2]-.034)
    m.beam('frame',base-.238*X,base+.238*X,.084,.067)
    m.beam('frame',base,.108*Z,.052,.063)
    m.tube('chrome',-.047*Z,.047*Z,.05)
    for s in BOTH:cable(m,'band'+str(s),'band',.008)


def resisted(p,i,t,q,active):
    s=active if i!=1432 else -1
    w=wave(2*t) if i!=1432 else q
    base=anchor(i,s)
    p['anchor']=frame(base)
    tilt=-22*s*w if i in (1434,1435) else 0
    turn=-s*w*46 if i==1430 else s*(34-66*w) if i in (1428,1429) else 0
    if i in (1421,1422,1428,1429,1432):
        chest(p,.476*Z,3+46*w if i==1432 else 0,turn,head=14*w if i==1432 else 0)
        for k in BOTH:
            if k==-s and i in (1422,1429):plant(p,k,v(.424,.16*k,.09),pole=X)
            else:freeleg(p,k,0,-90,154)
    elif i in (1423,1430,1435):
        chest(p,.54*Z,0,turn,tilt)
        for k in BOTH:plant(p,k,v(.42,.147*k,.09))
    else:
        chest(p,v(-.175*w if i==1427 else .241*w if i==1433 else -.1*w*s*s if i==1431 else 0,
                  -.132*s*w if i==1431 else 0,.887-.376*w if i==1427 else .917-.329*w if i==1433 else .87-.052*w if i==1431 else .895 if i==1424 else .917),
              24*w if i==1427 else 6*w if i==1433 else 0,turn,tilt)
        for k in BOTH:
            y=k*Y
            if i==1426 and k==(-1 if (t*2)%1<.5 else 1):
                u=wave(4*t)
                freeleg(p,k,14+72*u,-13+12*u,5*u)
            elif i==1426:plant(p,k,v(.006,HIPS*k,.09))
            elif i==1431 and k!=s:plant(p,k,v(0,k*(.163+.28*w),.09+.04*sin(pi*w)))
            elif i==1433 and k!=s:plant(p,k,v(.719*w,.135*k,.09+.109*sin(pi*w)))
            elif i==1433:
                from legs import forefoot
                rear=forefoot(v(.209,.135*k,0),63*w)
                plant(p,k,rear[:,3],63*w)
            else:plant(p,k,v(-.208*k*s if i==1424 else 0,.165*k,.09),pole=X+.22*y)
    b=p['spine']
    # Opposed grips and the wrist offset set the long-arm reach.
    d=.201+.439*w if i in (1421,1422,1423,1424) else .640
    if i in (1428,1429):
        sweep=w if i==1428 else 1-w
        g=at(b,v(.421,s*.266*(1-2*w),.792-.686*sweep))
    elif i==1425:g=at(b,.64*rotate_y(-76*w)[:,0]+Z*.493)
    else:g=at(b,v(d,0,.455))
    for k in BOTH:
        if i in (1434,1435):
            grip_point=extend(p,k,-b[:,2]+.204*k*Y,-X)
            if k==s:
                for n in BOTH:line(p,'band'+str(n),grip_point+X*.012*n,base)
        else:
            hand=at(b,v(.183,.223*k,.419)) if i==1432 else g+.038*k*b[:,1]
            forward=rotate_y(-76*w)[:,0] if i==1425 else b[:,0]
            target=grip(p,k,hand,forward,-k*b[:,1],-Z+.431*k*Y)
            line(p,'band'+str(k),target,base)

def flow_props(i,m):
    # All floor exercises use the open palm rig.
    pass


def long_arm(p,s,theta):
    axis=rotate_y(-theta)
    return extend(p,s,-axis[:,2]+s*.124*Y,-X+s*Y,-s*Y)


def flow(p,i,t,q,s):
    import legs, press
    w=wave(2*t)
    if i in (1436,1437,1447):
        rise=q*(i!=1436)
        bend=q if i==1436 else 1 if i==1437 else 0
        foot=legs.forefoot(.209*X,23*rise)
        hip=legs.squat_chain(.109,4+24*bend,4+64*bend,bend)[0]
        chest(p,hip+foot[:,3]-.09*Z,26*bend,head=-14*bend,pelvis=15*bend)
        for k in BOTH:
            plant(p,k,foot[:,3]+.109*k*Y,23*rise)
            if i==1447:extend(p,k,k*Y*sin(pi*q)-cos(pi*q)*Z+.114*X,X,-Z+.32*X)
            else:long_arm(p,k,169*bend)
    elif i in (1438,1443):
        high=i==1443
        back=legs.forefoot(v(-.517,-.137*s,0),48+17*w)[:,3] if high else v(-.399,-.137*s,.09)
        # Let the rear foot determine the hip arc, keeping a soft knee.
        x=.007+.211*w
        length=FEMUR+TIBIA-.005
        h=back[2]+sqrt(length**2-(x-back[0])**2-(.137-HIPS)**2)
        chest(p,v(x,0,h),7*w,head=-6*w)
        for k in BOTH:
            if k==s:plant(p,k,v(.411,.144*k,.09))
            elif high:plant(p,k,back,48+17*w)
            else:
                plant(p,k,back,pole=X+.21*k*Y)
                p['foot'+str(k)]=yaw(back,26*k)
            long_arm(p,k,174*w)
    elif i in (1439,1440,1441,1442):
        bent=1 if i==1440 else 0 if i==1442 else w
        tilt=s*w*{1439:0,1440:-32,1441:46,1442:64}[i]
        length=FEMUR+TIBIA-.005
        if i==1442:
            # Solve the pelvic shift for symmetric knee angles and fixed feet.
            roll=24*w
            d=.519-HIPS*cos(rad(roll))
            lift=HIPS*sin(rad(roll))
            h=sqrt((length**2-d*d-lift*lift)/(1+(lift/d)**2))
            c=v(0,-s*h*lift/d,.09+h)
        else:
            x=-.051*bent
            y=.21*bent
            c=v(x,s*y,.09+sqrt(length**2-x*x-(.519-HIPS+y)**2))
        chest(p,c,0,turn=0,side=tilt)
        if i==1442:p['pelvis']=compose(frame(c),rx(-s*roll))
        p['neck']=compose(p['neck'],yaw(O,51*s))
        p['head']=compose(p['neck'],rotate_y(0,.115*Z+.012*X))
        for k in BOTH:
            foot=v(0,k*.519,.09)
            pole=s*Y+.21*X if k==s else X-.213*s*Y
            plant(p,k,foot,pole=pole)
            p['foot'+str(k)]=yaw(foot,84*s if k==s else 13*s)
            y=k*Y
            if i==1440:
                d=unit(y*cos(rad(119*w))+Z*sin(rad(119*w)) if k==s else y*cos(rad(91*w))-Z*sin(rad(91*w))+.259*w*X)
                extend(p,k,d,X,-X)
            elif i==1441 and k==s:
                a=p['shin'+str(s)][:,3]
                hand=(joint(p,k)+.578*y)*(1-w)+(a+.173*Z+.316*X-.115*y)*w
                wrist(p,k,hand,-Z-.32*y+.48*X,X,-Z)
            elif i==1441:extend(p,k,cos(rad(138*w))*y+sin(rad(138*w))*Z,X,-X)
            else:extend(p,k,p['spine'][:,1]*k,X,-X)
    elif i==1444:
        chest(p,v(0,.109*s*w,.914))
        for k in BOTH:
            if k==s:plant(p,k,v(0,.117*k,.09))
            else:
                plant(p,k,v(.025,k*(.116-.104*w),.09+.312*w),43*w,pole=X*(1-.82*w)+k*Y*w)
                p['foot'+str(k)]=compose(yaw(p['foot'+str(k)][:,3],73*k*w),rotate_y(43*w))
            a=v(.122,.226*k,.378)
            wrist(p,k,a*(1-w)+v(.203,.036*k+.109*s,1.312)*w,-X+k*Y,-Z*cos(pi*w)+X*sin(pi*w),-k*Y)
    elif i in (1445,1446):
        c=v(-.128*w,.083*w*s,.923-.04*w)
        chest(p,c,79*w,head=-21*w,pelvis=65*w)
        plant(p,s,v(0,.105*s,.09))
        freeleg(p,-s,-9-70*w,-15-68*w,70*w)
        for k in BOTH:
            if i==1445:long_arm(p,k,96*w)
            else:extend(p,k,k*Y,X,-Z)
    elif i==1448:
        standing(p,height=.839,width=.458,lean=83*q,head=-14*q,x=-.086*q)
        p['pelvis']=rotate_y(61*q,p['spine'][:,3])
        for k in BOTH:
            wrist(p,k,at(p['pelvis'],v(.035,k*.151,.131)),-X+k*Y,-Z,-k*Y)
    elif i in (1449,1450):
        rock=rad(17-21*w if i==1449 else 11+33*w)
        c=v(.065-FEMUR*sin(rock),0,.055+FEMUR*cos(rock))
        chest(p,c,3-6*w if i==1449 else 7+42*w,head=-8*w)
        for k in BOTH:
            if k==s:plant(p,k,v(.56 if i==1449 else .565,k*.131,.09+(.04*w-.018*w*w)*(i==1450)),-43*w if i==1450 else 0)
            else:step(p,k,-np.degrees(rock),90,155)
        for k in BOTH:
            if i==1449:long_arm(p,k,171*w)
            else:
                thigh=p['thigh'+str(s)]
                resting=at(thigh,v(0,0,-.194))+.101*Z+.053*k*Y
                wrist(p,k,resting,k*Y-X,-thigh[:,2],-Z)
    elif i==1451:
        chest(p,.477*Z,0,side=38*s*w)
        freeleg(p,-s,0,-90,160)
        ankle=v(0,s*.842,.089)
        plant(p,s,ankle,pole=X)
        p['foot'+str(s)]=yaw(ankle,s*86)
        wrist(p,s,v(0,s*(.263+.24*w),.481-.159*w),X+s*Y,Y*s,-Z)
        extend(p,-s,p['spine'][:,2]+.156*s*Y,-s*Y,-s*Y)
    elif i in (1452,1453):
        a=57 if i==1452 else 0
        k=sin(2*pi*t) if i==1452 else 0
        c=v(-FEMUR*sin(rad(a)),0,.055+FEMUR*cos(rad(a)))
        chest(p,c,106 if i==1452 else 88+32*q,turn=13*k,head=-10,pelvis=82)
        for j in BOTH:
            step(p,j,-a,90,158)
            if i==1452:
                # Reach along the floor on a full arc from each shoulder.
                origin=joint(p,j)
                dy=.171*j+.302*k-origin[1]
                dz=.037-origin[2]
                hand=origin+v(sqrt(.5808**2-dy**2-dz**2),dy,dz)
            else:hand=v(.52+.49*q,.209*j,.027)
            wrist(p,j,hand,-X+.4*j*Y,X,-Z)
    elif i in (1454,1455,1456):
        angle={1454:88-16*q,1455:80-19*q,1456:88-14*q}[i]
        chest(p,.123*Z,angle,head=-8,pelvis=89)
        for k in BOTH:
            freeleg(p,k,-86-16*q*(i==1456),-84-15*q*(i==1456),161)
            if i==1454:wrist(p,k,v(.286,.256*k,.032),-X+k*.31*Y,X,-Z)
            elif i==1455:
                a=joint(p,k)
                dz=a[2]-.048
                elbow=a-sqrt(UPPER**2-dz**2)*X-dz*Z
                press.arm(p,k,frame(elbow+.265*X,-Z,-Y,-X),None,elbow)
            else:extend(p,k,-cos(q*pi/2)*X+sin(q*pi/2)*Y*k+.14*q*Z,k*Y+X,-Z)
    elif i in (1457,1458,1459):
        u=q if i==1457 else 1
        start=v(0,0,.218)
        f=legs.forefoot(v(-.09,0,0),90-51*u)
        wristpos=v(1.136,0,.026)
        c=f[:,3]+.849*rotate_y(73-27*u)[:,2]
        sh=ik(c,wristpos,Z,.493,.575)
        angle=np.degrees(np.arctan2(sh[0]-c[0],sh[2]-c[2]))
        chest(p,c,angle,head=-13,pelvis=73-22*u)
        for k in BOTH:
            if i==1459 and k==s:freeleg(p,k,-46-87*w,-46-87*w,39+76*w)
            else:
                alpha=90-51*u if i!=1458 else 39+35*k*sin(2*pi*t)
                shoe=legs.forefoot(v(-.09,.122*k,0),alpha)
                plant(p,k,shoe[:,3],alpha,pole=X-Z)
            wrist(p,k,wristpos+.191*k*Y,-X-.117*Z+k*Y,X,-Z)
    else:
        c=.139*Z
        chest(p,c,-89,head=-10.5,pelvis=-90)
        for k in BOTH:
            freeleg(p,k,215,177,-65,43*k,0)
            hand=p['shin'+str(k)][:,3]+.041*X+.037*k*Y-.081*Z
            wrist(p,k,hand,k*Y,X,-k*Y)
        rotate_pose(p,rx(13*sin(pi*2*t)),c)


def cardio_props(i,m):
    if i<=1480:
        support(m,-.134,.432,.429,.459)
        m.beam('pad',v(-.351,0,.445),v(-.351,0,.928),.45,.042)
    if i in (1502,1505):
        m.beam('steel',v(-.278,0,.004),v(.414,0,.004),.023,.005)
    if i in (1503,1506):
        m.beam('steel',v(0,-.45,.004),v(0,.45,.004),.023,.005)
    if i==1504:
        for s in BOTH:m.beam('steel',v(-.3,.195*s,.004),v(.414,.195*s,.004),.023,.005)


def cardio(p,i,t,q,s):
    w=wave(2*t)
    h=sin(t*2*pi)
    if i<=1480:chair(p,i,t,q,s,w,h)
    elif i<=1492:steps(p,i,t,q,s,w,h)
    elif i<=1500:boxing(p,i,t,q,s,w,h)
    else:quick(p,i,t,q,s,w,h)


def chair(p,i,t,q,s,w,h):
    a=t*2*pi
    tilt={1461:19*w,1462:3,1467:33*w,1468:31*q,1478:-7-14*q}.get(i,0)
    side={1471:-22*h,1476:-15*h}.get(i,0)
    turn={1461:-38*h,1467:-41*h,1472:-44*h,1473:-34*h,1474:18*h-42*h*w,1476:-36*h,1477:38*h,1479:37*h}.get(i,0)
    chest(p,.543*Z,tilt,turn,side,head=-.55*tilt,pelvis=-5)
    b=p['spine']
    for k in BOTH:
        z=k*Y
        u=w if k==s else 0
        v1=w-u
        if i in (1461,1462,1470,1471,1474,1480):
            rise=10 if i==1480 else 41 if i in (1461,1471,1474) else 29
            freeleg(p,k,86.67+rise*u,2+12*u,9*u,k*(7+27*u*(i==1471)),k*4)
        elif i in (1463,1464,1466,1476):
            f=u if i in (1464,1476) else q
            plant(p,k,v(.418-.139*f,k*(.094+.343*f),.09+.094*sin(f*pi)+.127*f*(i==1466)),pole=X+Z+.51*z*f)
        elif i in (1465,1467,1468,1475):
            f=q if i==1468 else u
            plant(p,k,v(.42+(.188 if i==1468 else .317)*f,.143*k,.09+.043*sin(f*pi)+.021*f),-28*f,pole=Z+X)
        elif i==1478:freeleg(p,k,86.89+45.11*q,2+16*q,10*q)
        else:plant(p,k,v(.43,.163*k,.09),pole=Z)
        shoulder=joint(p,k)
        if i in (1462,1480):
            dist=.21 if i==1462 else .105
            wrist(p,k,shoulder+(.195+dist*k*h)*X+.059*z-(.243-.153*k*h)*Z,-X,X+.36*Z,-z)
        elif i==1461:
            target=v(.301+.204*v1,-k*(.067+.157*v1)+k*.31*u,.972-.031*v1+.057*u)
            wrist(p,k,target,X+.34*z,-z+.2*X,-Z)
        elif i in (1463,1464):
            arc=rad(164*(u if i==1464 else q))
            extend(p,k,-cos(arc)*Z+sin(arc)*z+.206*X,X,-X+.1*z)
        elif i in (1465,1475):
            if i==1465:
                wrist(p,k,shoulder+v(.172+.407*w,0,-.077*(1-w)),-X-Z,X,-z)
            else:
                wrist(p,k,shoulder+.103*(1-w)*X+(.054+.524*w)*Z,.51*z-Z,Z,-z)
        elif i==1466:
            target=at(b,v(.219,-.105*k,.38))*(1-q)+(shoulder+.372*z+.439*Z)*q+.169*X*sin(pi*q)
            wrist(p,k,target,z-Z,-z*(1-q)+Z*q,-X)
        elif i in (1467,1476):
            foot=v(.737,-.143*k,.111) if i==1467 else v(.279,-.437*k,.09)
            hand=shoulder+.524*z+.16*X-.161*Z
            if i==1476:
                target=shoulder+.147*X-.249*Z+.238*z
                target=target*(1-v1)+v(.463,-.345*k,.793)*v1+.103*sin(pi*v1)*Z
                wrist(p,k,target,z+.38*X,X*(1-v1)+(.46*X-Z)*v1,-z)
            else:
                target=hand*(1-v1)+(foot+.172*Z)*v1
                wrist(p,k,target,z-X,X*(1-v1)-Z*v1,-z)
        elif i==1468:
            wrist(p,k,at(b,v(.322-.465*q,.241*k,.565-.573*q)),z-X,Z*(1-q)-q*Z+.25*X,-z)
        elif i==1469:
            g=shoulder+v(.318+.092*k*sin(2*a),-.077*k,.063+.109*k*cos(2*a))
            wrist(p,k,g,z-Z,-z,X)
        elif i==1470:
            wrist(p,k,shoulder+v(.191+.068*v1,.032*k,-.237+.417*v1),-X-Z,Z,-X)
        elif i==1471:ears(p,k)
        elif i==1472:wrist(p,k,at(b,v(.575-.478*u,.19*k,.488)),b[:,:3]@(-X+.52*z-.26*Z),b[:,0],-k*b[:,1])
        elif i==1473:
            target=at(b,v(.358+.176*k*h,.302*k,.367+.312*k*h))
            wrist(p,k,target,z-Z,X,-z)
        elif i==1474:
            target=v(.223+.22*w,h*(.57-.716*w)+.061*k,1.548-.525*w)
            wrist(p,k,target,z+.28*X,X+.32*Z-1.34*w*Z,-z)
        elif i==1477:
            wrist(p,k,at(b,v(.172+.275*u,.124*k-.31*k*u,.557-.073*u)),z-.128*Z,Z,-z)
        elif i==1478:wrist(p,k,v(.032,.234*k,.482),-X,-Z,-z)
        elif i==1479:
            # Draw both hands together in the rotating chest frame.
            height=.379+.202*sin(a*2)
            reach=min(.512,sqrt(.580**2-.155**2-(height-.493)**2))
            wrist(p,k,at(b,v(reach,.036*k,height)),z-Z,b[:,0],-k*b[:,1])


def gait(p,k,amplitude):
    a=joint(p,k)
    wrist(p,k,a+v(.211+.293*k*amplitude,.035*k,-.179+.204*k*amplitude),-X-Z,X+.672*Z,-k*Y)


def steps(p,i,t,q,s,w,h):
    import legs
    twist={1484:-39*h,1486:-18*h,1490:37*h}.get(i,0)
    side={1483:-13*h,1488:-21*h}.get(i,0)
    lean={1483:22,1484:14*w,1486:17*w,1490:21*abs(sin(4*pi*t)),1492:52*max(0,sin(4*pi*t))}.get(i,0)
    x=-.135*max(0,sin(4*pi*t)) if i in (1490,1492) else 0
    ht={1486:.925-.007*w,1481:.889-.035*w,1482:.895-.032*w,1483:.776-.082*w,1490:.907-.269*max(0,sin(4*pi*t)),1492:.915-.067*abs(sin(4*pi*t))}.get(i,.918)
    shift=-h*(.267 if i==1483 else .023 if i==1481 else -.093 if i==1482 else -.074)
    chest(p,v(x,shift,ht),lean,twist,side,head=-.45*lean,pelvis=lean*.49)
    b=p['spine']
    for k in BOTH:
        z=k*Y
        u=w if k==s else 0
        off=w-u
        peak=max(0,-sin(4*pi*t))
        if i==1481:plant(p,k,v(0,k*(.086+.379*u),.09+.069*sin(u*pi)),pole=X+.19*z)
        elif i==1482:plant(p,k,v(.344*u,k*.13,.09+.073*sin(pi*u)+.022*u),pitch=-32*u)
        elif i==1483:
            plant(p,k,v(-.337*off,k*(.319-.318*off),legs.forefoot(O,43*off)[2,3]+.073*sin(pi*off)),43*off)
        elif i==1487:
            plant(p,k,v(-.398*u,.122*k,.09+.343*u),57*u,pole=X)
        elif i==1492:
            high=peak if k==s else 0
            plant(p,k,v(.418*high,.117*k,.09+.384*high),pitch=7*high,pole=X+.26*z)
        elif i in (1490,1491):plant(p,k,v(0,.162*k,.09),pole=X+.19*z)
        elif k==s and i==1486:freeleg(p,k,11.72+63.28*u,-11.52+78.52*u,-16*u,2.016*k*(1-u))
        elif k==s:
            freeleg(p,k,13.88+80.12*u,-13.65+12.65*u,7*u,k*(2.016+u*(1.984+43*(i==1488))),2.016*k*(1-u))
        else:plant(p,k,v(0,.117*k,.09))
        a=joint(p,k)
        if i in (1481,1489):
            angle=rad(15+149*w if i==1481 else 83+110*w)
            extend(p,k,z*sin(angle)-Z*cos(angle)+.147*X,X,-X)
        elif i in (1482,1487):
            reach=1-w if i==1487 else w
            wrist(p,k,a+v(.107+.468*reach,.041*k,-.125*(1-reach)),z*.423-X-Z,X,-z)
        elif i==1483:wrist(p,k,a+v(.113+.358*off,-.3*k*off,-.225-.159*u),-X+z,X,-z)
        elif i in (1484,1488,1492):ears(p,k)
        elif i==1485:wrist(p,k,a+v(.038+.141*w,.031*k,.569-.774*w),z-Z,Z,-z)
        elif i==1486:
            direction=rotate_y(-11-70*off)[:,2]
            extend(p,k,-direction+.181*z,-X,-z)
        elif i==1490:
            target=at(b,v(.243+.161*off,.068*k,.377+.497*off))
            wrist(p,k,target,z-Z,b[:,2],-z)
        elif i==1491:wrist(p,k,a+v(.328+.116*k*sin(4*pi*t),-.087*k,.066+.128*k*cos(4*pi*t)),z-Z,-z,X)





def boxing(p,i,t,q,s,w,h):
    import legs
    peak=sin(t*4*pi)
    turn={1493:33*h,1494:44*h,1495:32*h,1496:17*h,1497:16*h,1498:36*q,1499:12*h,1500:27*h}[i]
    lean=6+9*w if i==1496 else 7+8*w if i==1497 else 4
    center=v(.162*q if i==1498 else 0,-.119*h if i==1497 else .065*h if i>=1499 else 0,
             .862-(.145*w if i==1497 else .091*max(0,peak) if i==1495 else 0))
    if i>=1499:center[2]=.912
    chest(p,center,lean,turn,side=-14*h if i==1496 else 0,head=-6,pelvis=0)
    p['pelvis']=yaw(center,.49*turn)
    b=p['spine']
    for k in BOTH:
        z=k*Y
        u=w if k==s else 0
        a=joint(p,k)
        if i>=1499 and k==s:
            thrust=(ease(u,.48,.96) if i==1499 else 0)
            # Match the stance leg at each handover before driving the knee.
            spread=3.697*k*(1-u)
            freeleg(p,k,15.184+88.816*u,-14.931+32.931*u+64*thrust,9*u-67*thrust,spread-11*k*u,spread-7*k*u)
        elif i>=1499:plant(p,k,v(0,k*.142,.09))
        else:
            slide=.244*q if i==1498 and k==-1 else 0
            pivot=25*(u if i!=1498 else q if k==1 else 0)
            ankle=v(-.209*k+slide,k*.157,legs.forefoot(O,pivot)[2,3]+.061*sin(pi*q)*(i==1498 and k==-1))
            plant(p,k,ankle,pivot,pole=X+.31*z)
            p['foot'+str(k)]=compose(yaw(ankle,.47*turn),rotate_y(pivot))
        target=at(b,v(.183,.129*k,.619))
        pole=z*.37-Z
        handdir=Z
        if i in (1493,1498):
            amount=u if i==1493 else q if k==-1 else 0
            target=target*(1-amount)+(a+.575*X+.064*Z)*amount
            handdir=X*amount+Z*(1-amount)
        elif i==1494:
            target=target*(1-u)+(a+.344*X-.22*z)*u
            pole=z*(.43+u)-Z*(1-u)
        elif i==1495:
            if k==s:
                rise=max(0,-peak)
                target=at(b,v(.183+.114*u,.147*k,.619-.269*max(0,peak)+.179*rise))
        elif i==1500:
            target=at(b,v(.287,.085*k,.945-.626*w))
            handdir=X
        wrist(p,k,target,pole,handdir,-z)


def quick(p,i,t,q,s,w,h):
    import legs
    # In the walking drills only one foot leaves a support at a time.
    if i in (1502,1503,1504):
        def travel(k):
            start=0 if k==(1 if i==1502 else -1) else .25
            u=ease(t,start,start+.25)-ease(t,.75-start,1-start)
            return u,.088*sin(pi*u)
        loc={k:travel(k) for k in BOTH}
        mean=sum(u for u,_ in loc.values())*.5
        x=-.282+.429*mean if i==1503 else 0
        y=-.247+.494*mean if i==1502 else 0
        chest(p,v(x,y,.823),13,turn=6*sin(4*pi*t),head=-7)
        for k in BOTH:
            u,lift=loc[k]
            if i==1502:foot=v(0,-.247+.494*u+.123*k,.09+lift)
            elif i==1503:foot=v(-.282+.429*u,.134*k,.09+lift)
            else:foot=v(0,(.315-.209*u)*k,.09+lift)
            plant(p,k,foot,pole=X+.214*k*Y)
            gait(p,k,.66*sin(4*pi*t))
        return
    if i==1501:
        chest(p,Z*.79,14,head=-6)
        for k in BOTH:
            plant(p,k,v(0,.171*k,.09+.054*max(0,-h*k)),pole=X+.18*k*Y)
            gait(p,k,.55*h)
        return
    # Ballistic transit with a planted compression interval at each landing.
    u=(t*2)%1
    direction=1 if t<.5 else -1
    phase=max(0,min(1,(u-.24)/.52))
    offset=direction*(1-2*ease(phase,0,1))
    air=4*phase*(1-phase)
    load=1-ease(u,0,.24)+ease(u,.76,1)
    rise=.113*air
    x=-.058-.227*offset if i==1506 else 0
    y=-.235*offset if i==1505 else 0
    half=.119 if i in (1505,1506,1507) else .102+.181*.5*(1-offset) if i==1508 else .113
    if i==1509:
        phase=sin(2*pi*t)
        half=.291-.398*abs(phase)
        rise=.109*abs(sin(4*pi*t))
        load=1-abs(sin(4*pi*t))
    long=.204*offset if i==1510 else 0
    height=.913-.103*load+rise
    if i==1507:
        pitch=16*(1-load)+5*air
        pogo=legs.forefoot(.209*X,pitch)[:,3]+rise*Z
        height=pogo[2]+.839-.031*load
    if i in (1508,1509):height-=.029
    chest(p,v(x-.037*load,y,height),6+8*load,head=-7)
    for k in BOTH:
        z=Y*k
        forward=long*k if i!=1509 else .188*k*phase
        landing=v(x+forward,y+k*half,.09+rise)
        if i==1507:plant(p,k,pogo+y*Y+k*half*Y,pitch,pole=X+.15*z)
        else:plant(p,k,landing,pole=X+.15*z)
        if i in (1508,1509):
            across=.5*(1+offset) if i==1508 else abs(phase)
            above=.11*k*phase if i==1509 else 0
            target=v(.516*across,k*(.739-(.703 if i==1508 else .92)*across),height+.431+above)
            wrist(p,k,target,-Z,X,-z)
        elif i==1510:gait(p,k,-offset)
        elif i==1507:
            wrist(p,k,joint(p,k)+v(.238+.105*air,.055*k,-.269+.096*air),-X-Z,X,-z)
        else:
            arc=rad(17+32*cos(2*pi*(u-.43)))
            d=v(sin(arc),.13*k,-cos(arc))
            extend(p,k,d,-X,-z)

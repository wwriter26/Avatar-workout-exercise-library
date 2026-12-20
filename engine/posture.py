"""Shared contact solves for floor, stance, seated and supported movements."""
from math import cos,sin,sqrt,pi
import numpy as np
from geometry import Model,frame,v,at,compose,rotate_y,unit,rad,along,X,Y,Z,O
from motion import ik,UPPER,FORE,FEMUR,TIBIA,HIPS,GRIP,yaw
from core import arm,leg,torso,planted,step,reach,folded,ears,wave,ease,line,support,BOTH
import body


def rx(a):
    a=rad(a)
    return frame(O,X,cos(a)*Y+sin(a)*Z,cos(a)*Z-sin(a)*Y)


def down(angle,spread=0):
    return rotate_y(-angle)[:,:3]@rx(spread)[:,:3]@(-Z)


def chest(p,c,lean=0,turn=0,side=0,head=0,pelvis=0):
    torso(p,c,lean,pelvis=pelvis)
    b=compose(rotate_y(lean,c),compose(rx(-side),yaw(O,turn)))
    p['spine']=b
    p['neck']=compose(b,rotate_y(head,Z*.516))
    p['head']=compose(p['neck'],rotate_y(head*.4,Z*.115+X*.012))


def joint(p,s,part='arm'):
    return at(p['spine'],Z*.493+s*.191*Y) if part=='arm' else at(p['pelvis'],s*HIPS*Y)


def wrist(p,s,w,pole=-X,hand=None,palm=None):
    a=joint(p,s)
    d=w-a
    axis=unit(d)
    if np.linalg.norm(np.cross(axis,pole))<1e-4:pole=Y*s
    if hand is not None and palm is not None and np.linalg.norm(np.cross(hand,palm))<.0001:palm=Z
    return arm(p,s,a+axis*np.clip(np.linalg.norm(d),.058,UPPER+FORE-.00015),
               pole,handdir=hand,palm=palm)


def grip(p,s,g,hand=Z,palm=X,pole=-Z):
    h=along(O,-unit(hand),palm)
    return wrist(p,s,g-h[:,:3]@GRIP,pole,hand,palm)


def extend(p,s,d,bend=-X,palm=None):
    d=unit(d)
    if palm is None:palm=-s*Y if abs(d[1])<.91 else X
    return wrist(p,s,joint(p,s)+.580*d,bend,d,palm)


def freeleg(p,s,a,b,pitch=0,spread=0,kick=None):
    hip=joint(p,s,'leg')
    k=hip+FEMUR*down(a,spread)
    ankle=k+TIBIA*down(b,spread if kick is None else kick)
    leg(p,s,k,ankle,rotate_y(pitch))
    return ankle


def plant(p,s,a,pitch=0,pole=X):
    h=joint(p,s,'leg')
    if np.linalg.norm(a-h)>=FEMUR+TIBIA:
        a=h+unit(a-h)*(FEMUR+TIBIA-.0001)
    planted(p,s,a,rotate_y(pitch),pole)
    return a


def standing(p,height=.929,width=.133,lean=0,turn=0,side=0,head=0,x=0,y=0):
    chest(p,v(x,y,height),lean,turn,side,head)
    for s in BOTH:
        plant(p,s,v(0,s*width,.09),pole=X+.18*s*Y)


def bar(m,name='bar',length=1.28,r=.133):
    m.attach(name)
    m.tube('chrome',-length*.5*Y,length*.5*Y,.016)
    for s in BOTH:
        c=s*(length*.5-.067)*Y
        m.tube('rubber',c-.034*Y,c+.034*Y,r,bevel=.006)
        m.tube('steel',c-.038*Y,c+.038*Y,r*.38)


def cable(m,name='cable',material='chrome',radius=.005):
    m.attach(name)
    m.tube(material,O,Z,radius,steps=10)


def pulley(m,anchor):
    m.attach('root')
    base=anchor.copy()
    base[2]=.04
    m.beam('frame',base-.19*Y,base+.19*Y,.091,.071)
    m.beam('steel',base,anchor+.088*Z,.056,.056)
    m.tube('rubber',anchor-.026*Y,anchor+.026*Y,.056)
    m.tube('accent',anchor-.028*Y,anchor+.028*Y,.021)


def ball(m,r=.295,name='ball'):
    m.attach(name)
    m.oval('steel',O,(r,r,r),resolution=44)
    for z in np.linspace(-.8*r,.8*r,9):
        m.tube('frame',Z*(z-.001),Z*(z+.001),sqrt(r*r-z*z)+.0009,steps=44)


def wall(m,x,height=2.03,width=.72,base=.04):
    m.attach('root')
    for s in BOTH:
        b=v(x,s*width/2,base)
        m.beam('steel',b,b+Z*(height-base),.035,.035)
    for z in np.linspace(base,height,10):
        a=v(x,0,z)
        m.beam('frame',a-.5*width*Y,a+.5*width*Y,.034,.024)


def rotate_pose(p,rot,pivot=O,exclude=('root',)):
    for name,f in list(p.items()):
        if name not in exclude:
            f=f.copy()
            f[:,3]-=pivot
            p[name]=compose(rot,f)
            p[name][:,3]+=pivot


def move(p,offset):
    for name,b in p.items():
        if name!='root':
            b[:,3]+=offset

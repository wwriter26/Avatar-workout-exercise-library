"""Rigid links plus contact-driven two-bone IK. All positions in metres."""
import math
from math import cos, sin, sqrt
import numpy as np
from geometry import (X,Y,Z,O,v,unit,rad,frame,rotate_y,at,along,compose)

UPPER, FORE, PALM = .316,.265,.078
FEMUR, TIBIA = .423,.43
HIPS = .087
ANKLE = .09
SEAT = .618
ROW = .522
ROW_ANKLE = v(.782,0,.216)
ROW_PULLEY = v(1.143,0,.633)
ROLLER = v(.101,0,-.351)
GRIP = v(.024,0,-PALM)


def phase(t, timing):
    wait,rise,hold,fall=timing
    t=t % sum(timing) - wait
    if t < 0:
        return 0.
    if t < rise:
        return .5-.5*cos(math.pi*t/rise)
    if t < rise+hold:
        return 1.
    return .5+.5*cos(math.pi*(t-rise-hold)/fall)


def ik(a,b,pole,upper,lower):
    ab=b-a
    d=np.linalg.norm(ab)
    if not abs(upper-lower)<d<=upper+lower:
        raise ValueError(f'Unreachable target {b}, distance {d:.4f}, max {upper+lower:.4f}')
    axis=unit(ab)
    bend=unit(pole-axis*np.dot(pole,axis))
    run=(d*d+upper*upper-lower*lower)/(2*d)
    return a+axis*run+bend*sqrt(max(0,upper*upper-run*run))


def yaw(origin,angle):
    a=rad(angle)
    return frame(origin, v(cos(a),sin(a),0),v(-sin(a),cos(a),0),Z)


def lower_body(key,q,pose):
    angle=0
    for s in (1,-1):
        side=s*Y
        hip_y=HIPS*side
        suffix=str(s)
        if key=='extension':
            center=Z*SEAT
            hip=center+hip_y
            knee=hip+FEMUR*X
            angle=5-92*q
            ankle=knee-rotate_y(angle)[:,2]*TIBIA
            pose['lever']=rotate_y(angle,knee-hip_y)
            pose['foot'+suffix]=rotate_y(angle+9,ankle)
        elif key=='row':
            center=Z*ROW
            hip=center+hip_y
            ankle=ROW_ANKLE+hip_y
            knee=ik(hip,ankle,Z,FEMUR,TIBIA)
            pose['foot'+suffix]=rotate_y(-62,ankle)
        else:
            u=q if key=='squat' else 0.
            stance=.167 if key=='squat' else .135
            ankle=ANKLE*Z+stance*side
            shin=rad(2+27*u)
            dy=(-.03+.052*u)
            knee=ankle+dy*side+sqrt(TIBIA**2-dy**2)*v(sin(shin),0,cos(shin))
            thigh=rad(2+88*u)
            hip=knee+(HIPS-abs(knee[1]))*side-sqrt(FEMUR**2-(knee[1]-s*HIPS)**2)*v(sin(thigh),0,-cos(thigh))
            center=hip-hip_y
            pose['foot'+suffix]=yaw(ankle,s*(12 if key=='squat' else 6))
        thigh=along(knee,hip,unit(np.cross(Y,hip-knee)))
        shin=along(ankle,knee,unit(np.cross(Y,knee-ankle)))
        thigh[:,3]=hip
        shin[:,3]=knee
        pose['thigh'+suffix]=thigh
        pose['shin'+suffix]=shin
    pose['pelvis']=rotate_y(9*q if key=='squat' else -6 if key in ('extension','row') else 0,center)
    return center


def pose_at(key,q):
    pose={'root':frame(O)}
    center=lower_body(key,q,pose)
    lean={'squat':36*q,'band':0,'curl':0,'row':7-11*q,'extension':-8,'master':0}[key]
    spine=rotate_y(lean,center)
    neck=rotate_y(lean*.72,at(spine,Z*.516))
    head=rotate_y(lean*.38,at(neck,Z*.115+X*.012))
    pose.update(spine=spine,neck=neck,head=head)
    for s in (1,-1):
        side=s*Y
        suffix=str(s)
        reach={'row':.042-.059*q,'band':.031-.057*q,'squat':.015}.get(key,0)
        shoulder=at(spine,Z*.493+side*.191+X*reach)
        if key in ('extension','row'):
            if key=='row':
                grip=center+X*(.654-.460*q)+side*.106+Z*(.158+.039*q)
                pole=v(-.45,s*.255,-.91)
                # Inward-facing palms, handle axes upright.
                palm=-side
                hand=frame(grip,palm,s*Z,-X)
            else:
                grip=center+v(.091,s*.242,-.095)
                palm=-side
                hand=frame(grip,palm,s*X,Z)
                pole=v(-1,s*.14,-.04)
            wrist=grip-hand[:,:3] @ GRIP
            hand[:,3]=wrist
            elbow=ik(shoulder,wrist,pole,UPPER,FORE)
            flex=unit(wrist-elbow)
            bend=unit(np.cross(flex,elbow-shoulder))
            arm=along(elbow,shoulder,flex)
            fore=along(wrist,elbow,unit(np.cross(bend,unit(elbow-wrist))))
            if key=='row':
                pose['handle']=frame(grip-.106*side)
        elif key in ('squat','band'):
            a=rad((-2 if key=='squat' else 5+70.5*q))
            f=v(cos(a),s*sin(a),0)
            elbow=shoulder+f*UPPER
            wrist=elbow+f*FORE
            twist=rad(71*q) if key=='band' else 0.
            toward=Z*cos(twist)+v(sin(a),-s*cos(a),0)*sin(twist)
            arm=along(elbow,shoulder,toward)
            fore=along(wrist,elbow,toward)
            hand=frame(wrist,-Z,unit(np.cross(-f,-Z)),-f)
            grip=at(hand,GRIP)
            if key=='band':
                pose['band']=frame(grip-grip[1]*Y,X,abs(grip[1])*Y,Z)
        else:
            swing=rad(8+122*q if key=='curl' else 3)
            spread=rad(9 if key=='curl' else 16)
            outer=sin(spread)*side-cos(spread)*Z
            elbow=shoulder+outer*UPPER
            d=outer*cos(swing)+X*sin(swing)
            if key=='curl':
                # The carrying angle opens the forearms at the bottom of a curl.
                carry=rad(9*(1-q))
                d=d*cos(carry)+(side*cos(spread)+Z*sin(spread))*sin(carry)
            wrist=elbow+d*FORE
            arm=along(elbow,shoulder,X)
            fore=along(wrist,elbow,X*cos(swing)-outer*sin(swing))
            hand=fore.copy()
            hand[:,3]=wrist
            if key=='curl':
                pose['weight'+suffix]=frame(at(hand,GRIP),hand[:,0],hand[:,1],hand[:,2])
        arm[:,3],fore[:,3]=shoulder,elbow
        pose['arm'+suffix]=arm
        pose['forearm'+suffix]=fore
        pose['hand'+suffix]=hand
    if key=='row':
        end=at(pose['handle'],X*.115)
        dist=np.linalg.norm(ROW_PULLEY-end)
        pose['cable']=along(end,ROW_PULLEY,Y)
        pose['cable'][:,2]*=dist
        pose['stack']=frame(Z*(dist-.375)*.5)
    return pose

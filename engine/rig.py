"""Shared exercise rig, camera fitting and kinematic checks."""
import importlib
import numpy as np
from studio import Scene, MUSCLES, camera
from motion import phase, UPPER, FORE, FEMUR, TIBIA, pose_at

BONES = ['root','spine','head','neck','pelvis'] + [k+str(side) for side in (-1,1)
        for k in ('arm','forearm','hand','thigh','shin','foot')]


class Motion(Scene):
    def __init__(self, i, spec, active=-1):
        self.i = i
        self.module = None if i <= 5 else importlib.import_module(spec['author'])
        # A flat support palm becomes a gripping hand across the row setup cut.
        model = self.module.model(i, active) if i in (7,823,824) else self.module.model(i) if self.module else None
        if i in (196,651):
            # These dorsiflexion and shin scenes use the existing lower-leg
            # control but light only the anterior panel of the shank.
            for part in model.parts:
                if part.bone.startswith('shin'):
                    part.material={'bone':'calves','calves':'suit'}.get(part.material,part.material)
        super().__init__(spec['key'],spec,model)
        self.cache = {}
        self.left = Motion(i,spec,1) if i in (7,823,824) and active == -1 else None

    def render(self,q,size=720,aa=2,parameters=None,targets=None):
        if q >= .5 and self.left:
            return self.left.render(q,size,aa,parameters,targets)
        if parameters is None and self.spec.get('follow_side') and q >= .5:
            # Reflect the camera at the cut so the second working limb stays visible.
            az,*rest=self.spec['camera']
            parameters=[-az,*rest]
        return super().render(q,size,aa,parameters,targets)

    def pose(self, q):
        q=float(q)
        if q not in self.cache:
            if self.module:
                transforms = self.module.pose(self.i,q)
                if self.spec.get('travel'):
                    # Follow the moving root. World fixtures keep their own transforms.
                    dx=transforms['root'][0,3]
                    transforms={k:b.copy() for k,b in transforms.items()}
                    for bone in transforms.values():
                        bone[0,3]-=dx
            else:
                transforms = pose_at(self.key,phase(q*self.spec['seconds'],self.spec['timing']))
            self.cache[q] = transforms
        return self.cache[q]

    def colors(self, q, targets):
        colors=super().colors(q,targets)
        if self.spec.get('unilateral'):
            # The anatomical right half is bit 5 in the region map.
            inactive = 0 if q < .5 else 32
            for name in self.spec['unilateral']:
                colors[1+MUSCLES.index(name)+inactive] = 0
        return colors

    def fit(self):
        az,el,x,z,span = self.spec.get('camera') or [57,9,0,0,0]
        view=camera([az,el,0,0,1])[0][:2]
        lo=np.full(2,np.inf)
        hi=-lo
        # An assistant, stand or anchor can stay on one side of the room
        # when the camera cuts to the other working limb. Fit both setups.
        opposite=view.copy()
        opposite[:,1]*=-1
        for t in np.arange(32)/32:
            projection=opposite if t>=.5 and self.spec.get('follow_side') else view
            pose=self.pose(t)
            for name,(a,b) in self.batches.items():
                f=pose[name]
                screen=self.vertices[a:b,:3]@(projection@f[:,:3]).T + projection@f[:,3]
                lo=np.minimum(lo,screen.min(axis=0))
                hi=np.maximum(hi,screen.max(axis=0))
        if span:
            offset=view@np.array([x,0,z])
            extent=max(np.max(hi-offset),np.max(offset-lo))
            if .4*span < extent < .463*span:
                return
        center=(lo+hi)*.5
        if abs(view[0,0])>.1:
            x=center[0]/view[0,0]
        z=(center[1]-x*view[1,0])/view[1,2]
        extent=max(np.max(hi-view@np.array([x,0,z])),np.max(view@np.array([x,0,z])-lo))
        self.spec['camera']=[az,el,round(float(x),5),round(float(z),5),round(float(extent/.447),5)]


def validate_motion(scene, count):
    gap=0.
    step=0.
    previous=None
    times=np.arange(count)/count
    points=[]
    for t in times:
        p=scene.pose(t)
        frames=np.stack([p[b] for b in BONES])
        assert np.isfinite(frames).all() and np.isfinite(np.stack(list(p.values()))).all()
        rotation=frames[:,:,:3]
        assert np.max(np.abs(rotation.transpose(0,2,1)@rotation-np.eye(3))) < .0005, ('non-rigid bone',t)
        assert np.min(np.linalg.det(rotation)) > .999
        for s in ('1','-1'):
            for a,b,l in [('arm','forearm',UPPER),('forearm','hand',FORE),
                          ('thigh','shin',FEMUR),('shin','foot',TIBIA)]:
                d=np.linalg.norm(p[a+s][:,3]-l*p[a+s][:,2]-p[b+s][:,3])
                gap=max(gap,float(d))
        tracked=frames[1:,:,3]
        if scene.i>106:
            # Finger isolation and wrist curls can leave the wrist joint fixed.
            extra=[p['hand'+s]@np.array([.024,0,-.078,1]) for s in ('1','-1')]
            extra.extend(b[:,3] for name,b in p.items() if name.startswith('finger'))
            tracked=np.vstack([tracked,*extra])
        if previous is not None and not (scene.spec.get('sides') and t==.5):
            step=max(step,float(np.linalg.norm(tracked-previous,axis=1).max()))
        points.append(tracked)
        previous=tracked
    seam=float(np.linalg.norm(points[-1]-points[0],axis=1).max())
    return dict(joint_gap_mm=round(gap*1000,3),max_step_mm=round(step*1000,2),
                seam_mm=round(seam*1000,2),travel_mm=round(float(np.ptp(np.array(points),axis=0).max())*1000,2))

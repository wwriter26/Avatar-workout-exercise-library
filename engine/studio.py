"""Common scene and material registry for the pilot exports."""
from pathlib import Path
import json, re, os, subprocess, ctypes as ct
from tempfile import TemporaryDirectory
import numpy as np
from geometry import Model, v, rad, Y, Z
from motion import pose_at
import body

HERE=Path(__file__).resolve().parent
if 'AV_TMP' not in os.environ:
    _scratch=TemporaryDirectory(prefix='trainrsync-avatar-')
    os.environ['AV_TMP']=_scratch.name
TMP=Path(os.environ['AV_TMP'])
PILOT=json.loads((HERE/'pilot.json').read_text())
MUSCLES=json.loads((HERE/'muscles.json').read_text())
MATS={
    'suit':(82,75,71,.28),'skin':(125,114,106,.25),'face':(142,128,119,.33),
    'bone':(114,103,97,.33),'trim':(89,81,76,.23),'shoe':(121,110,101,.36),
    'sole':(169,153,137,.27),'steel':(153,155,157,.94),'frame':(97,99,101,.77),
    'pad':(64,64,66,.38),'rubber':(53,54,56,.45),'chrome':(198,199,196,1.25),
    'band':(233,207,138,.32),'accent':(178,156,118,.65),'pin':(31,30,30,.47)
}
MATS.update({m:(115,104,97,.4) for m in MUSCLES})


def model(key):
    m=Model()
    body.build(m,key in ('squat','master'))
    if key not in ('squat','master'):
        from equipment import assemble
        assemble(m,key)
    return m


def statuses(spec):
    names=MUSCLES
    states=np.zeros(len(names)+1,np.uint8)
    for level,field in enumerate(('secondary_muscles','primary_muscles'),1):
        for name in spec.get(field,[]):
            states[1+names.index(name)]=level
    return states


def camera(parameters):
    az,el,mid_x,mid_z,height=parameters
    a,b=rad(az),rad(el)
    horizontal=v(np.sin(a),np.cos(a),0)
    direction=v(np.cos(a)*np.cos(b),-np.sin(a)*np.cos(b),np.sin(b))
    up=np.cross(direction,horizontal)
    return np.stack([horizontal,up,direction]), v(mid_x,0,mid_z),height


def load_renderer():
    src=HERE/'shade.cpp'
    lib=TMP/'studio.so'
    if not lib.exists() or lib.stat().st_mtime < src.stat().st_mtime:
        subprocess.run(['c++','-O3','-ffast-math','-std=c++17','-shared','-fPIC',str(src),'-o',str(lib)],check=True)
    draw=ct.CDLL(str(lib)).draw
    draw.argtypes=[ct.c_int]*3+[ct.c_void_p]*7
    draw.restype=None
    return draw


class Scene:
    def __init__(self,key,config,model_override=None):
        self.key,self.spec=key,config
        self.model=model_override or model(key)
        self.draw=load_renderer()
        self.model.parts.sort(key=lambda part:part.bone)
        self.batches={}
        vertices=[]
        triangles=[]
        materials=[(0,0,0,0,0,0)]
        start=0
        for idx,p in enumerate(self.model.parts,1):
            end=start+len(p.verts)
            self.batches.setdefault(p.bone,[start,end])[1]=end
            vertices.append(np.column_stack((p.verts,p.normals)))
            triangles.append(np.column_stack((p.faces+start,np.full(len(p.faces),idx))))
            reg=MUSCLES.index(p.material)+1 if p.material in MUSCLES else 0
            materials.append((*MATS[p.material],reg,p.side))
            start=end
        self.vertices=np.vstack(vertices)
        self.faces=np.ascontiguousarray(np.vstack(triangles),np.int32)
        self.mats=np.array(materials,dtype='f4,f4,f4,f4,i4,i4')

    def pose(self, q):
        return pose_at(self.key,q)

    def colors(self, q, targets):
        values=statuses(self.spec if targets is None else targets)
        return np.tile(np.pad(values, (0,32-len(values))), 2)

    def render(self,q,size=720,aa=2,parameters=None,targets=None):
        states=self.colors(q,targets)
        view,center,height=camera(parameters or self.spec['camera'])
        pose=self.pose(q)
        screen=np.empty(self.vertices.shape,np.float32)
        for bone,(a,b) in self.batches.items():
            p=pose[bone]
            rot=view @ p[:,:3]
            screen[a:b,:3]=self.vertices[a:b,:3] @ rot.T + view @ (p[:,3]-center)
            screen[a:b,3:]=self.vertices[a:b,3:] @ np.linalg.inv(rot)
        screen[:,:2]*=np.array([size*aa/height,-size*aa/height])
        screen[:,:2]+=(size*aa-1)*.5
        out=np.empty((size,size,3),np.uint8)
        mask=np.empty((size,size),np.uint8)
        contacts=[]
        if self.key in ('extension','row'):
            footprint=.34 if self.key=='extension' else 1.414
            for x in (-.152,footprint-.05):
                contacts.append((x,0.,.13,.46))
        else:
            for k in ('foot1','foot-1'):
                ankle=pose[k][:,3]
                if self.spec.get('cycle') and ankle[2]>.22:
                    contacts.append((ankle[0],ankle[1],0.,0.))
                else:
                    contacts.append((ankle[0]+.066,ankle[1],.211,.105))
        shadows=[]
        for x,y,rx,ry in contacts:
            proj=(view@(v(x,y,0)-center))[:2]
            pixels=(.5+proj*np.array([1,-1])/height)*size
            width=np.linalg.norm(view[0,:2]*[rx,ry])*(size/height)
            depth=max(.020,np.linalg.norm(view[1,:2]*[rx,ry]))*(size/height)
            shadows.extend([pixels[0],pixels[1],width,depth] if rx else [0.,-100.,1.,1.])
        data=[screen,self.faces,self.mats,states,out,mask,np.array(shadows,np.float32)]
        self.draw(size,aa,len(self.faces),*(x.ctypes.data for x in data))
        return out,mask


def png(path,array):
    h,w=array.shape[:2]
    subprocess.run(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24',
                    '-video_size',f'{w}x{h}','-i','-','-frames:v','1',str(path)],input=array.tobytes(),check=True)


if __name__=='__main__':
    import sys
    for key in sys.argv[1:]:
        scene=Scene(key,PILOT.get(key,{}))
        if key=='master':
            pics=[scene.render(0,720,2,[a,1,0,.88,1.94])[0] for a in (0,180)]
            png(TMP/'master.png',np.hstack([p[:,172:548] for p in pics]))
        else:
            png(TMP/(key+'.png'),np.hstack([scene.render(i,600,2)[0] for i in (0,1)]))

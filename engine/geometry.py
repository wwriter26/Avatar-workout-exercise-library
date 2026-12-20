"""Parametric surfaces, in metres. X forward, Y anatomical left, Z up."""
from dataclasses import dataclass
import math
import numpy as np

X, Y, Z = np.eye(3)
O = X * 0
rad = math.radians


def v(x, y, z):
    return np.array((x, y, z), dtype=float)


def unit(a):
    return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-10)


def frame(origin, x=X, y=Y, z=Z):
    return np.column_stack((x, y, z, origin))


def rotate_y(deg, origin=O):
    a = rad(deg)
    c, s = math.cos(a), math.sin(a)
    return frame(origin, c*X-s*Z, Y, s*X+c*Z)


def along(a, b, toward=X):
    """The local Z axis runs from a to b. Local +X faces toward the hint."""
    z = unit(b-a)
    y = unit(np.cross(z, toward))
    return frame(a, np.cross(y,z), y, z)


def at(m, point):
    return m[:, :3] @ point + m[:, 3]


def compose(m, n):
    return np.column_stack((m[:,:3] @ n[:,:3], at(m,n[:,3])))


def grid(points, outward, wrap=False):
    rows, cols = points.shape[:2]
    if wrap:
        du = np.roll(points,-1,axis=1) - np.roll(points,1,axis=1)
    else:
        du = np.gradient(points,axis=1)
    dv = np.gradient(points,axis=0)
    nn = unit(np.cross(du, dv))
    reverse = np.sum(nn * outward) < 0
    if reverse:
        nn = -nn
    idx = np.arange(rows*cols).reshape(rows, cols)
    q, r = idx[:-1], np.roll(idx[:-1],-1,axis=1)
    if not wrap:
        q, r = q[:,:-1], r[:,:-1]
    triangles = np.stack([q,r,r+cols, q,r+cols,q+cols],axis=-1).reshape(-1,3)
    return (points.reshape(-1,3), nn.reshape(-1,3),
            triangles[:,::-1] if reverse else triangles)


def spline(table, t):
    """Cubic interpolation of a profile on a nonuniform parameter grid."""
    table = np.asarray(table, dtype=float)
    ts, values = table[:,0], table[:,1:]
    tangent = np.gradient(values, ts, axis=0)
    j = np.clip(np.searchsorted(ts,t)-1, 0, len(ts)-2)
    dt = (ts[j+1]-ts[j])[...,None]
    u = (t-ts[j])[...,None]/dt
    return ((1-u)**2*((1+2*u)*values[j]+u*dt*tangent[j])
            +u*u*((3-2*u)*values[j+1]-(1-u)*dt*tangent[j+1]))


@dataclass
class Part:
    bone: str
    material: str
    side: int
    verts: np.ndarray
    normals: np.ndarray
    faces: np.ndarray


class Model:
    def __init__(self):
        self.parts = []
        self.bone = 'root'
        self.side = 0

    def attach(self, bone, side=0):
        self.bone, self.side = bone, side

    def surface(self, material, mesh, transform=None, mirror=False):
        p,n,f = mesh
        if mirror:
            flip = np.array([1,-1,1])
            p,n,f = p*flip,n*flip,f[:,::-1]
        if transform is not None:
            m = transform[:,:3]
            p = p @ m.T + transform[:,3]
            n = unit(n @ np.linalg.inv(m))
        self.parts.append(Part(self.bone,material,self.side,p,n,f))

    def shell(self, material, profile, direction=1, transform=None, resolution=40):
        return Shell(self, material, profile, direction, transform, resolution)

    def oval(self, material, center, radii, rotation=None, resolution=20):
        u,t = np.meshgrid(np.arange(resolution)*2*np.pi/resolution,
                          np.linspace(-1.569,1.569,resolution//2+1))
        sphere = np.stack((np.cos(t)*np.cos(u),np.cos(t)*np.sin(u),np.sin(t)),axis=-1)
        self.surface(material, grid(sphere*np.asarray(radii)+center, sphere, True),rotation)

    def tube(self, material, a, b, radius, end=None, bevel=None, steps=20, hint=None):
        """Turned cylinder with softly beveled rims, including caps."""
        length = np.linalg.norm(b-a)
        end = radius if end is None else end
        k = min(length*.24, min(radius,end)*.25 if bevel is None else bevel)
        if hint is None:
            hint = X if abs(unit(b-a)[0]) < .85 else Z
        rings = [(0,0.00001),(0,radius-k),(k*.27,radius-k*.27),(k,radius),
                 (length-k,end),(length-k*.27,end-k*.27),(length,end-k),(length,.00001)]
        u = np.arange(steps)*2*np.pi/steps
        radial = np.stack([np.cos(u), np.sin(u), 0*u],axis=-1)
        pts = np.array([Z*t+r*radial for t,r in rings])
        self.surface(material, grid(pts,radial,True),along(a,b,hint))

    def beam(self, material, a, b, width, depth, hint=None, corner=.14):
        """Rounded rectangular profile. Width follows hint projected into its end plane."""
        if hint is None:
            hint = Y if abs(unit(b-a)[1]) < .9 else X
        k = min(width,depth)*corner
        ring = []
        for i in range(4):
            for t in np.linspace(i*np.pi/2,(i+1)*np.pi/2,5):
                ring.append([(width/2-k)*(1 if i in (0,3) else -1)+k*np.cos(t),
                             (depth/2-k)*(1 if i<2 else -1)+k*np.sin(t),0])
        ring = np.array(ring)
        length = np.linalg.norm(b-a)
        d = min(k*.40,length*.2)
        pts = np.array([s*ring+Z*t for s,t in [(0.001,0),(.95,0),(1,d),(1,length-d),(.95,length),(.001,length)]])
        self.surface(material,grid(pts,ring,True),along(a,b,hint))


class Shell:
    """Loft a silhouette, then fit individually tagged muscle surfaces to its curvature."""
    def __init__(self, model, material, profile, direction, transform, resolution):
        self.model, self.profile, self.direction, self.transform = model,profile,direction,transform
        t0,t1 = profile[0][0],profile[-1][0]
        a,t = np.meshgrid(np.arange(resolution)*2*np.pi/resolution,
                         np.linspace(t0,t1, max(len(profile)*4,24)))
        p,normal = self.coords(t,a,0)
        model.surface(material,grid(p,normal,True),transform)

    def coords(self,t,theta,extra):
        offset,rx,ry = np.moveaxis(spline(self.profile,t),-1,0)
        c,s = np.cos(theta),np.sin(theta)
        p = np.stack([offset+(rx+extra)*c,(ry+extra)*s,self.direction*t],axis=-1)
        return p, np.stack([c,s,0*c],axis=-1)

    def panel(self, material, profile, height=.006, sides=(1,), across=14):
        # Each station describes distance along the bone and the two angular boundaries.
        u,t = np.meshgrid(np.linspace(0,1,across),np.linspace(0,1, max(17,len(profile)*4)))
        z = profile[0][0]+(profile[-1][0]-profile[0][0])*t
        lo,hi = np.moveaxis(spline(profile,z),-1,0)
        theta = np.deg2rad(lo+(hi-lo)*u)
        w = np.maximum(0,np.sin(u*np.pi)*np.sin(t*np.pi))
        # A fine, inset perimeter keeps the separation lines legible during motion.
        relief = .00135+height*w**.65
        p,normal = self.coords(z,theta,relief)
        mesh = grid(p,normal)
        original = self.model.side
        for sign in sides:
            if not original:
                self.model.side = sign
            self.model.surface(material,mesh,self.transform,mirror=sign<0)
        self.model.side = original

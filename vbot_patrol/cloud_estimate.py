"""Local display near the existing start. Confirm low and high bands independently."""
import math
from collections import deque

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from line_fit import cloud, metrics, move
from start_seek import reference


class Matcher:
    def __init__(self):
        self.ref, _ = reference()
        self.low, self.high = [
            cKDTree(np.concatenate([cloud(self.ref["snapshot"]+side,low,high,15)[0]
                                    for side in "AB"]))
            for low, high in [(.06,1.23),(1.6,4.5)]
        ]
        self.history = deque(maxlen=8)

    @staticmethod
    def fit(tree, points, seed):
        if len(points)<180:
            return None
        sample = points[::max(1,len(points)//550)]
        def cost(v):
            d = tree.query(move(sample,v), distance_upper_bound=.5)[0]
            return -np.mean(np.exp(-.5*(d/.12)**2))
        simplex = np.vstack([seed,seed+np.diag([.045,.045,.45])])
        v = minimize(cost, seed, method='Nelder-Mead',
                     options={'initial_simplex':simplex,'maxiter':45,'xatol':.003,'fatol':.001}).x
        if math.dist(seed[:2],v[:2])>.25 or abs(v[2]-seed[2])>4:
            return None
        return v, float(metrics(tree,points,v)[2])

    def update(self,s,p,q):
        pose = [s["x"],s["y"],math.degrees(s["yaw"])]
        source, quality = 'slam', None
        if s["loc"] == 0:
            seed = np.array(pose)-self.ref['seed']
            seed[:2] = move(seed[None,:2],[0,0,-self.ref['seed'][2]])[0]
            a = self.fit(self.low,p,seed)
            b = self.fit(self.high,q,seed)
            if (not a or not b or a[1]<.5 or b[1]<.68 or
                    math.dist(a[0][:2],b[0][:2])>.16 or abs(a[0][2]-b[0][2])>2.5):
                self.history.clear()
                return None,'none',None,False
            v = (a[0]+b[0])*.5
            pose = [*move(v[None,:2],self.ref['fit'])[0],
                    math.remainder(v[2]+self.ref['fit'][2],360)]
            quality, source = a[1], 'lidar'
        elif s["loc"]!=3:
            self.history.clear()
            return None,'none',None,False
        t = s["scan_time"]
        if self.history:
            previous, old, stamp = self.history[-1]
            if (old != source or not 0<t-stamp<.6 or math.dist(pose[:2],previous[:2])>.10
                    or abs(pose[2]-previous[2])>3):
                self.history.clear()
        if s["speed"]>.08 or abs(s["turn"])>.08:
            self.history.clear()
        else:
            self.history.append((pose,source,t))
        stable = len(self.history)>=6 and all(
            math.dist(a[:2],pose[:2])<=.09 and abs(a[2]-pose[2])<2.5 for a,_,_ in self.history)
        if stable and source=='lidar':
            pose = np.median([a for a,_,_ in self.history],axis=0).tolist()
        return pose,source,quality,stable

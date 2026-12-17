"""Signed body clearances and constant-velocity rectangular occupancy."""

import numpy as np
from numba import njit


# State columns: x, y, vx, vy, heading, length, width. Positive TTC is measured
# from the current instant. The signed SAT margin is not a Euclidean distance.
STATE = ["x","y","vx","vy","heading","length","width"]
CAUSAL_STATE = [key+"_causal" for key in STATE[:5]] + STATE[5:]


@njit(cache=True, inline="always")
def axes_and_radii(a,b):
    ca,sa = np.cos(a[4]),np.sin(a[4])
    cb,sb = np.cos(b[4]),np.sin(b[4])
    axis = np.array([[ca,sa],[-sa,ca],[cb,sb],[-sb,cb]])
    radius = np.empty(4)
    for i in range(4):
        u,v = axis[i]
        radius[i] = (a[5]*abs(ca*u+sa*v)+a[6]*abs(-sa*u+ca*v)
                     +b[5]*abs(cb*u+sb*v)+b[6]*abs(-sb*u+cb*v))/2
    xrad = (a[5]*abs(ca)+a[6]*abs(sa)+b[5]*abs(cb)+b[6]*abs(sb))/2
    yrad = (a[5]*abs(sa)+a[6]*abs(ca)+b[5]*abs(sb)+b[6]*abs(cb))/2
    return axis, radius, xrad, yrad


@njit(cache=True, inline="always")
def intersect_halfspace(entry,exit_,distance,rate,limit):
    # Intersect with distance + rate*t <= limit.
    if abs(rate)<1e-8:
        if distance>limit:
            exit_ = -1.
    elif rate>0:
        exit_ = min(exit_,(limit-distance)/rate)
    else:
        entry = max(entry,(limit-distance)/rate)
    return entry,exit_


@njit(cache=True)
def pair_geometry(states, deviations, ego, target, z):
    # The expanded/contracted envelopes bound contact due to translational
    # uncertainty. Observed vehicle headings are held fixed for the projection.
    values = np.empty((len(ego),8),np.float32)
    for k in range(len(ego)):
        a,b = states[ego[k]],states[target[k]]
        x,y = b[0]-a[0], b[1]-a[1]
        vx,vy = b[2]-a[2], b[3]-a[3]
        axis,radius,rx,ry = axes_and_radii(a,b)
        entry = np.zeros(3)
        exit_ = np.full(3,np.inf)
        sd = deviations[ego[k]]+deviations[target[k]]
        margin = -np.inf
        for j in range(4):
            u,v = axis[j]
            distance,rate = u*x+v*y,u*vx+v*vy
            margin = max(margin,abs(distance)-radius[j])
            shift = z*(abs(u)*sd[0]+abs(v)*sd[1])
            drift = z*(abs(u)*sd[2]+abs(v)*sd[3])
            for i, width in enumerate((0.,1.,-1.)):
                e,h = intersect_halfspace(entry[i],exit_[i],distance,rate-width*drift,radius[j]+width*shift)
                entry[i],exit_[i] = intersect_halfspace(e,h,-distance,-rate-width*drift,radius[j]+width*shift)
        values[k,0] = abs(x)-rx
        values[k,1] = abs(y)-ry
        values[k,2] = margin
        values[k,3] = entry[0] if entry[0]<=exit_[0] else np.inf
        values[k,4] = -np.sign(x)*vx
        values[k,5] = -np.sign(y)*vy
        values[k,6] = entry[1] if entry[1]<=exit_[1] else np.inf
        values[k,7] = entry[2] if entry[2]<=exit_[2] else np.inf
    return values


@njit(cache=True, inline="always")
def gap_at(x,y,axes,radii):
    margin = -np.inf
    for i in range(4):
        margin = max(margin,abs(axes[i,0]*x+axes[i,1]*y)-radii[i])
    return margin


@njit(cache=True)
def closest_margin(x,y,vx,vy,horizon,axes,radii):
    # The signed separation is the maximum of eight affine functions of time.
    # Its minimum over a bounded interval can be found by convex search.
    lo,hi = 0.,horizon
    for _ in range(17):
        t0,t1 = (2*lo+hi)/3,(lo+2*hi)/3
        m0 = gap_at(x+vx*t0,y+vy*t0,axes,radii)
        m1 = gap_at(x+vx*t1,y+vy*t1,axes,radii)
        if m0<=m1:
            hi = t1
        else:
            lo = t0
    t = (lo+hi)/2
    m = gap_at(x+vx*t,y+vy*t,axes,radii)
    for edge in (0.,horizon):
        end = gap_at(x+vx*edge,y+vy*edge,axes,radii)
        if end<=m:
            t,m = edge,end
    return t,m


@njit(cache=True)
def reach_and_response(online,smooth,sd,direction,pre,final,others,horizon,elapsed,z,channel):
    """Check who is ahead/alongside and how much room the observed action adds."""
    potential = np.full((len(others),3),np.nan)
    a,f = online[pre],smooth[final]
    dx = f[0]-(a[0]+elapsed*a[2])
    dy = f[1]-(a[1]+elapsed*a[3])
    dvx,dvy = f[2]-a[2],f[3]-a[3]
    travel_direction = direction[pre]
    action_dir = -travel_direction if channel==0 else np.sign(dvy)
    if (channel==0 and travel_direction*dvx>=0) or action_dir==0:
        return potential
    for i in range(len(others)):
        j = others[i]
        b = online[j]
        x,y = b[0]-a[0],b[1]-a[1]
        vx,vy = b[2]-a[2],b[3]-a[3]
        maximum_size = .5*(a[5]+a[6]+b[5]+b[6])
        if abs(x)>maximum_size+horizon*(abs(vx)+abs(dvx))+abs(dx):
            continue
        if abs(y)>maximum_size+horizon*(abs(vy)+abs(dvy))+abs(dy):
            continue
        axes,radii,_,_ = axes_and_radii(a,b)
        when,minimum = closest_margin(x,y,vx,vy,horizon,axes,radii)
        target_error = z*np.hypot(sd[pre,0]+sd[j,0],sd[pre,1]+sd[j,1])
        if when<=0. or gap_at(x,y,axes,radii)-minimum<=target_error:
            continue
        ex,ey = x+when*vx,y+when*vy
        if channel==0 and travel_direction*ex<=0:
            continue
        if channel==1 and action_dir*ey>=0:
            continue
        t = max(when,elapsed)
        xx,yy = x+vx*t,y+vy*t
        changed_x = xx-dx-dvx*(t-elapsed)
        changed_y = yy-dy-dvy*(t-elapsed)
        gain = gap_at(changed_x,changed_y,axes,radii)-gap_at(xx,yy,axes,radii)
        action_error = z*np.hypot(sd[pre,0]+sd[final,0],sd[pre,1]+sd[final,1])
        action_error += z*np.hypot(sd[pre,2]+sd[final,2],sd[pre,3]+sd[final,3])*(t-elapsed)
        if gain>action_error and minimum<=gain+action_error:
            potential[i] = when,minimum,gain
    return potential

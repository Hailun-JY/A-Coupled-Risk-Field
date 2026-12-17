"""Select actual vehicle pairs and synchronize them without filling missing frames."""

import numpy as np
import pandas as pd

from trajectory_reconstruction import segment_bounds


ROSTER_FIELDS = ["interaction_id","scene","ego_id","target_id","role","role_source","maneuver_id",
                 "first_tick","last_tick","n_frames","n_active_frames","lateral_phase_status"]
MANEUVER_FIELDS = ["maneuver_id","actor_id","source_lane","target_lane","lane_switch_tick",
                    "phase_first_tick","phase_last_tick","phase_status"]


class TrackIndex:
    def __init__(self, tracks):
        for key in ("id","tick","native_segment","direction","lane","lead","rear","x","y","vy","width","y_sd"):
            setattr(self,key,tracks[key].to_numpy())
        self.bounds = segment_bounds(self.id,self.tick,self.native_segment)
        self.base = int(self.id.max())+1
        code = self.tick.astype(np.int64)*self.base+self.id
        self.order = np.argsort(code)
        self.keys = code[self.order]

    def at(self, vehicle, tick):
        key = np.asarray(tick,dtype=np.int64)*self.base+vehicle
        hit = np.minimum(np.searchsorted(self.keys,key),len(self.keys)-1)
        exact = (vehicle>0) & (vehicle<self.base) & (self.keys[hit]==key)
        return np.where(exact,self.order[hit],-1)

    def snapshot(self,tick):
        a,b = np.searchsorted(self.keys,self.base*np.array([tick,tick+1],dtype=np.int64))
        return self.order[a:b]

    def lane_neighbour(self,row,ahead):
        ids = self.lead if ahead else self.rear
        target = int(self.at(ids[row],self.tick[row]))
        direction = self.direction[row]
        sense = direction if ahead else -direction
        same = (target>=0 and self.id[target]!=self.id[row] and self.lane[target]==self.lane[row]
                and self.direction[target]==direction and sense*(self.x[target]-self.x[row])>0)
        if same:
            return int(self.id[target]),"reported_neighbour"
        others = self.snapshot(self.tick[row])
        gap = sense*(self.x[others]-self.x[row])
        same = (self.direction[others]==direction) & (self.lane[others]==self.lane[row]) & (gap>0)
        if same.any():
            return int(self.id[others[same][gap[same].argmin()]]),"nearest_same_lane_at_switch"
        return 0,"unobserved"


def lateral_phase(track,lo,hi,switch,source_y,target_y):
    sense = np.sign(target_y-source_y)
    y = sense*track.y[lo:hi]
    velocity = sense*track.vy[lo:hi]
    q = switch-lo
    first = sense*source_y+track.width[switch]/3
    last = sense*target_y-track.width[switch]/3
    if last<=first:
        return None,None,"lane_centres_too_close"
    start = np.flatnonzero((y[:-1]<first)&(y[1:]>=first))+1
    stop = np.flatnonzero((y[:-1]<last)&(y[1:]>=last))+1
    start = start[(start<=q)&(velocity[start]>0)]
    stop = stop[(stop>=q)&(velocity[stop]>0)]
    if len(start) and len(stop):
        a,b = int(start[-1]),int(stop[0])
        if a<b:
            return lo+a,lo+b,"phase_observed"
    # An incomplete phase is accepted only when the switch actually crosses the
    # lane-centre midline and observed lateral travel exceeds position noise.
    middle = (first+last)/2
    crossing = np.flatnonzero((y[:-1]<middle)&(y[1:]>=middle))+1
    if len(crossing) and (y[-1]-y[0] > 2*(track.y_sd[lo]+track.y_sd[hi-1])):
        a,b = int(start[-1]) if len(start) else 0,int(stop[0]) if len(stop) else hi-lo-1
        if a<=q<=b and a<b and np.any((crossing>=a)&(crossing<=b)):
            return lo+a,lo+b,"phase_censored"
    return None,None,"lane_change_unconfirmed"


class Roster:
    def __init__(self, track, lanes):
        self.track = track
        self.lanes = {(int(r.direction),int(r.lane)):float(r.y_m) for r in lanes.itertuples()}
        self.orders = {d:list(z.sort_values("y_m").lane) for d,z in lanes.groupby("direction")}
        self.lateral = np.zeros(len(track.id),dtype=bool)
        self.rows, self.maneuvers = [],[]
        self.ego, self.target, self.active = [],[],[]

    def add(self,ego,target,active,scene,role,source,maneuver,phase):
        if not len(ego):
            return
        t = self.track
        self.rows.append((len(self.rows)+1,scene,int(t.id[ego[0]]),int(t.id[target[0]]),role,source,maneuver,
                          int(t.tick[ego[0]]),int(t.tick[ego[-1]]),len(ego),int(active.sum()),phase))
        self.ego.append(np.asarray(ego,dtype=np.int32))
        self.target.append(np.asarray(target,dtype=np.int32))
        self.active.append(active)

    def add_lateral(self):
        t = self.track
        changes = np.flatnonzero((t.native_segment[:-1]==t.native_segment[1:]) & (np.diff(t.tick)==1)
                                 & (t.lane[:-1]!=t.lane[1:]))+1
        by_track = np.searchsorted(t.bounds,changes,side="right")-1
        split = np.r_[0,np.flatnonzero(np.diff(by_track))+1,len(changes)]
        for a,b in zip(split[:-1],split[1:]):
            if a==b:
                continue
            switches = changes[a:b]
            start,end = t.bounds[by_track[a]:by_track[a]+2]
            context = np.r_[start,(switches[:-1]+switches[1:]+1)//2,end]
            for switch,lo,hi in zip(switches,context[:-1],context[1:]):
                self.add_maneuver(int(switch),int(lo),int(hi))

    def add_maneuver(self,switch,lo,hi):
        t = self.track
        before,after = int(t.lane[switch-1]),int(t.lane[switch])
        sign = t.direction[switch]
        order = self.orders.get(sign,[])
        if before in order and after in order and abs(order.index(after)-order.index(before))==1:
            first,last,status = lateral_phase(t,lo,hi,switch,self.lanes[sign,before],self.lanes[sign,after])
        else:
            first,last,status = None,None,"adjacent_lanes_unconfirmed"
        maneuver = len(self.maneuvers)+1
        self.maneuvers.append((maneuver,int(t.id[switch]),before,after,int(t.tick[switch]),
                               int(t.tick[first]) if first is not None else np.nan,
                               int(t.tick[last]) if last is not None else np.nan,status))
        actor = np.arange(lo,hi)
        active = np.zeros(len(actor),dtype=bool)
        if first is not None:
            active[first-lo:last-lo+1] = True
            self.lateral[first:last+1] = True
        roles = (
            (switch-1,True,"original_front",False),
            (switch-1,False,"original_rear",False),
            (switch,True,"target_front",False),
            (switch,False,"incoming_vehicle",True),
        )
        used = set()
        for row,ahead,role,reverse in roles:
            target,origin = t.lane_neighbour(row,ahead)
            if not target or target in used:
                continue
            used.add(target)
            opponent = t.at(target,t.tick[actor])
            sync = np.flatnonzero(opponent>=0)
            broken = (np.diff(sync)!=1) | (np.diff(t.native_segment[opponent[sync]])!=0)
            cut = np.r_[0,np.flatnonzero(broken)+1,len(sync)]
            for a,b in zip(cut[:-1],cut[1:]):
                idx = sync[a:b]
                ego,other = (opponent[idx],actor[idx]) if reverse else (actor[idx],opponent[idx])
                scene = "FrontCutIn" if reverse else "LaneChange"
                self.add(ego,other,active[idx],scene,role,origin,maneuver,status)

    def add_following(self):
        t = self.track
        target = t.at(t.lead,t.tick)
        j = np.maximum(target,0)
        same_lane = (t.lane==t.lane[j]) & (t.lane>0) & (t.direction==t.direction[j])
        ahead = (target>=0) & (t.id!=t.id[j]) & (t.direction*(t.x[j]-t.x)>0)
        ego = np.flatnonzero(same_lane & ahead & ~self.lateral & ~self.lateral[j])
        if not len(ego):
            return
        target = target[ego]
        key_change = (np.diff(ego)!=1) | (np.diff(t.native_segment[ego])!=0) | (np.diff(t.native_segment[target])!=0)
        time_or_lane_change = (np.diff(t.tick[ego])!=1) | (np.diff(t.lane[ego])!=0)
        cut = np.r_[0,np.flatnonzero(key_change | time_or_lane_change)+1,len(ego)]
        for a,b in zip(cut[:-1],cut[1:]):
            self.add(ego[a:b],target[a:b],np.ones(b-a,dtype=bool),"CarFollowing",
                     "preceding_vehicle","reported_same_lane_leader",0,"same_lane")

    def extract(self):
        self.add_lateral()
        self.add_following()
        table = pd.DataFrame(self.rows,columns=ROSTER_FIELDS)
        moves = pd.DataFrame(self.maneuvers,columns=MANEUVER_FIELDS)
        if not len(table):
            return table,moves,np.array([],np.int32),np.array([],np.int32),np.array([],bool)
        return table,moves,np.concatenate(self.ego),np.concatenate(self.target),np.concatenate(self.active)

"""Display-only, distance-domain reconstruction of four-bend practice tracks."""
from bisect import bisect_right
from math import cos, sin, pi
from statistics import median


def _bends(samples):
    # A spatial window keeps corner detection independent of throttle/poll rate.
    xx, yy = zip(*samples)
    def yaw(d):
        i = bisect_right(xx, d)
        if not i:
            return yy[0]
        if i == len(xx):
            return yy[-1]
        return yy[i-1]+(yy[i]-yy[i-1])*(d-xx[i-1])/(xx[i]-xx[i-1])
    sign = 1 if yy[-1]-yy[0] >= -260 else -1
    slopes = [(x,sign*(yaw(x+180)-yaw(x-180))/360)
              for x in range(xx[0],xx[-1],40)]
    threshold = min(.62,max(.29,sorted(v for x,v in slopes)[int(len(slopes)*.94)]*.27))
    groups = []
    for x,v in slopes:
        if v < threshold:
            continue
        if not groups or x-groups[-1][-1][0] > 540:
            groups.append([])
        groups[-1].append((x,min(v,2.4)))
    turns = []
    for g in groups:
        weight = sum(v for x,v in g)
        if weight*40 < 260:
            continue
        center = sum(x*v for x,v in g)/weight
        width,mass = g[-1][0]-g[0][0]+40, weight*40
        if turns and center-turns[-1][0]<1460 and min(turns[-1][2],mass)<570:
            # A long bend may have two distinct lobes separated by countersteer.
            prev,w,m = turns.pop()
            width = center-prev+(w+width)/2
            center,mass = (center*mass+prev*m)/(mass+m),mass+m
        turns.append((center,width,mass))
    # On the short course the two quarter turns often touch. A sustained
    # half-turn has two lobes even if the steering never reaches neutral.
    separate = []
    for center,width,mass in turns:
        if width>=1910 and mass>=2220:
            offset=max(695,.287*width)
            for direction in (-1,1):
                separate.append((center+direction*offset,.44*width,mass/2))
        else:
            separate.append((center,width,mass))
    return sign,separate


def _loop(turns, lengths, end):
    # Opposite pairs give two independent half-perimeter measurements.
    # Discard isolated steering kicks, including on the exit of a real turn.
    candidates = []
    for i in range(min(3,len(turns))):
        for j in range(i+1,min(i+3,len(turns))):
            for k in range(j+1,min(j+3,len(turns))):
                for l in range(k+1,min(k+3,len(turns))):
                    group = [turns[n] for n in (i,j,k,l)]
                    a,b,c,d = (t[0] for t in group)
                    if min(b-a,c-b,d-c) < 900 or sum(t[2] for t in group)<2850:
                        continue
                    estimate = (c-a)+(d-b)
                    if abs((c-a)-(d-b)) > .145*estimate or not 5400<estimate<31000:
                        continue
                    nearby = min(lengths, key=lambda x:abs(x-estimate),default=estimate)
                    period = nearby if abs(nearby-estimate)<.092*estimate else round(estimate)
                    if not .89*period <= end or period-d+a<900:
                        continue
                    score = (abs(nearby-estimate)+abs((c-a)-(d-b))*.5+300*i+
                             sum(max(0,750-t[2]) for t in group)+80*(l-3))
                    candidates.append((score,period,group))
    if not candidates:
        return None
    _,period,group = min(candidates)
    # Repeated laps refine the measured bend centres without changing odometry.
    centres, widths = [], []
    for center,_,_ in group:
        near = [(x-round((x-center)/period)*period,w) for x,w,m in turns
                if abs((x-center+period/2)%period-period/2)<.065*period and m>350]
        if not near:
            return None
        centres.append(median(x for x,w in near))
        widths.append(median(w for x,w in near))
    a,b,c,d = centres
    short = max(.153*period,min(.236*period,((b-a)+(d-c))/2))
    long = period/2-short
    arc = max(.057*period,min(short*.74,.137*period,median(widths)))
    # Anchor the start to the lower straight. The measured run may start partway along it.
    phase = max(arc/2,min(long-arc/2,(a+b+c+d-period-2*short)/4))
    bends = [(phase+offset-arc/2,arc,pi/2) for offset in (0,short,period/2,period/2+short)]
    return period,bends


def fit(samples, lengths=()):
    if len(samples)<4 or samples[0][0]>800 or samples[-1][0]<200:
        return {}
    end = samples[-1][0]
    sign,turns = _bends(samples)
    loop = _loop(turns,lengths,end)
    if loop:
        period,bends = loop
    else:
        period,bends = 0,[]
        for center,width,mass in turns:
            last = bends[-1][0]+bends[-1][1] if bends else 0
            start = max(last,center-width/2)
            if start>=end:
                continue
            extent = min(width,end-start)
            angle = pi/2 if mass>590 and center+width/2<end-140 else min(pi/2,mass/1000)
            bends.append((start,extent,angle))
    # Integrate exactly at every tangent. Force neither a straight-line seam
    # nor a fixed aspect ratio. Length and angles are in mm and milliradians.
    stop = period or end
    x=y=pos=0.
    theta = pi if sign>0 else 0.
    points = [[0,0,0,round(theta*1000)]]
    def advance(to,k):
        nonlocal pos,x,y,theta
        while pos < to:
            target = min(to,pos+75)
            ds = target-pos
            angle = theta+ds*k
            if k:
                x += (sin(angle)-sin(theta))/k
                y += (cos(theta)-cos(angle))/k
            else:
                x += ds*cos(theta)
                y += ds*sin(theta)
            pos,theta = target,angle
            row = [round(pos),round(x),round(y),round(theta*1000)]
            if points[-1][0]==row[0]:
                points[-1]=row
            else:
                points.append(row)
    for start,width,turn in bends:
        advance(start,0)
        advance(start+width,sign*turn/width)
    advance(stop,0)
    return dict(points=points,period=period,corners=len(bends),source=end)


class LiveFit:
    """Only retain the first few laps. Snapshot under relay lock, fit outside it."""
    def __init__(self):
        self.key = None
        self.samples = []

    def add(self,boot,live):
        path = live.get("path")
        if not isinstance(path,list) or len(path)<3 or not all(type(v) is int for v in path[:3]):
            return
        run,mm,yaw = path[:3]
        if not run or not 0<=mm<=39000 or abs(yaw)>200000 or live.get("state")=="manual":
            return
        if (boot,run)!=self.key:
            if live.get("ready"):
                return
            self.key = (boot,run)
            self.samples = [(0,0)] if 0<mm<=800 else []
        if not self.samples or mm-self.samples[-1][0]>=18:
            self.samples.append((mm,yaw))

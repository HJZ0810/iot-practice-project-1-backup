"""Distance-domain fusion of independently observed, closed laps (10 cm bins)."""
from statistics import median
from math import sqrt

def smooth(values):
    return [(values[i-2]+2*values[i-1]+3*x+2*values[(i+1)%len(values)]
             +values[(i+2)%len(values)])/9 for i,x in enumerate(values)]

def register(reference, lap):
    """Match signed wheel curvature, not servo commands. Reject ambiguous offsets."""
    n,m=len(reference),len(lap)
    if not .93<=m/n<=1.07: raise ValueError("圈长不匹配")
    a=smooth([r[0] for r in reference])
    rev=sum(a)*sum(row[0] for row in lap)<0
    seq=list(reversed(lap)) if rev else lap
    indices=[round((i+.5)*m/n-.5)%m for i in range(n)]
    b=smooth([seq[j][0]*(-1 if rev else 1) for j in indices])
    def centered(x):
        mean=sum(x)/n
        scale=sqrt(sum((v-mean)**2 for v in x))
        if scale<30: raise ValueError("缺少弯道")
        return [(v-mean)/scale for v in x]
    u,v=centered(a),centered(b)
    scores=[sum(x*v[i-j] for i,x in enumerate(u)) for j in range(n)]
    j=max(range(n),key=scores.__getitem__)
    runner=max(s for k,s in enumerate(scores) if min(abs(k-j),n-abs(k-j))>=max(6,n//12))
    if scores[j]<.77 or scores[j]-runner<.045: raise ValueError("弯道顺序不明确")
    aligned=[]
    for i in range(n):
        t,s,mask,q,ms=seq[indices[i-j]]
        if rev:
            t=-t
            mask=int(f'{mask:08b}'[::-1],2)
            # Directional linkage is NOT symmetric. Use the forward reference
            # as the steering prior. Reverse passes contribute geometry only.
            s=reference[i][1]
        aligned.append([t,s,mask,q,ms])
    return aligned,round(scores[j],4),j if j<=n//2 else j-n,rev

def reverse_observation(ref,lap):
    rows,_,_,reverse=register(ref,lap)
    if not reverse: raise ValueError("方向不符")
    # Match wheel slip scale in the canonical direction.
    factor=abs(sum(x[0] for x in ref)/sum(x[0] for x in rows))
    if not .65<=factor<=1.6: raise ValueError("转角量程不符")
    for r in rows: r[0]=max(-100,min(100,round(r[0]*factor)))
    return rows

def refine(laps,assist):
    """Anchor to current low-speed steering. Old/other-direction steering
    never contributes. Median within groups prevents repeated passes voting
    a noisy calibration into the current profile."""
    ref=laps[0]
    n=len(ref)
    base=sum(r[0] for r in ref)
    groups=[[],[],[]]
    for i,lap in enumerate(laps):
        aligned=lap if i==0 else register(ref,lap)[0]
        groups[0 if i<2 else 1].append(aligned)
    groups[2]=assist
    fields=[]
    for group in groups:
        if not group: continue
        turns=[]
        for lap in group:
            gain=base/sum(r[0] for r in lap)
            if not .60<=gain<=1.65: continue
            turns.append(smooth([r[0]*gain for r in lap]))
        if not turns: continue
        fields.append([median(x) for x in zip(*turns)])
    if len(fields)<2: raise ValueError("缺少独立圈次")
    turns=[]
    for row in zip(*fields):
        v=median(row)
        # Stable 30% captures dominate uncorroborated disagreement.
        v=.58*row[0]+.42*v
        turns.append(v)
    profile=[]
    low=smooth([median([r[1] for r in rs]) for rs in zip(*groups[0])])
    high=smooth([median([r[1] for r in rs]) for rs in zip(*groups[1])]) if groups[1] else low
    for i,v in enumerate(turns):
        # Quantisation and static drift should not become false corners.
        sign=1 if v>0 else -1
        turn=sign*round(max(0,abs(v)-3)*min(1,max(0,(abs(v)-4)/8)))
        if turn*base<0 and abs(turn)<14: turn=0
        steer=low[i]+.22*max(-12,min(12,high[i]-low[i]))
        blend=min(1,abs(turn)/18)
        steer=blend*(.68*steer+.32*turn*.78)
        if steer*turn<0: steer=0
        profile.append((max(-100,min(100,turn)),round(max(-90,min(90,steer)))))
    return profile

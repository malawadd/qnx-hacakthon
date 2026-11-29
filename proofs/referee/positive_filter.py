"""Directed block enclosures of a positive, stable, scalar recurrence on three motors."""
import numpy as np
from kic_circle_interval import Interval, down, interval, up


def block_peak(forcings, factor, size=128):
    if not 0 < factor.lo <= factor.hi < 1 or size < 1 or size > 1024:
        raise ValueError("Positive stable scalar factor and short prefix blocks required")
    powers=[interval(1.)]
    for _ in range(size):
        powers.append(powers[-1]*factor)
    low=np.array([p.lo for p in powers[1:]])[:,None]
    high=np.array([p.hi for p in powers[1:]])[:,None]
    # For k ordinary additions, |fl(sum)-sum| <= gamma_k sum for
    # nonnegative inputs. 4*k*eps exceeds both gamma_k and gamma_k/(1-gamma_k)
    # on this bounded range. The additive allowance also covers subnormal values.
    relative=4*size*np.finfo(float).eps
    absolute=4*size*np.finfo(float).tiny
    blocks=[]
    past=interval(np.zeros(3))
    cycle=interval(1.)
    for start in range(0,len(forcings.lo),size):
        lo=np.maximum(0.,forcings.lo[start:start+size])
        hi=forcings.hi[start:start+size]
        n=len(lo)
        left=np.cumsum(np.maximum(0.,down(lo/high[:n])),axis=0)
        right=np.cumsum(up(hi/low[:n]),axis=0)
        accumulated=Interval(np.maximum(0.,down(down(left*(1.-relative))-absolute)),
                             up(up(right*(1.+relative))+absolute))
        power=Interval(low[:n],high[:n])
        offsets=power*accumulated
        last=Interval(offsets.lo[-1],offsets.hi[-1])
        past=powers[n]*past+last
        cycle=cycle*powers[n]
        blocks.append((power,offsets))
    initial=past/(1.-cycle)
    state=peak=initial
    index=np.zeros(3,dtype=int)
    for number,(power,offsets) in enumerate(blocks):
        states=power*state+offsets
        upper=states.hi.max(axis=0)
        index=np.where(upper>peak.hi,number*size+states.hi.argmax(axis=0)+1,index)
        peak=Interval(np.maximum(peak.lo,states.lo.max(axis=0)),np.maximum(peak.hi,upper))
        state=Interval(states.lo[-1],states.hi[-1])
    return initial,peak,index

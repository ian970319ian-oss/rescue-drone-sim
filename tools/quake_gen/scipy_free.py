import numpy as np
def gauss1d(a,sigma,closed=False):
    a=np.asarray(a,float); r=int(3*sigma); k=np.exp(-0.5*(np.arange(-r,r+1)/sigma)**2); k/=k.sum()
    if r>=len(a): r=len(a)-1; k=np.exp(-0.5*(np.arange(-r,r+1)/sigma)**2); k/=k.sum()
    p=np.pad(a,(r,r),mode='wrap' if closed else 'edge')
    return np.convolve(p,k,mode='valid')

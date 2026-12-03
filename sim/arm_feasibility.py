"""Feasibility of the arm balancer: LQR with IMU, 12-bit AS5600, backlash,
+-30 % model error, push and center-of-mass offset. Run from sim/.
"""
import numpy as np
from dataclasses import replace
from wobble.arms import *
from wobble.sensors import ImuModel, CompFilter
DT=0.005; Q12=2*np.pi/4096
def run(p_true,K,x0,rng,backlash_deg=0.0,push=0.0,offset=0.0,T=5):
    imu=ImuModel(gyro_bias=rng.normal(0,0.005),rng=rng); f=CompFilter()
    x=np.array(x0,float); phi_prev=None; pd_f=0.0; t0=rng.uniform(1,3)
    bl=np.deg2rad(backlash_deg); u_prev=0.0
    for i in range(int(T/DT)):
        t=i*DT
        ay,az,g=imu.read(x[0],x[1]); th=f.update(ay,az,g,DT)
        ph=np.round(x[2]/Q12)*Q12
        if phi_prev is not None: pd_f=0.7*pd_f+0.3*(ph-phi_prev)/DT
        phi_prev=ph
        u=float(np.clip(-K@np.array([th,g,ph,pd_f]),-1,1))
        # backlash: crude model, torque lost while direction flips through the gap
        ue=u
        if bl>0 and np.sign(u)!=np.sign(u_prev) and abs(u)>0.02: ue=0.0; bl_t=bl
        u_prev=u if abs(u)>0.02 else u_prev
        d=offset+(push if t0<=t<t0+0.05 else 0)
        x=step(p_true,x,ue,DT,d)
        if abs(x[0])>0.5: return False
    return True
rng=np.random.default_rng(0)
for R in [0.02,0.08]:
    p=arm_balancer_params(R=R); K=design_lqr(p,DT)
    for bl in [0,2]:
        ok=0;N=60
        for k in range(N):
            pt=replace(p,tau_stall=p.tau_stall*rng.uniform(0.6,1.3),I_b=p.I_b*rng.uniform(0.7,1.3),
                       h_b=p.h_b*rng.uniform(0.85,1.15),m_a=p.m_a*rng.uniform(0.8,1.2))
            ok+=run(pt,K,[rng.uniform(-0.15,0.15),rng.uniform(-.5,.5),rng.uniform(-.3,.3),0],rng,bl,
                    push=rng.uniform(-0.004,0.004),offset=(pt.m_b+pt.m_a)*9.81*pt.com_height()*np.sin(np.deg2rad(rng.uniform(-2,2))))
        print(f"R={R*1000:.0f}mm backlash={bl}deg success {ok}/{N}")

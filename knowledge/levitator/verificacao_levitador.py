"""Verificacao numerica do levitador (Fases 1-3). Rodar: uv run --with numpy --with scipy python knowledge/levitator/verificacao_levitador.py"""
import numpy as np, scipy.linalg as sl, scipy.signal as ss
g=9.81; Ca=1.17; rho=1.225; A=0.0025; mg=0.0294
alpha=Ca*rho*A/2; m=mg/g; Veq=np.sqrt(mg/alpha); beta=2*g/Veq
print("alpha",alpha,"m",m,"Veq",Veq,"beta",beta)
tau=1;K=1
Ap=np.array([[0,1,0],[0,-beta,beta],[0,0,-1/tau]]); Bp=np.array([[0],[0],[K/tau]]); Cp=np.array([[1,0,0]])
print("eig",np.linalg.eigvals(Ap))
Co=np.hstack([Bp,Ap@Bp,Ap@Ap@Bp]); Ob=np.vstack([Cp,Cp@Ap,Cp@Ap@Ap])
print("Co\n",Co,"rank",np.linalg.matrix_rank(Co),"det",np.linalg.det(Co)); print("Ob rank",np.linalg.matrix_rank(Ob))
num,den=ss.ss2tf(Ap,Bp,Cp,np.zeros((1,1))); print("TF",num,den)
# Ackermann for poles -2,-2.5,-6 (subset of Fase 3 choice) 
for poles in ([-2,-2.5,-6],[-3+2.0j,-3-2.0j,-8]):
    pc=np.poly(poles); phi=sum(c*np.linalg.matrix_power(Ap,3-i) for i,c in enumerate(pc))
    Kg=np.array([[0,0,1]])@np.linalg.inv(Co)@phi
    Acl=Ap-Bp@Kg; N=-1/(Cp@np.linalg.inv(Acl)@Bp)
    print("poles",poles,"K",Kg.round(4),"N",N.round(4),"eig",np.linalg.eigvals(Acl).round(4))
# integral augmented
Aa=np.block([[Ap,np.zeros((3,1))],[-Cp,np.zeros((1,1))]]); Ba=np.vstack([Bp,[[0]]])
print("aug ctrb rank",np.linalg.matrix_rank(np.hstack([np.linalg.matrix_power(Aa,i)@Ba for i in range(4)])))
Kaug=ss.place_poles(Aa,Ba,[-2,-2.5,-5,-6]).gain_matrix; print("Kaug (poles -2,-2.5,-5,-6)",Kaug.round(4))
for Ts in (0.01,0.02,0.05):
    Ad,*_=ss.cont2discrete((Ap,Bp,Cp,np.zeros((1,1))),Ts,'zoh')
    print("Ts",Ts,"eig Ad",np.linalg.eigvals(Ad).round(5))
Ts=0.02; Ad,Bd,*_=ss.cont2discrete((Ap,Bp,Cp,np.zeros((1,1))),Ts,'zoh')
print("Ad\n",Ad.round(6),"\nBd\n",Bd.round(8))
print("Euler Ad\n",(np.eye(3)+Ts*Ap).round(6))
# DLQR augmented with discrete integrator
Ada=np.block([[Ad,np.zeros((3,1))],[-Cp*Ts,np.eye(1)]]); Bda=np.vstack([Bd,[[0]]])
Q=np.diag([100,1,0.1,50]); R=np.array([[1.0]])
P=sl.solve_discrete_are(Ada,Bda,Q,R); Kd=np.linalg.solve(R+Bda.T@P@Bda,Bda.T@P@Ada)
print("DLQR K",Kd.round(4),"|eig cl|",np.abs(np.linalg.eigvals(Ada-Bda@Kd)).round(4))
# Fase 3 check: closed loop poles of PID+Dc
Kp,Ki,Kd_,b=29.582,30.98,4.7988,9.658
den=np.polyadd(np.polymul([1,b],[1,5.842,4.842,0]),4.842*np.array([0,0,Kd_,Kp,Ki]))
print("Fase3 CL poly",den.round(3),"roots",np.roots(den).round(3))

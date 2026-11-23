"""Quando o drone capota? Varredura do tamanho do degrau de posição com o LQR do hover.

Planta: modelo não linear de Cowling et al. (2010), com empuxo saturado em [0, 0,58 N / 30 g].
Ganho: o mesmo LQR de scripts/checklist_cowling.py (pesos de Bryson).
Critérios: "capota" = inclinação máxima > 90°; "bate no chão" = cai mais de 1 m
(partindo de 1 m de altura).

Rode (na raiz do repositório):
    uv run --with numpy --with scipy --with control python scripts/varredura_capotamento_cowling.py
"""
import numpy as np, control
from scipy.integrate import solve_ivp
G=9.81; U1_MAX=0.58/0.030
A=np.zeros((12,12));B=np.zeros((12,4))
A[0,3]=A[1,4]=A[2,5]=1;A[6,9]=A[7,10]=A[8,11]=1;A[3,7]=-G;A[4,6]=G
B[5,0]=-1;B[9,1]=B[10,2]=B[11,3]=1
xm=np.array([0.1]*3+[0.5]*3+[np.radians(10)]*3+[2.0]*3);um=np.array([0.5*G,20,20,20])
K,_,_=control.lqr(A,B,np.diag(1/xm**2),np.diag(1/um**2));K=np.asarray(K)
ue=np.array([G,0,0,0])
def f(x,u):
    _,_,_,vx,vy,vz,ph,th,_,p,q,r=x;u1,u2,u3,u4=u
    return np.array([vx,vy,vz,-u1*np.cos(ph)*np.sin(th),u1*np.sin(ph),G-u1*np.cos(ph)*np.cos(th),p,q,r,u2,u3,u4])
def run(dx,dy,dh,sat=True,T=8):
    xd=np.zeros(12);xd[:3]=[dx,dy,-dh]
    def lei(x):
        u=ue-K@(x-xd)
        if sat:u[0]=np.clip(u[0],0,U1_MAX)
        return u
    s=solve_ivp(lambda t,x:f(x,lei(x)),(0,T),np.zeros(12),max_step=2e-3,rtol=1e-7,atol=1e-9)
    X=s.y.T;ang=np.degrees(np.max(np.abs(X[:,6:8])))
    err=np.max(np.abs(X[-1,:3]-xd[:3])) if s.success else np.inf
    return ang,err,np.min(-X[:,2])

print("Degrau só em x (altura constante):")
for d in [0.5,1,1.5,2,2.5,3,3.5,4,5,6]:
    a,e,hmin=run(d,0,0);print(f"  {d:4.1f} m  ang máx {a:6.1f}°  erro final {e*100:8.2f} cm  menor altura {hmin:6.2f} m")

def bis(fun,lo,hi,n=14):
    for _ in range(n):
        m=(lo+hi)/2
        if fun(m):hi=m
        else:lo=m
    return (lo+hi)/2
print()
for nome,dirv in [("só x",(1,0,0)),("diagonal x=y",(1,1,0)),("x e subir 1 m junto",(1,0,None))]:
    def mk(d):
        dh=1.0 if dirv[2] is None else 0
        return run(d*dirv[0],d*dirv[1],dh)
    d90=bis(lambda d:mk(d)[0]>90,0.5,4)
    dch=bis(lambda d:mk(d)[2]<-1.0,0.5,4.5)
    print(f"{nome:22}: passa de 90° com degrau de {d90:.2f} m;  cai mais de 1 m (bate no chão) com {dch:.2f} m")
a,e,h=run(2.43,0,0,sat=False);print("sem saturação, 2.43 m:",round(a,1))

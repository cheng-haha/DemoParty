# ISolvedJepa_tasks

[Project page](https://cheng-haha.github.io/DemoParty/) · [Live demo](https://cheng-haha.github.io/DemoParty/#play) · [Heuristic code](policy.py)

Two YAM arms use one Python controller for four MuJoCo tasks. The controller handles visual localization, inverse kinematics and closed-loop control.

## Demos

Orange arrows show how far each object moves and in which direction. Green labels show the scale factor.

| Random initialization | Random perturbation | Random geometry |
|:---:|:---:|:---:|
| [![JEPA letters at random starting positions](asserts/jepa_clean.webp)](asserts/jepa_clean.webp) | [![Move J, then E](asserts/jepa_drag.webp)](asserts/jepa_drag.webp) | [![Letters at 1.28× scale](asserts/jepa_geometry.webp)](asserts/jepa_geometry.webp) |
| [![Cube at a random starting pose](asserts/cube_clean.webp)](asserts/cube_clean.webp) | [![Move the cube twice](asserts/cube_drag.webp)](asserts/cube_drag.webp) | [![Cube at 0.70× scale](asserts/cube_geometry.webp)](asserts/cube_geometry.webp) |
| [![Marker and cup at random starting positions](asserts/marker_clean.webp)](asserts/marker_clean.webp) | [![Move the marker, then the cup](asserts/marker_drag.webp)](asserts/marker_drag.webp) | [![Marker at 0.73× and cup at 1.23× scale](asserts/marker_geometry.webp)](asserts/marker_geometry.webp) |
| [![Earbud and case at random starting positions](asserts/airpods_clean.webp)](asserts/airpods_clean.webp) | [![Move the earbud twice](asserts/airpods_drag.webp)](asserts/airpods_drag.webp) | [![Earbud and case at 1.30× scale](asserts/airpods_geometry.webp)](asserts/airpods_geometry.webp) |

## Validation results

**RTX 3090** · 100 trials per task and setting · **1,172 of 1,200 successful trials**

| Task | Random initialization | Random perturbation | Random geometry | Overall |
|---|---:|---:|---:|---:|
| Spell JEPA | 100% | 100% | 100% | 100% |
| Turn one face of a cube | 100% | 100% | 96% | 98.67% |
| Place a marker in a cup | 96% | 97% | 97% | 96.67% |
| Insert an AirPod and close the lid | 96% | 92% | 98% | 95.33% |
| **All tasks** | **98%** | **97.25%** | **97.75%** | **97.67%** |

Random initialization and random perturbation use the same starting layouts. In each perturbation trial, two drags occur at preset stages with random displacements. A missed or blocked drag counts as a failure.

## Run locally

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
```

| Mode | Command |
|---|---|
| Linux with NVIDIA GPU · All tasks | `MUJOCO_GL=egl python run.py` |
| Linux with NVIDIA GPU · Fixed seed | `MUJOCO_GL=egl python run.py --seed 1037858385120418` |
| Linux desktop | `python run.py marker --view` |
| macOS desktop | `mjpython run.py marker --view` |

Choose `jepa`, `cube`, `marker` or `airpods`. With `--seed`, the runner shifts each object group by up to 12 mm along each horizontal axis. Drag to orbit and scroll to zoom.

## Controller

| Component | How it works |
|---|---|
| [Policy](run.py#L99-L110) | The task name, control step, overhead RGB image and 14 encoder readings determine 14 motor targets. |
| [Priors](policy.py#L316-L356) | The controller uses robot and camera calibration, color thresholds and geometric heuristics. |
| [Independent judge](judge.py#L82-L115) | The judge checks object states and contacts. The policy receives neither these values nor the score. |

**The policy receives no privileged simulator information.**

## Source code

<details>
<summary>View the complete policy.py (614 lines)</summary>

[Kinematics and closed-loop control](policy.py#L58-L159) · [Cube](policy.py#L161-L229) · [Marker](policy.py#L231-L314) · [AirPods](policy.py#L316-L560) · [JEPA](policy.py#L562-L614)

```python
C='JEPA'
Ap='empty'
A8='route'
An='side reach'
O='cube grasp'
AC='blocked'
Ae='reacquire'
w=sorted
L='turn'
D='solved'
v='A'
At='close'
AL='lift'
AK='look'
Au='transfer'
AX='orient'
A3=enumerate
A1=range
M=int
AH='insert'
Af='grasp'
h='cube'
e='marker'
A7='release'
A6='descend'
Al=min
y='cup'
Av='approach'
Aq='bud'
Am=InterruptedError
o='case'
AA='retreat'
B=len
p=False
l=max
k=True
AZ=ValueError
Q=abs
AR=None
import numpy as I,cv2 as V
P=I.linalg.norm
Ao=I.arctan2
Ag=I.array
Z=V.findNonZero
T=I.exp
j=I.cos
_=I.hypot
R=I.pi
Y=Ag([0,0,1.])
S=.7694
E=-.30641
Ak=Ag([[.002872,-.612826,.757718],[0,0,.75]])
AY=V.Rodrigues(Ag([-.029704,-.00684,.018808]))[0],I.eye(3)
A9=I.diag([-1,1,-1])
b=Ag([0,.05,.025,-.1,0,0])
W=-170.36-297.24j
c=930.66
def U(b,n=0):w,j=b.T;return W+(c-n)*(804.59-.000874*w-.867866*j+1j*(630.506-.999741*w-.010574*j))/(469.95-.02272*w+.49868*j)
def Ad(f,k):return Ag([f.real*.001,f.imag*.001,S+k*.001])
def Ah(f,X):return .5-.5*j(R*f/X)
def AB(q):w,t=j(q),I.sin(q);return Ag([[w,-t,0],[t,w,0],[0,0,1]])
def AE(q):w,t=j(q),I.sin(q);return Ag([[w,0,t],[0,1,0],[-t,0,w]])
def _z(H,X):r,A,C,s,d,K=X[:6];E=AY[H]@AB(r);q=A-C-s;m=E@AE(q)@AB(-d)@AE(R/2)@AB(K);u=T(-1j*A)*((.245+0.06j)*T(1j*C)-.264)+(.070385-0.000199j)*T(-1j*q);return Ak[H]+E@[.02+u.real,.0035887,.1125+u.imag]+.176648*m[:,2],m
def AM(X):return(X+R)%(2*R)-R
def AS(A,y,t):
	E=AY[A].T;G=E@t;a,v,z=E@(y-Ak[A])-.176648*G[:,2];X=a*a+v*v-.0035887**2
	if X>=0:
		for L in(I.sqrt(X),-I.sqrt(X)):
			f=AM(Ao(v,a)-Ao(.0035887,L))
			if not-2.61799<=f<=3.05433:continue
			i=AB(-f)@G;d,K,e=i[:,2];H=Ao(-e,d);q=Ao(-K,_(d,e));m=AE(-R/2)@AB(q)@AE(-H)@i[:,0];b=Ao(m[1],m[0])
			if Q(b)>2.0944:continue
			c=L-.02+1j*(z-.1125)-(.070385-0.000199j)*T(-1j*H);p=.245+0.06j;r=(Q(p)**2+.264**2-Q(c)**2)/(.528*Q(p))
			if Q(r)>1+1e-09:continue
			U=I.arccos(I.clip(r,-1,1));r=I.angle(p)
			for C in(U-r,2*R-U-r):
				l=I.angle((p*T(1j*C)-.264)*c.conjugate())%(2*R);s=AM(l-C-H)
				if 0<=C<=3.66519 and l<=3.65 and Q(s)<=R/2:return Ag([f,l,C,s,q,b])
	raise AZ('unreachable pose')
F=Ag([b,b])
F[:,2:4]=1.21,-1.5
a=Ag([-2.61799,0,0,-R/2,-R/2,-2.0944,0])
f=Ag([3.05433,3.65,3.66519,R/2,R/2,2.0944,.0475])
class Controller:
	view='top'
	def __init__(s,task):s.P,s.C={'intact_jepa':(i,N),'intact_cube':(d,K),'intact_airpods':(z,end),'intact_marker':(H,X)}[task];s.frames=s.retries=0;s.phase=AK;s.target=s.reason='';s.exchanging=p;s.I=Ag([list(b)+[.0475]]*2);s.O=s.N();s.R=next(s.O)
	def wants_rgb(s,tick):return bool(s.R)
	def __call__(s,i,tick):
		s.F=Ag(i.joints).reshape(2,7)
		if s.R:s.frames+=1;s.M=i.rgb;s.D=s.P(s.M)
		y=s.I.copy();s.R=next(s.O)
		if not((s.I>=a-1e-08)&(s.I<=f+1e-08)).all():s.I[:]=y;s.R=s.O.throw(AZ('joint limit'))
		return I.clip(s.I,a,f).flatten()
	def Z(s,H):return _z(H,s.F[H])[0]
	def A(s,y):return y in s.D and y in s.J and P(s.D[y][0]-s.J[y][0])>.017
	def K(s):
		for y in s.J:
			if y not in s.D or s.phase!=D and y!=s.target:continue
			a,G,e,*F=s.J[y];d,K,q,*F=s.D[y]
			if I.ndim(e):
				A=I.sqrt(B(q)/B(e));e,q=I.std(e),I.std(q)
				if Q(q/l(e,1e-06)-A)>.08:continue
			if Al(e,q)<=0 or Q(e-q)<.11*l(e,q):continue
			if s.phase!=D:
				if P((a-d)[:2])>.0045 or not s.B(y):continue
				if y!=h and Q(AM(G-K))>.08:continue
				if Al(P((s.Z(C)-a)[:2])for C in(0,1))<.15:continue
			return y,q
	def Q(s):
		J=s.K()
		if J:
			yield k;t=s.K()
			if t and t[0]==J[0]and Q(t[1]-J[1])<.035*J[1]:raise Am('size changed')
	def B(s,y):
		y=s.J[y][0];t=Ad(W,c)-y
		for H in(0,1):
			b,J=_z(H,s.F[H])
			if Al(P(I.cross(b-L*J[:,2]-y,t))for L in(0,.09,.18))<.11*P(t):return p
		return k
	def G(s,A,J,H=AR,B=AR,X=0,t=AR):
		s.phase=J;q=s.I[A].copy();b=q.copy()
		if H is not AR:b[:6]=H
		if B is not AR:b[6]=I.clip((B-.00536)/2,0,.0475)
		i=b-q;X=M(l(X,1+l(Q(i[:6]))*32,1+Q(i[6])*510))
		for f in A1(1,X+1):
			s.I[A]=q+i*Ah(f,X)
			r=bool(t and(f==X or f%10==0));yield r
			if r and s.A(t)and s.B(t):
				yield k
				if s.A(t):raise Am('target moved')
		if X>=8 and(H is not AR or B is not AR):yield from(p,)*5
	def H(s):
		for A in(0,1):
			if l(Q(s.I[A,:6]-F[A]))>.001:yield from s.G(A,AA,F[A],.101)
	def N(s):
		yield k
		for A in A1(1,56):s.I[:,:6]=b+(F-b)*Ah(A,55);yield A%10==0
		yield from(p,)*6
		while k:
			s.phase=AK;yield k;s.J=s.D.copy()
			try:
				r=k;L=0
				for y in s.C(s):
					if s.exchanging or s.phase==Af:r=s.exchanging
					if r and s.phase in(Av,Ae)and s.target!=o:
						L+=1
						if y or L%10==0:yield k;yield from s.Q();continue
					yield y
				yield from s.H();s.phase=D;yield k;s.J=s.D.copy()
				while k:
					yield from(p,)*9;yield k;yield from s.Q()
					if any(s.A(y)for y in s.J):raise Am('scene changed')
			except(AZ,KeyError,Am)as J:
				s.reason=str(J)
				s.retries+=not isinstance(J,Am)
				s.exchanging=p
				for _ in(0,1):
					if s.I[_,6]<.047:yield from s.G(_,A7,AR,.101)
				yield from s.H()

def d(J):
	def N(s):_,r,A=V.split(s);return(_>215)&(r<90),(A>215)&(_<70)
	v,d=N(J[::8]);e,f,t,A=V.boundingRect(I.uint8(v|d))
	if not t:return{}
	i,s=l(e-10,0),l(f*8-10,0);r,u=[U(V.connectedComponentsWithStats(I.uint8(t))[3][1:]+[i+.5,s+.5])for t in N(J[s:(f+A)*8+10,i:e+t+10])];q=I.r_[r,u]
	if B(q)-9:return{}
	w=I.std(q)*I.sqrt(6.75);R=c/(c+w);b=q.mean();return{h:(Ad(W+(b-W)*R,w*R/2),I.angle(r.mean()-b)if B(r)else AR,w*R/1000)}
def K(s):
	s.target=h;J,B,f=s.D[h]
	if B is AR:return
	t=s.reason in(AC,O)or f>2*Al(s.F[:,6]);yield from(n if t else A)(s,J,B,f);yield from s.H();yield k
	if h in s.D and s.D[h][1]is not AR:raise AZ('check layer')
def A(s,q,AF,w):
	AO='cube shifted';t=100;m=q-.3*w*AB(AF)[:,0]
	for H in(0,-.14,.14,-.26,.26,-.4,.4)if s.reason!=An else(-.2,.2,-.33,.33):
		for A in(0,1):
			d=(.5-A)*R;i=AB(d)[:,0];x=AB(-d)@AE(R/2);c=Ag([.31,E+(2*A-1)*.15,S+.115]);n=c+(.49*w+.01265)*i
			try:e,B=AS(1-A,n,x),AS(1-A,n+.063*i,x)
			except AZ:continue
			for _ in(0,R):
				l=AB(AF+_)@AE(H)@A9;X=AB(d+_)@AE(H)@A9
				try:
					b,J=AS(A,m,l),AS(A,c,X)
					for y in(.085,.07,.055,.035,.02,.009):
						try:f=AS(A,m+y*Y,l);break
						except AZ:pass
					else:continue
					o=Q(b[5]-J[5])+.2*Q(b[0])+80*(.085-y)+9*P((m-Ak[A])[:2])
					if o<t:U=A,f,b,J,B,e,AS(A,c-(.115-w/2-.003)*Y,X);t=o
				except AZ:pass
		if t<100:break
	else:raise AZ(O)
	A,f,b,J,B,e,a=U;yield from s.G(A,Av,f,AR,0,h);q,l=_z(A,f);i=_z(A,b)[0]-q
	for r in A1(1,51):
		u=q+i*Ah(r,50);yield from s.G(A,A6,AS(A,u,l))
		if r>10 and s.reason!=AO and P((s.Z(A)-u)[:2])>.071*w:yield from s.G(A,AA,f,AR,28);raise Am(AO)
	yield from s.G(A,A6,AR,AR,8)
	if s.Z(A)[2]-q[2]-i[2]>.025:yield from s.G(A,AA,f,AR,35);raise AZ(AC)
	yield from s.G(A,Af,AR,w-.029,25);yield from s.G(A,AL,f,AR,35)
	if s.F[A,6]<s.I[A,6]+.004:raise AZ('empty grasp')
	yield from s.G(A,AX,J,AR,80);yield from s.G(1-A,Av,B);yield from s.G(1-A,Av,e,AR,35);yield from s.G(1-A,Af,AR,w-.017,25)
	for r in(e,B):r[5]-=R/2+.035
	yield from s.G(1-A,L,e,AR,81);yield from s.G(1-A,A7,AR,.101,16);yield from s.G(1-A,AA,B,AR,35);yield from s.G(1-A,AA,F[1-A]);yield from s.G(A,A6,a,AR,35);yield from s.G(A,A7,AR,.101,16);yield from s.G(A,AA,J,AR,30)
def n(s,i,e,u):
	B=M(I.sin(e)>0);x=[]
	for A in(0,1):
		def n(O,y,t):H=e*(1-O)+(B-.5)*R*O;X=AB(H+(1-A)*R)@AE(R/2)@AB(_)@AE(Q(r)*(1-O))@AB(R*(r<0));a=i*(1-O)+O*Ag([.415,E+.03,i[2]])+y*Y;return AS(B^A,a+(1-2*A)*(.5*u+t)*AB(H)[:,0],X)
		for r in I.outer((.08,.15,.26,.4,.55,.72,.9),[1,-1]).flat:
			for _ in(0,.32,-.32,.58,-.58,.92,-.92,1.27,-1.27):
				try:
					y=Ag([n(0,0,.035),n(0,0,-.002)]+[n(y,.055,-.002)for y in I.linspace(0,1,9)]+[n(1,.002,-.002),n(1,.002,.035)])
					if I.abs(I.diff(y,axis=0)).max()<.72 and y[-3:,5].min()>(-.42,-2.09)[A]:break
				except AZ:pass
			else:continue
			break
		else:raise AZ(An)
		x.append(y)
	k=Ag(x)[::1-2*B].swapaxes(0,1)
	for(A,c)in A3(k[0]):yield from s.G(A,Av,c,.55*u,0,h)
	for(J,H,X)in((Af,1,38),(AL,2,44),(AX,10,186),(L,-3,72),(A6,-2,44),(A7,-1,38)):
		y=k[H].copy()
		if H<0:y[B,5]-=1.65
		s.phase=J;q=s.I[:,:6].copy()
		for f in A1(1,X+1):
			e=Ah(f,X)
			if J==AX:H=Al(7,M(8*e));s.I[:,:6]=k[H+2]+(k[H+3]-k[H+2])*(8*e-H)
			else:s.I[:,:6]=q+(y-q)*e
			yield p
		yield from(p,)*6

def H(s):
	j,G,_=V.split(s);F,i,x,q=V.boundingRect(V.subtract(V.max(G,_),j));r={}
	if not x:return r
	def l(t):return U(Z(I.uint8(t))[:,0]+[F,i])
	j,G,_=V.split(s[i:i+q,F:F+x]);t=(G>j*1.3)&(G>_*1.2)
	if t.any():b=l(t);z,L,J,z=V.connectedComponentsWithStats(I.uint8(t&(G>.8*G[t].max())));u=l((L>0)&(J[L,4]>.035*J[1:,4].max()));(n,X),q=V.minEnclosingCircle(I.column_stack((u.real,u.imag)).astype('f'));d=n+1j*X;O=Al(1,Q(b-W).min()/(Q(d-W)-q));r[y]=Ad(W+(d-W)*O,c*(1-O)),0,q*O*.001
	w=(_>45)&(_>j*2.)&(_>G*1.35)
	if w.any():
		b=l(w);H=I.angle(((b-b.mean())**2).mean())/2;x=b*T(-1j*H);f=I.ptp(x.real);q=I.ptp(x.imag)
		if f>4*q:
			d=(x.real.min()+f/2+1j*(x.imag.min()+q/2))*T(1j*H);O=1-q/(2*c)
			if x.real.mean()<x.real.min()+f/2:H=AM(H+R)
			F=Ad(W+(d-W)*O,.5*q*O);f*=.001*O
			if y not in r or P((F-AB(H)[:,0]*f*.5-r[y][0])[:2])>r[y][2]:r[e]=F,H,f,.001*q*O
	return r
def AO(A,c,X,H,f,p):
	for L in(0,.045,.09,.16,.24,.33):
		for s in(0,.15,-.15,.29,.44,.62,.85,.54):
			e=AB(s*Ao(*(c-Ak[A])[1::-1]))@AE(R/2+L);m=c-X*.5*Ag([1,0,0])+e[:,2]*(L*f*.8-p)
			try:
				b=l(.018,f+.005+S-c[2]);r=[AS(A,m+Y*s,e)for s in(1.42*H,f+.07*H,(b+f)/2,b)]
				if Q(r[0][4])<1.37:return r
			except AZ:pass
	raise AZ('cup reach')
def AW(s,A):H=F[A].copy();H[2:5]=1.5,-1.55,(2*A-1)*.32;yield from s.G(A,AK,H)
def X(s):
	g='regrasp';A2='lost';h='handoff'
	if not all(y in s.D and s.B(y)for y in(y,e)):
		for A in(0,1):yield from AW(s,A)
		yield k;s.J|=s.D;s.D=s.J.copy()
	m,z,j,J=s.D[e];O,i,d=s.D[y];s.target=e;G=I.clip(O[2]-S+.019,.71*j,.82*j);r=w((0,1),key=lambda A:P((m-Ak[A])[:2]))
	for X in A1(4):
		A=r[X//2];X%=2;Z,u,i=m-Ak[A];q=Ao(u,Z);t=Q(AM(z-q))>2;H=AB(q)@AE(-l(0,(_(Z,u)-.47)*4.3))@AB(z-q+R*t)@A9;F=m-(G-.5*j)*H[:,0];t=X or t or Q(H[2,0])>.115 or P((F-O)[:2])<d+.058
		if t:
			F=m.copy()
			if X:F+=H[:,0]*j*.15*I.sign(H[:,0]@(Ak[A]-m))
		F[2]=S+.013
		try:
			a=AS(A,F,H)
			for C in(.105,.075,.042,.023,.014):
				try:f=AS(A,F+C*Y,H);break
				except AZ:pass
			else:continue
			c=Ak[A]+.31*AB(q)[:,0]+Y*(S-Ak[A,2]+l(j*1.94,O[2]-S+.08+.74*j));Ab=AS(A,c,AB(q)@AE(R/2));break
		except AZ:pass
	else:raise AZ(A8)
	s.exchanging=bool(s.reason==h and A!=s.E and P((m-s.L)[:2])<J);Ac=Ae if s.exchanging else Av
	for(D,i)in A3(s.G(A,Ac,f,.055 if s.retries else .044)):
		yield D%10==9
		if D%10==9 and s.A(e)and .92*j<s.D[e][2]<1.08*j:raise Am('moved')
	yield from s.G(A,A6,a,AR,29)
	if s.Z(A)[2]>F[2]+.012:yield from s.G(A,AA,f,AR,25);t=k;F=m+H[:,0]*j*.23*I.sign(H[:,0]@(m-O));F[2]=S+.013;f=AS(A,F+.066*Y,H);yield from s.G(A,Ac,f,.062,24);yield from s.G(A,A6,AS(A,F,H),AR,25)
	yield from s.G(A,Af,AR,0,24);s.exchanging=p;yield from s.G(A,AL,f,AR,32)
	if s.F[A,6]<.001:raise AZ(Ap)
	if not t:
		yield from s.G(A,AX,Ab,AR,70)
		if s.F[A,6]<.001:raise AZ(A2)
		s.target=y
		try:
			while k:
				yield k
				if y not in s.D or P(s.D[y][0]-O)>.8*d:yield from AW(s,1-A);yield k
				if y in s.D:
					o,i,x=s.D[y]
					if Q((o[2]-S)*d-(O[2]-S)*x)<d*x*.25:O,d=o,x
				b,B,v,M=AO(A,O,d,j,G,.0103-s.F[A,6]);yield from s.G(A,Au,b,AR,l(69,54*l(Q(b-s.I[A,:6])),Al(102,72*Q(b[0]-s.I[A,0]))));yield k
				if y not in s.D:break
				o,i,x=s.D[y]
				if P((o-O)[:2])<1.4*d or Q((o[2]-S)*d-(O[2]-S)*x)>d*x*.32:break
				O,d=o,x
				if s.F[A,6]<.001:raise Am(A2)
				yield from s.G(A,AX,Ab,AR,64)
			if s.F[A,6]<.001:raise Am(A2)
			yield from s.G(A,AH,B,AR,36);yield from s.G(A,AH,v,AR,24);yield from s.G(A,AH,M,AR,23);yield from s.G(A,A7,AR,2*s.F[A,6]+.023,25);yield from s.G(A,AA,v,AR,17);yield from s.G(A,AA,b,AR,30);yield from s.H();yield k
			if e in s.D and s.D[e][2]>.8*j:raise Am('fell')
			return
		except AZ:c=Ag([.235,E+(.5-A)*.11,F[2]]);H=A9
	else:
		u=I.copysign(.15,Ak[A,1]-m[1])if s.reason==g else(1-2*A)*.15
		if _(O[0]-.285,O[1]-Ak[A,1]-u)<d+j*.72:u=-u
		c=Ag([.285,u+Ak[A,1],F[2]]);H=AB(Ao(u,.285)+I.sign(AM(z-q))*1.42)@A9
	s.target=e;b=AS(A,c+.09*Y,H);s.exchanging=not t;yield from s.G(A,L if t else h,b,AR,70);yield from s.G(A,'set_down',AS(A,c,H),AR,30);yield from s.G(A,A7,AR,.044,18)
	if not t:s.E,s.L=A,c+(G-.5*j)*H[:,0]
	s.exchanging=p;yield from s.G(A,AA,b,AR,26);raise Am(g if t else h)

def z(F):
	P=V.contourArea;h=F[:,:,0]
	def m(t):return w(V.findContours(I.uint8(h>t),0,1)[0],key=P,reverse=k)
	def N(c):
		u=U(c[:,0]+.5);(n,X),(s,y),q=V.minAreaRect(I.float32([u.real,u.imag]).T)
		if s<y:s,y,q=y,s,q+90
		return n+1j*X,T(1j*q*R/180),s,y,u
	r={};b=m(240);n=m(231)
	if n and(not b or P(n[0])>3*P(b[0])):b=n
	if not b:return r
	g,u,x,z,B=N(b[0])
	if not x:return r
	i,s,t,A=V.boundingRect(b[0]);O=t+A;i,s=l(i-O,0),l(s-O,0);H=U(Z(I.uint8(h[s:s+3*O,i:i+3*O]>205))[:,0]+[i+.5,s+.5]);y=(H-g)/(u*x)
	if y.imag[(Q(y.real)<.43)&(Q(y.imag)<.95)].sum()>0:u=-u
	y=(B-g)/u;K=y.real[y.imag>z/2-.31*x];x=I.ptp(K)
	if not x:return r
	g+=u*(K.max()+K.min()+1j*(z-.52*x))/2;x/=1+.64*x/c;g+=(W-g)*.667*x/c;r[o]=Ad(g,.64*x),I.angle(u),x*.001
	for X in m(66)+m(112):
		s,f,t,A,B=N(X)
		if s.real<=0 or not .18*x<A<.65*x or not t or not .24*t<A<.62*t or Q(s-g)<.7*x or P(X)<.58*P(V.convexHull(X)):continue
		K,p,i,z=V.boundingRect(X)
		if (h[p:p+z,K:K+i]>244).mean()<.035:continue
		y=(B-s)/f
		if (y.real*y.imag**2).sum()>0:f,y=-f,-y
		if y.imag[y.real>.16*t].std()>.28*A:continue
		for q in A1(2):
			y=(B-s)/f
			def j(t):return .5*(Al(t)+l(t))
			d=s+f*(y.real.min()+A*.47+1j*j(y.imag[y.real<-.13*t]));a=s+f*(y.real.max()-t*.07+1j*j(y.imag[y.real>.19*t]));f=(a-d)/Q(a-d)
		d+=(W-d)*A*.42/c;a+=(W-a)*A*.17/c;r[Aq]=Ad(d,.42*A),I.angle(a-d),.001*A,.001*Q(a-d);break
	return r
def Ai(A,c,p):
	f=.36*c+.64*p;m,l=_z(A,f)
	for y in(.095,.055,.025):
		try:n=AS(A,m+y*Y,l)
		except AZ:continue
		if P(n-f)<1.5:return n
	return f
def tick(A,F,f,t,y,s,q,X,p):A2,r,v=s;H=Ai(A,F,t);O,b=_z(A,f);e,i=_z(A,y);j=b.T@(p*AB(q)[:,0]+(S+.17*X-O[2])*Y);u=X*.54+.004;d=Ag([[r,E,s]for r in(-.011,.011)for E in(-u,u)for s in(.011,-.011,-.031,-.051)]+[[0,0,-.07],[0,0,-.106],[0,0,-.15]]);T=[F+s*(H-F)for s in(.2,.4,.6,.8,1)]+[t+s*(H-t)for s in(.8,.6,.4,.2,0)];G=I.vstack([d,j,j*.5]);m=I.vstack([e+G@b.T for y in T for e,b in[_z(A,y)]]);c,n,L=((m-A2)@AB(r)/v).T;w=l(I.minimum.reduce([.62-Q(c),.46-Q(n),.38-L]).max(),I.minimum.reduce([.61-Q(c),.22-Q(n+.36),.67-L]).max(),(S+.006-m[:,2].min())/v);m=I.vstack([e+y*Y+d@i.T for y in(0,.024,.048)]);c,n,L=((m-A2)@AB(r)/v).T;J=I.minimum.reduce([.55-Q(c),.13-Q(n+.36),.55-L]);K=.205-I.sqrt((c+.233)**2+n**2+(L-.073)**2);return 25*l(0,w)+18*l(0,J.max(),K.max())
def AP(h,A2,r,t=AR,c=0,J=0,blocked=p):
	o,AF,z=h[:3];O,H,g=A2;C=O+.233*g*AB(H)[:,0];x=[];m=(o-O)[:2]-.24*g*AB(H-R/2)[:2,0];b=P(m)<1.58*g and not t;W=1 if AB(AF)[:2,0]@m>0 else-1
	for w in(0,1):
		for K in(0,R):
			if t and t[:2]!=(w,K):continue
			F=o+.04*z*AB(AF)[:,0]
			for q in((.17,-.17)[c%3-1:c%3]+(0,-.16,-.29,-.45,-.58,-.67)):
				if t and t[2]!=q:continue
				G=AB(AF+R+J)@AE(R-q)@AB(K);u=.0134*j(q)+.0127*Q(I.sin(q));F[2]=S+u
				try:f=AS(w,F,G);v=AS(w,F+.046*Y,G)
				except AZ:continue
				if f[2]>R:continue
				if b and q*W<.08:
					_=V.Rodrigues(.19*Ag([-m[1],m[0],0])/l(P(m),1e-06))[0]
					try:
						n=AS(w,F+.046*Y,_@G)
						if P(n-f)<1:v=n
					except AZ:pass
				E=15*l(0,Al(1.37,P(m)/g+.12)-P(m-.106*G[:2,2])/g)if b else 0
				if blocked:E+=28*Q(q)
				if not t:x.append((20+Q(q)+E,w,v,f,AR,AR,(K,q)))
				y=w,K,q
				if y not in r:
					r[y]=[]
					for A in(0,-.1,.1,-.24,.24,-.42,.42,-.85,-1.,-1.12,-1.24,-1.36,-1.48,-1.6,-1.72,-1.84,-1.96,-2.12,-2.32,.94,1.05,1.16,1.26,1.37,1.47,1.57,1.67,1.77,1.9,2.1,-2.55,2.4,R):
						d=A+H-R/2;X=AB(d)@AE(R/2+(.16 if K else .068)-q)@AB(K);T=C+.02*Y+(.43*z-u)*AB(d)[:,0]
						try:e=AS(w,T+(.084 if K or Q(A)>.5 or q else .128)*Y,X);L=AS(w,T,X)
						except AZ:continue
						if P(L-e)>1.8:continue
						Z=-.53 if A>.7 else-.16 if A<-.7 else 0;s=Al(5*Q(A),2.9+5*Q(A+1.15),4.5+6*Q(A-1.1));s+=8*l(0,-A-1.5,A-1.35)+4.5*Q(q-Z)+1.25*K;s+=8*l(0,Q(L[4])-1.28,Q(L[5])-1.86,L[3]-1.35,-L[3]-1.08);r[y].append((s,e,L))
				for(i,e,L)in r[y]:x.append((i+E+P(e-v),w,v,f,e,L,(K,q)))
	if not x and not J:
		for p in(.09,-.09,.18,-.18,.29,-.29):
			try:return AP(h,A2,r,t,c,p)
			except AZ:pass
	x.sort(key=lambda A:A[0])
	if not x:raise AZ('unreachable')
	if B(h)==3:return x[0]
	U=I.inf
	for(s,w,v,f,e,L,AD)in x[:24]:
		if s>=U:break
		if e is not AR:s+=tick(w,v,f,e,L,A2,AF,z,h[3])
		if s<U:U,D=s,(s,w,v,f,e,L,AD)
	return D
def end(s):
	AO='bud moved';AC='blocked pickup';s.target=Aq
	def An():return Aq in s.D and o in s.D and .22<s.D[Aq][2]/s.D[o][2]<.44
	if not An():
		s.phase=AK
		for(V,AD)in((1.36,-1.47),(1.6,-1.55)):
			b=s.I[:,:6].copy();F=Ag([0,.05,V,AD,0,0]);X=12+M(32*Q(b-F).max())
			for AV in A1(1,X+1):s.I[:,:6]=b+(F-b)*Ah(AV,X);yield p
			yield k
			if An():break
		s.J=s.D.copy()
	h,A8=s.D[Aq],s.D[o];x,AF,z=h[:3];O,_,t=A8;AT={};U,A,f,Ab,B,v,g=AP(h,A8,AT,c=s.retries,blocked=s.reason==AC and not s.exchanging);r=AR
	if U>5.15 and not s.exchanging:
		AW,AU=f,Ab;u=Ak[A,1]
		for AV,V in[(.21,u+.13*I.sign(x[1]-u)),(.19,E-.11*I.sign(O[1]-E)),(.34,E)]+[(.32,u+s)for s in(-.07,.07)]*(s.reason==AC):
			Ae=Ag([AV,V,S+.016])
			if P((Ae-O)[:2])<1.75*t or s.reason==AC and P((Ae-x)[:2])<t:continue
			for(K,q)in((0,0),(R,0),g):
				for Ap in(0,1,-1,1.8,-1.8,2.55,-2.55):
					i=AB(Ap)@AE(R-q)@AB(K);AG=AB(AF+R)@A9@AB(K);d=x+.04*z*AB(AF)[:,0];d[2]=S+.016
					try:T=[AS(A,Ae+(s+.006*Q(q))*Y,i)for s in(.063,0)];y,L=(AW,AU)if(K,q)==g else[AS(A,d+s*Y,AG)for s in(.056,0)];As=AP((Ae,Ap+R,z),A8,AT)[0]+1.3+.5*P(y-T[0])
					except AZ:continue
					if As<U:U,r,f,Ab=As,T,y,L
	if B is AR and not r:raise AZ('no insertion route')
	if P((x-O)[:2])<1.06*t:
		D,i=_z(A,Ab)
		try:Ab=AS(A,D+.105*t*Y,i)
		except AZ:pass
	yield from s.G(A,Av,f,z+.023,0,Aq);yield k
	if s.A(Aq)and Q(s.D[Aq][2]/z-1)<.23:
		C,d,a=s.D[Aq][:3]
		if P(C-x+.5*(a*AB(d)-z*AB(AF))[:,0])>.42*z:raise Am(AO)
	if 2*s.F[A,6]<z:
		yield from s.G(A,Av,AR,z+.025,15)
		if 2*s.F[A,6]<z:raise AZ('jaw obstructed')
	yield from s.G(A,A6,Ab,AR,27);yield k
	if s.A(Aq)and P(s.D[Aq][0]-x)>1.7*z and Q(s.D[Aq][2]/z-1)<.16:yield from s.G(A,AA,f,AR,22);raise Am(AO)
	def G():return s.Z(A)
	N=G()[2]-_z(A,Ab)[0][2]>.01;yield from s.G(A,Af,AR,.011,26);yield from s.G(A,AL,f,AR,24)
	if s.F[A,6]<l(.005,.27*z):
		if N or P((x-O)[:2])<1.26*t:
			D=x+1.05*z*AB(AF)[:,0];D[2]=S+.016;m=(D-O)[:2];q=P(m)
			if .61*t<q<1.96*t:
				for K in(0,R,R+.24,R-.24,.24,-.24):
					i=AB(AF+K)@A9
					for w in(1.17,.94,.7,.52):
						n=D+I.r_[w*t*m/q,.0]
						if n[0]<.055:continue
						try:d,L,e,Ao=[AS(A,s,i)for s in(D+.052*Y,D,n+.004*Y,n+.063*Y)]
						except AZ:continue
						if P(d-f)<2.1 and P(L-e)<1.4:break
					else:continue
					yield from s.G(A,Av,d,.036,20);yield from s.G(A,A6,L,AR,24)
					if G()[2]>D[2]+.016:break
					yield from s.G(A,Af,AR,.007,17)
					if s.F[A,6]>.002:yield from s.G(A,Au,e,AR,44)
					else:Ao=d
					yield from s.G(A,A7,AR,.058,15);yield from s.G(A,AA,Ao,AR,21);break
			raise AZ(AC)
		raise AZ('retry pickup')
	if r:
		J=(f+r[0])/2;J[1:4]=AS(1,Ag([.26,0,S+.15]),A9)[1:4]
		for y in I.vstack([I.linspace(f,J,7),I.linspace(J,r[0],7)]):
			A0,A2,Ap=(_z(A,y)[0]-O)@AB(_)/t
			if Q(A0)<1.2 and Q(A2+.36)<.9 and Ap<1.28:J[1]-=.25;break
		yield from s.G(A,Au,J,AR,64);yield from s.G(A,Au,r[0],AR,65);yield from s.G(A,A6,r[1],AR,27);s.exchanging=k;yield from s.G(A,A7,AR,.063,23);yield from s.G(A,AA,r[0],AR,25);yield from s.H();yield k;s.J=s.D.copy();yield from end(s);return
	s.exchanging=p;s.target=o;yield k;y=s.F[A];e,i=_z(A,y);V=Ak[A]+AY[A]@AB(y[0])@[.02-.264*j(y[1]),.0036,.1125+.264*I.sin(y[1])];A4=Ad(W,c)-O;AQ=I.linspace(e-.177*i[:,2],V,9)-O
	if o in s.D and s.B(o)and Al(P(I.cross(AQ,A4),axis=1))>.11*P(A4):
		e,L,Aj=s.D[o]
		if Q(Aj/t-1)<.08 and(P(e-O)>.005 or Q(AM(L-_))>.09)or Q(AM(L-_))<.06 and P(e-O)<.005 and Q(Aj/t-1)>.11:
			yield k;Ac=s.D[o]
			if P(Ac[0]-e)<.004 and Q(AM(Ac[1]-L))<.05:s.J[o]=Ac;displaced,A,f,Ab,B,v,g=AP(h,Ac,{},(A,*g),s.retries);O,_,t=Ac
	yield from s.G(A,AX,Ai(A,f,B),AR,75);yield from s.G(A,Au,B,AR,60)
	if s.F[A,6]<l(.005,.27*z):raise AZ('bud slipped')
	x,H=_z(A,v)
	if H[:,2]@AB(_)[:,1]>-.05:
		u=H@AB(-I.sign(H[:,2]@AB(_)[:,0])*.18);C=x-.3*t*I.sign(H[2,0])*(H-u)[:,0]
		try:
			a=AS(A,C,u)
			if P(a-v)<.55:x,H,v=C,u,a
		except AZ:pass
	K=g[0]
	m=H[:,2].copy();m[2]=0;m*=.65*I.clip(.26*z-(.16 if K else .068)*h[3],0,.19*z)/l(P(m),1e-06)if Q(H[2,2])<.29 else 0
	def Z(o,r):return s.G(A,AH,AS(A,x+o,H),AR,r)
	for(e,X)in((.064,31),(.027,23)):
		try:yield from Z(e*Y-m,X)
		except AZ:yield from Z(e*Y,X)
	yield from s.G(A,AH,v,AR,29)
	for L in(.055,-.055,0):
		if G()[2]<x[2]+.007:break
		try:yield from Z(-L*t*AB(_)[:,1],8)
		except AZ:break
	for C in(-1,1):
		if G()[2]<x[2]+.08*t or s.F[A,6]<.26*z:break
		try:
			for(e,L)in((.18,.09),(.015,.055)):yield from Z(t*(e*Y+C*L*AB(_)[:,0]),14)
		except AZ:break
	A0=G();yield from s.G(A,A7,AR,2*s.F[A,6]+.03036,20)
	try:
		n=AS(A,x-.035*H[:,2]+.008*Y,H)
		if P(n-v)<.65:yield from s.G(A,AA,n,AR,22)
	except AZ:pass
	yield from s.G(A,AA,B,AR,26);yield from s.H();yield k;A5=p
	def tick():r,z,u=s.D.get(o,(O,_,t));return Q(u/t-1)<.1 and P(r-O)>.016 and(Q(AM(z-_))<.14 or n and P(r-O)>.36*t and Q(AM(2*(z-_)))<.28)
	while k:
		for(J,n)in A3(rgb(s,O,_,t,z,H,A0,x,A5)):
			if not n and(J%7 or s.phase not in(Av,At)):yield p;continue
			yield k
			if not tick():continue
			yield k
			if tick():
				yield from s.H();yield k
				if o not in s.D:raise AZ('case hidden')
				if tick():O,Ar,t=s.D[o];_+=.5*AM(2*(Ar-_));A5=k
				break
		else:return
def rgb(s,O,H,f,e,F,i,D,C=p):
	def z():
		if Aq in s.D and .6<s.D[Aq][2]/e<1.46:raise AZ('outside case')
	z();r,c,u=s.D.get(o,(O,H,f))
	if Q(u/f-1)<.075 and Q(AM(c-H))<.16 and P(r-O)>.006:O,H,f=r,c,u
	_,t=AB(H)[:,0],AB(H-R/2)[:,0]
	def Z(o,r):return(U(o+.5,r*f)*.001-O[0]-1j*O[1])*T(-1j*H)/f
	J=s.M[:,:,0];c=I.int16(s.M[:,:,2])-J;y=Z(I.argwhere((J>170)&(J<252)&(c>=4)&(c<13))[:,::-1],825)-.233;x=y+.466;x,q=x[Q(x)<.245],y[Q(y)<.245];u=q.mean()-x.mean()if B(q)>B(x)/4>0 else 0;m=y[(Q(y.real)<.21)&(Q(y.imag)<.37)]
	if u and B(m)and m.imag.std()>.218:u=.25j
	y=y[Q(y)<.4];b=B(y)and y.real.mean();y=Z(I.argwhere(J[::4,::4]>=0)[:,::-1]*4,960)
	if C:
		p=J[::4,::4].ravel()
		def N(q):m=p[(Q(y.real)<.31)&(Q(y.imag-q)<.11)];return B(m)and(m>232).mean()
		if N(0)>.56 and l(N(-.14),N(.14))>.88:return
	def G():
		yield from s.H();yield k;z();r=s.M[::4,::4,0].ravel();m=r[(Q(y.real)<.26)&(Q(y.imag)<.125)]
		if B(m)and(m>227).mean()>.7:_=y.imag[(Q(y.real)<.32)&(Q(y.imag)<.55)&(r>244)];return 1+M(B(_)and Q(_.mean()-.02)>.06)
	def AL(r,J=0,l=t):return[AS(A,O+f*(J*_+(e-75 if e!=30 else-9.5)/100*l+(X-22)/100*Y),E)for(e,X)in zip(r[::2],r[1::2])]
	def L(r,i,J=0,l=t,f=AR):
		try:
			for(t,w)in A3(AL(r,J,l)):u={0:Av,B(r)//2-1:AA}.get(t,f)if f else At;yield from s.G(A,u,w,.007,i)
		except AZ:pass
	n=0
	for X in A1(10):
		A,c=X%2,(0,.24,.46,.65,.87)[X//2];E=AB(Ao(*(O-Ak[A])[1::-1]))@AE(R-c);d=b'h=KA%<?('if c else b'h@KD:;A('
		try:*a,j=AL(b'\x9ff\x9c.'+d+b';]')
		except AZ:continue
		if not n and(u.imag>.033 and F[:,2]@_<.31 or Q(u.real)>.11):h=(u.real*_-l(0,u.imag)*t)/Q(u);yield from L(b'pXp=R5M.K\\',21,.233,h,AH)
		elif Q(b)>.14:yield from L(b'\xffl\xff9U4Kk',22,.233,b*_,AH)
		elif i[2]>D[2]+.067*f:yield from L(b'KsK1Ku',25,.233,t,AH)
		for(K,w)in A3(a):yield from s.G(A,At if K else Av,w,.007,23)
		def V():return(s.Z(A)-O)/f
		if .51<V()[2]<.6 and V()@t>-.066:yield from L(b'C[9@="E(:"',18,.195)
		if V()[2]>.57:yield from L(b'"G:3;%',21)
		if V()[2]>.59:yield from L(b'U[.S28>#',18,.12)
		yield from s.G(A,AA,j,AR,28);X=yield from G()
		if X:
			if X==2:yield from L(b'?]H6>&E*?]',24,.18,f=At)
			return
		n+=1;g=P(s.D[o][0]-O)/f
		if n>1 or g>.4:
			if g<.65:
				yield from L(b'\x9ff}PdKV=\x1e5A*;]',23,f=At)
				if(yield from G()):return
			raise AZ('lid not seated')
	raise AZ('lid')

def i(s):
	_,j,G=V.split(s);e=Z(I.uint8(V.max(V.max(_,j),G)-V.min(V.min(_,j),G)>22))
	if e is AR:return{}
	e=e[:,0];_,j,G=s[e[:,1],e[:,0]].T;J=U(e);r={}
	for(K,t,d)in zip(C,((G>j*1.5)&(G>_*2.),(j>G*1.3)&(j>_*2.),(_>j*2.)&(_>G*2.),(j>2.*G)&(_>j)),(G,j,_,_)):
		t&=d>45
		if not t.any():continue
		u,d=J[t],d[t];b=u[d>(.76 if K=='E'else .82)*d.max()];m=c*(1-Q(u-W).min()/Q(b-W).min());u=W+(b-W)*(1-m/c);y=V.convexHull(I.float32([u.real,u.imag]).T);f=V.approxPolyDP(y,V.arcLength(y,k)*.012,k)[:,0];f=f[:,0]+1j*f[:,1];q=I.diff(f,append=f[0])
		if B(q)<3:continue
		w,i=Q(q).argsort()[-2:];H=I.angle(q[i]-q[w]if K==v else q[w]if K=='J'else q[i]);x=u*T(-1j*H);p=(x.real.min()+x.real.max()+1j*(x.imag.min()+x.imag.max()))/2;X=Ad(p*T(1j*H),m/2);x=x-p
		if K==v and x.mean().real>0 or K in'EP'and x.mean().imag<0:H,x=AM(H+R),-x
		r[K]=X,H,x,b.mean()
	return r
def t(K,x):
	r=I.ptp(x.real);q={'J':.09,'P':.22,'E':0,v:-.34}[K]*r
	if K==v:x=x[x.imag<0]
	A=x[Q(x.real-q)<.07*r].imag
	if not B(A):raise AZ('bad grip')
	return Ad(q+1j*(A.min()+A.max())/2,0)-S*Y,.34 if K==v else 0,I.ptp(A)*.001+.017
def Ac(A,c,_,f,p):
	m=c+AB(_)@f;m[2]=l(m[2],S+.0132);q=Ao(*(c-Ak[A])[1::-1])
	for L in(0,.06,.1,.15,.2,.25):
		t=AB(q)@AE(-L)@AB(_+p-q)@A9
		try:n=AS(A,m,t)
		except AZ:continue
		for y in(.084,.055,.032):
			try:return AS(A,m+y*Y,t),n
			except AZ:pass
	raise AZ('pose')
def N(s):
	def z():yield k;s.J=s.D.copy()
	while k:
		for(n,o)in A3(C):
			c,b,q,O=s.D[o];d=Ag([.349,E+.165-.11*n,c[2]])
			if P(d-c)>.016 or Q(b)>.17:break
		else:return
		s.target=o
		if not s.B(o):A=M(c[1]>E);H=F[A].copy();H[2:4]=1.55,-1.55;yield from s.G(A,AK,H);yield from z();c,b,q,O=s.D[o]
		w,u,_=t(o,q);_+=.009*(s.retries>0);e=M(n<2);A=M(c[1]>E)if Q(c[1]-E)>.05 else e
		for y in(AR,)*(A==e)+(0,.7,-.7,1.45,-1.45,2.15,-2.15,R):
			if y is not AR:d[:2]=.188,E
			for K in(u,u+R):
				try:f,L,J,a=Ac(A,c,b,w,K)+Ac(A,d,y or 0,w,K);break
				except AZ:pass
			else:continue
			break
		else:raise AZ('stage')
		for(D,i)in A3(s.G(A,Av,f,_)):
			yield D%10==9
			if D%10==9 and o in s.D and .81*B(q)<B(s.D[o][2])<1.21*B(q)and Q(s.D[o][3]-O)>28 and s.B(o):raise Am('letter moved')
		yield from s.G(A,A6,L,AR,20);yield from s.G(A,Af,AR,0,22);yield from s.G(A,AL,f,AR,24)
		if s.F[A,6]<.001:raise AZ(Ap)
		yield from s.G(A,Au,J,AR,56);yield from s.G(A,A6,a,AR,22);yield from s.G(A,A7,AR,_,15);s.exchanging=y is not AR;yield from s.G(A,AA,J,AR,20);yield from s.H();yield from z();s.exchanging=p
```

</details>

[YAM mesh license](scenes/LICENSE)

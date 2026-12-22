#!/usr/bin/env python3
"""Séance 11 — Comparaison LQR, MPC linéaire et mode glissant.
Dépendances : numpy, scipy, matplotlib.
Exemples :
    python mpc_mode_glissant.py --mode mpc
    python mpc_mode_glissant.py --mode smc
    python mpc_mode_glissant.py --mode lqr
"""
import argparse
import time
import numpy as np
from scipy.linalg import solve_discrete_are, solve_continuous_are, expm
from scipy.optimize import minimize, Bounds, LinearConstraint
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle

G, L, DT, DUREE = 9.81, 0.15, 0.001, 8.0
Q = np.diag([4., 2., 100., 1.])
R = np.array([[1.]])
A = np.array([[0,1,0,0],[0,0,0,0],[0,0,0,1],[0,0,G/L,0]], float)
B = np.array([[0],[1],[0],[-1/L]], float)
P = solve_continuous_are(A,B,Q,R)
K = np.linalg.solve(R,B.T@P).ravel()

def saturation(u, lim):
    return float(np.clip(u,-lim,lim))

class MPC:
    """MPC à horizon glissant : QP condensé résolu avec SLSQP."""
    def __init__(self, ts, horizon, amax, theta_max):
        self.N, self.amax, self.theta_max = horizon, amax, theta_max
        # Discrétisation exacte du modèle linéaire sous maintien d'ordre zéro.
        aug = np.zeros((5,5))
        aug[:4,:4], aug[:4,4:] = A,B
        em = expm(aug*ts)
        ad, bd = em[:4,:4], em[:4,4:]
        qd, rd = Q*ts, R*ts
        terminal = solve_discrete_are(ad,bd,qd,rd)
        self.F = np.vstack([np.linalg.matrix_power(ad,i+1) for i in range(horizon)])
        self.G = np.zeros((4*horizon,horizon))
        for i in range(horizon):
            for j in range(i+1):
                self.G[4*i:4*i+4,j] = (np.linalg.matrix_power(ad,i-j)@bd).ravel()
        W = np.kron(np.eye(horizon),qd)
        W[-4:,-4:] = terminal
        self.H = 2*(self.G.T@W@self.G + rd[0,0]*np.eye(horizon))
        self.M = 2*self.G.T@W@self.F
        self.Ftheta = self.F[2::4]
        self.Gtheta = self.G[2::4]
        self.bounds = Bounds(-amax*np.ones(horizon),amax*np.ones(horizon))
        self.warm = np.zeros(horizon)
        self.echecs = 0

    def commande(self,e):
        lin = self.M@e
        open_angle = self.Ftheta@e
        constraint = LinearConstraint(self.Gtheta,
                    -self.theta_max-open_angle, self.theta_max-open_angle)
        def cost(u): return .5*u@self.H@u + lin@u
        def jac(u): return self.H@u+lin
        result = minimize(cost,self.warm,jac=jac,method="SLSQP",
                          bounds=self.bounds,constraints=[constraint],
                          options={"maxiter":80,"ftol":1e-8})
        if result.success and np.all(np.isfinite(result.x)):
            self.warm = np.r_[result.x[1:],result.x[-1]]
            return float(result.x[0]),False
        # Repli expérimental explicite, non une garantie de sécurité.
        self.echecs += 1
        self.warm[:] = 0
        return float(-K@e),True

def smc(e, phi, gain, pur=False):
    """s=K e (surface issue de B^T P) ; f,g du pendule non linéaire."""
    _,v,theta,omega=e
    c=K
    sliding=float(c@e)
    f=np.array([v,0.,omega,G/L*np.sin(theta)])
    b=np.array([0.,1.,0.,-np.cos(theta)/L])
    cb=float(c@b)
    if abs(cb)<1e-6:
        return float(-K@e),sliding,True
    equiv=-float(c@f)/cb
    switching=-gain*np.sign(cb)*(np.sign(sliding) if pur else np.clip(sliding/phi,-1,1))
    return float(equiv+switching),sliding,False

def simuler(mode, xref, theta0, v0, amax, theta_max, ts, horizon, phi, gain, biais, debut, pur=False):
    step=round(ts/DT)
    if step<1 or abs(step*DT-ts)>1e-10:
        raise ValueError("Ts doit être un multiple de 1 ms")
    ctrl=MPC(ts,horizon,amax,np.radians(theta_max)) if mode=="mpc" else None
    Z=np.array([0.,v0,np.radians(theta0),0.])
    ref=np.array([xref,0.,0.,0.])
    history=[]
    durations=[]
    demand=0.; failure=False
    for i in range(round(DUREE/DT)+1):
        t=i*DT
        e=Z-ref
        if i%step==0:
            start=time.perf_counter()
            if mode=="mpc":
                demand,failure=ctrl.commande(e)
            elif mode=="smc":
                demand,_,failure=smc(e,phi,gain,pur)
            else:
                demand,failure=float(-K@e),False
            durations.append(time.perf_counter()-start)
        # Biais inconnu du contrôleur ; accélération physique saturée.
        disturbance=-biais if t>=debut else 0.
        a=saturation(demand+disturbance,amax)
        x,v,theta,omega=Z
        s=float(K@e)
        history.append((t,x,v,theta,omega,demand,a,s,float(failure)))
        if abs(theta)>=np.pi/2 or i==round(DUREE/DT): break
        omega+=(G*np.sin(theta)-a*np.cos(theta))/L*DT
        theta+=omega*DT
        v+=a*DT
        x+=v*DT
        Z=np.array([x,v,theta,omega])
    return np.array(history).T, np.array(durations), ctrl.echecs if ctrl else 0

def visualiser(data, mode, xref, amax, theta_max, phi, animer=True, fps=60):
    t,x,v,theta,omega,commande,a,s,fail=data
    angle=np.degrees(theta)
    sature=np.abs(a)>=amax-1e-9
    fig=plt.figure(figsize=(13,9),layout="constrained")
    fig.suptitle(f"STM32 — Séance 11 | {mode.upper()} · Position cible = {xref:g} m", fontsize=16,fontweight="bold")
    gs=fig.add_gridspec(5,2,width_ratios=[1.05,1.2])
    ax_robot=fig.add_subplot(gs[:,0])
    axes=[fig.add_subplot(gs[i,1]) for i in range(5)]
    courbes=[
        (x,"Position (m)","#0891b2"),(v,"Vitesse (m/s)","#9333ea"),
        (angle,"Angle (°)","#2563eb"),
        (s if mode=="smc" else omega,"Surface s" if mode=="smc" else "Vitesse ang. (rad/s)","#ea580c"),
        (commande,"Accélération (m/s²)","#059669")]
    marqueurs=[]
    for i,(ax,(y,label,couleur)) in enumerate(zip(axes,courbes)):
        ax.plot(t,y,color=couleur,lw=2,label="Demandée" if i==4 else "État")
        ax.axhline(xref if i==0 else 0,color="#64748b",lw=.8,ls="--",label="Consigne" if i==0 else None)
        ax.set_ylabel(label)
        ax.set_xlim(0,max(t[-1],DT))
        ax.grid(alpha=.2)
        ax.fill_between(t,0,1,where=sature,transform=ax.get_xaxis_transform(),color="#f59e0b",alpha=.16,lw=0)
        ax.fill_between(t,0,1,where=fail.astype(bool),transform=ax.get_xaxis_transform(),color="#ef4444",alpha=.15,lw=0)
        curseur=ax.axvline(0,color="#475569",lw=1,ls=":")
        point,=ax.plot([0],[y[0]],"o",color=couleur,ms=6)
        marqueurs.append((curseur,point,y))
    axes[0].legend(loc="best",fontsize=8)
    if mode=="mpc":
        axes[2].axhline(theta_max,color="#dc2626",ls="--",lw=1,label="Contraintes prédites")
        axes[2].axhline(-theta_max,color="#dc2626",ls="--",lw=1)
        axes[2].legend(loc="best",fontsize=8)
    if mode=="smc":
        axes[3].axhspan(-phi,phi,color="#16a34a",alpha=.12,label="Couche limite")
        axes[3].legend(loc="best",fontsize=8)
    axes[4].plot(t,a,":",color="#0f172a",lw=1.5,label="Réelle")
    axes[4].axhline(amax,color="#dc2626",ls="--",lw=1,label="Limites")
    axes[4].axhline(-amax,color="#dc2626",ls="--",lw=1)
    axes[4].legend(loc="best",ncol=3,fontsize=8)
    axes[-1].set_xlabel("Temps (s)")
    # Géométrie simplifiée du robot : pivot au centre de la roue,
    # centre de gravité à une distance L du pivot.
    r = 0.028
    y_pivot = r
    # Caméra embarquée : la base reste centrée ; des repères du sol
    # défilent selon la position absolue, affichée en temps réel.
    x_cg = L * np.sin(theta)
    y_cg = y_pivot + L * np.cos(theta)
    ax_robot.set_aspect("equal", adjustable="box")
    ax_robot.set_xlim(-0.22, 0.22)
    ax_robot.set_ylim(-0.04, y_pivot + L + 0.17)
    ax_robot.axhline(0, color="#64748b", lw=2)
    ax_robot.set_xlabel("Position relative à la base (m)")
    ax_robot.set_ylabel("Hauteur (m)")
    ax_robot.set_title("Vue latérale · caméra de suivi")
    ax_robot.grid(alpha=0.15)
    sol, = ax_robot.plot([], [], "|", color="#64748b", ms=11)
    fig.text(0.02, 0.015, "Espace : pause / reprise · orange : limite actionneur · rouge : repli", fontsize=9)

    roue = Circle((x[0], y_pivot), r, fc="#334155", ec="#0f172a", lw=1.5)
    ax_robot.add_patch(roue)
    moyeu = Circle((x[0], y_pivot), 0.008, fc="#cbd5e1", ec="none", zorder=5)
    ax_robot.add_patch(moyeu)
    rayon, = ax_robot.plot([], [], color="#cbd5e1", lw=2, zorder=4)
    tige, = ax_robot.plot([], [], lw=7, color="#64748b", solid_capstyle="round", zorder=3)
    masse, = ax_robot.plot([], [], "o", color="#f59e0b", ms=13, zorder=6)
    verticale, = ax_robot.plot([], [], "--", color="#94a3b8", lw=1)
    fleche = ax_robot.annotate("", xy=(0, 0), xytext=(0, 0),
        arrowprops=dict(arrowstyle="->", color="#059669", lw=2.5))
    info = ax_robot.text(0.02, 0.98, "", transform=ax_robot.transAxes,
                         va="top", fontsize=10,
                         bbox=dict(boxstyle="round,pad=0.4", fc="white",
                                   ec="#cbd5e1", alpha=0.91))

    # Échantillonnage de l'animation indépendant de la simulation (1 ms).
    # À 60 i/s, les indices avancent alternativement de 16 ou 17 pas.
    indices = np.unique(np.rint(
        np.arange(0, t[-1], 1.0 / fps) / DT
    ).astype(int).clip(0, len(t) - 1)).tolist()
    if not indices or indices[-1] != len(t) - 1:
        indices.append(len(t) - 1)

    # Le blitting ne redessine que les objets mobiles.
    artistes = [roue, moyeu, rayon, tige, masse, verticale, fleche, info, sol]
    for curseur, point, _ in marqueurs:
        artistes.extend([curseur, point])
    amplitude = max(np.max(np.abs(a)), 1e-9)

    def actualiser(i):
        roue.center = (0, y_pivot)
        marques = np.arange(-0.30, 0.35, 0.05) - (x[i] % 0.05)
        sol.set_data(marques, np.zeros_like(marques))
        moyeu.center = roue.center
        # Roulement sans glissement (hypothèse visuelle).
        rotation = -(x[i] - x[0]) / r
        rayon.set_data([0, r * np.cos(rotation)],
                       [y_pivot, y_pivot + r * np.sin(rotation)])
        tige.set_data([0, x_cg[i]], [y_pivot, y_cg[i]])
        masse.set_data([x_cg[i]], [y_cg[i]])
        verticale.set_data([0, 0], [y_pivot, y_pivot + L])
        # Flèche à l'échelle de la commande sur l'ensemble de l'essai.
        fleche.set_position((0, y_pivot + 0.045))
        fleche.xy = (0.055 * a[i] / amplitude, y_pivot + 0.045)
        fleche.set_visible(abs(a[i]) > 1e-8)
        info.set_text(f"t = {t[i]:.3f} s\n"
                      f"Angle : {angle[i]:+.2f}°\n"
                      f"Position cible : {xref:+.2f} m\n"
                      f"Commande : {commande[i]:+.2f} m/s²\n"
                      f"a réelle : {a[i]:+.2f} m/s²\n"
                      f"État : {'REPLI' if fail[i] else 'SATURÉ' if sature[i] else 'NORMAL'}\n"
                      f"x : {x[i]*100:+.1f} cm\n"
                      f"v : {v[i]:+.2f} m/s")
        for curseur, point, y in marqueurs:
            curseur.set_xdata([t[i], t[i]])
            point.set_data([t[i]], [y[i]])
        return artistes

    actualiser(0)
    animation = None
    if animer:
        # Repli automatique si le backend graphique ne supporte pas le blitting.
        animation = FuncAnimation(
            fig, actualiser, frames=indices, init_func=lambda: actualiser(0),
            interval=1000.0 / fps, repeat=True, repeat_delay=800,
            blit=fig.canvas.supports_blit, cache_frame_data=False
        )
        pause = False

        def clavier(event):
            nonlocal pause
            if event.key == " ":
                if pause:
                    animation.resume()
                else:
                    animation.pause()
                pause = not pause

        fig.canvas.mpl_connect("key_press_event", clavier)
    else:
        actualiser(len(t) - 1)

    return fig, animation, actualiser

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode",choices=["mpc","smc","lqr"],default="mpc")
    p.add_argument("--x-ref",type=float,default=0.)
    p.add_argument("--angle-init",type=float,default=5.)
    p.add_argument("--v0",type=float,default=0.)
    p.add_argument("--amax",type=float,default=1.5)
    p.add_argument("--angle-max",type=float,default=12.)
    p.add_argument("--ts",type=float,default=.02)
    p.add_argument("--horizon",type=int,default=40)
    p.add_argument("--phi",type=float,default=.1)
    p.add_argument("--gain",type=float,default=.65)
    p.add_argument("--pur",action="store_true",help="SMC : signe discontinu au lieu de la couche limite")
    p.add_argument("--biais",type=float,default=0.)
    p.add_argument("--debut",type=float,default=1.)
    p.add_argument("--fps",type=int,default=60)
    p.add_argument("--sans-animation",action="store_true")
    args=p.parse_args()
    numbers=(args.x_ref,args.angle_init,args.v0,args.amax,args.angle_max,args.ts,args.phi,args.gain,args.biais,args.debut)
    if not all(np.isfinite(v) for v in numbers) or not (args.amax>0 and 0<args.angle_max<90 and abs(args.angle_init)<90 and .001<=args.ts<=.1 and abs(round(args.ts/DT)*DT-args.ts)<1e-10 and 3<=args.horizon<=100 and args.phi>0 and args.gain>0 and args.debut>=0 and 15<=args.fps<=120):
        p.error("Paramètres hors limites (Ts multiple de 1 ms entre 1 et 100 ms).")
    d,times,failures=simuler(args.mode,args.x_ref,args.angle_init,args.v0,args.amax,args.angle_max,args.ts,args.horizon,args.phi,args.gain,args.biais,args.debut,args.pur)
    t,x,v,theta,omega,u,a,s,fail=d
    print(f"Mode            : {args.mode.upper()}")
    print(f"Ts commande     : {args.ts*1000:.1f} ms")
    if args.mode=="mpc": print(f"Horizon         : {args.horizon*args.ts:.3f} s ({args.horizon} pas)")
    print(f"Position finale : {x[-1]:+.6f} m (cible {args.x_ref:+g})")
    print(f"Vitesse finale  : {v[-1]:+.6f} m/s")
    print(f"Angle final     : {np.degrees(theta[-1]):+.6f} deg")
    print(f"Angle max       : {np.max(np.abs(np.degrees(theta))):.3f} deg")
    print(f"Durée à la limite actionneur : {np.count_nonzero(np.abs(a[:-1])>=args.amax-1e-9)*DT:.3f} s")
    print(f"Replis solveur  : {failures}")
    print(f"Temps calcul PC : médiane {np.median(times)*1000:.3f} ms | max {np.max(times)*1000:.3f} ms")
    if abs(theta[-1])>=np.pi/2: print(f"Chute à t={t[-1]:.3f} s")
    fig,anim,_=visualiser(d,args.mode,args.x_ref,args.amax,args.angle_max,args.phi,not args.sans_animation,args.fps)
    plt.show()

if __name__=="__main__":
    main()

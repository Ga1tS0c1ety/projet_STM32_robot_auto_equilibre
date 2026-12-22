#!/usr/bin/env python3
"""Séance 11 — Retour d'état LQR à quatre états.
Dépendances : numpy, scipy, matplotlib.

Exemples :
    python correcteur_lqr.py
    python correcteur_lqr.py --angle-init 0 --v0 0.48
    python correcteur_lqr.py --angle-init 0 --x-ref 0.5
"""
import argparse
import numpy as np
from scipy.linalg import solve_continuous_are
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle

G, L = 9.81, 0.15
DT, DUREE = 0.001, 8.0
Q_DEFAUT = (4, 2, 100, 1)
R_DEFAUT = 1.0

# Ordre des états : position (m), vitesse (m/s), angle (rad), omega (rad/s).
A = np.array([[0, 1, 0, 0],
              [0, 0, 0, 0],
              [0, 0, 0, 1],
              [0, 0, G/L, 0]], dtype=float)
B = np.array([[0], [1], [0], [-1/L]], dtype=float)

def dimensionner(q, r):
    Q = np.diag(q)
    R = np.array([[r]])
    C = np.column_stack([np.linalg.matrix_power(A, i) @ B for i in range(4)])
    rang = np.linalg.matrix_rank(C)
    if rang != 4:
        raise ValueError("Système non complètement commandable.")
    # CARE : dimensionnement continu sur le modèle linéarisé.
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P).ravel()
    poles = np.linalg.eigvals(A - B @ K.reshape(1, -1))
    return K, P, poles, rang

def simuler(K, x0, v0, angle_init, xref, amax):
    # Consigne d'équilibre fixe : (xref, 0, 0, 0).
    # LQR continu appliqué numériquement à 1 ms.
    Z = np.array([x0, v0, np.radians(angle_init), 0.0], dtype=float)
    Zref = np.array([xref, 0, 0, 0], dtype=float)
    historique = []
    for k in range(round(DUREE/DT) + 1):
        x, v, theta, omega = Z
        commande = -float(K @ (Z - Zref))
        a = float(np.clip(commande, -amax, amax))
        historique.append((k * DT, x, v, theta, omega, commande, a))
        if abs(theta) >= np.pi/2 or k == round(DUREE/DT):
            break
        # Plant non linéaire : seule la synthèse du gain utilise A, B.
        alpha = (G*np.sin(theta)-a*np.cos(theta))/L
        omega += alpha*DT
        theta += omega*DT
        v += a*DT
        x += v*DT
        Z = np.array([x, v, theta, omega])
    return np.array(historique).T

def visualiser(data, xref, amax, animer=True, fps=60):
    t, x, v, theta, omega, commande, a = data
    angle = np.degrees(theta)
    sature = np.abs(commande) > amax
    fig = plt.figure(figsize=(13, 9), layout="constrained")
    fig.suptitle("STM32 — Séance 11 | LQR : quatre états", fontsize=16, fontweight="bold")
    gs = fig.add_gridspec(5, 2, width_ratios=[1.05, 1.2])
    ax_robot = fig.add_subplot(gs[:, 0])
    axes = [fig.add_subplot(gs[i, 1]) for i in range(5)]
    courbes = [(x, "Position (m)", "#0891b2"),
               (v, "Vitesse (m/s)", "#9333ea"),
               (angle, "Angle (°)", "#2563eb"),
               (omega, "Vitesse ang. (rad/s)", "#ea580c"),
               (commande, "Accélération (m/s²)", "#059669")]
    marqueurs = []
    for idx, (ax, (y, label, couleur)) in enumerate(zip(axes, courbes)):
        ax.plot(t, y, color=couleur, lw=2, label="Demandée" if idx==4 else "État")
        ax.axhline(xref if idx==0 else 0, color="#64748b", lw=1, ls="--",
                   label="Consigne" if idx==0 else None)
        ax.set_ylabel(label)
        ax.set_xlim(0, max(t[-1], DT))
        ax.grid(alpha=0.2)
        ax.fill_between(t, 0, 1, where=sature,
                        transform=ax.get_xaxis_transform(),
                        color="#f59e0b", alpha=0.16, linewidth=0)
        curseur = ax.axvline(0, color="#475569", lw=1, ls=":")
        point, = ax.plot([t[0]], [y[0]], "o", color=couleur, ms=6)
        marqueurs.append((curseur, point, y))
    axes[0].legend(loc="best", fontsize=8)
    axes[4].plot(t, a, ":", color="#0f172a", lw=1.5, label="Réelle")
    axes[4].axhline(amax, color="#dc2626", ls="--", lw=1, label="Limites")
    axes[4].axhline(-amax, color="#dc2626", ls="--", lw=1)
    axes[4].legend(loc="best", ncol=3, fontsize=8)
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
    fig.text(0.02, 0.015, "Espace : pause / reprise · zones orange : saturation", fontsize=9)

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
                      f"État : {'SATURÉ' if sature[i] else 'NORMAL'}\n"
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--q", nargs=4, type=float, default=Q_DEFAUT, metavar=("X","V","THETA","OMEGA"))
    parser.add_argument("--r", type=float, default=R_DEFAUT)
    parser.add_argument("--x0", type=float, default=0.0)
    parser.add_argument("--v0", type=float, default=0.0)
    parser.add_argument("--angle-init", type=float, default=5.0)
    parser.add_argument("--x-ref", type=float, default=0.0)
    parser.add_argument("--amax", type=float, default=1.5)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--sans-animation", action="store_true")
    args = parser.parse_args()
    if not all(np.isfinite(val) for val in (*args.q,args.r,args.x0,args.v0,args.angle_init,args.x_ref,args.amax)):
        parser.error("Les paramètres doivent être finis.")
    if any(v<=0 for v in args.q) or args.r<=0 or args.amax<=0 or abs(args.angle_init)>=90 or not 15<=args.fps<=120:
        parser.error("Q, R, amax doivent être positifs ; angle initial entre -90 et 90 ; FPS entre 15 et 120.")
    K, P, poles, rang = dimensionner(args.q, args.r)
    print("Rang de commandabilité :", rang, "/ 4")
    print("Q =", np.diag(args.q))
    print("R =", args.r)
    print("K =", K)
    print("Pôles en boucle fermée (linéaire, continu) :", poles)
    data = simuler(K, args.x0,args.v0,args.angle_init,args.x_ref,args.amax)
    t,x,v,theta,omega,commande,a = data
    print(f"Position finale   : {x[-1]:+.6f} m (cible {args.x_ref:+.3f} m)")
    print(f"Vitesse finale    : {v[-1]:+.6f} m/s")
    print(f"Angle final       : {np.degrees(theta[-1]):+.6f} deg")
    print(f"Vitesse ang. fin  : {omega[-1]:+.6f} rad/s")
    print(f"Angle max absolu  : {np.max(np.abs(np.degrees(theta))):.3f} deg")
    print(f"Durée saturée     : {np.count_nonzero(np.abs(commande[:-1])>args.amax)*DT:.3f} s")
    if abs(theta[-1]) >= np.pi/2:
        print(f"Chute à t={t[-1]:.3f} s")
    fig, animation, _ = visualiser(data,args.x_ref,args.amax,not args.sans_animation,args.fps)
    plt.show()

if __name__ == "__main__":
    main()

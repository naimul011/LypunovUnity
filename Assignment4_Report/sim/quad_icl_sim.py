"""
EE 7500 Assignment 4 - Adaptive / integral-concurrent-learning (ICL) control of a
quadrotor with an unknown total mass (vehicle + payload).

Model (reduced-order translational dynamics of Lee, Leok, McClamroch, CDC 2010,
written here with the z axis pointing up):
    p_dot = v
    m v_dot = u - m g e3 (+ d(t))          u = f R e3  (thrust vector, the input)
    m = 4.34 kg (source value), g = 9.81 m/s^2.
Attitude loop assumed fast enough to realise the commanded thrust direction.

Unknown: m (scalar).  Measured: p, v.  No acceleration is used anywhere.

Controller (same for all cases, baseline has gamma = 0):
    e = p - p_d,   r = e_dot + alpha e
    Y = p_d_ddot - alpha e_dot + g e3          (regressor, 3x1)
    u = Y m_hat - K r - k_e e
    m_hat_dot = gamma [ -Y^T r + k_cl * sum_i Yi^T (Ui - Yi m_hat) ]   (ICL)
ICL data from the integral of the dynamics over a window Delta:
    m [ v(t) - v(t-Delta) + g e3 Delta ] = int_{t-Delta}^t u dtau
    => Yi = v(t)-v(t-Delta)+g e3 Delta ,  Ui = int u.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os, json

OUT = os.path.join(os.path.dirname(__file__), "..", "figures")
os.makedirs(OUT, exist_ok=True)

g = 9.81
M_TRUE = 4.34          # Lee et al. 2010
M_HAT0 = 2.5           # initial / nominal guess (kg)
E3 = np.array([0.0, 0.0, 1.0])

# gains
ALPHA, K, KE = 1.5, 8.0, 6.0
GAMMA = 0.4
KCL = 0.05
DELTA = 0.5            # ICL window (s)
N_STACK = 20
REC_DT = 0.2           # record a candidate data point every 0.2 s
DT = 1e-3
T_END = 40.0


def ref(t):
    w = 0.5
    p = np.array([3*np.cos(w*t), 3*np.sin(w*t), 2 + 0.5*np.sin(2*w*t)])
    v = np.array([-3*w*np.sin(w*t), 3*w*np.cos(w*t), 0.5*2*w*np.cos(2*w*t)])
    a = np.array([-3*w*w*np.cos(w*t), -3*w*w*np.sin(w*t), -0.5*4*w*w*np.sin(2*w*t)])
    return p, v, a


def simulate(mode, mass_jump=None, purge=False, noise=0.0, seed=0):
    """mode: 'baseline' | 'gradient' | 'icl'."""
    rng = np.random.default_rng(seed)
    n = int(T_END/DT)
    p, v, _ = ref(0.0)
    p = p + np.array([0.5, -0.5, -0.5])   # initial offset
    v = v.copy()
    m_hat = M_HAT0
    gam = 0.0 if mode == "baseline" else GAMMA
    use_cl = mode == "icl"

    win = int(DELTA/DT)
    v_hist = np.zeros((win+1, 3)); u_int_hist = np.zeros((win+1, 3))
    u_int = np.zeros(3)
    stackY, stackU = [], []
    rec_every = int(REC_DT/DT)
    purge_timer = 0.0

    log = {k: [] for k in ["t", "e", "m_hat", "m", "u", "stack", "p", "pd"]}
    for k in range(n):
        t = k*DT
        m = M_TRUE + (mass_jump[1] if (mass_jump and t >= mass_jump[0]) else 0.0)
        pd, vd, ad = ref(t)
        pm = p + noise*rng.standard_normal(3)
        vm = v + noise*rng.standard_normal(3)
        e = pm - pd; ed = vm - vd; r = ed + ALPHA*e
        Y = ad - ALPHA*ed + g*E3
        u = Y*m_hat - K*r - KE*e

        # ICL bookkeeping (ring buffer of measured v and running integral of u)
        idx = k % (win+1)
        v_hist[idx] = vm; u_int_hist[idx] = u_int
        if use_cl and k >= win and k % rec_every == 0:
            old = (k - win) % (win+1)
            Yi = vm - v_hist[old] + g*E3*DELTA
            Ui = u_int - u_int_hist[old]
            if len(stackY) < N_STACK:
                stackY.append(Yi); stackU.append(Ui)
            else:
                # singular-value-maximising rule (scalar case: keep largest |Yi|^2)
                j = int(np.argmin([y @ y for y in stackY]))
                if Yi @ Yi > stackY[j] @ stackY[j]:
                    stackY[j] = Yi; stackU[j] = Ui
            if purge:
                m_inst = (Yi @ Ui)/(Yi @ Yi)
                if abs(m_inst - m_hat) > 0.3:
                    purge_timer += REC_DT
                    if purge_timer >= 0.6:
                        stackY, stackU = [Yi], [Ui]; purge_timer = 0.0
                else:
                    purge_timer = 0.0

        cl = 0.0
        if use_cl and stackY:
            cl = KCL*sum(y @ (uu - y*m_hat) for y, uu in zip(stackY, stackU))
        m_hat += DT*gam*(-(Y @ r) + cl)

        # plant (semi-implicit Euler at 1 kHz)
        a = (u - m*g*E3)/m
        v = v + DT*a
        p = p + DT*v
        u_int = u_int + DT*u

        if k % 10 == 0:
            log["t"].append(t); log["e"].append(np.linalg.norm(p-pd))
            log["m_hat"].append(m_hat); log["m"].append(m)
            log["u"].append(np.linalg.norm(u)); log["stack"].append(len(stackY))
            log["p"].append(p.copy()); log["pd"].append(pd.copy())
    return {k: np.array(vv) for k, vv in log.items()}


def rms(log, t0, t1):
    s = (log["t"] >= t0) & (log["t"] < t1)
    return float(np.sqrt(np.mean(log["e"][s]**2)))


def main():
    C = {"baseline": "#888888", "gradient": "#1f77b4", "icl": "#d62728", "icl_purge": "#2ca02c"}
    L = {"baseline": "Baseline PD + fixed $\\hat m$", "gradient": "Gradient adaptive (Lyapunov)",
         "icl": "Gradient + ICL", "icl_purge": "Gradient + ICL with stack purge"}
    metrics = {}

    # ---------------- Part 3: nominal ----------------
    P3 = {m: simulate(m) for m in ["baseline", "gradient", "icl"]}
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.0))
    for k, lg in P3.items():
        ax[0].semilogy(lg["t"], lg["e"], color=C[k], label=L[k], lw=1.3)
        ax[1].plot(lg["t"], lg["m_hat"], color=C[k], lw=1.3)
    ax[1].plot(P3["icl"]["t"], P3["icl"]["m"], "k--", lw=1, label="true $m$")
    ax[0].set(xlabel="t (s)", ylabel="$\\|p-p_d\\|$ (m)", title="Tracking error", ylim=(1e-3, 3))
    ax[1].set(xlabel="t (s)", ylabel="$\\hat m$ (kg)", title="Mass estimate")
    ax[0].legend(fontsize=7); ax[1].legend(fontsize=7)
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "part3_nominal.png"), dpi=200)
    metrics["part3"] = {k: {"rms_10_40": rms(lg, 10, 40), "m_hat_final": float(lg["m_hat"][-1]),
                             "t_m_within_2pct": float(next((t for t, mh in zip(lg["t"], lg["m_hat"])
                                  if np.all(np.abs(lg["m_hat"][lg["t"] >= t] - M_TRUE) < 0.02*M_TRUE)), np.nan))}
                        for k, lg in P3.items()}

    # ---------------- Part 4: payload attached at t = 20 s ----------------
    jump = (20.0, 1.0)
    P4 = {"baseline": simulate("baseline", jump), "gradient": simulate("gradient", jump),
          "icl": simulate("icl", jump), "icl_purge": simulate("icl", jump, purge=True)}
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.0))
    for k, lg in P4.items():
        ax[0].semilogy(lg["t"], lg["e"], color=C[k], label=L[k], lw=1.3)
        ax[1].plot(lg["t"], lg["m_hat"], color=C[k], lw=1.3)
    ax[1].plot(P4["icl"]["t"], P4["icl"]["m"], "k--", lw=1, label="true $m(t)$")
    for a in ax: a.axvline(20, color="k", lw=.6, ls=":"); a.grid(alpha=.3)
    ax[0].set(xlabel="t (s)", ylabel="$\\|p-p_d\\|$ (m)", title="Tracking error (payload +1 kg at t=20 s)", ylim=(1e-3, 3))
    ax[1].set(xlabel="t (s)", ylabel="$\\hat m$ (kg)", title="Mass estimate")
    ax[0].legend(fontsize=7); ax[1].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "part4_payload.png"), dpi=200)
    metrics["part4"] = {k: {"rms_25_40": rms(lg, 25, 40), "m_hat_final": float(lg["m_hat"][-1])}
                        for k, lg in P4.items()}

    # ---------------- extra results: trajectory and thrust ----------------
    fig, ax = plt.subplots(1, 3, figsize=(10, 3.0))
    pdl = P3["icl"]["pd"]
    ax[0].plot(pdl[:, 0], pdl[:, 1], "k--", lw=1, label="reference")
    for k in ["baseline", "icl"]:
        ax[0].plot(P3[k]["p"][:, 0], P3[k]["p"][:, 1], color=C[k], lw=1.1, label=L[k])
    ax[0].set(xlabel="x (m)", ylabel="y (m)", title="Top view (Part 3)"); ax[0].axis("equal")
    ax[1].plot(P3["icl"]["t"], pdl[:, 2], "k--", lw=1, label="reference")
    for k in ["baseline", "icl"]:
        ax[1].plot(P3[k]["t"], P3[k]["p"][:, 2], color=C[k], lw=1.1)
    ax[1].set(xlabel="t (s)", ylabel="z (m)", title="Altitude (Part 3)")
    for k in ["baseline", "gradient", "icl", "icl_purge"]:
        ax[2].plot(P4[k]["t"], P4[k]["u"], color=C[k], lw=1.0, label=L[k])
    ax[2].axvline(20, color="k", lw=.6, ls=":")
    ax[2].set(xlabel="t (s)", ylabel="$\|u\|$ (N)", title="Thrust magnitude (Part 4)")
    ax[0].legend(fontsize=6, loc="lower left"); ax[2].legend(fontsize=6)
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "results_traj_thrust.png"), dpi=200)
    metrics["peak_thrust_N"] = {k: float(np.max(P4[k]["u"][P4[k]["t"] > 1.0])) for k in P4}

    # sanity checks
    # (1) exact mass known, no adaptation -> error decays to ~0 (limiting case)
    global M_HAT0
    keep = M_HAT0; M_HAT0 = M_TRUE
    lg = simulate("baseline"); metrics["check_exact_mass_rms_10_40"] = rms(lg, 10, 40)
    M_HAT0 = keep
    # (2) baseline steady offset: (K alpha + k_e) e_z = -(m - m_hat) g
    metrics["check_baseline_offset_pred"] = (M_TRUE - M_HAT0)*g/(K*ALPHA + KE)
    print(json.dumps(metrics, indent=2))
    json.dump(metrics, open(os.path.join(OUT, "metrics.json"), "w"), indent=2)


if __name__ == "__main__":
    main()

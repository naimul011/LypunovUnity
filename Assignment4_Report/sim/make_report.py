"""Builds Assignment4_Report.docx from the simulation metrics and figures."""
import json, os
from docx import Document
from docx.shared import Pt, Inches, Cm
from docx.enum.text import WD_ALIGN_PARAGRAPH

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "figures")
M = json.load(open(os.path.join(FIG, "metrics.json")))
p3, p4 = M["part3"], M["part4"]

doc = Document()
for s in doc.sections:
    s.left_margin = s.right_margin = Cm(1.9)
    s.top_margin = s.bottom_margin = Cm(1.6)
st = doc.styles["Normal"]; st.font.name = "Calibri"; st.font.size = Pt(10.5)
st.paragraph_format.space_after = Pt(3)


def H(text, size=12):
    p = doc.add_paragraph(); r = p.add_run(text); r.bold = True; r.font.size = Pt(size)
    p.paragraph_format.space_before = Pt(6); p.paragraph_format.space_after = Pt(2)


def P(text, italic=False):
    p = doc.add_paragraph()
    # **bold** markup
    parts = text.split("**")
    for i, part in enumerate(parts):
        r = p.add_run(part); r.bold = (i % 2 == 1); r.italic = italic
    return p


def EQ(text):
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(text); r.font.name = "Cambria Math"; r.font.size = Pt(10.5)
    p.paragraph_format.space_after = Pt(2)


t = doc.add_paragraph(); t.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = t.add_run("EE 7500 Assignment 4 (Mini Project)\nAdaptive Tracking of a Quadrotor with Unknown Payload Mass using "
              "Integral Concurrent Learning"); r.bold = True; r.font.size = Pt(13)
t2 = doc.add_paragraph("Naimul Haque · Fall 2026"); t2.alignment = WD_ALIGN_PARAGRAPH.CENTER

# ---------------- Part 1 ----------------
H("Part 1 — Problem")
P("**System.** A quadrotor UAV that picks up a payload from a robotic arm. I use the reduced-order translational "
  "dynamics of the quadrotor model of Lee, Leok and McClamroch [1], with the attitude loop assumed fast so that the "
  "thrust vector u = f R e₃ is the control input. With the z axis pointing up,")
EQ("ṗ = v,        m v̇ = u − m g e₃,        p, v ∈ ℝ³")
P("with the source values m = 4.34 kg (vehicle), g = 9.81 m/s², J = diag(0.0820, 0.0845, 0.1377) kg·m², arm length "
  "d = 0.315 m, c_τf = 8.004×10⁻⁴ m (J, d, c_τf belong to the attitude/rotor model and are not needed in the reduced "
  "model). The total mass m = vehicle + payload is **unknown** in the application, because the drone carries payloads "
  "of unknown weight (here handed over by an SO-101 robot arm).")
P("**Objective.** Track the smooth reference p_d(t) = [3cos(0.5t), 3sin(0.5t), 2 + 0.5sin(t)]ᵀ m and estimate m. "
  "**Measured:** position p and velocity v (e.g. motion capture or GPS/INS). **Unknown:** the constant θ = m. "
  "**Not used:** acceleration v̇. The initial estimate is m̂(0) = 2.5 kg and p(0) − p_d(0) = [0.5, −0.5, −0.5]ᵀ m.")

# ---------------- Part 2 ----------------
H("Part 2 — Design")
P("Define e = p − p_d and the filtered error r = ė + αe. Then m ṙ = u − Y m, with the measurable regressor")
EQ("Y(t) = p̈_d − α ė + g e₃  ∈ ℝ³.")
P("**Controller:**  u = Y m̂ − K r − k_e e.  The closed loop is  m ṙ = −Y m̃ − K r − k_e e,  with m̃ = m − m̂.")
P("**Integral concurrent learning (ICL) data.** Integrating the dynamics over a window Δ removes the acceleration:")
EQ("m·𝒴ᵢ = 𝒰ᵢ,     𝒴ᵢ = v(tᵢ) − v(tᵢ − Δ) + g e₃ Δ,     𝒰ᵢ = ∫_{tᵢ−Δ}^{tᵢ} u(τ) dτ.")
P("A history stack of N = 20 pairs is recorded every 0.2 s and kept with the singular-value-maximising rule "
  "(a new point replaces the weakest one only if it increases Σ‖𝒴ᵢ‖²).")
P("**Adaptation law (gradient term from the Lyapunov function + ICL term):**")
EQ("dm̂/dt = γ [ −Yᵀ r + k_cl Σᵢ 𝒴ᵢᵀ (𝒰ᵢ − 𝒴ᵢ m̂) ]")
P("Gains: α = 1.5 s⁻¹, K = 8 N·s/m, k_e = 6 N/m, γ = 0.4, k_cl = 0.05, Δ = 0.5 s. With "
  "V = ½ m rᵀr + ½ k_e eᵀe + (1/2γ) m̃², the derivative along the closed loop is "
  "V̇ = −rᵀK r − α k_e ‖e‖² − k_cl (Σ‖𝒴ᵢ‖²) m̃² ≤ 0.")
P("**Supporting result.** For γ only (k_cl = 0): the Lyapunov-based adaptive tracking theorem (Barbalat/LaSalle–"
  "Yoshizawa): all signals bounded and e, r → 0. With ICL: the ICL theorem of Parikh, Kamalapurkar and Dixon [2] "
  "(concurrent learning, Chowdhary and Johnson [3]): once the stack satisfies λ_min(Σ𝒴ᵢᵀ𝒴ᵢ) ≥ λ̲ > 0 (finite "
  "excitation), e, r and m̃ converge exponentially. Assumptions and whether they hold:")
rows = [
    ("A1  Dynamics linear in the unknown parameter (m ṙ = u − Y m)", "Holds exactly."),
    ("A2  Unknown parameter constant", "Holds in Part 3; violated on purpose in Part 4."),
    ("A3  p, v measured exactly; v̇ not needed", "Holds in simulation (ideal sensors)."),
    ("A4  p_d, ṗ_d, p̈_d known and bounded", "Holds (smooth closed reference)."),
    ("A5  Finite excitation of the stack (ICL)", "Holds: every 𝒴ᵢ contains gΔe₃, so Σ‖𝒴ᵢ‖² ≈ N(gΔ)² ≈ 481 > 0 even at hover."),
    ("A6  Thrust vector realised exactly, no saturation, no disturbance", "Approximation: reduced-order model with an ideal attitude loop "
     "and no thrust limit."),
]
tb = doc.add_table(rows=0, cols=2); tb.style = "Light Grid Accent 1"
for a, b in rows:
    c = tb.add_row().cells; c[0].text = a; c[1].text = b
    for cell in c:
        for pp in cell.paragraphs:
            for rr in pp.runs: rr.font.size = Pt(9)
tb.columns[0].width = Inches(3.6)

# ---------------- Part 3 ----------------
H("Part 3 — Results")
P("Simulation: semi-implicit Euler, 1 kHz, 40 s (Python; the same controller runs in the Unity demo). "
  "**Baseline (no course method):** the same PD + feed-forward law with the fixed guess m̂ = 2.5 kg (γ = 0).")
doc.add_picture(os.path.join(FIG, "part3_nominal.png"), width=Inches(6.6))
b, gr, ic = p3["baseline"], p3["gradient"], p3["icl"]
P(f"RMS tracking error for t ∈ [10, 40] s: baseline **{b['rms_10_40']:.3f} m**, gradient **{gr['rms_10_40']*1000:.1f} mm**, "
  f"gradient + ICL **{ic['rms_10_40']*1000:.1f} mm**. m̂ enters and stays within 2 % of m after "
  f"{gr['t_m_within_2pct']:.2f} s (gradient) and {ic['t_m_within_2pct']:.2f} s (ICL), final m̂ = {ic['m_hat_final']:.3f} kg. "
  f"The baseline has a persistent ≈1 m altitude offset: in steady state (Kα + k_e) e_z = −(m − m̂) g, so "
  f"e_z = −1.84·9.81/18 = −{M['check_baseline_offset_pred']:.2f} m, which matches the simulation. The 1.7 mm floor of the "
  "adaptive laws is the integration error of the 1 kHz zero-order hold: the same floor appears when the true mass "
  "is given to the baseline. Because gravity excites the mass at all times, the gradient law already converges "
  "here. ICL removes the overshoot and oscillation of m̂ and gives exponential convergence that does not depend on "
  "the trajectory.")

# ---------------- Part 4 ----------------
H("Part 4 — Robustness: payload attached in flight")
P("**Change:** at t = 20 s the robot arm attaches a 1 kg payload, so m jumps from 4.34 to 5.34 kg. This "
  "**violates A2** (constant unknown parameter). Everything else is unchanged. A fourth design adds a simple fix: "
  "if the mass implied by the newest data point, (𝒴ᵢᵀ𝒰ᵢ)/(𝒴ᵢᵀ𝒴ᵢ), differs from m̂ by more than 0.3 kg for 0.6 s, "
  "the stack is purged and refilled.")
doc.add_picture(os.path.join(FIG, "part4_payload.png"), width=Inches(6.6))
P(f"RMS error for t ∈ [25, 40] s: baseline {p4['baseline']['rms_25_40']:.2f} m (the offset grows to ≈1.5 m), gradient "
  f"{p4['gradient']['rms_25_40']*1000:.1f} mm, **ICL without purge {p4['icl']['rms_25_40']:.2f} m**, ICL with purge "
  f"{p4['icl_purge']['rms_25_40']*1000:.1f} mm. Final m̂: gradient {p4['gradient']['m_hat_final']:.2f} kg, ICL "
  f"{p4['icl']['m_hat_final']:.2f} kg, ICL + purge {p4['icl_purge']['m_hat_final']:.2f} kg (true 5.34 kg). "
  "Compared with Part 3, the gradient law recovers within about 4 s because its excitation (gravity) is persistent. "
  "Plain ICL now does worse than the gradient law: its stack still holds data from the 4.34 kg vehicle, and the "
  "max-singular-value rule rarely replaces it, so the ICL term pulls m̂ back toward the old mass. The result is "
  "a biased estimate and a 0.1–0.4 m tracking error that decays only as stale points are slowly replaced. "
  "Purging the stack when the residual is inconsistent restores Part 3 performance. Memory makes ICL fast "
  "for constant parameters and fragile when they jump, so a data-validity check is needed in practice.")

P("**Interactive demonstration (bonus).** Unity 6 demo with the VoodooPlay drone and the ArmLink SO-101 arm "
  "(github.com/naimul011/LypunovUnity; Windows .exe included, WebGL build option for the browser). A start menu "
  "chooses the drone project, which runs the controller above with live plots of ‖e‖ and m̂, or a robot-arm "
  "pick-and-place project with a per-joint Lyapunov adaptive law for the unknown load. In the drone project you can "
  "switch controllers (1/2/3), have the arm hand over a payload (L) or drop it (U), toggle the purge (P) and a "
  "wind gust (W). Seven camera views are available (orbit, chase, top, side, onboard, cinematic, front).")

H("References", 11)
for ref in [
    "[1] T. Lee, M. Leok, N. H. McClamroch, “Geometric tracking control of a quadrotor UAV on SE(3),” in Proc. 49th IEEE "
    "Conf. Decision and Control (CDC), Atlanta, GA, 2010, pp. 5420–5425.",
    "[2] A. Parikh, R. Kamalapurkar, W. E. Dixon, “Integral concurrent learning: Adaptive control with parameter "
    "convergence using finite excitation,” Int. J. Adaptive Control and Signal Processing, vol. 33, no. 12, "
    "pp. 1775–1787, 2019.",
    "[3] G. Chowdhary, E. Johnson, “Concurrent learning for convergence in adaptive control without persistency of "
    "excitation,” in Proc. 49th IEEE CDC, 2010, pp. 3674–3679.",
]:
    p = doc.add_paragraph(ref); p.runs[0].font.size = Pt(9)

# ---------------- AI statement ----------------
doc.add_page_break()
H("AI Use Statement")
P("**What I used AI for.** I used Claude Code (Anthropic) to import the drone and robot-arm assets into my Unity project "
  "and fix a compile error in the arm asset, and to write the Unity scripts (simulation, controller, arm IK, HUD) and "
  "the Python simulation that produced the figures. It also drafted the text of Parts 1–4. I chose the system, the "
  "method and the Part 4 experiment, and I edited the text. [Edit this paragraph so it matches what you did.]")
P("**How I checked the results.** (i) Limiting case: with the true mass given to the non-adaptive controller, the error "
  f"falls to the same {M['check_exact_mass_rms_10_40']*1000:.1f} mm numerical floor as the adaptive laws. (ii) Hand "
  f"computation: the baseline's steady altitude offset (m − m̂)g/(Kα + k_e) = {M['check_baseline_offset_pred']:.3f} m "
  f"matches the simulated {p3['baseline']['rms_10_40']:.3f} m RMS. (iii) I checked by hand that V̇ ≤ 0 for the stated "
  "law and that the integral identity m𝒴ᵢ = 𝒰ᵢ holds exactly in simulation (m̂ → 4.340 kg). "
  "(iv) The Unity implementation of the same law converges to the same m̂ = 4.34 kg. [Add your own checks.]")
P("**What I can now do on my own.** Write a quadrotor's translational dynamics in linear-in-parameter form, derive a "
  "Lyapunov-based adaptation law, build an acceleration-free ICL regressor, and explain why stale history-stack "
  "data breaks ICL when a parameter jumps. [Edit.]")
H("Prompts used for the interactive demonstration", 11)
P("“Please complete the project mentioned in assignment4.pdf in the Unity project I am currently working on. I just "
  "downloaded two new assets, a drone and a robot arm; find them, edit the sample scene and finish the project.”",
  italic=True)
for extra in ["“Make a menu to choose either the drone or the robot-arm project, add more options and keyboard shortcuts "
              "to change the camera angle and view.”",
              "“The robot action is not realistic.” / “Joints are not working properly.”",
              "“Build the .exe and push it to github.com/naimul011/LypunovUnity; write the report (name: Naimul Haque).”"]:
    P(extra, italic=True)

out = os.path.join(HERE, "..", "Assignment4_Report.docx")
doc.save(out)
print("saved", os.path.abspath(out))

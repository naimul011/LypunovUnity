using System.Collections.Generic;
using UnityEngine;

namespace Assignment4
{
    public enum ControllerMode { Baseline = 0, Gradient = 1, GradientICL = 2 }

    /// <summary>
    /// Quadrotor translational dynamics (Lee, Leok &amp; McClamroch, CDC 2010; m = 4.34 kg)
    /// with an unknown total mass, controlled by
    ///   u = Y m_hat - K r - k_e e,   r = e_dot + alpha e,   Y = pd_ddot - alpha e_dot - g_vec
    ///   m_hat_dot = gamma [ -Y^T r + k_cl * sum_i Yi^T (Ui - Yi m_hat) ]      (integral CL)
    /// Unity world frame: y is up. The simulation is integrated here, not by PhysX,
    /// at a fixed internal step so it matches the Python report simulation.
    /// </summary>
    public class AdaptiveQuadController : MonoBehaviour
    {
        [Header("Plant (Lee et al. 2010)")]
        public float vehicleMass = 4.34f;
        public float g = 9.81f;

        [Header("Controller")]
        public ControllerMode mode = ControllerMode.GradientICL;
        public float initialMassEstimate = 2.5f;
        public float alpha = 1.5f, K = 8f, ke = 6f;
        public float gamma = 0.4f;
        public float kcl = 0.05f;
        public float iclWindow = 0.5f;
        public int stackSize = 20;
        public float recordPeriod = 0.2f;
        public bool purgeStaleData = true;
        public float purgeThreshold = 0.3f;

        [Header("Reference trajectory (relative to 'center')")]
        public Transform center;
        public float radius = 3f, height = 2f, heightAmp = 0.5f, omega = 0.5f;
        public float blendTime = 4f;

        [Header("Disturbance (robustness demo)")]
        public bool wind = false;
        public float windAmplitude = 6f;

        [Header("Visual")]
        public Transform visual;          // rotated to the commanded thrust direction
        public float attitudeRate = 8f;

        [Header("Simulation")]
        public float simDt = 0.002f;
        public float timeScale = 1f;

        // --- state (read by HUD / loader) ---
        public float payloadMass { get; private set; }
        public float TrueMass => vehicleMass + payloadMass;
        public float MassEstimate => mHat;
        public float TrackingError => (p - pd).magnitude;
        public int StackCount => stackY.Count;
        public float SimTime => t;
        public Vector3 Position => p;
        public Vector3 Velocity => v;
        public Vector3 DesiredPosition => pd;
        public Vector3 Thrust => u;
        public bool HoldReached => holdTarget && blendTau >= 1f && TrackingError < 0.15f;

        Vector3 p, v, u, pd, vd, ad;
        float mHat, t;
        Vector3 holdPoint;
        bool holdTarget;
        float blendTau;          // 0 = trajectory, 1 = hold point (progress of the blend)

        // ICL buffers
        int win;
        Vector3[] vHist, uIntHist;
        Vector3 uInt;
        long step;
        int recEvery;
        readonly List<Vector3> stackY = new List<Vector3>();
        readonly List<Vector3> stackU = new List<Vector3>();
        float purgeTimer;
        float accumulator;

        // logs for the HUD (one sample every 0.05 s)
        public const int LogLength = 600;
        public readonly Queue<Vector3> log = new Queue<Vector3>(); // (|e|, m_hat, m)
        float logTimer;

        void Start() { ResetSim(); }

        public void ResetSim()
        {
            t = 0f; step = 0; accumulator = 0f;
            payloadMass = 0f;
            mHat = initialMassEstimate;
            holdTarget = false; blendTau = 0f;
            Reference(0f, out pd, out vd, out ad);
            p = pd + new Vector3(0.5f, -0.5f, -0.5f);
            v = vd;
            u = Vector3.zero;
            win = Mathf.Max(1, Mathf.RoundToInt(iclWindow / simDt));
            vHist = new Vector3[win + 1];
            uIntHist = new Vector3[win + 1];
            uInt = Vector3.zero;
            recEvery = Mathf.Max(1, Mathf.RoundToInt(recordPeriod / simDt));
            stackY.Clear(); stackU.Clear();
            purgeTimer = 0f;
            log.Clear();
            transform.position = p;
        }

        public void SetMode(ControllerMode m)
        {
            mode = m;
            if (m != ControllerMode.GradientICL) { stackY.Clear(); stackU.Clear(); }
        }

        public void ResetEstimate()
        {
            mHat = initialMassEstimate;
            stackY.Clear(); stackU.Clear();
        }

        public void AddPayload(float kg) { payloadMass += kg; }
        public void RemovePayload(float kg) { payloadMass = Mathf.Max(0f, payloadMass - kg); }

        /// <summary>Fly smoothly to a hover point (true) or back onto the trajectory (false).</summary>
        public void SetHold(bool hold, Vector3 point)
        {
            holdTarget = hold;
            if (hold) holdPoint = point;
        }

        Vector3 C => center ? center.position : Vector3.zero;

        void Trajectory(float time, out Vector3 pos, out Vector3 vel, out Vector3 acc)
        {
            float w = omega, c = Mathf.Cos(w * time), s = Mathf.Sin(w * time);
            float c2 = Mathf.Cos(2 * w * time), s2 = Mathf.Sin(2 * w * time);
            pos = C + new Vector3(radius * c, height + heightAmp * s2, radius * s);
            vel = new Vector3(-radius * w * s, heightAmp * 2 * w * c2, radius * w * c);
            acc = new Vector3(-radius * w * w * c, -heightAmp * 4 * w * w * s2, -radius * w * w * s);
        }

        void Reference(float time, out Vector3 pos, out Vector3 vel, out Vector3 acc)
        {
            Trajectory(time, out var pt, out var vt, out var at);
            // smoothstep blend between the trajectory and the hold point
            float tau = blendTau;
            float s = tau * tau * (3 - 2 * tau);
            float dir = holdTarget ? 1f : -1f;
            bool moving = (holdTarget && tau < 1f) || (!holdTarget && tau > 0f);
            float sd = moving ? dir * 6f * tau * (1 - tau) / blendTime : 0f;
            float sdd = moving ? (6f - 12f * tau) / (blendTime * blendTime) : 0f;
            Vector3 dp = holdPoint - pt;
            pos = pt + s * dp;
            vel = (1 - s) * vt + sd * dp;
            acc = (1 - s) * at - 2 * sd * vt + sdd * dp;
        }

        void Update()
        {
            accumulator += Mathf.Min(Time.deltaTime, 0.05f) * timeScale;
            while (accumulator >= simDt)
            {
                StepSim(simDt);
                accumulator -= simDt;
            }

            transform.position = p;
            if (visual)
            {
                Vector3 up = u.sqrMagnitude > 1e-6f ? u.normalized : Vector3.up;
                Vector3 fwd = Vector3.ProjectOnPlane(vd.sqrMagnitude > 0.01f ? vd : visual.forward, up);
                if (fwd.sqrMagnitude < 1e-6f) fwd = Vector3.ProjectOnPlane(Vector3.forward, up);
                Quaternion target = Quaternion.LookRotation(fwd.normalized, up);
                visual.rotation = Quaternion.Slerp(visual.rotation, target, 1f - Mathf.Exp(-attitudeRate * Time.deltaTime));
            }
        }

        void StepSim(float dt)
        {
            // advance the blend between trajectory and hold point
            blendTau = Mathf.Clamp01(blendTau + (holdTarget ? dt : -dt) / blendTime);

            Reference(t, out pd, out vd, out ad);
            Vector3 gVec = new Vector3(0, -g, 0);
            Vector3 e = p - pd, ed = v - vd, r = ed + alpha * e;
            Vector3 Y = ad - alpha * ed - gVec;
            u = Y * mHat - K * r - ke * e;

            // ---- integral concurrent learning data ----
            int idx = (int)(step % (win + 1));
            vHist[idx] = v; uIntHist[idx] = uInt;
            if (mode == ControllerMode.GradientICL && step >= win && step % recEvery == 0)
            {
                int old = (int)((step - win) % (win + 1));
                Vector3 Yi = v - vHist[old] - gVec * iclWindow;
                Vector3 Ui = uInt - uIntHist[old];
                if (stackY.Count < stackSize) { stackY.Add(Yi); stackU.Add(Ui); }
                else
                {
                    int j = 0; float minN = float.MaxValue;
                    for (int i = 0; i < stackY.Count; i++)
                    {
                        float n = stackY[i].sqrMagnitude;
                        if (n < minN) { minN = n; j = i; }
                    }
                    if (Yi.sqrMagnitude > minN) { stackY[j] = Yi; stackU[j] = Ui; }
                }
                if (purgeStaleData)
                {
                    float mInst = Vector3.Dot(Yi, Ui) / Mathf.Max(1e-6f, Yi.sqrMagnitude);
                    if (Mathf.Abs(mInst - mHat) > purgeThreshold)
                    {
                        purgeTimer += recordPeriod;
                        if (purgeTimer >= 0.6f)
                        {
                            stackY.Clear(); stackU.Clear();
                            stackY.Add(Yi); stackU.Add(Ui);
                            purgeTimer = 0f;
                        }
                    }
                    else purgeTimer = 0f;
                }
            }

            float gam = mode == ControllerMode.Baseline ? 0f : gamma;
            float cl = 0f;
            if (mode == ControllerMode.GradientICL)
                for (int i = 0; i < stackY.Count; i++)
                    cl += Vector3.Dot(stackY[i], stackU[i] - stackY[i] * mHat);
            mHat += dt * gam * (-Vector3.Dot(Y, r) + kcl * cl);

            // ---- plant ----
            float m = TrueMass;
            Vector3 d = wind ? new Vector3(windAmplitude * (0.7f + 0.3f * Mathf.Sin(1.3f * t)), 0f,
                                           0.5f * windAmplitude * Mathf.Sin(0.7f * t)) : Vector3.zero;
            Vector3 a = (u + d) / m + gVec;
            v += dt * a;
            p += dt * v;
            uInt += dt * u;
            t += dt; step++;

            logTimer += dt;
            if (logTimer >= 0.05f)
            {
                logTimer = 0f;
                log.Enqueue(new Vector3((p - pd).magnitude, mHat, m));
                while (log.Count > LogLength) log.Dequeue();
            }
        }

        void OnDrawGizmos()
        {
            if (!Application.isPlaying) return;
            Gizmos.color = Color.cyan; Gizmos.DrawWireSphere(pd, 0.1f);
        }
    }
}

using System.Collections.Generic;
using UnityEngine;

namespace Assignment4
{
    public enum ArmControllerMode { Baseline = 0, Adaptive = 1 }

    /// <summary>
    /// Robot-arm project: adaptive joint-space tracking for the ArmLink SO-101 doing pick-and-place
    /// with a box of unknown mass.
    ///
    /// Reduced decoupled joint model (per joint i, q = joint angle about its axis a_i):
    ///     J_i q''_i + b_i q'_i = tau_i + m h_i(q)
    ///     h_i(q) = g ((p_jaw - p_i) x (-y)) . a_i      (gravity torque of the load at the jaw, per kg)
    /// m = gripper + box mass (unknown), J_i, b_i unknown.
    /// Controller (per joint):
    ///     e = q - q_d,  r = e' + alpha e,  q''_r = q''_d - alpha e'
    ///     tau_i = J^_i q''_r,i + b^_i q'_i - m^ h_i - k_i r_i
    ///     J^'_i = -gJ q''_r,i r_i,   b^'_i = -gB q'_i r_i,   m^' = gM sum_i h_i r_i
    /// so V = 1/2 sum J_i r_i^2 + 1/2 theta~^T Gamma^-1 theta~ is non-increasing.
    ///
    /// Motion: joint-space quintic segments between IK keyframes (like servo trajectories), top-down
    /// grasps, the jaw opens/closes, a grasp only succeeds if the jaw is really at the box, and a released box
    /// falls onto the table and stays where it lands.
    /// </summary>
    public class ArmAdaptiveController : MonoBehaviour
    {
        public Transform armRoot;
        public Transform boxA, boxB;          // the two places (box-centre height on the table)
        public GameObject box;                // the payload box
        public Transform desiredTipMarker;

        [Header("True plant (simulation)")]
        public float[] J = { 0.40f, 0.60f, 0.30f, 0.08f };
        public float[] B = { 0.50f, 0.80f, 0.40f, 0.10f };
        public float gripperMass = 0.3f;
        public float boxMass = 1.0f;
        public float g = 9.81f;
        public bool jointDisturbance = false;
        public float disturbanceAmp = 2f;

        [Header("Controller")]
        public ArmControllerMode mode = ArmControllerMode.Adaptive;
        public float alpha = 4f;
        public float[] k = { 6f, 10f, 6f, 2f };
        public float gammaJ = 0.5f, gammaB = 0.5f, gammaM = 0.3f;
        public float initialMassEstimate = 0.3f;     // knows only the gripper
        public float initialParamScale = 0.5f;       // J^, b^ start at this fraction of the truth

        [Header("Motion")]
        public float segmentTime = 1.6f;
        public float dwellTime = 0.5f;
        public float timeScale = 1f;
        public float simDt = 0.002f;
        public float graspTolerance = 0.06f;         // m: jaw must be this close to the grasp point

        // ----- public state for HUD -----
        public float TrueLoad => gripperMass + (holding ? boxMass : 0f);
        public float LoadEstimate => mHat;
        public float JointErrorNorm { get; private set; }
        public float TipError { get; private set; }
        public float SimTime => t;
        public bool Holding => holding;
        public string PhaseName { get; private set; } = "";
        public int Missed { get; private set; }
        public float[] JHat => jHat;
        public float[] BHat => bHat;
        public Transform Hand => rig ? rig.Hand : null;
        public const int LogLength = 600;
        public readonly Queue<Vector3> log = new Queue<Vector3>(); // (|e| deg, m^, m)

        // ----- internals -----
        SO101Rig rig;
        readonly float[] q = new float[4], qd = new float[4], jHat = new float[4], bHat = new float[4];
        float mHat, t, accumulator, logTimer;
        bool holding;
        float boxFallV;
        float tableY;                         // box-centre height when resting on the table
        bool toB = true;                      // next delivery goes to B
        float jaw = 1f, jawTarget = 1f;

        struct Seg { public float[] from, to; public float dur; public string name; public int evt; public float jaw; }
        readonly List<Seg> plan = new List<Seg>();
        int segIdx; float segT;
        float[] home;

        void Start()
        {
            rig = SO101Rig.Get(armRoot);
            if (!rig) { enabled = false; return; }
            tableY = boxA.position.y;
            ResetSim();
        }

        void OnEnable() { if (rig) ResetSim(); }

        void OnDisable()
        {
            if (rig) { rig.ApplyRest(); rig.SetJaw(0f); }
            if (box && holding) { box.transform.SetParent(transform, true); holding = false; }
        }

        public void SetMode(ArmControllerMode m) { mode = m; }

        public void ResetEstimate()
        {
            mHat = initialMassEstimate;
            for (int i = 0; i < 4; i++) { jHat[i] = initialParamScale * J[i]; bHat[i] = initialParamScale * B[i]; }
        }

        public void ResetSim()
        {
            if (!rig) return;
            t = 0; accumulator = 0; logTimer = 0; Missed = 0;
            ResetEstimate();
            holding = false; boxFallV = 0; toB = true;
            if (box)
            {
                box.transform.SetParent(transform, true);
                box.transform.SetPositionAndRotation(boxA.position, Quaternion.identity);
            }
            home = rig.Home(boxA.position - rig.BasePos);
            for (int i = 0; i < 4; i++) { q[i] = home[i]; qd[i] = 0; }
            log.Clear();
            BuildCycle();
            rig.Apply(q);
        }

        /// <summary>Plan one pick-and-place cycle from the box's actual position to the other place.</summary>
        void BuildCycle()
        {
            plan.Clear(); segIdx = 0; segT = 0;
            float bh = box ? box.transform.lossyScale.y : 0.15f;
            Vector3 pick = box ? box.transform.position : boxA.position;
            Vector3 place = (toB ? boxB : boxA).position;
            float above = bh * 1.5f + 0.12f;
            Vector3 gripOff = Vector3.up * bh * 0.15f;
            float[] start = (float[])q.Clone();
            float[] abovePick = rig.Solve(pick + Vector3.up * above, Vector3.down, start);
            float[] atPick = rig.Solve(pick + gripOff, Vector3.down, abovePick);
            float[] abovePlace = rig.Solve(place + Vector3.up * above, Vector3.down, abovePick);
            float[] atPlace = rig.Solve(place + gripOff + Vector3.up * 0.01f, Vector3.down, abovePlace);
            float[] homeN = rig.Home(place - rig.BasePos);
            rig.Apply(q);
            float T = segmentTime, W = dwellTime;
            string P = toB ? "A" : "B", Q = toB ? "B" : "A";
            void S(float[] f, float[] to, float d, string n, float jw, int e = 0) => plan.Add(new Seg { from = f, to = to, dur = d, name = n, evt = e, jaw = jw });
            S(start, abovePick, T, "approach " + P, 1f);
            S(abovePick, atPick, T * 0.6f, "descend", 1f);
            S(atPick, atPick, W, "close jaw", 0f, 1);
            S(atPick, abovePick, T * 0.6f, "lift", 0f);
            S(abovePick, abovePlace, T * 1.2f, "carry to " + Q, 0f);
            S(abovePlace, atPlace, T * 0.6f, "lower", 0f);
            S(atPlace, atPlace, W, "open jaw", 1f, 2);
            S(atPlace, abovePlace, T * 0.6f, "retreat", 1f);
            S(abovePlace, homeN, T, "home", 0.3f);
            S(homeN, homeN, W, "wait", 0.3f, 3);
        }

        // quintic blend s(tau) with zero velocity/acceleration at both ends
        static void Quintic(float tau, out float s, out float sd, out float sdd)
        {
            float t2 = tau * tau, t3 = t2 * tau;
            s = t3 * (10 - 15 * tau + 6 * t2);
            sd = 30 * t2 * (1 - tau) * (1 - tau);
            sdd = 60 * tau * (1 - tau) * (1 - 2 * tau);
        }

        readonly float[] pd = new float[4], vd = new float[4], ad = new float[4], h = new float[4];

        void Reference()
        {
            var sg = plan[segIdx];
            float tau = Mathf.Clamp01(segT / sg.dur);
            Quintic(tau, out float s, out float sd, out float sdd);
            for (int i = 0; i < 4; i++)
            {
                float d = sg.to[i] - sg.from[i];
                pd[i] = sg.from[i] + s * d;
                vd[i] = sd * d / sg.dur;
                ad[i] = sdd * d / (sg.dur * sg.dur);
            }
        }

        void Update()
        {
            if (!rig || plan.Count == 0) return;
            float frame = Mathf.Min(Time.deltaTime, 0.05f) * timeScale;
            accumulator += frame;
            while (accumulator >= simDt) { Step(simDt); accumulator -= simDt; }

            // jaw servo
            jaw = Mathf.MoveTowards(jaw, jawTarget, frame * 2.5f);
            rig.SetJaw(jaw);

            // desired jaw marker = forward kinematics of q_d
            rig.Apply(pd); Vector3 tipD = rig.Tip;
            rig.Apply(q);
            if (desiredTipMarker) desiredTipMarker.position = tipD;
            TipError = (rig.Tip - tipD).magnitude;

            // a released box falls to the table
            if (box && !holding && box.transform.parent == transform)
            {
                Vector3 p = box.transform.position;
                if (p.y > tableY + 1e-4f)
                {
                    boxFallV += 9.81f * frame;
                    p.y = Mathf.Max(tableY, p.y - boxFallV * frame);
                    box.transform.position = p;
                }
                else { boxFallV = 0; if (p.y < tableY) { p.y = tableY; box.transform.position = p; } }
                // settle upright (keep yaw)
                var e = box.transform.eulerAngles;
                box.transform.rotation = Quaternion.Slerp(box.transform.rotation, Quaternion.Euler(0, e.y, 0), frame * 8f);
            }
        }

        void Step(float dt)
        {
            Reference();
            rig.Apply(q);
            Vector3 tip = rig.Tip;
            for (int i = 0; i < 4; i++)
            {
                Vector3 ax = rig.joints[i].TransformDirection(rig.axes[i]);
                h[i] = g * Vector3.Dot(Vector3.Cross(tip - rig.joints[i].position, Vector3.down), ax);
            }
            float mTrue = TrueLoad, en = 0f, sumHr = 0f;
            for (int i = 0; i < 4; i++)
            {
                float e = q[i] - pd[i], ed = qd[i] - vd[i], r = ed + alpha * e;
                float qrdd = ad[i] - alpha * ed;
                float tau = jHat[i] * qrdd + bHat[i] * qd[i] - mHat * h[i] - k[i] * r;
                if (mode == ArmControllerMode.Adaptive)
                {
                    jHat[i] += dt * (-gammaJ * qrdd * r);
                    bHat[i] += dt * (-gammaB * qd[i] * r);
                    sumHr += h[i] * r;
                }
                float dist = jointDisturbance ? disturbanceAmp * Mathf.Sin(2.1f * t + i) : 0f;
                float acc = (tau + mTrue * h[i] + dist - B[i] * qd[i]) / J[i];
                qd[i] += dt * acc;
                q[i] += dt * qd[i];
                // hard joint stops
                if (q[i] < SO101Rig.Lo[i]) { q[i] = SO101Rig.Lo[i]; qd[i] = Mathf.Max(0, qd[i]); }
                if (q[i] > SO101Rig.Hi[i]) { q[i] = SO101Rig.Hi[i]; qd[i] = Mathf.Min(0, qd[i]); }
                en += e * e;
            }
            if (mode == ArmControllerMode.Adaptive) mHat += dt * gammaM * sumHr;
            JointErrorNorm = Mathf.Sqrt(en) * Mathf.Rad2Deg;

            segT += dt; t += dt;
            if (segT >= plan[segIdx].dur)
            {
                var done = plan[segIdx];
                if (done.evt == 1 && box) TryGrasp();
                if (done.evt == 2 && box && holding)
                {
                    rig.Apply(q);
                    box.transform.SetParent(transform, true);   // let go: it drops onto the table
                    holding = false; boxFallV = 0;
                    toB = !toB;
                }
                if (done.evt == 3) { BuildCycle(); }
                else { segT = 0; segIdx = Mathf.Min(segIdx + 1, plan.Count - 1); }
                PhaseName = plan[segIdx].name;
                jawTarget = plan[segIdx].jaw;
            }
            if (PhaseName == "") { PhaseName = plan[segIdx].name; jawTarget = plan[segIdx].jaw; }

            logTimer += dt;
            if (logTimer >= 0.05f)
            {
                logTimer = 0;
                log.Enqueue(new Vector3(JointErrorNorm, mHat, mTrue));
                while (log.Count > LogLength) log.Dequeue();
            }
        }

        void TryGrasp()
        {
            rig.Apply(q);
            float bh = box.transform.lossyScale.y;
            Vector3 grip = box.transform.position + Vector3.up * bh * 0.15f;
            if ((rig.Tip - grip).magnitude <= graspTolerance)
            {
                box.transform.SetParent(rig.Hand, true);
                holding = true;
            }
            else
            {
                Missed++;
                // missed: skip the carry, go home and try again next cycle from where the box is
                PhaseName = "missed grasp";
                int homeIdx = plan.FindIndex(s => s.name == "home");
                if (homeIdx > segIdx)
                {
                    var from = (float[])q.Clone();
                    var sg = plan[homeIdx]; sg.from = from; sg.jaw = 1f; plan[homeIdx] = sg;
                    segIdx = homeIdx - 1;
                }
            }
        }
    }
}

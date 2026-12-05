using UnityEngine;

namespace Assignment4
{
    /// <summary>
    /// Kinematic rig for the ArmLink SO-101 model: finds the joints, remembers the model's zero pose,
    /// and solves geometric inverse kinematics the way the real arm is used:
    ///   base yaw (shoulder_pan) points the arm plane at the target,
    ///   shoulder_lift + elbow_flex form an elbow-up two-link solution for the wrist point,
    ///   wrist_flex keeps the gripper along a requested tool direction (straight down for top grasps).
    /// Joint angles q (rad) are measured from the zero pose about each joint's local axis.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class SO101Rig : MonoBehaviour
    {
        public Transform[] joints;     // pan, lift, elbow, wrist
        public Vector3[] axes;
        Quaternion[] rest;
        Transform hand, thumb;
        Quaternion thumbRest;
        Vector3 tipLocal;
        public float L1, L2, L3;       // shoulder->elbow, elbow->wrist, wrist->jaw centre
        public bool Valid { get; private set; }

        public static readonly float[] Lo = { -2.8f, -1.9f, -2.7f, -2.0f };
        public static readonly float[] Hi = { 2.8f, 1.9f, 2.7f, 2.0f };

        public static SO101Rig Get(Transform armRoot)
        {
            if (!armRoot) return null;
            var r = armRoot.GetComponent<SO101Rig>();
            if (!r) r = armRoot.gameObject.AddComponent<SO101Rig>();
            return r.Valid ? r : null;
        }

        void Awake() { Init(); }

        void Init()
        {
            if (Valid) return;
            string[] names = { "ShoulderPan", "ShoulderLift", "Elbow", "Hand" };
            joints = new Transform[4]; axes = new Vector3[4]; rest = new Quaternion[4];
            for (int i = 0; i < 4; i++)
            {
                joints[i] = Find(names[i]);
                if (!joints[i]) { Debug.LogWarning("[SO101Rig] joint not found: " + names[i]); return; }
                rest[i] = joints[i].localRotation;
            }
            axes[0] = BestAxis(joints[0], Vector3.up);
            // pitch joints: the local axis that is most horizontal and perpendicular to the arm links
            for (int i = 1; i < 4; i++) axes[i] = PitchAxis(joints[i]);
            hand = joints[3];
            thumb = Find("Thumb");
            if (thumb) thumbRest = thumb.localRotation;
            Bounds b = new Bounds(); bool init = false;
            foreach (var n in new[] { "Gripper", "Thumb" })
            {
                var tr = Find(n); if (!tr) continue;
                foreach (var r in tr.GetComponentsInChildren<Renderer>())
                { if (!init) { b = r.bounds; init = true; } else b.Encapsulate(r.bounds); }
            }
            tipLocal = hand.InverseTransformPoint(init ? b.center : hand.position);
            L1 = Vector3.Distance(joints[1].position, joints[2].position);
            L2 = Vector3.Distance(joints[2].position, joints[3].position);
            L3 = Vector3.Distance(joints[3].position, Tip);
            Valid = true;
        }

        Transform Find(string n)
        {
            foreach (var t in GetComponentsInChildren<Transform>(true)) if (t.name == n) return t;
            return null;
        }

        static Vector3 BestAxis(Transform t, Vector3 worldDir)
        {
            Vector3[] a = { Vector3.right, Vector3.up, Vector3.forward };
            Vector3 best = Vector3.up; float bd = -1;
            foreach (var v in a) { float d = Mathf.Abs(Vector3.Dot(t.TransformDirection(v), worldDir)); if (d > bd) { bd = d; best = v; } }
            return best;
        }

        Vector3 PitchAxis(Transform t)
        {
            // vendor convention is local X; verify it is roughly horizontal, otherwise pick the most horizontal axis
            if (Mathf.Abs(Vector3.Dot(t.TransformDirection(Vector3.right), Vector3.up)) < 0.5f) return Vector3.right;
            Vector3[] a = { Vector3.right, Vector3.up, Vector3.forward };
            Vector3 best = Vector3.right; float bd = 2;
            foreach (var v in a) { float d = Mathf.Abs(Vector3.Dot(t.TransformDirection(v), Vector3.up)); if (d < bd) { bd = d; best = v; } }
            return best;
        }

        public Transform Hand => hand;
        public Vector3 Tip => hand.TransformPoint(tipLocal);
        public Vector3 Shoulder => joints[1].position;
        public Vector3 BasePos => joints[0].position;

        public void Apply(float[] q)
        {
            for (int i = 0; i < 4; i++) joints[i].localRotation = rest[i] * Quaternion.AngleAxis(q[i] * Mathf.Rad2Deg, axes[i]);
        }

        public void ApplyRest() { if (Valid) for (int i = 0; i < 4; i++) joints[i].localRotation = rest[i]; }

        /// <summary>Jaw opening 0 (closed) .. 1 (open).</summary>
        public void SetJaw(float open01)
        {
            if (thumb) thumb.localRotation = thumbRest * Quaternion.AngleAxis(-40f * Mathf.Clamp01(open01), Vector3.right);
        }

        static float Wrap(float a) { while (a > Mathf.PI) a -= 2 * Mathf.PI; while (a < -Mathf.PI) a += 2 * Mathf.PI; return a; }

        float Turn(int i, Vector3 from, Vector3 to)
        {
            Vector3 ax = joints[i].TransformDirection(axes[i]);
            Vector3 a = Vector3.ProjectOnPlane(from, ax), b = Vector3.ProjectOnPlane(to, ax);
            if (a.sqrMagnitude < 1e-10f || b.sqrMagnitude < 1e-10f) return 0f;
            return Vector3.SignedAngle(a, b, ax) * Mathf.Deg2Rad;
        }

        /// <summary>
        /// Joint angles that put the jaw centre at 'target' with the wrist->jaw direction along 'toolDir'.
        /// 'near' (optional) picks the base-yaw branch closest to the current angle. Leaves the model posed at the result;
        /// callers re-apply their own state afterwards.
        /// </summary>
        public float[] Solve(Vector3 target, Vector3 toolDir, float[] near = null)
        {
            var q = new float[4];
            Apply(q);
            toolDir = toolDir.normalized;
            // 1) base yaw: rotate the arm plane (shoulder->wrist) toward the target
            q[0] = Turn(0, hand.position - joints[0].position, target - joints[0].position);
            if (near != null) q[0] = near[0] + Wrap(q[0] - near[0]);
            q[0] = Mathf.Clamp(q[0], Lo[0], Hi[0]);
            Apply(q);

            // 2) two-link solution for the wrist point W, elbow up
            Vector3 P = joints[1].position;
            Vector3 W = target - toolDir * L3;
            Vector3 h = Vector3.ProjectOnPlane(W - joints[0].position, Vector3.up);
            if (h.sqrMagnitude < 1e-6f) h = Vector3.ProjectOnPlane(hand.position - joints[0].position, Vector3.up);
            h.Normalize();
            Vector3 D = W - P;
            float x = Vector3.Dot(D, h), y = Vector3.Dot(D, Vector3.up);
            float d = Mathf.Clamp(Mathf.Sqrt(x * x + y * y), Mathf.Abs(L1 - L2) + 1e-3f, L1 + L2 - 1e-3f);
            float a = Mathf.Atan2(y, x);
            float beta = Mathf.Acos(Mathf.Clamp((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1f, 1f));
            Vector3 E = P + L1 * (Mathf.Cos(a + beta) * h + Mathf.Sin(a + beta) * Vector3.up);
            Vector3 Wr = P + d * (Mathf.Cos(a) * h + Mathf.Sin(a) * Vector3.up);   // reachable wrist point

            q[1] = Mathf.Clamp(Turn(1, joints[2].position - P, E - P), Lo[1], Hi[1]); Apply(q);
            q[2] = Mathf.Clamp(Turn(2, joints[3].position - joints[2].position, Wr - joints[2].position), Lo[2], Hi[2]); Apply(q);
            // 3) wrist pitch: align wrist->jaw with the tool direction
            q[3] = Mathf.Clamp(Turn(3, Tip - joints[3].position, toolDir), Lo[3], Hi[3]); Apply(q);
            return q;
        }

        /// <summary>A natural "ready" pose: jaw in front of the shoulder, pointing down.</summary>
        public float[] Home(Vector3 facing)
        {
            Vector3 h = Vector3.ProjectOnPlane(facing, Vector3.up);
            if (h.sqrMagnitude < 1e-6f) h = Vector3.forward;
            h.Normalize();
            Vector3 target = Shoulder + h * 0.45f * (L1 + L2) + Vector3.up * 0.05f * (L1 + L2);
            return Solve(target, Vector3.down);
        }
    }
}

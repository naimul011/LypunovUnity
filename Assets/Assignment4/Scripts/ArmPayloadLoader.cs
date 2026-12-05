using UnityEngine;

namespace Assignment4
{
    /// <summary>
    /// Drone project: the SO-101 arm picks up a payload box (top-down grasp) and lifts it up to the hook under the
    /// hovering drone. When the box is attached the drone's TRUE mass jumps by payloadMass; the adaptive controller
    /// is not told. This is the Part 4 experiment (a "constant" parameter that changes in flight).
    /// Joint motion is servo-like: each joint moves toward the geometric IK solution with limited speed and acceleration.
    /// </summary>
    public class ArmPayloadLoader : MonoBehaviour
    {
        public AdaptiveQuadController drone;
        public Transform armRoot;
        public Transform droneHook;        // point under the drone where the box hangs
        public Transform boxSpawn;         // where a fresh payload box appears
        public GameObject boxPrefabSource; // template box (inactive in the scene)
        public float payloadMass = 1.0f;
        public float maxJointSpeed = 1.6f; // rad/s
        public float maxJointAccel = 4f;   // rad/s^2

        public enum Phase { Idle, FlyIn, Approach, Descend, Grasp, Lift, Present, Release, Retract, FlyOut }
        public Phase phase { get; private set; } = Phase.Idle;
        public bool PayloadOnDrone => attachedBox != null;

        SO101Rig rig;
        readonly float[] q = new float[4], qv = new float[4];
        float[] home;
        float jaw = 0.3f, jawTarget = 0.3f;
        GameObject box, attachedBox;
        float phaseTimer;

        void Start()
        {
            rig = SO101Rig.Get(armRoot);
            if (rig)
            {
                home = rig.Home(boxSpawn ? boxSpawn.position - rig.BasePos : Vector3.forward);
                System.Array.Copy(home, q, 4);
                rig.Apply(q);
            }
            SpawnBox();
        }

        void OnDisable() { if (rig) { rig.ApplyRest(); rig.SetJaw(0f); } }

        void OnEnable()
        {
            if (rig && home != null) { System.Array.Copy(home, q, 4); System.Array.Clear(qv, 0, 4); rig.Apply(q); }
        }

        void SpawnBox()
        {
            if (box || !boxPrefabSource || !boxSpawn) return;
            box = Instantiate(boxPrefabSource, boxSpawn.position, boxSpawn.rotation, transform);
            box.name = "PayloadBox";
            box.SetActive(true);
        }

        // ---------------- public commands ----------------
        public void StartLoading()
        {
            if (phase != Phase.Idle || PayloadOnDrone) return;
            SpawnBox();
            drone.SetHold(true, HoverPoint());
            phase = Phase.FlyIn; phaseTimer = 0;
        }

        public void DropPayload()
        {
            if (!attachedBox || phase != Phase.Idle) return;
            attachedBox.transform.SetParent(null, true);
            var rb = attachedBox.GetComponent<Rigidbody>();
            if (!rb) rb = attachedBox.AddComponent<Rigidbody>();
            rb.mass = payloadMass;
            rb.isKinematic = false;
            rb.linearVelocity = drone.Velocity;
            Destroy(attachedBox, 8f);
            attachedBox = null;
            drone.RemovePayload(payloadMass);
        }

        public void ResetAll()
        {
            if (attachedBox) Destroy(attachedBox);
            attachedBox = null;
            if (box) Destroy(box);
            box = null;
            if (rig && home != null) { System.Array.Copy(home, q, 4); System.Array.Clear(qv, 0, 4); rig.Apply(q); }
            jaw = jawTarget = 0.3f;
            phase = Phase.Idle;
            if (drone) drone.SetHold(false, Vector3.zero);
            SpawnBox();
        }

        Vector3 OutDir()
        {
            Vector3 d = boxSpawn && rig ? Vector3.ProjectOnPlane(boxSpawn.position - rig.BasePos, Vector3.up) : Vector3.right;
            return d.sqrMagnitude > 1e-4f ? d.normalized : Vector3.right;
        }

        float BoxH => box ? box.transform.lossyScale.y : (boxPrefabSource ? boxPrefabSource.transform.localScale.y : 0.18f);

        /// <summary>Where the box centre is presented to the drone (reachable, in front of and above the shoulder).</summary>
        Vector3 PresentPoint()
        {
            if (!rig) return armRoot.position + Vector3.up;
            float reach = rig.L1 + rig.L2;
            return rig.Shoulder + OutDir() * (0.6f * reach) + Vector3.up * (0.5f * reach);
        }

        Vector3 HoverPoint()
        {
            float hookDrop = droneHook ? (drone.transform.position.y - droneHook.position.y) : 0.2f;
            // box hangs from the hook by its top face; the jaw holds it near the top
            return PresentPoint() + Vector3.up * (BoxH * 0.5f + hookDrop + 0.01f);
        }

        // ---------------- state machine ----------------
        void LateUpdate()
        {
            if (!rig) return;
            float dt = Time.deltaTime;
            phaseTimer += dt;
            float bh = BoxH;
            Vector3 gripOff = Vector3.up * bh * 0.15f;
            float[] goal = home;

            switch (phase)
            {
                case Phase.Idle:
                case Phase.FlyOut:
                    goal = home; jawTarget = 0.3f;
                    if (phase == Phase.FlyOut && phaseTimer > drone.blendTime) { phase = Phase.Idle; SpawnBox(); }
                    break;

                case Phase.FlyIn:
                    goal = home; jawTarget = 1f;
                    if (drone.HoldReached || phaseTimer > 10f) Next(Phase.Approach);
                    break;

                case Phase.Approach:
                    jawTarget = 1f;
                    if (!box) { Next(Phase.Lift); break; }
                    goal = rig.Solve(box.transform.position + Vector3.up * (bh * 1.5f + 0.12f), Vector3.down, q);
                    if (Settled(goal) || phaseTimer > 6f) Next(Phase.Descend);
                    break;

                case Phase.Descend:
                    jawTarget = 1f;
                    goal = rig.Solve(box.transform.position + gripOff, Vector3.down, q);
                    if (Settled(goal) || phaseTimer > 4f) Next(Phase.Grasp);
                    break;

                case Phase.Grasp:
                    goal = rig.Solve(box.transform.position + gripOff, Vector3.down, q);
                    jawTarget = 0f;
                    if (phaseTimer > 0.5f) { rig.Apply(q); box.transform.SetParent(rig.Hand, true); Next(Phase.Lift); }
                    break;

                case Phase.Lift:
                    jawTarget = 0f;
                    goal = rig.Solve(PresentPoint() - Vector3.up * 0.2f * (rig.L1 + rig.L2), (OutDir() + Vector3.down).normalized, q);
                    if (Settled(goal) || phaseTimer > 4f) Next(Phase.Present);
                    break;

                case Phase.Present:
                    {
                        jawTarget = 0f;
                        // put the box top against the drone hook, following the drone as it sways
                        Vector3 desiredBox = droneHook.position - Vector3.up * bh * 0.5f;
                        Vector3 tipTarget = box ? desiredBox + (rig.Tip - box.transform.position) : desiredBox;
                        goal = rig.Solve(tipTarget, OutDir(), q);
                        float err = box ? (box.transform.position - desiredBox).magnitude : 0f;
                        if ((err < 0.04f && phaseTimer > 0.5f) || phaseTimer > 6f)
                        {
                            if (box)
                            {
                                box.transform.SetParent(droneHook, true);
                                box.transform.localPosition = -Vector3.up * bh * 0.5f / Mathf.Max(1e-4f, droneHook.lossyScale.y);
                                box.transform.localRotation = Quaternion.identity;
                                attachedBox = box; box = null;
                                drone.AddPayload(payloadMass);   // <-- the unknown mass changes here
                            }
                            Next(Phase.Release);
                        }
                        break;
                    }

                case Phase.Release:
                    jawTarget = 1f;
                    goal = (float[])q.Clone();
                    if (phaseTimer > 0.5f) Next(Phase.Retract);
                    break;

                case Phase.Retract:
                    goal = home; jawTarget = 0.3f;
                    if (Settled(home) || phaseTimer > 4f) { drone.SetHold(false, Vector3.zero); Next(Phase.FlyOut); }
                    break;
            }

            Servo(goal, dt);
            jaw = Mathf.MoveTowards(jaw, jawTarget, dt * 2.5f);
            rig.Apply(q);
            rig.SetJaw(jaw);
        }

        void Next(Phase p) { phase = p; phaseTimer = 0; }

        bool Settled(float[] goal)
        {
            for (int i = 0; i < 4; i++) if (Mathf.Abs(goal[i] - q[i]) > 0.02f || Mathf.Abs(qv[i]) > 0.05f) return false;
            return true;
        }

        /// <summary>Velocity/acceleration-limited servo toward goal (trapezoidal-like profile).</summary>
        void Servo(float[] goal, float dt)
        {
            for (int i = 0; i < 4; i++)
            {
                float err = goal[i] - q[i];
                // speed that still allows stopping at the goal
                float vStop = Mathf.Sqrt(2f * maxJointAccel * Mathf.Abs(err));
                float vDes = Mathf.Sign(err) * Mathf.Min(maxJointSpeed, vStop, Mathf.Abs(err) / Mathf.Max(dt, 1e-4f));
                qv[i] = Mathf.MoveTowards(qv[i], vDes, maxJointAccel * dt);
                q[i] += qv[i] * dt;
            }
        }
    }
}

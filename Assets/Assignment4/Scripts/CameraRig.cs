using UnityEngine;
using UnityEngine.InputSystem;

namespace Assignment4
{
    public enum CamMode { Orbit = 0, Chase = 1, TopDown = 2, Side = 3, Onboard = 4, Cinematic = 5, Front = 6 }

    /// <summary>
    /// Multi-view camera. Keys: 4-9,0 or F1-F7 pick a view, C / Shift+C cycle, arrows orbit, PgUp/PgDn or Z/X zoom,
    /// O orthographic, Home reset, F follow target (orbit view). Mouse: drag orbit, wheel zoom.
    /// </summary>
    public class CameraRig : MonoBehaviour
    {
        public const string HelpText =
            "<b>Camera</b>  4 orbit · 5 chase · 6 top · 7 side · 8 onboard · 9 cinematic · 0 front\n" +
            "(or F1–F7) · C cycle · arrows orbit · PgUp/PgDn or Z/X zoom\nO ortho · Home reset · F follow · mouse drag/wheel";

        public static readonly string[] ModeNames = { "Orbit", "Chase", "Top-down", "Side", "Onboard", "Cinematic", "Front" };

        public CamMode mode = CamMode.Orbit;
        public Transform pivot;          // centre of the scene
        public Transform target;         // drone root or arm hand
        public Transform onboardMount;   // drone visual or arm hand (camera rides here)
        public Vector3 onboardOffset = new Vector3(0, -0.12f, 0.25f);
        public float distance = 11f, yaw = 35f, pitch = 25f;
        public float minDistance = 1.5f, maxDistance = 40f;
        public bool follow = false;
        public float fov = 55f;
        public bool inputEnabled = true;

        Camera cam;
        Vector3 focus;
        float cineYaw;
        Vector3 lastTargetPos, chaseDir = Vector3.forward;

        void Awake() { cam = GetComponent<Camera>(); }
        void Start() { focus = PivotPoint; if (target) lastTargetPos = target.position; }

        public float pivotHeight = 1.5f;
        Vector3 PivotPoint => (pivot ? pivot.position : Vector3.zero) + Vector3.up * pivotHeight;

        public void SetMode(CamMode m)
        {
            mode = m;
            if (cam) cam.orthographic = cam.orthographic && (m == CamMode.TopDown || m == CamMode.Side || m == CamMode.Front);
        }

        public void ResetView() { distance = 11f; yaw = 35f; pitch = 25f; follow = false; if (cam) { cam.orthographic = false; cam.fieldOfView = fov; } }

        void LateUpdate()
        {
            float dt = Time.unscaledDeltaTime;
            if (inputEnabled) HandleInput(dt);

            Vector3 tgt = target ? target.position : PivotPoint;
            Vector3 vel = (tgt - lastTargetPos) / Mathf.Max(1e-4f, dt);
            lastTargetPos = tgt;
            Vector3 flat = Vector3.ProjectOnPlane(vel, Vector3.up);
            if (flat.sqrMagnitude > 0.05f) chaseDir = Vector3.Slerp(chaseDir, flat.normalized, 1f - Mathf.Exp(-2f * dt));

            if (cam && !cam.orthographic) cam.fieldOfView = Mathf.Lerp(cam.fieldOfView, mode == CamMode.Onboard ? 75f : fov, 1f - Mathf.Exp(-6f * dt));
            float k = 1f - Mathf.Exp(-5f * dt);

            switch (mode)
            {
                case CamMode.Orbit:
                    {
                        Vector3 goal = follow && target ? tgt : PivotPoint;
                        focus = Vector3.Lerp(focus, goal, k);
                        Place(Quaternion.Euler(pitch, yaw, 0), focus, distance, k, true);
                        break;
                    }
                case CamMode.Chase:
                    {
                        focus = Vector3.Lerp(focus, tgt, k);
                        Vector3 pos = tgt - chaseDir * (distance * 0.25f) + Vector3.up * (distance * 0.1f + 0.4f);
                        transform.position = Vector3.Lerp(transform.position, pos, k);
                        transform.rotation = Quaternion.Slerp(transform.rotation, Quaternion.LookRotation(focus - transform.position), k);
                        break;
                    }
                case CamMode.TopDown:
                    focus = Vector3.Lerp(focus, PivotPoint, k);
                    Place(Quaternion.Euler(89.9f, yaw, 0), focus, distance * 1.2f, k, false);
                    if (cam && cam.orthographic) cam.orthographicSize = distance * 0.45f;
                    break;
                case CamMode.Side:
                    focus = Vector3.Lerp(focus, PivotPoint, k);
                    Place(Quaternion.Euler(0f, yaw, 0), focus, distance, k, false);
                    if (cam && cam.orthographic) cam.orthographicSize = distance * 0.35f;
                    break;
                case CamMode.Front:
                    focus = Vector3.Lerp(focus, PivotPoint, k);
                    Place(Quaternion.Euler(8f, yaw + 90f, 0), focus, distance, k, false);
                    if (cam && cam.orthographic) cam.orthographicSize = distance * 0.35f;
                    break;
                case CamMode.Onboard:
                    if (onboardMount)
                    {
                        transform.position = onboardMount.TransformPoint(onboardOffset);
                        Vector3 fwd = onboardMount.forward;
                        Vector3 look = Vector3.ProjectOnPlane(fwd, Vector3.up).sqrMagnitude > 0.01f ? fwd : chaseDir;
                        Quaternion r = Quaternion.LookRotation(Quaternion.AngleAxis(pitch * 0.5f, Vector3.Cross(Vector3.up, look).normalized) * look, Vector3.up);
                        transform.rotation = Quaternion.Slerp(transform.rotation, r, 1f - Mathf.Exp(-10f * dt));
                    }
                    break;
                case CamMode.Cinematic:
                    {
                        cineYaw += dt * 12f;
                        focus = Vector3.Lerp(focus, Vector3.Lerp(PivotPoint, tgt, 0.5f), k * 0.5f);
                        float d = distance * (0.9f + 0.25f * Mathf.Sin(Time.unscaledTime * 0.21f));
                        float p = 18f + 14f * Mathf.Sin(Time.unscaledTime * 0.13f);
                        Place(Quaternion.Euler(p, yaw + cineYaw, 0), focus, d, k * 0.6f, true);
                        break;
                    }
            }
        }

        void Place(Quaternion q, Vector3 f, float d, float k, bool smooth)
        {
            Vector3 pos = f - q * Vector3.forward * d;
            if (pos.y < 0.2f) pos.y = 0.2f;
            transform.position = smooth ? Vector3.Lerp(transform.position, pos, Mathf.Max(k, 0.35f)) : Vector3.Lerp(transform.position, pos, k);
            transform.rotation = Quaternion.Slerp(transform.rotation, Quaternion.LookRotation(f - transform.position, Vector3.up), smooth ? Mathf.Max(k, 0.35f) : k);
        }

        void HandleInput(float dt)
        {
            var kb = Keyboard.current; var mouse = Mouse.current;
            if (kb != null)
            {
                Key[] num = { Key.Digit4, Key.Digit5, Key.Digit6, Key.Digit7, Key.Digit8, Key.Digit9, Key.Digit0 };
                Key[] fk = { Key.F1, Key.F2, Key.F3, Key.F4, Key.F5, Key.F6, Key.F7 };
                for (int i = 0; i < num.Length; i++)
                    if (kb[num[i]].wasPressedThisFrame || kb[fk[i]].wasPressedThisFrame) SetMode((CamMode)i);
                if (kb.cKey.wasPressedThisFrame)
                {
                    int n = ModeNames.Length, step = kb.shiftKey.isPressed ? n - 1 : 1;
                    SetMode((CamMode)(((int)mode + step) % n));
                }
                if (kb.fKey.wasPressedThisFrame) follow = !follow;
                if (kb.oKey.wasPressedThisFrame && cam)
                {
                    cam.orthographic = !cam.orthographic;
                    if (cam.orthographic && (mode == CamMode.Orbit || mode == CamMode.Chase || mode == CamMode.Onboard || mode == CamMode.Cinematic)) mode = CamMode.Side;
                }
                if (kb.homeKey.wasPressedThisFrame) ResetView();
                float rate = 90f * dt;
                if (kb.leftArrowKey.isPressed) yaw += rate;
                if (kb.rightArrowKey.isPressed) yaw -= rate;
                if (kb.upArrowKey.isPressed) pitch = Mathf.Clamp(pitch + rate * 0.6f, -5f, 85f);
                if (kb.downArrowKey.isPressed) pitch = Mathf.Clamp(pitch - rate * 0.6f, -5f, 85f);
                if (kb.pageUpKey.isPressed || kb.zKey.isPressed) distance = Mathf.Clamp(distance * (1f - 1.2f * dt), minDistance, maxDistance);
                if (kb.pageDownKey.isPressed || kb.xKey.isPressed) distance = Mathf.Clamp(distance * (1f + 1.2f * dt), minDistance, maxDistance);
            }
            if (mouse != null)
            {
                Vector2 mp = mouse.position.ReadValue();
                bool overHud = (mp.x < 360 && Screen.height - mp.y < 590) || (mp.x > Screen.width - 330 && Screen.height - mp.y < 190);
                if ((mouse.leftButton.isPressed && !overHud) || mouse.rightButton.isPressed)
                {
                    Vector2 d = mouse.delta.ReadValue();
                    yaw += d.x * 0.25f;
                    pitch = Mathf.Clamp(pitch - d.y * 0.25f, -5f, 85f);
                }
                float s = mouse.scroll.ReadValue().y;
                if (Mathf.Abs(s) > 0.01f && !overHud) distance = Mathf.Clamp(distance * (s > 0 ? 0.9f : 1.1f), minDistance, maxDistance);
            }
        }
    }
}

using UnityEngine;
using UnityEngine.InputSystem;

namespace Assignment4
{
    /// <summary>On-screen controls and live plots (IMGUI, works in the Editor and in WebGL).</summary>
    public class DemoHUD : MonoBehaviour
    {
        public AdaptiveQuadController drone;
        public ArmPayloadLoader loader;
        public Transform referenceMarker;

        const int W = 330, H = 78;
        Texture2D errTex, massTex;
        Color32[] buf;
        GUIStyle box, title, small;
        bool showHelp = true;
        public bool visible = true;

        static readonly string[] ModeNames = { "1  Baseline PD (fixed m_hat)", "2  Gradient adaptive", "3  Gradient + ICL" };

        void Awake()
        {
            errTex = NewTex(); massTex = NewTex();
            buf = new Color32[W * H];
        }

        Texture2D NewTex()
        {
            var t = new Texture2D(W, H, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp };
            return t;
        }

        void Update()
        {
            var kb = Keyboard.current;
            if (kb != null)
            {
                if (kb.digit1Key.wasPressedThisFrame) drone.SetMode(ControllerMode.Baseline);
                if (kb.digit2Key.wasPressedThisFrame) drone.SetMode(ControllerMode.Gradient);
                if (kb.digit3Key.wasPressedThisFrame) drone.SetMode(ControllerMode.GradientICL);
                if (kb.lKey.wasPressedThisFrame) loader.StartLoading();
                if (kb.uKey.wasPressedThisFrame) loader.DropPayload();
                if (kb.wKey.wasPressedThisFrame) drone.wind = !drone.wind;
                if (kb.pKey.wasPressedThisFrame) drone.purgeStaleData = !drone.purgeStaleData;
                if (kb.eKey.wasPressedThisFrame) drone.ResetEstimate();
                if (kb.rKey.wasPressedThisFrame) { drone.ResetSim(); loader.ResetAll(); }
                if (kb.hKey.wasPressedThisFrame) showHelp = !showHelp;
                if (kb.equalsKey.wasPressedThisFrame || kb.numpadPlusKey.wasPressedThisFrame) drone.timeScale = Mathf.Min(4f, drone.timeScale * 2f);
                if (kb.minusKey.wasPressedThisFrame || kb.numpadMinusKey.wasPressedThisFrame) drone.timeScale = Mathf.Max(0.25f, drone.timeScale * 0.5f);
            }
            if (referenceMarker) referenceMarker.position = drone.DesiredPosition;
            DrawPlots();
        }

        void DrawPlots()
        {
            var log = drone.log.ToArray();
            // tracking error, 0..1 m
            Clear(new Color32(20, 22, 28, 230));
            Grid(4);
            for (int i = 1; i < log.Length; i++)
                Line(i - 1, log[i - 1].x / 1.0f, i, log[i].x / 1.0f, log.Length, new Color32(255, 90, 80, 255));
            errTex.SetPixels32(buf); errTex.Apply(false);

            // mass estimate vs true mass, 0..8 kg
            Clear(new Color32(20, 22, 28, 230));
            Grid(4);
            for (int i = 1; i < log.Length; i++)
            {
                Line(i - 1, log[i - 1].z / 8f, i, log[i].z / 8f, log.Length, new Color32(230, 230, 230, 255));
                Line(i - 1, log[i - 1].y / 8f, i, log[i].y / 8f, log.Length, new Color32(80, 200, 255, 255));
            }
            massTex.SetPixels32(buf); massTex.Apply(false);
        }

        void Clear(Color32 c) { for (int i = 0; i < buf.Length; i++) buf[i] = c; }

        void Grid(int n)
        {
            var c = new Color32(60, 64, 74, 255);
            for (int k = 1; k < n; k++)
            {
                int y = k * H / n;
                for (int x = 0; x < W; x++) buf[y * W + x] = c;
            }
        }

        void Line(int i0, float v0, int i1, float v1, int n, Color32 c)
        {
            int span = AdaptiveQuadController.LogLength;
            int offset = span - n;
            int x0 = (i0 + offset) * (W - 1) / span, x1 = (i1 + offset) * (W - 1) / span;
            int y0 = Mathf.Clamp(Mathf.RoundToInt(v0 * (H - 1)), 0, H - 1);
            int y1 = Mathf.Clamp(Mathf.RoundToInt(v1 * (H - 1)), 0, H - 1);
            int steps = Mathf.Max(Mathf.Abs(x1 - x0), Mathf.Abs(y1 - y0), 1);
            for (int s = 0; s <= steps; s++)
            {
                int x = x0 + (x1 - x0) * s / steps, y = y0 + (y1 - y0) * s / steps;
                buf[y * W + x] = c;
                if (y + 1 < H) buf[(y + 1) * W + x] = c;
            }
        }

        void Styles()
        {
            if (box != null) return;
            box = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, padding = new RectOffset(10, 10, 8, 8) };
            title = new GUIStyle(GUI.skin.label) { fontSize = 15, fontStyle = FontStyle.Bold, richText = true };
            small = new GUIStyle(GUI.skin.label) { fontSize = 12, richText = true, wordWrap = true };
        }

        void OnGUI()
        {
            if (!visible) return;
            Styles();
            float x = 10, y = 10, pw = W + 20;
            GUI.Box(new Rect(x, y, pw, 575), GUIContent.none, box);
            GUILayout.BeginArea(new Rect(x + 10, y + 8, W, 565));
            GUILayout.Label("Adaptive quadrotor + robot-arm payload", title);
            GUILayout.Label("Unknown mass m · Lyapunov gradient law + integral concurrent learning", small);
            GUILayout.Space(4);

            GUILayout.Label("<b>Controller</b>", small);
            int sel = GUILayout.SelectionGrid((int)drone.mode, ModeNames, 1);
            if (sel != (int)drone.mode) drone.SetMode((ControllerMode)sel);

            GUILayout.BeginHorizontal();
            drone.purgeStaleData = GUILayout.Toggle(drone.purgeStaleData, " ICL stack purge (P)");
            drone.wind = GUILayout.Toggle(drone.wind, " Wind gust (W)");
            GUILayout.EndHorizontal();

            GUILayout.Space(4);
            GUILayout.BeginHorizontal();
            GUI.enabled = loader.phase == ArmPayloadLoader.Phase.Idle && !loader.PayloadOnDrone;
            if (GUILayout.Button("Load payload (L)")) loader.StartLoading();
            GUI.enabled = loader.phase == ArmPayloadLoader.Phase.Idle && loader.PayloadOnDrone;
            if (GUILayout.Button("Drop payload (U)")) loader.DropPayload();
            GUI.enabled = true;
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Reset m_hat (E)")) drone.ResetEstimate();
            if (GUILayout.Button("Reset all (R)")) { drone.ResetSim(); loader.ResetAll(); }
            GUILayout.EndHorizontal();

            GUILayout.Space(6);
            GUILayout.Label(string.Format(
                "t = {0:F1} s   speed ×{1:0.##}   arm: {2}\n" +
                "true m = <b>{3:F2} kg</b>   (vehicle 4.34 + payload {4:F2})\n" +
                "m_hat = <color=#50C8FF><b>{5:F2} kg</b></color>   ICL stack: {6}\n" +
                "|p - p_d| = <color=#FF5A50><b>{7:F3} m</b></color>",
                drone.SimTime, drone.timeScale, loader.phase, drone.TrueMass, drone.payloadMass,
                drone.MassEstimate, drone.mode == ControllerMode.GradientICL ? drone.StackCount.ToString() : "off",
                drone.TrackingError), small);

            GUILayout.Label("Tracking error |e| (0 – 1 m, last 30 s)", small);
            GUILayout.Box(errTex, GUIStyle.none, GUILayout.Width(W), GUILayout.Height(H));
            GUILayout.Label("<color=#50C8FF>m_hat</color> vs <color=#E6E6E6>true m</color> (0 – 8 kg)", small);
            GUILayout.Box(massTex, GUIStyle.none, GUILayout.Width(W), GUILayout.Height(H));
            GUILayout.EndArea();

            if (showHelp)
            {
                float hw = 320;
                GUI.Box(new Rect(Screen.width - hw - 10, 10, hw, 215), GUIContent.none, box);
                GUILayout.BeginArea(new Rect(Screen.width - hw, 16, hw - 20, 205));
                GUILayout.Label(
                    "<b>Drone</b>  1/2/3 controller · L load payload · U drop\n" +
                    "W wind · P purge · E reset m_hat · R reset · +/− speed · H hide\n" +
                    CameraRig.HelpText + "\n<b>Esc</b> main menu · <b>Tab</b> arm project\n" +
                    "Cyan = reference p_d(t), red = drone trail. Payload = mass jump (Part 4).", small);
                GUILayout.EndArea();
            }
        }
    }
}

using UnityEngine;
using UnityEngine.InputSystem;

namespace Assignment4
{
    /// <summary>Small texture-based line plot for IMGUI.</summary>
    public class MiniPlot
    {
        public readonly Texture2D tex; readonly int W, H; readonly Color32[] buf;
        public MiniPlot(int w, int h)
        {
            W = w; H = h; buf = new Color32[w * h];
            tex = new Texture2D(w, h, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp };
        }
        public void Begin()
        {
            var bg = new Color32(20, 22, 28, 230); var gc = new Color32(60, 64, 74, 255);
            for (int i = 0; i < buf.Length; i++) buf[i] = bg;
            for (int k = 1; k < 4; k++) { int y = k * H / 4; for (int x = 0; x < W; x++) buf[y * W + x] = gc; }
        }
        public void Series(Vector3[] data, int comp, float max, int span, Color32 c)
        {
            int off = span - data.Length;
            for (int i = 1; i < data.Length; i++)
            {
                int x0 = (i - 1 + off) * (W - 1) / span, x1 = (i + off) * (W - 1) / span;
                int y0 = Mathf.Clamp(Mathf.RoundToInt(data[i - 1][comp] / max * (H - 1)), 0, H - 1);
                int y1 = Mathf.Clamp(Mathf.RoundToInt(data[i][comp] / max * (H - 1)), 0, H - 1);
                int n = Mathf.Max(Mathf.Abs(x1 - x0), Mathf.Abs(y1 - y0), 1);
                for (int s = 0; s <= n; s++)
                {
                    int x = x0 + (x1 - x0) * s / n, y = y0 + (y1 - y0) * s / n;
                    buf[y * W + x] = c; if (y + 1 < H) buf[(y + 1) * W + x] = c;
                }
            }
        }
        public void End() { tex.SetPixels32(buf); tex.Apply(false); }
    }

    /// <summary>HUD for the robot-arm project.</summary>
    public class ArmHUD : MonoBehaviour
    {
        public ArmAdaptiveController arm;
        const int W = 330, H = 78;
        MiniPlot errPlot, massPlot;
        GUIStyle box, title, small;
        bool showHelp = true;
        public bool visible = true;

        void Awake() { errPlot = new MiniPlot(W, H); massPlot = new MiniPlot(W, H); }

        void Update()
        {
            var kb = Keyboard.current;
            if (kb != null)
            {
                if (kb.digit1Key.wasPressedThisFrame) arm.SetMode(ArmControllerMode.Baseline);
                if (kb.digit2Key.wasPressedThisFrame) arm.SetMode(ArmControllerMode.Adaptive);
                if (kb.leftBracketKey.wasPressedThisFrame) arm.boxMass = Mathf.Max(0f, arm.boxMass - 0.25f);
                if (kb.rightBracketKey.wasPressedThisFrame) arm.boxMass = Mathf.Min(3f, arm.boxMass + 0.25f);
                if (kb.tKey.wasPressedThisFrame) arm.jointDisturbance = !arm.jointDisturbance;
                if (kb.eKey.wasPressedThisFrame) arm.ResetEstimate();
                if (kb.rKey.wasPressedThisFrame) arm.ResetSim();
                if (kb.hKey.wasPressedThisFrame) showHelp = !showHelp;
                if (kb.equalsKey.wasPressedThisFrame || kb.numpadPlusKey.wasPressedThisFrame) arm.timeScale = Mathf.Min(4f, arm.timeScale * 2f);
                if (kb.minusKey.wasPressedThisFrame || kb.numpadMinusKey.wasPressedThisFrame) arm.timeScale = Mathf.Max(0.25f, arm.timeScale * 0.5f);
            }
            var log = arm.log.ToArray();
            errPlot.Begin(); errPlot.Series(log, 0, 30f, ArmAdaptiveController.LogLength, new Color32(255, 90, 80, 255)); errPlot.End();
            massPlot.Begin();
            massPlot.Series(log, 2, 4f, ArmAdaptiveController.LogLength, new Color32(230, 230, 230, 255));
            massPlot.Series(log, 1, 4f, ArmAdaptiveController.LogLength, new Color32(80, 200, 255, 255));
            massPlot.End();
        }

        void OnGUI()
        {
            if (!visible) return;
            if (box == null)
            {
                box = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, padding = new RectOffset(10, 10, 8, 8) };
                title = new GUIStyle(GUI.skin.label) { fontSize = 15, fontStyle = FontStyle.Bold, richText = true };
                small = new GUIStyle(GUI.skin.label) { fontSize = 12, richText = true, wordWrap = true };
            }
            GUI.Box(new Rect(10, 10, W + 20, 560), GUIContent.none, box);
            GUILayout.BeginArea(new Rect(20, 18, W, 550));
            GUILayout.Label("Adaptive robot arm (SO-101) pick-and-place", title);
            GUILayout.Label("Unknown load mass, joint inertia and damping · Lyapunov gradient law", small);
            GUILayout.Space(4);
            int sel = GUILayout.SelectionGrid((int)arm.mode, new[] { "1  Baseline PD + nominal gravity", "2  Adaptive (Lyapunov)" }, 1);
            if (sel != (int)arm.mode) arm.SetMode((ArmControllerMode)sel);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Box mass  " + arm.boxMass.ToString("F2") + " kg", small, GUILayout.Width(130));
            arm.boxMass = Mathf.Round(GUILayout.HorizontalSlider(arm.boxMass, 0f, 3f) * 4f) / 4f;
            GUILayout.EndHorizontal();
            arm.jointDisturbance = GUILayout.Toggle(arm.jointDisturbance, " Joint torque disturbance (T)");
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Reset estimates (E)")) arm.ResetEstimate();
            if (GUILayout.Button("Reset all (R)")) arm.ResetSim();
            GUILayout.EndHorizontal();
            GUILayout.Space(4);
            var jh = arm.JHat; var bh = arm.BHat;
            GUILayout.Label(string.Format(
                "t = {0:F1} s  speed ×{1:0.##}  phase: <b>{2}</b>\n" +
                "true load m = <b>{3:F2} kg</b> (gripper {4:F2}{5})\n" +
                "m_hat = <color=#50C8FF><b>{6:F2} kg</b></color>   missed grasps: {17}\n" +
                "|q - q_d| = <color=#FF5A50><b>{7:F2}°</b></color>   tip error {8:F3} m\n" +
                "J_hat = [{9:F2} {10:F2} {11:F2} {12:F2}]  (true {13:F2} {14:F2} {15:F2} {16:F2})",
                arm.SimTime, arm.timeScale, arm.PhaseName, arm.TrueLoad, arm.gripperMass,
                arm.Holding ? " + box " + arm.boxMass.ToString("F2") : "", arm.LoadEstimate, arm.JointErrorNorm, arm.TipError,
                jh[0], jh[1], jh[2], jh[3], arm.J[0], arm.J[1], arm.J[2], arm.J[3], arm.Missed), small);
            GUILayout.Label("Joint error |e| (0 – 30°, last 30 s)", small);
            GUILayout.Box(errPlot.tex, GUIStyle.none, GUILayout.Width(W), GUILayout.Height(H));
            GUILayout.Label("<color=#50C8FF>m_hat</color> vs <color=#E6E6E6>true load</color> (0 – 4 kg)", small);
            GUILayout.Box(massPlot.tex, GUIStyle.none, GUILayout.Width(W), GUILayout.Height(H));
            GUILayout.EndArea();

            if (showHelp)
            {
                float hw = 310;
                GUI.Box(new Rect(Screen.width - hw - 10, 10, hw, 200), GUIContent.none, box);
                GUILayout.BeginArea(new Rect(Screen.width - hw, 16, hw - 20, 190));
                GUILayout.Label(
                    "<b>Arm</b>  1/2 controller · [ ] box mass · T disturbance\nE reset estimates · R reset · +/− speed · H hide\n" +
                    CameraRig.HelpText + "\n<b>Esc</b> main menu\n" +
                    "Cyan sphere = desired jaw position. The load changes every grasp/release.", small);
                GUILayout.EndArea();
            }
        }
    }
}

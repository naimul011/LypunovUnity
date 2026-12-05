using UnityEngine;
using UnityEngine.InputSystem;

namespace Assignment4
{
    public enum DemoProject { None, Drone, Arm }

    /// <summary>Start menu: choose the drone project or the robot-arm project, set options. Esc returns here.</summary>
    public class DemoMenu : MonoBehaviour
    {
        public GameObject droneProject;     // drone, loader, reference path, drone HUD
        public GameObject armProject;       // arm adaptive controller, markers, arm HUD
        public AdaptiveQuadController drone;
        public ArmPayloadLoader loader;
        public DemoHUD droneHud;
        public ArmAdaptiveController arm;
        public ArmHUD armHud;
        public CameraRig rig;
        public Transform pedestal;
        public LineRenderer referencePath;
        public TrailRenderer droneTrail;
        public Transform droneVisual;

        public DemoProject current = DemoProject.None;

        // ---- options ----
        float droneMassGuess = 2.5f, dronePayload = 1.0f, droneGain = 1f, droneRadius = 3f, droneOmega = 0.5f, windAmp = 6f;
        int droneStartMode = 2; bool dronePurge = true;
        float armBoxMass = 1.0f, armGain = 1f, armSegTime = 1.6f, armInitScale = 0.5f;
        float simSpeed = 1f;
        bool showPath = true, showTrail = true, showHud = true, showShadows = true;
        int startCam = 0, quality = -1;
        int tab = 0;
        Vector2 scroll;
        GUIStyle titleS, h2, body, card, bigBtn;

        void Start()
        {
            quality = QualitySettings.GetQualityLevel();
            // command line:  -project drone|arm   -cam 0..6   (start directly in a project / view)
            var args = System.Environment.GetCommandLineArgs();
            DemoProject start = DemoProject.None;
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == "-project") start = args[i + 1].ToLower().StartsWith("arm") ? DemoProject.Arm : DemoProject.Drone;
                if (args[i] == "-cam" && int.TryParse(args[i + 1], out int c)) startCam = Mathf.Clamp(c, 0, CameraRig.ModeNames.Length - 1);
                if (args[i] == "-autoshots")
                {
                    var shots = gameObject.AddComponent<AutoShots>();
                    shots.menu = this; shots.folder = args[i + 1];
                }
            }
            Show(start);
        }

        void Update()
        {
            var kb = Keyboard.current;
            if (kb == null) return;
            if (kb.escapeKey.wasPressedThisFrame) Show(current == DemoProject.None ? lastProject : DemoProject.None);
            if (current == DemoProject.None)
            {
                if (kb.dKey.wasPressedThisFrame) Show(DemoProject.Drone);
                if (kb.aKey.wasPressedThisFrame) Show(DemoProject.Arm);
            }
            else if (kb.tabKey.wasPressedThisFrame) Show(current == DemoProject.Drone ? DemoProject.Arm : DemoProject.Drone);
        }

        DemoProject lastProject = DemoProject.Drone;

        public void Show(DemoProject p)
        {
            // stop the arm loader before handing the shared arm model to the other project
            if (loader && loader.isActiveAndEnabled) loader.ResetAll();
            current = p;
            if (p != DemoProject.None) lastProject = p;

            if (droneProject) droneProject.SetActive(p == DemoProject.Drone);
            if (armProject) armProject.SetActive(p == DemoProject.Arm);

            if (p == DemoProject.Drone)
            {
                drone.initialMassEstimate = droneMassGuess;
                loader.payloadMass = dronePayload;
                drone.gamma = 0.4f * droneGain;
                drone.radius = droneRadius; drone.omega = droneOmega;
                drone.windAmplitude = windAmp;
                drone.purgeStaleData = dronePurge;
                drone.timeScale = simSpeed;
                drone.SetMode((ControllerMode)droneStartMode);
                drone.ResetSim();
                loader.ResetAll();
                BuildPath();
                if (droneTrail) { droneTrail.Clear(); droneTrail.enabled = showTrail; }
                if (referencePath) referencePath.enabled = showPath;
                droneHud.enabled = true; droneHud.visible = showHud;
                rig.target = drone.transform; rig.onboardMount = droneVisual;
                rig.onboardOffset = new Vector3(0, -0.12f, 0.25f);
                rig.distance = 11f; rig.pivotHeight = 1.5f;
            }
            else if (p == DemoProject.Arm)
            {
                arm.boxMass = armBoxMass;
                arm.gammaJ = 0.5f * armGain; arm.gammaB = 0.5f * armGain; arm.gammaM = 0.3f * armGain;
                arm.segmentTime = armSegTime;
                arm.initialParamScale = armInitScale;
                arm.timeScale = simSpeed;
                arm.ResetSim();
                armHud.visible = showHud;
                rig.target = arm.Hand ? arm.Hand : arm.transform;
                rig.onboardMount = arm.Hand;
                rig.onboardOffset = new Vector3(0, 0.05f, -0.05f);
                rig.distance = 5f; rig.pivotHeight = 1.15f;
            }
            if (p != DemoProject.None) rig.SetMode((CamMode)startCam); else rig.SetMode(CamMode.Cinematic);
            rig.inputEnabled = p != DemoProject.None;
        }

        void BuildPath()
        {
            if (!referencePath) return;
            const int N = 240;
            referencePath.positionCount = N;
            Vector3 c = drone.center ? drone.center.position : Vector3.zero;
            for (int i = 0; i < N; i++)
            {
                float t = i * (2 * Mathf.PI / drone.omega) / N, w = drone.omega;
                referencePath.SetPosition(i, c + new Vector3(drone.radius * Mathf.Cos(w * t), drone.height + drone.heightAmp * Mathf.Sin(2 * w * t), drone.radius * Mathf.Sin(w * t)));
            }
        }

        void Styles()
        {
            if (titleS != null) return;
            titleS = new GUIStyle(GUI.skin.label) { fontSize = 26, fontStyle = FontStyle.Bold, alignment = TextAnchor.MiddleCenter, richText = true };
            h2 = new GUIStyle(GUI.skin.label) { fontSize = 16, fontStyle = FontStyle.Bold, richText = true };
            body = new GUIStyle(GUI.skin.label) { fontSize = 13, wordWrap = true, richText = true };
            card = new GUIStyle(GUI.skin.box) { padding = new RectOffset(14, 14, 12, 12) };
            bigBtn = new GUIStyle(GUI.skin.button) { fontSize = 16, fontStyle = FontStyle.Bold, fixedHeight = 44 };
        }

        void OnGUI()
        {
            Styles();
            if (current != DemoProject.None)
            {
                // small persistent bar at the bottom
                var r = new Rect(Screen.width / 2f - 260, Screen.height - 34, 520, 26);
                GUI.Box(r, GUIContent.none);
                GUILayout.BeginArea(new Rect(r.x + 6, r.y + 3, r.width - 12, 22));
                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Menu (Esc)", GUILayout.Width(95))) Show(DemoProject.None);
                if (GUILayout.Button(current == DemoProject.Drone ? "Switch to arm (Tab)" : "Switch to drone (Tab)", GUILayout.Width(150))) Show(current == DemoProject.Drone ? DemoProject.Arm : DemoProject.Drone);
                GUILayout.Label("View: " + CameraRig.ModeNames[(int)rig.mode] + (rig.follow ? " (follow)" : ""), GUILayout.Width(130));
                if (GUILayout.Button("Next view (C)")) rig.SetMode((CamMode)(((int)rig.mode + 1) % CameraRig.ModeNames.Length));
                GUILayout.EndHorizontal();
                GUILayout.EndArea();
                return;
            }

            GUI.color = new Color(0, 0, 0, 0.55f);
            GUI.DrawTexture(new Rect(0, 0, Screen.width, Screen.height), Texture2D.whiteTexture);
            GUI.color = Color.white;

            float w = Mathf.Min(900, Screen.width - 40), h = Mathf.Min(640, Screen.height - 40);
            var area = new Rect((Screen.width - w) / 2, (Screen.height - h) / 2, w, h);
            GUI.Box(area, GUIContent.none, card);
            GUILayout.BeginArea(new Rect(area.x + 16, area.y + 12, w - 32, h - 24));
            GUILayout.Label("EE 7500 · Assignment 4 · Lyapunov-based adaptive control", titleS);
            GUILayout.Label("<i>Naimul Haque · Unity demo with the VoodooPlay drone and the ArmLink SO-101 robot arm</i>",
                new GUIStyle(body) { alignment = TextAnchor.MiddleCenter });
            GUILayout.Space(8);
            tab = GUILayout.Toolbar(tab, new[] { "Projects", "Options", "Controls" }, GUILayout.Height(28));
            GUILayout.Space(8);
            scroll = GUILayout.BeginScrollView(scroll);
            if (tab == 0) ProjectsTab(w);
            else if (tab == 1) OptionsTab();
            else ControlsTab();
            GUILayout.EndScrollView();
            GUILayout.EndArea();
        }

        void ProjectsTab(float w)
        {
            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(card, GUILayout.Width((w - 50) / 2));
            GUILayout.Label("Drone project", h2);
            GUILayout.Label("Quadrotor (Lee et al. 2010, m = 4.34 kg) tracking a 3-D loop with <b>unknown total mass</b>. " +
                            "Compare baseline PD, the Lyapunov gradient law and gradient + integral concurrent learning. " +
                            "The robot arm hands the drone a payload in flight (the mass jumps), and you can drop it again.", body);
            GUILayout.Space(6);
            if (GUILayout.Button("Start drone project  (D)", bigBtn)) Show(DemoProject.Drone);
            GUILayout.EndVertical();
            GUILayout.Space(10);
            GUILayout.BeginVertical(card, GUILayout.Width((w - 50) / 2));
            GUILayout.Label("Robot-arm project", h2);
            GUILayout.Label("SO-101 arm doing pick-and-place with a box of <b>unknown mass</b>. A per-joint Lyapunov " +
                            "adaptive law estimates the load mass, joint inertia and damping online while the load changes at " +
                            "each grasp and release. Compare with PD + nominal gravity compensation.", body);
            GUILayout.Space(6);
            if (GUILayout.Button("Start robot-arm project  (A)", bigBtn)) Show(DemoProject.Arm);
            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
            GUILayout.Space(10);
            GUILayout.Label("Tip: open <b>Options</b> to change the unknown masses, gains, trajectory, wind and display. " +
                            "Press <b>Esc</b> in a project to come back here, or <b>Tab</b> to switch projects.", body);
#if !UNITY_WEBGL
            GUILayout.Space(6);
            if (GUILayout.Button("Quit", GUILayout.Width(120))) Application.Quit();
#endif
        }

        float Slider(string label, float v, float lo, float hi, string fmt = "F2")
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, body, GUILayout.Width(250));
            v = GUILayout.HorizontalSlider(v, lo, hi, GUILayout.Width(300));
            GUILayout.Label(v.ToString(fmt), body, GUILayout.Width(60));
            GUILayout.EndHorizontal();
            return v;
        }

        void OptionsTab()
        {
            GUILayout.Label("Drone project", h2);
            droneMassGuess = Slider("Initial mass estimate m_hat(0) (kg)", droneMassGuess, 0.5f, 8f);
            dronePayload = Slider("Payload handed over by the arm (kg)", dronePayload, 0.1f, 3f);
            droneGain = Slider("Adaptation gain ×", droneGain, 0.1f, 3f);
            droneRadius = Slider("Trajectory radius (m)", droneRadius, 1.5f, 6f);
            droneOmega = Slider("Trajectory angular speed ω (rad/s)", droneOmega, 0.1f, 1.2f);
            windAmp = Slider("Wind gust amplitude (N)", windAmp, 0f, 20f, "F1");
            GUILayout.BeginHorizontal();
            GUILayout.Label("Start controller", body, GUILayout.Width(250));
            droneStartMode = GUILayout.Toolbar(droneStartMode, new[] { "Baseline", "Gradient", "Gradient+ICL" });
            GUILayout.EndHorizontal();
            dronePurge = GUILayout.Toggle(dronePurge, " ICL stack purge enabled");
            GUILayout.Space(8);
            GUILayout.Label("Robot-arm project", h2);
            armBoxMass = Slider("Box mass (kg)", armBoxMass, 0f, 3f);
            armGain = Slider("Adaptation gain ×", armGain, 0.1f, 3f);
            armInitScale = Slider("Initial J_hat, b_hat (fraction of true)", armInitScale, 0.1f, 2f);
            armSegTime = Slider("Motion segment time (s)", armSegTime, 0.6f, 3f);
            GUILayout.Space(8);
            GUILayout.Label("Simulation & display", h2);
            simSpeed = Slider("Simulation speed ×", simSpeed, 0.25f, 4f);
            showPath = GUILayout.Toggle(showPath, " Show reference path");
            showTrail = GUILayout.Toggle(showTrail, " Show drone trail");
            showHud = GUILayout.Toggle(showHud, " Show HUD panels");
            bool sh = GUILayout.Toggle(showShadows, " Shadows");
            if (sh != showShadows) { showShadows = sh; foreach (var l in FindObjectsByType<Light>(FindObjectsSortMode.None)) l.shadows = sh ? LightShadows.Soft : LightShadows.None; }
            GUILayout.BeginHorizontal();
            GUILayout.Label("Start camera view", body, GUILayout.Width(250));
            startCam = GUILayout.SelectionGrid(startCam, CameraRig.ModeNames, 4);
            GUILayout.EndHorizontal();
            var names = QualitySettings.names;
            if (names.Length > 1)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label("Graphics quality", body, GUILayout.Width(250));
                int nq = GUILayout.Toolbar(Mathf.Clamp(quality, 0, names.Length - 1), names);
                if (nq != quality) { quality = nq; QualitySettings.SetQualityLevel(nq, true); }
                GUILayout.EndHorizontal();
            }
            GUILayout.Space(6);
            GUILayout.Label("Options apply when a project starts.", body);
        }

        void ControlsTab()
        {
            GUILayout.Label("General", h2);
            GUILayout.Label("Esc menu · Tab switch project · H hide help · +/− simulation speed · R reset · E reset estimates", body);
            GUILayout.Label("Camera", h2);
            GUILayout.Label(CameraRig.HelpText, body);
            GUILayout.Label("Drone project", h2);
            GUILayout.Label("1 baseline · 2 gradient · 3 gradient + ICL · L arm loads payload · U drop payload · W wind · P ICL purge", body);
            GUILayout.Label("Robot-arm project", h2);
            GUILayout.Label("1 baseline · 2 adaptive · [ / ] box mass −/+ · T joint disturbance", body);
        }
    }
}

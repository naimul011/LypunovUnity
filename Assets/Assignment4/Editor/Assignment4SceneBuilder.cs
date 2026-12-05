using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace Assignment4.EditorTools
{
    /// <summary>
    /// Builds the Assignment 4 demo into Assets/Scenes/SampleScene.unity:
    /// ground, pedestal, ArmLink SO-101 arm, VoodooPlay drone with the adaptive controller,
    /// payload box, reference path, HUD and orbit camera.
    /// Runs once automatically after this script first compiles; re-run from the menu
    /// "Assignment 4 > Build Demo Scene" at any time (it replaces the previous demo objects).
    /// </summary>
    [InitializeOnLoad]
    public static class Assignment4SceneBuilder
    {
        const string ScenePath = "Assets/Scenes/SampleScene.unity";
        const string RootName = "Assignment4_Demo";
        const string MatDir = "Assets/Assignment4/Materials";
        const string ArmFbx = "Assets/ArmLink/Models/Arm - Unity.fbx";
        const string ArmMat = "Assets/ArmLink/Materials/BlackPLAMaterial.mat";
        const string DronePrefab = "Assets/VoodooPlay/Prefab/Drone.prefab";
        const string DroneTex = "Assets/VoodooPlay/Models/Materials/";

        static string FlagKey => "A4_DemoBuilt_v3_" + Application.dataPath;

        static Assignment4SceneBuilder()
        {
            EditorApplication.delayCall += AutoBuildOnce;
        }

        static void AutoBuildOnce()
        {
            if (EditorPrefs.GetBool(FlagKey, false)) return;
            if (EditorApplication.isPlayingOrWillChangePlaymode || EditorApplication.isCompiling || EditorApplication.isUpdating)
            {
                EditorApplication.delayCall += AutoBuildOnce;
                return;
            }
            var active = SceneManager.GetActiveScene();
            if (active.path != ScenePath && active.isDirty) return; // never discard the user's unsaved work
            EditorPrefs.SetBool(FlagKey, true);
            BuildDemoScene();
        }

        [MenuItem("Assignment 4/Build Demo Scene")]
        public static void BuildDemoScene()
        {
            var scene = SceneManager.GetActiveScene();
            if (scene.path != ScenePath)
            {
                if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
                scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            }

            var old = GameObject.Find(RootName);
            if (old) Object.DestroyImmediate(old);

            Directory.CreateDirectory(MatDir);
            var matGround = LitMat("A4_Ground", new Color(0.32f, 0.34f, 0.37f), 0.2f);
            var matPedestal = LitMat("A4_Pedestal", new Color(0.75f, 0.76f, 0.78f), 0.4f);
            var matPayload = LitMat("A4_Payload", new Color(1.0f, 0.55f, 0.1f), 0.3f);
            var matServo = LitMat("A4_Servo", new Color(0.12f, 0.16f, 0.25f), 0.6f);
            var matRef = UnlitMat("A4_RefLine", new Color(0.2f, 0.9f, 1f));
            var matTrail = UnlitMat("A4_Trail", new Color(1f, 0.3f, 0.25f));
            var matDrone = DroneMat();
            var matArm = AssetDatabase.LoadAssetAtPath<Material>(ArmMat);

            var root = new GameObject(RootName);
            var env = new GameObject("Environment"); env.transform.SetParent(root.transform);
            var droneProject = new GameObject("DroneProject"); droneProject.transform.SetParent(root.transform);
            var armProject = new GameObject("ArmProject"); armProject.transform.SetParent(root.transform);

            // ---------- environment ----------
            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
            ground.name = "Ground"; ground.transform.SetParent(env.transform);
            ground.transform.localScale = new Vector3(4, 1, 4);
            ground.GetComponent<Renderer>().sharedMaterial = matGround;

            const float pedH = 0.75f;
            var pedestal = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            pedestal.name = "Pedestal"; pedestal.transform.SetParent(env.transform);
            pedestal.transform.position = new Vector3(0, pedH / 2, 0);
            pedestal.transform.localScale = new Vector3(2.6f, pedH / 2, 2.6f);
            pedestal.GetComponent<Renderer>().sharedMaterial = matPedestal;

            // ---------- robot arm (ArmLink SO-101) ----------
            var armAsset = AssetDatabase.LoadAssetAtPath<GameObject>(ArmFbx);
            GameObject arm = null;
            float L = 1.2f;
            if (armAsset)
            {
                arm = (GameObject)PrefabUtility.InstantiatePrefab(armAsset);
                arm.name = "SO101_Arm (ArmLink)";
                arm.transform.SetParent(root.transform);
                arm.transform.position = Vector3.zero;
                arm.transform.localScale = Vector3.one;
                var b0 = Bounds(arm);
                float scale = 1.3f / Mathf.Max(0.01f, b0.size.y);     // rest pose ~1.3 m tall in the demo
                arm.transform.localScale = Vector3.one * scale;
                var b1 = Bounds(arm);
                arm.transform.position += new Vector3(0, pedH - b1.min.y, 0);
                var panJ = FindDeep(arm.transform, "ShoulderPan");
                Vector3 baseXZ = panJ ? panJ.position : b1.center;
                arm.transform.position -= new Vector3(baseXZ.x, 0, baseXZ.z);   // base joint at the table centre
                foreach (var r in arm.GetComponentsInChildren<Renderer>())
                {
                    var mats = r.sharedMaterials;
                    bool servo = r.name.StartsWith("ServoID");
                    for (int i = 0; i < mats.Length; i++) mats[i] = servo ? matServo : (matArm ? matArm : matPedestal);
                    r.sharedMaterials = mats;
                }
                foreach (var c in arm.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(c);
                arm.AddComponent<SO101Rig>();
                Transform lift = FindDeep(arm.transform, "ShoulderLift"), elbow = FindDeep(arm.transform, "Elbow"),
                          hand = FindDeep(arm.transform, "Hand");
                if (lift && elbow && hand)
                    L = Vector3.Distance(lift.position, elbow.position) + 1.6f * Vector3.Distance(elbow.position, hand.position);
            }
            else Debug.LogWarning("[Assignment4] ArmLink model not found at " + ArmFbx);

            // ---------- payload box ----------
            const float boxSize = 0.18f;
            var template = GameObject.CreatePrimitive(PrimitiveType.Cube);
            template.name = "PayloadBox_Template (1 kg)";
            template.transform.SetParent(droneProject.transform);
            template.transform.localScale = Vector3.one * boxSize;
            template.GetComponent<Renderer>().sharedMaterial = matPayload;
            template.SetActive(false);

            var spawn = new GameObject("PayloadSpawn").transform;
            spawn.SetParent(droneProject.transform);
            float spawnR = Mathf.Clamp(0.45f * L, 0.35f, 0.8f);
            spawn.position = new Vector3(spawnR * 0.8f, pedH + boxSize / 2 + 0.001f, spawnR * 0.6f);

            // ---------- drone ----------
            var droneGo = new GameObject("Drone (adaptive controller)");
            droneGo.transform.SetParent(droneProject.transform);
            var visual = new GameObject("Visual").transform;
            visual.SetParent(droneGo.transform, false);
            var droneAsset = AssetDatabase.LoadAssetAtPath<GameObject>(DronePrefab);
            float droneHalfH = 0.08f;
            if (droneAsset)
            {
                var model = (GameObject)PrefabUtility.InstantiatePrefab(droneAsset);
                model.name = "Drone (VoodooPlay)";
                model.transform.SetParent(visual, false);
                foreach (var r in model.GetComponentsInChildren<Renderer>())
                {
                    var mats = r.sharedMaterials;
                    for (int i = 0; i < mats.Length; i++) mats[i] = matDrone;
                    r.sharedMaterials = mats;
                }
                foreach (var c in model.GetComponentsInChildren<Collider>()) Object.DestroyImmediate(c);
                var b = Bounds(model);
                float span = Mathf.Max(b.size.x, b.size.z);
                float s = 0.7f / Mathf.Max(0.001f, span);              // Lee et al.: arm length 0.315 m -> ~0.7 m span
                model.transform.localScale *= s;
                b = Bounds(model);
                model.transform.position -= b.center - visual.position;
                droneHalfH = Bounds(model).extents.y;
            }
            else Debug.LogWarning("[Assignment4] Drone prefab not found at " + DronePrefab);

            var hook = new GameObject("PayloadHook").transform;
            hook.SetParent(visual, false);
            hook.localPosition = new Vector3(0, -droneHalfH - 0.01f, 0);

            var trail = visual.gameObject.AddComponent<TrailRenderer>();
            trail.time = 10f; trail.minVertexDistance = 0.05f;
            trail.widthMultiplier = 0.035f; trail.sharedMaterial = matTrail;
            trail.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;

            var ctrl = droneGo.AddComponent<AdaptiveQuadController>();
            ctrl.center = root.transform;
            ctrl.visual = visual;

            // ---------- reference path + marker ----------
            var pathGo = new GameObject("ReferencePath");
            pathGo.transform.SetParent(droneProject.transform);
            var lr = pathGo.AddComponent<LineRenderer>();
            const int N = 240;
            lr.positionCount = N; lr.loop = true; lr.useWorldSpace = true;
            lr.widthMultiplier = 0.015f; lr.sharedMaterial = matRef;
            lr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            for (int i = 0; i < N; i++)
            {
                float t = i * (2 * Mathf.PI / ctrl.omega) / N, w = ctrl.omega;
                lr.SetPosition(i, new Vector3(ctrl.radius * Mathf.Cos(w * t), ctrl.height + ctrl.heightAmp * Mathf.Sin(2 * w * t), ctrl.radius * Mathf.Sin(w * t)));
            }
            var marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            marker.name = "ReferenceMarker p_d(t)";
            marker.transform.SetParent(droneProject.transform);
            marker.transform.localScale = Vector3.one * 0.12f;
            marker.GetComponent<Renderer>().sharedMaterial = matRef;
            Object.DestroyImmediate(marker.GetComponent<Collider>());
            marker.transform.position = new Vector3(ctrl.radius, ctrl.height, 0);
            droneGo.transform.position = marker.transform.position;

            // ---------- arm loader + HUD ----------
            var loaderGo = new GameObject("ArmPayloadLoader");
            loaderGo.transform.SetParent(droneProject.transform);
            var loader = loaderGo.AddComponent<ArmPayloadLoader>();
            loader.drone = ctrl;
            loader.armRoot = arm ? arm.transform : pedestal.transform;
            loader.droneHook = hook;
            loader.boxSpawn = spawn;
            loader.boxPrefabSource = template;
            loader.payloadMass = 1.0f;

            var hudGo = new GameObject("DemoHUD");
            hudGo.transform.SetParent(droneProject.transform);
            var hud = hudGo.AddComponent<DemoHUD>();
            hud.drone = ctrl; hud.loader = loader; hud.referenceMarker = marker.transform;

            // ---------- robot-arm project ----------
            var matPad = LitMat("A4_Pad", new Color(0.2f, 0.55f, 0.35f), 0.3f);
            var panT = arm ? FindDeep(arm.transform, "ShoulderPan") : null;
            Vector3 armBase = panT ? new Vector3(panT.position.x, 0, panT.position.z) : Vector3.zero;
            Vector3 aPos = spawn.position;
            Vector3 bPos = armBase + Quaternion.AngleAxis(-110f, Vector3.up) * (aPos - armBase);
            Transform MakeMarker(string n, Vector3 p)
            {
                var pad = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                pad.name = n; pad.transform.SetParent(armProject.transform);
                pad.transform.position = new Vector3(p.x, pedH + 0.003f, p.z);
                pad.transform.localScale = new Vector3(boxSize * 1.6f, 0.003f, boxSize * 1.6f);
                pad.GetComponent<Renderer>().sharedMaterial = matPad;
                Object.DestroyImmediate(pad.GetComponent<Collider>());
                var m = new GameObject(n + "_BoxCentre").transform;
                m.SetParent(armProject.transform); m.position = p;
                return m;
            }
            var markA = MakeMarker("PlaceA", aPos);
            var markB = MakeMarker("PlaceB", bPos);
            var armCtrlGo = new GameObject("ArmAdaptiveController");
            armCtrlGo.transform.SetParent(armProject.transform);
            var armBox = GameObject.CreatePrimitive(PrimitiveType.Cube);
            armBox.name = "ArmBox (unknown mass)";
            armBox.transform.SetParent(armCtrlGo.transform);
            armBox.transform.localScale = Vector3.one * boxSize;
            armBox.transform.position = aPos;
            armBox.GetComponent<Renderer>().sharedMaterial = matPayload;
            var tipMarker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            tipMarker.name = "DesiredJawMarker";
            tipMarker.transform.SetParent(armProject.transform);
            tipMarker.transform.localScale = Vector3.one * 0.05f;
            tipMarker.GetComponent<Renderer>().sharedMaterial = matRef;
            Object.DestroyImmediate(tipMarker.GetComponent<Collider>());
            var armCtrl = armCtrlGo.AddComponent<ArmAdaptiveController>();
            armCtrl.armRoot = arm ? arm.transform : pedestal.transform;
            armCtrl.boxA = markA; armCtrl.boxB = markB; armCtrl.box = armBox;
            armCtrl.desiredTipMarker = tipMarker.transform;
            var armHudGo = new GameObject("ArmHUD");
            armHudGo.transform.SetParent(armProject.transform);
            var armHud = armHudGo.AddComponent<ArmHUD>();
            armHud.arm = armCtrl;

            // ---------- camera ----------
            var cam = Camera.main ? Camera.main : Object.FindFirstObjectByType<Camera>();
            if (!cam)
            {
                var camGo = new GameObject("Main Camera") { tag = "MainCamera" };
                cam = camGo.AddComponent<Camera>();
            }
            var oldOrbit = cam.GetComponent<OrbitCamera>();
            if (oldOrbit) Object.DestroyImmediate(oldOrbit);
            var rig = cam.GetComponent<CameraRig>();
            if (!rig) rig = cam.gameObject.AddComponent<CameraRig>();
            rig.pivot = pedestal.transform;
            rig.target = droneGo.transform;
            rig.onboardMount = visual;
            cam.nearClipPlane = 0.03f;
            Quaternion q = Quaternion.Euler(rig.pitch, rig.yaw, 0);
            cam.transform.SetPositionAndRotation(Vector3.up * 1.5f - q * Vector3.forward * rig.distance, q);

            // ---------- main menu ----------
            var menuGo = new GameObject("DemoMenu");
            menuGo.transform.SetParent(root.transform);
            var menu = menuGo.AddComponent<DemoMenu>();
            menu.droneProject = droneProject; menu.armProject = armProject;
            menu.drone = ctrl; menu.loader = loader; menu.droneHud = hud;
            menu.arm = armCtrl; menu.armHud = armHud; menu.rig = rig;
            menu.pedestal = pedestal.transform; menu.referencePath = lr;
            menu.droneTrail = trail; menu.droneVisual = visual;

            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Selection.activeGameObject = droneGo;
            Debug.Log("[Assignment4] Demo scene built in " + ScenePath + ". Press Play: a menu lets you pick the drone or robot-arm project.");
        }

        [MenuItem("Assignment 4/Build WebGL (browser demo)")]
        public static void BuildWebGL()
        {
            string outDir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Builds", "WebGL"));
            PlayerSettings.WebGL.compressionFormat = WebGLCompressionFormat.Disabled;
            PlayerSettings.WebGL.decompressionFallback = false;
            var opts = new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = outDir,
                target = BuildTarget.WebGL,
                options = BuildOptions.None
            };
            var report = BuildPipeline.BuildPlayer(opts);
            Debug.Log("[Assignment4] WebGL build " + report.summary.result + " -> " + outDir +
                      "\nServe it with:  python -m http.server 8000  (run inside that folder), then open http://localhost:8000");
            if (report.summary.result == UnityEditor.Build.Reporting.BuildResult.Succeeded) EditorUtility.RevealInFinder(outDir);
        }

        [MenuItem("Assignment 4/Build Windows EXE")]
        public static void BuildWindows()
        {
            if (Application.isBatchMode) { EditorPrefs.SetBool(FlagKey, true); BuildDemoScene(); }
            string outDir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Builds", "Windows"));
            Directory.CreateDirectory(outDir);
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = Path.Combine(outDir, "LyapunovAdaptiveDemo.exe"),
                target = BuildTarget.StandaloneWindows64,
                options = BuildOptions.None
            });
            Debug.Log("[Assignment4] Windows build " + report.summary.result + " -> " + outDir);
            if (Application.isBatchMode) EditorApplication.Exit(report.summary.result == UnityEditor.Build.Reporting.BuildResult.Succeeded ? 0 : 1);
        }

        // ---------------- helpers ----------------
        static Bounds Bounds(GameObject go)
        {
            var rs = go.GetComponentsInChildren<Renderer>();
            if (rs.Length == 0) return new Bounds(go.transform.position, Vector3.one * 0.1f);
            var b = rs[0].bounds;
            foreach (var r in rs) b.Encapsulate(r.bounds);
            return b;
        }

        static Transform FindDeep(Transform t, string n)
        {
            foreach (var c in t.GetComponentsInChildren<Transform>(true)) if (c.name == n) return c;
            return null;
        }

        static Material SaveMat(Material m, string name)
        {
            string path = MatDir + "/" + name + ".mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (existing) { existing.shader = m.shader; existing.CopyPropertiesFromMaterial(m); EditorUtility.SetDirty(existing); return existing; }
            AssetDatabase.CreateAsset(m, path);
            return m;
        }

        static Shader Lit => Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        static Shader Unlit => Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color");

        static Material LitMat(string name, Color c, float smooth)
        {
            var m = new Material(Lit);
            m.SetColor("_BaseColor", c); m.SetColor("_Color", c);
            m.SetFloat("_Smoothness", smooth);
            return SaveMat(m, name);
        }

        static Material UnlitMat(string name, Color c)
        {
            var m = new Material(Unlit);
            m.SetColor("_BaseColor", c); m.SetColor("_Color", c);
            return SaveMat(m, name);
        }

        static Material DroneMat()
        {
            // The VoodooPlay material uses the built-in Standard shader (renders pink in URP); rebuild it for URP.
            var m = new Material(Lit);
            var albedo = AssetDatabase.LoadAssetAtPath<Texture2D>(DroneTex + "Drone_Albedo.png");
            var normal = AssetDatabase.LoadAssetAtPath<Texture2D>(DroneTex + "Drone_NormalMap.png");
            var emis = AssetDatabase.LoadAssetAtPath<Texture2D>(DroneTex + "Drone_Emission.png");
            var occ = AssetDatabase.LoadAssetAtPath<Texture2D>(DroneTex + "Drone_Occlusion.png");
            m.SetColor("_BaseColor", Color.white);
            if (albedo) m.SetTexture("_BaseMap", albedo);
            if (normal)
            {
                var imp = AssetImporter.GetAtPath(DroneTex + "Drone_NormalMap.png") as TextureImporter;
                if (imp && imp.textureType != TextureImporterType.NormalMap) { imp.textureType = TextureImporterType.NormalMap; imp.SaveAndReimport(); }
                m.SetTexture("_BumpMap", normal); m.EnableKeyword("_NORMALMAP");
            }
            if (occ) { m.SetTexture("_OcclusionMap", occ); m.EnableKeyword("_OCCLUSIONMAP"); }
            if (emis)
            {
                m.SetTexture("_EmissionMap", emis); m.SetColor("_EmissionColor", Color.white * 1.5f);
                m.EnableKeyword("_EMISSION");
                m.globalIlluminationFlags = MaterialGlobalIlluminationFlags.RealtimeEmissive;
            }
            m.SetFloat("_Smoothness", 0.55f);
            m.SetFloat("_Metallic", 0.3f);
            return SaveMat(m, "A4_Drone_URP");
        }
    }
}

using System.Collections;
using System.IO;
using UnityEngine;

namespace Assignment4
{
    /// <summary>
    /// Scripted screenshot capture for the report:  LyapunovAdaptiveDemo.exe -batchmode -autoshots &lt;folder&gt;
    /// Renders the main camera into an off-screen texture (no window needed), steps through the drone and arm projects.
    /// </summary>
    public class AutoShots : MonoBehaviour
    {
        public DemoMenu menu;
        public string folder;
        public int width = 1600, height = 900;

        IEnumerator Start()
        {
            Application.targetFrameRate = 60;
            Directory.CreateDirectory(folder);
            var rig = menu.rig;
            var cam = rig.GetComponent<Camera>();

            // ---- drone project ----
            menu.Show(DemoProject.Drone);
            rig.SetMode(CamMode.Orbit); rig.distance = 8f; rig.yaw = 35f; rig.pitch = 24f;
            yield return new WaitForSeconds(9f);
            Shot(cam, "drone_overview");
            rig.SetMode(CamMode.Chase); rig.distance = 7f;
            yield return new WaitForSeconds(3f);
            Shot(cam, "drone_chase");
            rig.SetMode(CamMode.TopDown); rig.distance = 7.5f;
            yield return new WaitForSeconds(3f);
            Shot(cam, "drone_topdown");

            // payload hand-off by the arm
            menu.loader.StartLoading();
            Vector3 outDir = Vector3.ProjectOnPlane(menu.loader.boxSpawn.position - menu.pedestal.position, Vector3.up).normalized;
            Vector3 side = Vector3.Cross(Vector3.up, outDir);
            rig.SetMode(CamMode.Orbit); rig.follow = false; rig.distance = 4.2f; rig.pitch = 12f;
            rig.yaw = Mathf.Atan2(side.x, side.z) * Mathf.Rad2Deg;
            float t0 = Time.time;
            while (menu.loader.phase != ArmPayloadLoader.Phase.Approach && Time.time - t0 < 14f) yield return null;
            yield return new WaitForSeconds(1.0f);
            Shot(cam, "handoff_1_reach");
            while (menu.loader.phase != ArmPayloadLoader.Phase.Present && Time.time - t0 < 30f) yield return null;
            yield return new WaitForSeconds(1.2f);
            Shot(cam, "handoff_2_present");
            while (menu.loader.phase != ArmPayloadLoader.Phase.Retract && Time.time - t0 < 40f) yield return null;
            yield return new WaitForSeconds(0.3f);
            Shot(cam, "handoff_3_attached");
            rig.distance = 7f; rig.pitch = 22f;
            yield return new WaitForSeconds(6f);
            Shot(cam, "drone_with_payload");

            // ---- robot-arm project ----
            menu.Show(DemoProject.Arm);
            // look at the arm from the side of the pick/place pads
            Vector3 mid = 0.5f * (menu.arm.boxA.position + menu.arm.boxB.position);
            Vector3 fwd = Vector3.ProjectOnPlane(menu.pedestal.position - mid, Vector3.up).normalized;
            rig.SetMode(CamMode.Orbit); rig.distance = 3.4f; rig.pitch = 26f; rig.follow = false;
            rig.yaw = Mathf.Atan2(fwd.x, fwd.z) * Mathf.Rad2Deg;
            float a0 = Time.time;
            var arm = menu.arm;
            while (arm.PhaseName != "descend" && Time.time - a0 < 10f) yield return null;
            yield return new WaitForSeconds(0.9f);
            Shot(cam, "arm_1_grasp");
            while (arm.PhaseName != "carry to B" && Time.time - a0 < 20f) yield return null;
            yield return new WaitForSeconds(0.9f);
            Shot(cam, "arm_2_carry");
            while (arm.PhaseName != "open jaw" && Time.time - a0 < 30f) yield return null;
            yield return new WaitForSeconds(0.3f);
            Shot(cam, "arm_3_place");
            rig.SetMode(CamMode.Side); rig.distance = 3.6f; rig.yaw += 60f;
            yield return new WaitForSeconds(4f);
            Shot(cam, "arm_side");

            // arm estimate log for the report
            using (var w = new StreamWriter(Path.Combine(folder, "arm_log.csv")))
            {
                w.WriteLine("t,err_deg,m_hat,m_true");
                int i = 0;
                foreach (var v in arm.log) { w.WriteLine((i * 0.05f).ToString("F2") + "," + v.x.ToString("F4") + "," + v.y.ToString("F4") + "," + v.z.ToString("F4")); i++; }
            }
            Debug.Log("[AutoShots] done -> " + folder);
            Application.Quit();
        }

        void Shot(Camera cam, string name)
        {
            var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32) { antiAliasing = 4 };
            var prevTarget = cam.targetTexture; var prevActive = RenderTexture.active;
            cam.targetTexture = rt;
            cam.Render();
            RenderTexture.active = rt;
            var tex = new Texture2D(width, height, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0);
            tex.Apply();
            cam.targetTexture = prevTarget; RenderTexture.active = prevActive;
            File.WriteAllBytes(Path.Combine(folder, name + ".png"), tex.EncodeToPNG());
            Destroy(tex); rt.Release(); Destroy(rt);
            Debug.Log("[AutoShots] " + name);
        }
    }
}

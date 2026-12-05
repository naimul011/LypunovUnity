using UnityEngine;
using UnityEngine.InputSystem;

namespace Assignment4
{
    /// <summary>Mouse-orbit camera around a pivot; F toggles following the drone.</summary>
    public class OrbitCamera : MonoBehaviour
    {
        public Transform pivot;
        public Transform followTarget;
        public float distance = 11f, yaw = 35f, pitch = 25f;
        public float minDistance = 2f, maxDistance = 30f;
        public bool follow = false;
        Vector3 focus;

        void Start() { focus = pivot ? pivot.position + Vector3.up * 1.5f : Vector3.up * 1.5f; }

        void LateUpdate()
        {
            var mouse = Mouse.current;
            var kb = Keyboard.current;
            if (kb != null && kb.fKey.wasPressedThisFrame) follow = !follow;
            if (mouse != null)
            {
                // ignore drags that start over the HUD panel (left 350 px)
                bool overHud = mouse.position.ReadValue().x < 350 && Screen.height - mouse.position.ReadValue().y < 590;
                if ((mouse.leftButton.isPressed && !overHud) || mouse.rightButton.isPressed)
                {
                    Vector2 d = mouse.delta.ReadValue();
                    yaw += d.x * 0.25f;
                    pitch = Mathf.Clamp(pitch - d.y * 0.25f, -5f, 85f);
                }
                float s = mouse.scroll.ReadValue().y;
                if (Mathf.Abs(s) > 0.01f) distance = Mathf.Clamp(distance * (s > 0 ? 0.9f : 1.1f), minDistance, maxDistance);
            }
            Vector3 goal = follow && followTarget ? followTarget.position : (pivot ? pivot.position + Vector3.up * 1.5f : Vector3.up * 1.5f);
            focus = Vector3.Lerp(focus, goal, 1f - Mathf.Exp(-5f * Time.deltaTime));
            Quaternion q = Quaternion.Euler(pitch, yaw, 0);
            transform.position = focus - q * Vector3.forward * distance;
            transform.rotation = q;
        }
    }
}

using UnityEngine;
using UnityEngine.InputSystem;

public class PedestrianCutIn : MonoBehaviour
{
    [Header("Cut-In Trigger Settings")]
    public Transform egoCar;             // Drag EgoCar here
    public float triggerDistance = 32f;  // Starts crossing when EgoCar is 32m away
    public float walkSpeed = 2.0f;       // Crossing speed (~7.2 km/h)
    public float maxCrossX = 6f;         // Stops on opposite curb

    private Vector3 startPos;
    private bool isCrossing = false;

    void Start()
    {
        startPos = transform.position;
    }

    void Update()
    {
        if (Keyboard.current != null && Keyboard.current.rKey.wasPressedThisFrame)
        {
            transform.position = startPos;
            isCrossing = false;
            return;
        }

        if (egoCar == null) return;

        float distZ = transform.position.z - egoCar.position.z;

        if (!isCrossing && distZ > 0f && distZ <= triggerDistance)
        {
            isCrossing = true;
        }

        if (isCrossing && transform.position.x < maxCrossX)
        {
            transform.Translate(Vector3.right * walkSpeed * Time.deltaTime);
        }
    }
}

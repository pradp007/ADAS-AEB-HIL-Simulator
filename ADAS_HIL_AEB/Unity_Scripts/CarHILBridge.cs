using UnityEngine;
using UnityEngine.InputSystem;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

public class CarHILBridge : MonoBehaviour
{
    [Header("1. HIL Hardware Bridge (ESP32)")]
    public bool useHardwareECU = false;
    public bool simulateECUInSoftware = true;
    public string portName = "COM4";
    public int baudRate = 115200;

    [Header("2. 1.4-Ton Vehicle Physics (1400 kg)")]
    public float vehicleMassKg = 1400f;
    public float engineForceN = 4800f;
    public float reverseForceN = 3200f;
    public float maxBrakeForceN = 11200f;
    public float maxForwardKmh = 85f;
    public float maxReverseKmh = 25f;
    public float radarRange = 60f;
    public Renderer brakeLightRenderer;

    [Header("3. Live Telemetry (Read-Only)")]
    public string currentGear = "D";
    public float currentSpeedKmh;
    public float radarDistance = 60f;
    public float relativeVelocity;
    public float timeToCollision = 99f;
    public float ecuBrakeCommand;
    public int adasState;

    private Rigidbody rb;
    private List<LineRenderer> radarBeams = new List<LineRenderer>();
    private SerialPort serialPort;
    private Thread readThread;
    private bool isRunning = false;
    private float sendTimer = 0f;

    private Vector3 startPos;
    private Quaternion startRot;
    private StringBuilder csvLog = new StringBuilder();
    private float simTime = 0f;
    private bool aebLatched = false;

    void Start()
    {
        rb = GetComponent<Rigidbody>();
        rb.mass = vehicleMassKg;
        rb.linearDamping = 0.08f;
        rb.angularDamping = 2.0f;

        startPos = transform.position;
        startRot = transform.rotation;

        for (int i = 0; i < 12; i++)
        {
            radarBeams.Add(CreateRadarLine(0.06f));
        }

        csvLog.AppendLine("Time_s,Gear,Speed_kmh,Distance_m,RelVel_ms,TTC_s,BrakeCmd,ADAS_State");

        if (useHardwareECU)
        {
            try
            {
                serialPort = new SerialPort(portName, baudRate);
                serialPort.ReadTimeout = 50;
                serialPort.WriteTimeout = 50;
                serialPort.Open();
                isRunning = true;
                readThread = new Thread(ReadESP32Loop);
                readThread.Start();
            }
            catch (System.Exception e)
            {
                Debug.LogError("Serial Open Failed: " + e.Message);
            }
        }
    }

    LineRenderer CreateRadarLine(float width)
    {
        GameObject child = new GameObject("RadarRay");
        child.transform.SetParent(transform);
        LineRenderer lr = child.AddComponent<LineRenderer>();
        lr.startWidth = width;
        lr.endWidth = width * 2.5f;
        lr.material = new Material(Shader.Find("Sprites/Default"));
        lr.positionCount = 2;
        return lr;
    }

    void FixedUpdate()
    {
        simTime += Time.fixedDeltaTime;

        float signedSpeedMs = Vector3.Dot(rb.linearVelocity, transform.forward);
        float absSpeedMs = Mathf.Abs(signedSpeedMs);
        currentSpeedKmh = absSpeedMs * 3.6f;

        Vector3 lateralVelocity = Vector3.Dot(rb.linearVelocity, transform.right) * transform.right;
        rb.AddForce(-lateralVelocity * 8f, ForceMode.Acceleration);

        // 12-Beam Radar Sweep with Exact Meter Path-Corridor Filtering
        Vector3 baseOrigin = transform.position + Vector3.up * 0.4f + transform.forward * 1.85f;
        float minDist = radarRange;

        for (int i = 0; i < radarBeams.Count; i++)
        {
            float t = i / 11f;
            float lateralOffset = Mathf.Lerp(-0.88f, 0.88f, t);
            float angleOffset = Mathf.Lerp(-12f, 12f, t);

            Vector3 rayOrigin = baseOrigin + transform.right * lateralOffset;
            Vector3 rayDir = Quaternion.Euler(0f, angleOffset, 0f) * transform.forward;

            LineRenderer lr = (LineRenderer)radarBeams.ToArray().GetValue(i);
            lr.SetPosition(0, rayOrigin);

            if (Physics.Raycast(rayOrigin, rayDir, out RaycastHit hit, radarRange))
            {
                lr.SetPosition(1, hit.point);

                float lateralMeters = Mathf.Abs(Vector3.Dot(hit.point - transform.position, transform.right));
                bool isPedestrian = hit.collider.gameObject.name.Contains("Pedestrian");

                if (lateralMeters <= 1.05f || (isPedestrian && lateralMeters <= 2.5f))
                {
                    lr.startColor = Color.red;
                    lr.endColor = Color.red;
                    if (hit.distance < minDist) minDist = hit.distance;
                }
                else
                {
                    lr.startColor = Color.yellow;
                    lr.endColor = Color.yellow;
                }
            }
            else
            {
                lr.SetPosition(1, rayOrigin + rayDir * radarRange);
                lr.startColor = new Color(0f, 1f, 0.4f, 0.6f);
                lr.endColor = new Color(0f, 1f, 0.4f, 0.1f);
            }
        }

        float prevDist = radarDistance;
        radarDistance = minDist;

        if (radarDistance < radarRange)
        {
            relativeVelocity = (prevDist - radarDistance) / Time.fixedDeltaTime;
            timeToCollision = (relativeVelocity > 0.2f) ? (radarDistance / relativeVelocity) : 99f;
        }
        else
        {
            relativeVelocity = 0f;
            timeToCollision = 99f;
        }
        // Read Driver Inputs First
        var kb = Keyboard.current;
        if (kb != null && kb.rKey.wasPressedThisFrame)
        {
            ResetTestRun();
            return;
        }

        bool wPressed = kb != null && kb.wKey.isPressed;
        bool sPressed = kb != null && kb.sKey.isPressed;
        float steerInput = 0f;
        if (kb != null)
        {
            if (kb.aKey.isPressed) steerInput = -1f;
            if (kb.dKey.isPressed) steerInput = 1f;
        }

        // Hardware ECU Bridge OR Software-in-the-Loop Preview
        float targetBrake = 0f;
        if (useHardwareECU && serialPort != null && serialPort.IsOpen)
        {
            sendTimer += Time.fixedDeltaTime;
            if (sendTimer >= 0.02f)
            {
                sendTimer = 0f;
                try
                {
                    serialPort.Write($"S:{signedSpeedMs:F2},D:{radarDistance:F2},V:{relativeVelocity:F2}\n");
                }
                catch { }
            }
            targetBrake = ecuBrakeCommand;
        }
        else if (simulateECUInSoftware)
        {
            float stoppingDist = (signedSpeedMs * signedSpeedMs) / (2f * 8.0f);

            if (aebLatched && (radarDistance > stoppingDist + 12.0f || (signedSpeedMs <= 0.1f && (!wPressed || sPressed || Mathf.Abs(steerInput) > 0.1f))))
            {
                aebLatched = false;
            }

            bool allowManeuver = !aebLatched && ((signedSpeedMs <= 2.8f) || (Mathf.Abs(steerInput) > 0.1f && signedSpeedMs < 6.0f));

            if (!allowManeuver && radarDistance < 48f)
            {
                if (aebLatched || timeToCollision < 1.35f || radarDistance <= stoppingDist + 4.0f)
                {
                    aebLatched = true;
                    adasState = 2;
                    targetBrake = 1.0f;
                }
                else if (timeToCollision < 2.4f || radarDistance <= stoppingDist + 10.0f)
                {
                    adasState = 1;
                    targetBrake = 0.30f;
                }
                else
                {
                    adasState = 0;
                    targetBrake = 0f;
                }
            }
            else
            {
                adasState = 0;
                targetBrake = 0f;
            }
        }

        ecuBrakeCommand = Mathf.MoveTowards(ecuBrakeCommand, targetBrake, Time.fixedDeltaTime * 4.0f);

        float manualBrake = 0f;

        if (ecuBrakeCommand > 0.05f)
        {
            currentGear = "D (AEB)";
        }
        else if (wPressed)
        {
            if (signedSpeedMs < -0.3f)
            {
                manualBrake = 1.0f;
                currentGear = "R";
            }
            else
            {
                currentGear = "D";
                if (currentSpeedKmh < maxForwardKmh)
                {
                    rb.AddForce(transform.forward * engineForceN, ForceMode.Force);
                }
            }
        }
        else if (sPressed)
        {
            if (signedSpeedMs > 0.3f)
            {
                manualBrake = 1.0f;
                currentGear = "D";
            }
            else
            {
                currentGear = "R";
                if (currentSpeedKmh < maxReverseKmh)
                {
                    rb.AddForce(-transform.forward * reverseForceN, ForceMode.Force);
                }
            }
        }

        float activeBrake = Mathf.Max(ecuBrakeCommand, manualBrake);
        if (activeBrake > 0.02f && absSpeedMs > 0.05f)
        {
            rb.AddForce(-rb.linearVelocity.normalized * maxBrakeForceN * activeBrake, ForceMode.Force);
        }

        if (absSpeedMs > 0.2f)
        {
            float reverseDir = (signedSpeedMs >= 0f) ? 1f : -1f;
            transform.Rotate(0f, steerInput * reverseDir * 45f * Time.fixedDeltaTime, 0f);
        }

        if (brakeLightRenderer != null)
        {
            Color lightCol = (activeBrake > 0.1f) ? new Color(1f, 0.05f, 0.05f) : new Color(0.25f, 0f, 0f);
            brakeLightRenderer.material.color = lightCol;
            brakeLightRenderer.material.SetColor("_EmissionColor", lightCol * (activeBrake > 0.1f ? 3.5f : 0f));
        }

        csvLog.AppendLine($"{simTime:F2},{currentGear},{currentSpeedKmh:F1},{radarDistance:F2},{relativeVelocity:F2},{timeToCollision:F2},{activeBrake:F2},{adasState}");
    }

    public void ResetTestRun()
    {
        rb.linearVelocity = Vector3.zero;
        rb.angularVelocity = Vector3.zero;
        transform.position = startPos;
        transform.rotation = startRot;
        ecuBrakeCommand = 0f;
        adasState = 0;
        aebLatched = false;
        currentGear = "D";
    }

    void OnGUI()
    {
        Texture2D bgTex = new Texture2D(1, 1);
        bgTex.SetPixel(0, 0, new Color(0.05f, 0.06f, 0.09f, 0.80f));
        bgTex.Apply();

        GUIStyle boxStyle = new GUIStyle(GUI.skin.box);
        boxStyle.normal.background = bgTex;
        boxStyle.fontSize = 13;
        boxStyle.fontStyle = FontStyle.Bold;
        boxStyle.alignment = TextAnchor.UpperLeft;
        boxStyle.padding = new RectOffset(10, 10, 8, 8);

        string modeStr = useHardwareECU ? "HW ECU (ESP32)" : "SIL PREVIEW (1.4T)";
        string ttcStr = timeToCollision < 20f ? $"{timeToCollision:F2}s" : "CLEAR";
        string stateStr;

        if (adasState == 2)
        {
            boxStyle.normal.textColor = new Color(1f, 0.25f, 0.25f);
            stateStr = "AEB EMERGENCY BRAKE!";
        }
        else if (adasState == 1)
        {
            boxStyle.normal.textColor = Color.yellow;
            stateStr = "FCW COLLISION WARNING";
        }
        else
        {
            boxStyle.normal.textColor = new Color(0.2f, 1f, 0.4f);
            stateStr = "SAFE";
        }

        GUI.Box(new Rect(10, 10, 275, 115),
            $"MODE: {modeStr} | GEAR: [{currentGear}]\n" +
            $"SPD: {currentSpeedKmh:F1} km/h | DIST: {radarDistance:F1} m\n" +
            $"TTC: {ttcStr}\n" +
            $"ECU: {stateStr}\n" +
            $"[W] Gas  [S] Brake/Rev  [R] Reset", boxStyle);
    }

    void ReadESP32Loop()
    {
        serialPort.NewLine = "\n";
        while (isRunning && serialPort != null && serialPort.IsOpen)
        {
            try
            {
                if (serialPort.BytesToRead > 0)
                {
                    string line = serialPort.ReadLine().Trim();
                    string[] parts = line.Split(',');
                    if (parts.Length >= 2)
                    {
                        string part0 = parts.GetValue(0).ToString().Trim();
                        string part1 = parts.GetValue(1).ToString().Trim();
                        if (part0.StartsWith("B:"))
                            float.TryParse(part0.Substring(2), NumberStyles.Float, CultureInfo.InvariantCulture, out ecuBrakeCommand);
                        if (part1.StartsWith("ST:"))
                            int.TryParse(part1.Substring(3), out adasState);
                    }
                }
                else
                {
                    Thread.Sleep(5);
                }
            }
            catch { }
        }
    }

    void OnDisable()
    {
        isRunning = false;
        if (readThread != null && readThread.IsAlive)
        {
            readThread.Join(150);
        }
        if (serialPort != null)
        {
            if (serialPort.IsOpen) serialPort.Close();
            serialPort.Dispose();
            serialPort = null;
        }
    }

    void OnApplicationQuit()
    {
        OnDisable();
        string path = Path.Combine(Application.dataPath, "ADAS_Test_Log.csv");
        File.WriteAllText(path, csvLog.ToString());
        Debug.Log("Saved ADAS Telemetry CSV to: " + path);
    }
}

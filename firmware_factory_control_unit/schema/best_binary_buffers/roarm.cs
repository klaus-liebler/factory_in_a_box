using BestBinaryBuffers;

namespace roarm;

[BinaryType]
public enum ServoStatusBits : byte
{
    Ok = 0,
    CommError = 1,
    Overload = 2,
    Overheat = 3,
    Undervoltage = 4,
}

/// <summary>Aktiviert den Teach-Modus (sperrt Mission-Playback, armiert die Jog-Tracker und die
/// periodische PoseFeedback-Aussendung).</summary>
[BinaryMessage(MessageKind.Request)]
public class StartTeachModeRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class StartTeachModeResponse
{
    public bool success;
}

[BinaryMessage(MessageKind.Request)]
public class StopTeachModeRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class StopTeachModeResponse
{
    public bool success;
}

/// <summary>Setzt neue Ziel-Gelenkwinkel waehrend des Teach-Modus -- beliebig oft/schnell sendbar
/// (z.B. bei jeder Slider-Bewegung); die Firmware naehert sich per JointTracker glatt an (siehe
/// roarm_motion.hh). Event statt Request/Response, da kein Umlauf pro Nachricht noetig ist.</summary>
[BinaryMessage(MessageKind.Event)]
public class JointJogTarget
{
    [BinaryCount(6)]
    public short[] jointAnglesCentiDeg = new short[6];
}

/// <summary>Wie JointJogTarget, aber als kartesische Pose -- die Firmware macht IK
/// (roarm_kinematics.hh) und setzt daraus die Gelenk-Ziele.</summary>
[BinaryMessage(MessageKind.Event)]
public class CartesianJogTarget
{
    public short xMm;
    public short yMm;
    public short zMm;
    public short pitchCentiDeg;
    public short rollCentiDeg;
    public short gripperCentiDeg;
}

/// <summary>Laufende Ist-Werte waehrend des Teach-Modus, ca. alle 100ms gesendet.</summary>
[BinaryMessage(MessageKind.Event)]
public class PoseFeedback
{
    [BinaryCount(6)]
    public short[] jointAnglesCentiDeg = new short[6];
    public short xMm;
    public short yMm;
    public short zMm;
    public short pitchCentiDeg;
    public short rollCentiDeg;
    [BinaryCount(7)]
    public ServoStatusBits[] servoStatus = new ServoStatusBits[7];
}

[BinaryMessage(MessageKind.Request)]
public class ListMissionsRequest
{
}

/// <summary>Nur eine Variante (MissionSummary) implementiert dieses Interface -- BinaryUnion wird
/// hier ausschliesslich gebraucht, weil ein Array aus direkten Klassenreferenzen vom Generator
/// nicht unterstuetzt wird (siehe BestBinaryBuffers-README).</summary>
[BinaryUnion]
public interface IMissionSummary
{
}

[BinaryType]
public class MissionSummary : IMissionSummary
{
    public ushort missionIndex;
    // Matches RoArmMissionStore::kMaxNameLength (roarm_mission_store.hh).
    [BinaryMaxEncodedByteLength(31)] public string name = "";
}

[BinaryMessage(MessageKind.Response)]
public class ListMissionsResponse
{
    // Matches the MissionSummary list of 32 in src/roarm/roarm.cpp (ListMissionsRequest).
    [BinaryMaxItemCount(32)] public IMissionSummary[] missions = System.Array.Empty<IMissionSummary>();
}

[BinaryMessage(MessageKind.Request)]
public class GetMissionRequest
{
    public ushort missionIndex;
}

[BinaryMessage(MessageKind.Response)]
public class GetMissionResponse
{
    public bool found;
    public ushort missionIndex;
    // Bounds match RoArmSetupAndLoop::kMaxNameLength / kMaxStepsPerMission (roarm.hh).
    [BinaryMaxEncodedByteLength(31)] public string name = "";
    [BinaryMaxItemCount(64)] public IMissionStep[] steps = System.Array.Empty<IMissionStep>();
}

[BinaryMessage(MessageKind.Request)]
public class SaveMissionRequest
{
    public ushort missionIndex;
    [BinaryMaxEncodedByteLength(31)] public string name = "";
    [BinaryMaxItemCount(64)] public IMissionStep[] steps = System.Array.Empty<IMissionStep>();
}

[BinaryMessage(MessageKind.Response)]
public class SaveMissionResponse
{
    public bool success;
    public short errorCode;
}

[BinaryMessage(MessageKind.Request)]
public class DeleteMissionRequest
{
    public ushort missionIndex;
}

[BinaryMessage(MessageKind.Response)]
public class DeleteMissionResponse
{
    public bool success;
}

/// <summary>Liefert die Namen der Eintraege aus der Mission-GPIO-Tabelle (siehe
/// roarm_mission_gpio.hh) fuer das GPIO-Schritt-Dropdown im Teach-UI.</summary>
[BinaryMessage(MessageKind.Request)]
public class GetMissionGpioListRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class GetMissionGpioListResponse
{
    // RoArmMissionGpio::kCount is currently 4 (roarm_mission_gpio.hh); 8/31 leaves headroom for
    // the placeholder entries there to be filled in without needing a schema change.
    [BinaryMaxItemCount(8)] [BinaryMaxEncodedByteLength(31)] public string[] names = System.Array.Empty<string>();
}

// ---- Servo-Inbetriebnahme (Seite "RoArm-Servos", web/src/workspaces/roarm/servo-setup-app.ts) ----------
// Jede dieser Anfragen startet oder verlaengert den Servicebetrieb: der Arm-Betrieb (Positionen an
// die Servos 11..17, Rueckmeldungen) ruht, bis ServoServiceEndRequest kommt oder 10 s lang keine
// Anfrage. Abgelehnt (Busy), solange eine Mission laeuft oder das IEC-Programm Steuerquelle ist.

[BinaryType]
public enum ServoResult : byte
{
    Ok = 0,
    /// <summary>Der Servo antwortet nicht (oder nicht mit gueltiger Pruefsumme).</summary>
    NoAnswer = 1,
    /// <summary>Mission laeuft oder das IEC-Programm ist Steuerquelle.</summary>
    Busy = 2,
    /// <summary>Unzulaessige ID, Adresse oder Laenge.</summary>
    Invalid = 3,
}

/// <summary>Ping an firstId .. firstId + count - 1 (count hoechstens 8: ein Servo ohne Antwort
/// kostet ca. 6 ms im I/O-Zyklus). Ein Bus-Scan sind viele dieser Anfragen.</summary>
[BinaryMessage(MessageKind.Request)]
public class ServoPingRequest
{
    public byte firstId;
    public byte count;
}

[BinaryMessage(MessageKind.Response)]
public class ServoPingResponse
{
    public ServoResult result;
    [BinaryMaxItemCount(8)] public byte[] found = System.Array.Empty<byte>();
}

/// <summary>Die Speichertabelle (STS-Serie, Adressen 0..70) eines Servos.</summary>
[BinaryMessage(MessageKind.Request)]
public class ServoReadRequest
{
    public byte id;
}

[BinaryMessage(MessageKind.Response)]
public class ServoReadResponse
{
    public ServoResult result;
    public byte id;
    [BinaryCount(71)] public byte[] memory = new byte[71];
}

/// <summary>Schreibt data ab address; unter 40 (EEPROM) entsperrt die Firmware das EEPROM dafuer.</summary>
[BinaryMessage(MessageKind.Request)]
public class ServoWriteRequest
{
    public byte id;
    public byte address;
    [BinaryMaxItemCount(8)] public byte[] data = System.Array.Empty<byte>();
}

[BinaryMessage(MessageKind.Response)]
public class ServoWriteResponse
{
    public ServoResult result;
}

/// <summary>Neue Bus-Adresse (im EEPROM). Nur ein Servo mit der alten ID darf am Bus sein.</summary>
[BinaryMessage(MessageKind.Request)]
public class ServoSetIdRequest
{
    public byte id;
    public byte newId;
}

[BinaryMessage(MessageKind.Response)]
public class ServoSetIdResponse
{
    public ServoResult result;
}

/// <summary>Beendet den Servicebetrieb: die Servos 11..17 werden neu gesucht (ohne Neustart).</summary>
[BinaryMessage(MessageKind.Request)]
public class ServoServiceEndRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class ServoServiceEndResponse
{
    /// <summary>Wie viele der sieben Arm-Servos jetzt antworten.</summary>
    public byte answering;
}

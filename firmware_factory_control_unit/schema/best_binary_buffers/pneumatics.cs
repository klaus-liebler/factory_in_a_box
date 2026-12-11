using BestBinaryBuffers;

namespace pneumatics;

/// <summary>Regelrelevante Mess- und Stellwerte der Druckregelstrecke (s.
/// docs/druckregelstrecke-modes.md), periodisch gesendet -- bewusst kompakt (ein einzelnes
/// Registerfeld je Groesse statt des kompletten Modbus-Registersatzes), damit der clientseitige
/// Regler im Reglerbetrieb-Modus (500ms-Zyklus) sie unabhaengig vom schwereren Mehr-Paket-
/// "/api/registers"-Polling der uebrigen Seiten lesen kann. Die Antwort auf
/// PressureControlFeedbackRequest, nur an den Fragenden: die Seite fragt alle 500 ms, solange sie
/// sichtbar ist (kein Broadcast an alle Browser).</summary>
[BinaryMessage(MessageKind.Response)]
public class PressureControlFeedback
{
    public ushort pressureRaw;
    public ushort compressorPwmPermille;
    public bool valve1Open;
    public bool valve2Open;
    public bool valve3Open;
}

/// <summary>Bewusst leer: fragt PressureControlFeedback ab (Seite "Druckregelstrecke", alle 500 ms).</summary>
[BinaryMessage(MessageKind.Request)]
public class PressureControlFeedbackRequest
{
}

using BestBinaryBuffers;

namespace modbus;

/// <summary>Eine Seite der Holding- und Input-Register, binaer -- Nachfolger des frueheren
/// Ad-hoc-REST-Endpunkts GET /api/registers der HAL-Firmware, jetzt ueber denselben
/// WebSocket-Kanal wie alles andere (s. Projektentscheidung "einmalig SPA, dann nur noch binaere
/// WebSockets"). Alle Register passen nicht mehr in eine WebSocket-Nachricht (1280 Byte): die Seite
/// liest sie seitenweise (web/src/core/registers.ts fetchRegisters(), src/register_space.hpp).
/// Je Tabelle Start und Anzahl; Anzahl hoechstens 300 (die Seitengroesse), 0: diese Tabelle nicht.
/// Ein Start hinter der Tabelle oder eine groessere Anzahl lehnt das Geraet ab (Fehlerantwort).</summary>
[BinaryMessage(MessageKind.Request)]
public class GetRegistersRequest
{
    public ushort holdingStart;
    public ushort holdingCount;
    public ushort inputStart;
    public ushort inputCount;
}

[BinaryMessage(MessageKind.Response)]
public class RegistersMessage
{
    // Je Tabelle: der Start der Anfrage, die Groesse der Tabelle (register_map::holding_count /
    // input_count: bis dahin liest die Seite weiter) und die Werte ab Start - hoechstens die angefragte
    // Anzahl, hoechstens bis zum Ende der Tabelle. 300 = fcu::register_space::page_size (src/register_space.hpp);
    // src/web.cpp prueft beim Uebersetzen, dass die Nachricht in eine WebSocket-Nachricht passt.
    public ushort holdingStart;
    public ushort holdingTotal;
    [BinaryMaxItemCount(300)] public ushort[] holding = System.Array.Empty<ushort>();
    public ushort inputStart;
    public ushort inputTotal;
    [BinaryMaxItemCount(300)] public ushort[] input = System.Array.Empty<ushort>();
}

/// <summary>Schreibt aufeinanderfolgende Holding-Register ab address in einem Schreibvorgang (wie Modbus
/// FC16): ein 32-Bit-Wert (zwei Register, hohes Wort zuerst) kommt nie halb an.</summary>
[BinaryMessage(MessageKind.Request)]
public class WriteHoldingRequest
{
    public ushort address;
    [BinaryMaxItemCount(8)] public ushort[] values = System.Array.Empty<ushort>();
}

[BinaryMessage(MessageKind.Response)]
public class WriteHoldingResponse
{
    public bool success;
}

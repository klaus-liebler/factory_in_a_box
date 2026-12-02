using System.Text.Json;
using FirmwareBuilder.Common;
using FirmwareBuilder.Common.Stm32;

namespace Builder;

// The NUCLEO-H563ZI test rig (src/hal/nucleoH563, CMake preset "nucleoH563"): ST's Nucleo-144 board with the chip of
// revision 1 - LD1..LD3 are the valves, the user button B1 is light barrier 1, every other process value
// stays at its rest value. It is identified like a real board (chip UID, board archive); its board type is
// "NUCLEO-H563ZI". The first build with --preset nucleoH563 writes that type into the board's archive entry, so
// that later builds without --preset (PipelineLastBoard) find the preset again (Stm32BuildContext).
public static class NucleoBoard
{
    public const string TypeName = "NUCLEO-H563ZI";
    public const string TypeVersion = "0.0.0";
    public const string Preset = "nucleoH563";

    public static bool IsNucleoPreset(string preset) => preset is "nucleoH563" or "nucleoH563-debug";

    /// With a nucleo preset: marks the board in the archive as the test rig (once).
    public static void MarkIfNucleoPreset(IBuildContextStm32 ctx)
    {
        if (!IsNucleoPreset(ctx.Preset))
        {
            return;
        }
        var path = BoardStateStore.BoardJsonPath(ctx.BoardStorage, ctx.BoardUid);
        if (!File.Exists(path))
        {
            return;
        }
        var board = JsonSerializer.Deserialize<BoardRecord>(File.ReadAllText(path), JsonDefaults.Compact)
            ?? throw new InvalidOperationException($"{path} konnte nicht gelesen werden.");
        if (board.BoardTypeName == TypeName)
        {
            return;
        }
        File.WriteAllText(path, JsonSerializer.Serialize(board with { BoardTypeName = TypeName, BoardTypeVersion = TypeVersion },
                                                         JsonDefaults.Pretty) + "\n");
        Console.WriteLine($"Board {ctx.BoardUid} als {TypeName} (Testaufbau) im Board-Archiv eingetragen.");
    }
}

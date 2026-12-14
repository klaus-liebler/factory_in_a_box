using System.Text.Json;
using FirmwareBuilder.Common;
using FirmwareBuilder.Common.Stm32;

namespace Builder;

// The board over the ROM bootloader's USB DFU instead of the ST-LINK (docs/build-process.md, "Ohne
// ST-LINK"): BOOT0 high, reset, USB cable at the board's USB-C. The connection tells the chip (Device
// ID), which decides the firmware variant before anything is built; the board itself is found by its
// unique ID when the bootloader lets it be read, else by the bootloader's USB serial number, which the
// archive keeps per board (boardSettings.dfuSerialNumber) from the first time both were known.
public static class DfuBoard
{
    public const string SerialKey = "dfuSerialNumber";
    public const string PortFlag = "--dfu-port";

    // Device ID of each chip and the presets built for it (src/hal/<revision>/hal.cmake, RTOS_CHIP).
    public const int Stm32H563 = 0x484;
    public const int Stm32H743 = 0x450;

    public static int DeviceIdForPreset(string preset) =>
        preset.StartsWith("rev3", StringComparison.Ordinal) ? Stm32H743 : Stm32H563;

    /// The chip type board_info.json records for a preset (FlashFirmware and FlashFirmwareDfu).
    public static string McuTypeForPreset(string preset) => Stm32HardwareIdentityService.McuTypeName(DeviceIdForPreset(preset));

    /// Refuses a preset built for another chip than the one connected.
    public static void RequireMatchingPreset(string preset, int deviceId)
    {
        var expected = DeviceIdForPreset(preset);
        if (expected != deviceId)
        {
            throw new InvalidOperationException(
                $"Preset \"{preset}\" ist fuer {Stm32HardwareIdentityService.McuTypeName(expected)}, angeschlossen ist " +
                $"{Stm32HardwareIdentityService.McuTypeName(deviceId)} (Device ID 0x{deviceId:X3}). " +
                (deviceId == Stm32H743 ? "Fuer die H743-Platine: --preset rev3." : "Fuer H563-Boards: --preset rev1 bzw. nucleoH563."));
        }
    }

    public static Stm32DfuDevice Identify(IBuildContextStm32 ctx) =>
        Stm32DfuService.Identify(ctx.Stm32Programmer, Cli.GetOptionalArgValue(ctx.Args, PortFlag), ctx.RootDir);

    /// The archived board with this DFU serial number, null if none (or several) has it.
    public static string? FindBoardBySerial(string boardsDir, string serial)
    {
        if (!Directory.Exists(boardsDir))
        {
            return null;
        }
        var matches = Directory.EnumerateDirectories(boardsDir)
            .Where(dir => TryRead(Path.Combine(dir, "board_info.json"))?.BoardSettings?.GetValueOrDefault(SerialKey) == serial)
            .Select(Path.GetFileName)
            .ToList();
        if (matches.Count > 1)
        {
            Console.WriteLine($"DFU-Seriennummer {serial} steht bei mehreren Boards: {string.Join(", ", matches)} -- --board angeben.");
            return null;
        }
        return matches.SingleOrDefault();
    }

    /// Records what DFU told about the board in its archive entry: the serial number, the chip type
    /// and, for a revision 3 board (the only board with an H743) without a version yet, 3.0.0, so
    /// that builds without --preset choose rev3 (Stm32BuildContext.DefaultPreset).
    public static void Remember(string boardJsonPath, Stm32DfuDevice device, string defaultBoardTypeName)
    {
        var board = TryRead(boardJsonPath) ?? throw new InvalidOperationException($"{boardJsonPath} fehlt.");
        var settings = new Dictionary<string, string>(board.BoardSettings ?? []);
        if (device.SerialNumber is { } serial)
        {
            settings[SerialKey] = serial;
        }
        var version = board.BoardTypeVersion;
        if (device.DeviceId == Stm32H743 && string.IsNullOrEmpty(version) && board.BoardTypeName == defaultBoardTypeName)
        {
            version = "3.0.0";
        }
        BoardStateStore.Save(boardJsonPath, board with
        {
            BoardSettings = settings,
            McuType = Stm32HardwareIdentityService.McuTypeName(device.DeviceId),
            BoardTypeVersion = version,
        });
    }

    private static BoardRecord? TryRead(string path) =>
        File.Exists(path) ? JsonSerializer.Deserialize<BoardRecord>(File.ReadAllText(path), JsonDefaults.Compact) : null;
}

using System.Text.Json;
using FirmwareBuilder.Common;
using FirmwareBuilder.Common.Stm32;

namespace Builder;

// The virtual FCU revision 3 board of the Renode emulation (tools/renode-demo.py, docs/kommandos.md):
// its own identity instead of borrowing a real board's - chip UID 00000000-00000000-00000001 (words
// W0..W2 as the chip has them at 0x1FF1E800; tools/run-renode-fcu.py writes them there), hostname,
// MACs, certificates and one-time password derived and kept like a real board's in the board archive.
// The CMake preset rev3-renode builds into build/rev3-renode, so the firmware of the real revision 3
// board in build/rev3 stays. The board is never written to build/.last-board-id: a later
// PipelineLastBoard still means the real board last connected.
public static class RenodeBoard
{
    public const string Preset = "rev3-renode";
    public static readonly Stm32UidReadResult Uid = new("000000000000000000000001", [0u, 0u, 1u]);
    public static readonly Stm32HardwareIdentity Identity = Stm32HardwareIdentityService.BuildIdentity(Uid);
    public static string BoardId => Identity.BoardId;

    /// Creates the board's archive entry (hardware identity snapshot and board_info.json) unless it exists.
    public static void Ensure(IBoardsDirectoryOptions storage)
    {
        var generatedDir = BoardArchiveContext.BoardGeneratedDir(storage, BoardId);
        Directory.CreateDirectory(BoardArchiveContext.BoardArchiveDir(storage, BoardId));
        Directory.CreateDirectory(generatedDir);
        var snapshotPath = Path.Combine(generatedDir, "hardware-identity.json");
        if (!File.Exists(snapshotPath))
        {
            var snapshot = new HardwareIdentitySnapshot(
                Hostname: Identity.Hostname,
                ChipUid: Identity.ChipUid,
                ChipUidWords: Uid.Words,
                UsbNcmMacBytes: Identity.UsbNcmMac,
                EthMacBytes: Identity.EthMac,
                BoardName: BuilderSettings.Current.BoardDefaults.DefaultBoardTypeName);
            File.WriteAllText(snapshotPath, JsonSerializer.Serialize(snapshot, JsonDefaults.Pretty) + "\n");
            Console.WriteLine($"Renode-Board angelegt: {BoardId} ({Identity.Hostname}) im Board-Archiv");
        }
        BoardStateStore.EnsureBoard(BoardStateStore.BoardJsonPath(storage, BoardId), updateLastConnected: false,
            now => new BoardRecord(now, now, null, new Dictionary<string, string>(), ChipUid: Identity.ChipUid,
                                   Hostname: Identity.Hostname, McuType: "STM32H743VIT6 (Renode)",
                                   BoardTypeName: BuilderSettings.Current.BoardDefaults.DefaultBoardTypeName,
                                   BoardTypeVersion: "3.0.0"));
    }
}

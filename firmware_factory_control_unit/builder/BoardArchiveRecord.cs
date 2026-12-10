using FirmwareBuilder.Common;

namespace Builder;

// The board's record in the board archive (board_info.json) must exist before the generation steps:
// GenerateWebCredentials keeps the one-time password there, NucleoBoard marks the board type there and
// GenerateDeviceArtifacts mirrors it into generated/. A new board has none yet (the flash writes one only
// after the build), so the pipeline creates it at first contact; an existing record stays untouched.
public static class BoardArchiveRecord
{
    public static BoardRecord Ensure(string boardJsonPath, string chipUid, string hostname, string boardTypeName) =>
        BoardStateStore.EnsureBoard(boardJsonPath, updateLastConnected: false,
            now => new BoardRecord(now, now, null, new Dictionary<string, string>(), ChipUid: chipUid,
                                   Hostname: hostname, BoardTypeName: boardTypeName));

    public static BoardRecord Ensure(IBuildContextStm32 ctx) =>
        Ensure(BoardStateStore.BoardJsonPath(ctx.BoardStorage, ctx.BoardUid), ctx.ChipUid, ctx.Hostname, ctx.BoardTypeName);
}

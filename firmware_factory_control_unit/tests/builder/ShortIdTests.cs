using FirmwareBuilder.Common;
using FirmwareBuilder.Common.Stm32;

namespace Builder.Tests;

// The short ID of hostname and board ID: wafer number + X + Y of the die (ChipIdStm32.ShortId). The
// last six hex digits of the UID, used before, are lot number: two revision 3 boards of one lot were
// both factory-box-303731.
public sealed class ShortIdTests : IDisposable
{
    private readonly string _dir = Directory.CreateTempSubdirectory("fcu-shortid-test-").FullName;

    public void Dispose() => Directory.Delete(_dir, recursive: true);

    private sealed record Storage(string BoardsDir) : IBoardsDirectoryOptions;

    [Theory]
    [InlineData("002C004D3333510938303731", "092c4d")]  // the two rev3 boards of one lot
    [InlineData("0036002E3333510C38303731", "0c362e")]
    [InlineData("003400343035510834303537", "083434")]
    [InlineData("000000010000000000000000", "000001")]  // the Renode board (RenodeBoard.cs)
    public void Short_id_is_wafer_x_y(string uid, string shortId)
    {
        Assert.Equal(shortId, ChipIdStm32.ShortIdOfChipUidHex(uid));
        Assert.Equal($"{shortId}_{uid.ToLowerInvariant()}", ChipIdStm32.FromChipUidHex(uid).ToBoardUid());
    }

    [Fact]
    public void Same_short_id_of_another_board_is_refused_without_own_hostname()
    {
        var hw = Stm32HardwareIdentityService.BuildIdentity(new Stm32UidReadResult("002C004D3333510938303731", [0x002C004Du, 0x33335109u, 0x38303731u]));
        Assert.Equal("factory-box-092c4d", hw.Hostname);
        var storage = new Storage(_dir);
        Stm32BoardProvisioningService.RequireUniqueShortId(storage, hw);  // empty archive

        Directory.CreateDirectory(Path.Combine(_dir, "092c4d_002c004d0000000141414141"));  // other lot, same wafer/X/Y
        Assert.Contains("overrideHostname", Assert.Throws<InvalidOperationException>(
            () => Stm32BoardProvisioningService.RequireUniqueShortId(storage, hw)).Message);

        var own = Path.Combine(_dir, hw.BoardId);
        Directory.CreateDirectory(own);
        File.WriteAllText(Path.Combine(own, "board_info.json"),
            """{"firstConnectedAtEpoch":1,"lastConnectedAtEpoch":1,"webAdminPassword":null,"boardSettings":{"overrideHostname":"fcu-anlage-2"}}""");
        Stm32BoardProvisioningService.RequireUniqueShortId(storage, hw);
    }
}

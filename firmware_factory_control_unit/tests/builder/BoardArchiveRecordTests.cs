using System.Text.Json;
using Builder;
using FirmwareBuilder.Common;

namespace Builder.Tests;

// A new board has no board_info.json in the archive until its first flash; the build steps before the
// flash (GenerateWebCredentials) need it. The pipeline creates it at first contact.
public sealed class BoardArchiveRecordTests : IDisposable
{
    private readonly string _dir = Directory.CreateTempSubdirectory("fcu-board-record-test-").FullName;

    public void Dispose() => Directory.Delete(_dir, recursive: true);

    [Fact]
    public void New_board_gets_a_record_without_password()
    {
        var path = Path.Combine(_dir, "303731_0036002e3333510c38303731", "board_info.json");
        BoardArchiveRecord.Ensure(path, "0036002E3333510C38303731", "factory-box-303731", "FCU");

        var board = JsonSerializer.Deserialize<BoardRecord>(File.ReadAllText(path), JsonDefaults.Compact)!;
        Assert.Equal("0036002E3333510C38303731", board.ChipUid);
        Assert.Equal("factory-box-303731", board.Hostname);
        Assert.Equal("FCU", board.BoardTypeName);
        Assert.Null(board.WebAdminPassword);  // GenerateWebCredentials creates it (and the label)
        Assert.True(board.FirstConnectedAtEpoch > 0);
    }

    [Fact]
    public void Existing_record_stays_untouched()
    {
        var path = Path.Combine(_dir, "board_info.json");
        const string text = """{"firstConnectedAtEpoch":1,"lastConnectedAtEpoch":2,"webAdminPassword":"Test-Pass","boardSettings":{},"boardTypeName":"NUCLEO-H563ZI"}""";
        File.WriteAllText(path, text);

        BoardArchiveRecord.Ensure(path, "X", "factory-box-x", "FCU");

        Assert.Equal(text, File.ReadAllText(path));
    }
}

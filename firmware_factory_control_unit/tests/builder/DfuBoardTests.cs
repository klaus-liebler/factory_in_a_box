using System.Text.Json;
using Builder;
using FirmwareBuilder.Common;
using FirmwareBuilder.Common.Stm32;

namespace Builder.Tests;

// The DFU mode of the builder (DfuBoard.cs, Stm32DfuService): parsing STM32_Programmer_CLI's USB
// output, choosing the variant by the chip and finding the board by its DFU serial number. The
// outputs below follow the CLI's format; real hardware checks the rest.
public sealed class DfuBoardTests : IDisposable
{
    private readonly string _dir = Directory.CreateTempSubdirectory("fcu-dfu-test-").FullName;

    public void Dispose() => Directory.Delete(_dir, recursive: true);

    private const string ListTwo = """
        =====  DFU Interface   =====

        Total number of available STM32 device in DFU mode: 2

          Device Index           : USB1
          USB Bus Number         : 001
          USB Address Number     : 004
          Product ID             : DFU in FS Mode
          Serial number          : 3360365E3034
          Firmware version       : 0x011a
          Device ID              : 0x0450

          Device Index           : USB2
          USB Bus Number         : 001
          USB Address Number     : 007
          Product ID             : DFU in FS Mode
          Serial number          : 207A33A3484D
          Firmware version       : 0x011a
          Device ID              : 0x0484
        """;

    private const string Connected = """
        USB speed   : Full Speed (12MBit/s)
        Manuf. ID   : STMicroelectronics
        Product ID  : DFU in FS Mode
        SN          : 3360365E3034
        DFU protocol: 1.1
        Board       : --
        Device ID   : 0x0450
        Device name : STM32H7xx
        """;

    [Fact]
    public void List_gives_port_serial_and_chip_of_each_device()
    {
        var list = Stm32DfuService.ParseList(ListTwo);
        Assert.Equal(2, list.Count);
        Assert.Equal(new Stm32DfuListEntry("USB1", "3360365E3034", 0x450), list[0]);
        Assert.Equal(new Stm32DfuListEntry("USB2", "207A33A3484D", 0x484), list[1]);
        Assert.Empty(Stm32DfuService.ParseList("=====  DFU Interface   =====\n\nNo STM32 device in DFU mode connected\n"));
    }

    [Fact]
    public void Connection_output_gives_chip_and_serial()
    {
        Assert.Equal(0x450, Stm32HardwareIdentityService.ParseDeviceId(Connected));
        Assert.Equal("3360365E3034", Stm32DfuService.ParseSerialNumber(Connected));
    }

    [Fact]
    public void Port_is_the_only_device_or_must_be_chosen()
    {
        var list = Stm32DfuService.ParseList(ListTwo);
        Assert.Equal("USB1", Stm32DfuService.SelectPort(list[..1], null));
        Assert.Equal("USB2", Stm32DfuService.SelectPort(list, "USB2"));
        Assert.Contains("--dfu-port", Assert.Throws<InvalidOperationException>(() => Stm32DfuService.SelectPort(list, null)).Message);
        Assert.Contains("BOOT0", Assert.Throws<InvalidOperationException>(() => Stm32DfuService.SelectPort([], null)).Message);
    }

    [Theory]
    [InlineData("rev3", DfuBoard.Stm32H743)]
    [InlineData("rev3-debug", DfuBoard.Stm32H743)]
    [InlineData("rev1", DfuBoard.Stm32H563)]
    [InlineData("nucleoH563", DfuBoard.Stm32H563)]
    public void Preset_must_fit_the_chip(string preset, int deviceId)
    {
        DfuBoard.RequireMatchingPreset(preset, deviceId);
        var other = deviceId == DfuBoard.Stm32H743 ? DfuBoard.Stm32H563 : DfuBoard.Stm32H743;
        Assert.Throws<InvalidOperationException>(() => DfuBoard.RequireMatchingPreset(preset, other));
    }

    [Fact]
    public void H743_board_is_remembered_as_revision_3_with_its_serial()
    {
        var path = Board("044517_004500173434510434363836", """{"firstConnectedAtEpoch":1,"lastConnectedAtEpoch":2,"webAdminPassword":"pw","boardSettings":{"lastDebugProbeId":"066F"},"boardTypeName":"FactoryControlUnit"}""");

        DfuBoard.Remember(path, new Stm32DfuDevice("USB1", DfuBoard.Stm32H743, "3360365E3034", null), "FactoryControlUnit");

        var board = JsonSerializer.Deserialize<BoardRecord>(File.ReadAllText(path), JsonDefaults.Compact)!;
        Assert.Equal("3.0.0", board.BoardTypeVersion);
        Assert.Equal("STM32H743", board.McuType);
        Assert.Equal("3360365E3034", board.BoardSettings[DfuBoard.SerialKey]);
        Assert.Equal("066F", board.BoardSettings[BoardSettingsKeys.LastDebugProbeId]);
        Assert.Equal("pw", board.WebAdminPassword);
        Assert.Equal("044517_004500173434510434363836", DfuBoard.FindBoardBySerial(_dir, "3360365E3034"));
        Assert.Null(DfuBoard.FindBoardBySerial(_dir, "000000000000"));
    }

    [Fact]
    public void Nucleo_and_set_versions_stay()
    {
        var nucleo = Board("a", """{"firstConnectedAtEpoch":1,"lastConnectedAtEpoch":2,"webAdminPassword":null,"boardSettings":{},"boardTypeName":"NUCLEO-H563ZI","boardTypeVersion":"0.0.0"}""");
        DfuBoard.Remember(nucleo, new Stm32DfuDevice("USB1", DfuBoard.Stm32H563, "207A33A3484D", null), "FactoryControlUnit");
        Assert.Equal("0.0.0", JsonSerializer.Deserialize<BoardRecord>(File.ReadAllText(nucleo), JsonDefaults.Compact)!.BoardTypeVersion);
    }

    private string Board(string id, string json)
    {
        var dir = Path.Combine(_dir, id);
        Directory.CreateDirectory(dir);
        var path = Path.Combine(dir, "board_info.json");
        File.WriteAllText(path, json);
        return path;
    }
}

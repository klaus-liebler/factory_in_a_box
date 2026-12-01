using FirmwareBuilder.Common.Stm32;
using UniversalRegisterAccess;
using UniversalRegisterAccess.Generators;
using UniversalRegisterAccess.Parsing;

namespace Builder.Tests;

// The BACnet objects of the register map (UniversalRegisterAccess BacnetGenerator ->
// register_map_bacnet.hpp, rto5s rtos/bacnet) and the device instance from the chip UID.
public sealed class BacnetGeneratorTests
{
    private static string Generate(string schema)
    {
        var path = Path.Combine(Path.GetTempPath(), $"bacnet_schema_{Guid.NewGuid():N}.cs");
        File.WriteAllText(path, schema);
        try
        {
            var regions = SchemaParser.Parse([path]);
            AddressAssignment.Assign(regions);
            return BacnetGenerator.Generate(regions);
        }
        finally
        {
            File.Delete(path);
        }
    }

    private const string Header = "using UniversalRegisterAccess;\n";

    [Fact]
    public void Analog_input_takes_scale_units_fault_register_and_alarm()
    {
        var cpp = Generate(Header + """
            [ModbusRegion("Versorgung")]
            public class Power
            {
                /// <summary>Busspannung</summary>
                [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 110)]
                [BacnetObject(BacnetObjectType.AnalogInput, 3, Name = "Spannung", Units = "Volts", Scale = 0.001, FaultRegister = nameof(PwrStatus))]
                [BacnetAlarm(1, LowLimit = 18, Deadband = 0.5, TimeDelay = 5)]
                [BacnetTrend(2, IntervalS = 10, Records = 30)]
                public ushort PwrBusVoltageMv;

                [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 117)]
                public ushort PwrStatus;
            }
            """);
        Assert.Contains("{.type = bn::ObjectType::AnalogInput, .instance = 3, .name = \"Spannung\", .description = \"Busspannung\", " +
                        ".value = {Table::Input, 110, 1, false}, .units = bn::Units::Volts, .scale = 0.001f", cpp);
        Assert.Contains(".max_value = 65.535f", cpp);
        Assert.Contains(".has_fault = true, .fault = {Table::Input, 117, 1, false}, .fault_reliability = bn::Reliability::NoSensor", cpp);
        Assert.Contains(".alarm = {.enabled = true, .notification_class = 1, .time_delay_s = 5, .low_limit = 18.0f, .deadband = 0.5f, " +
                        ".limit_enable = bn::limit_enable::low}", cpp);
        Assert.Contains(".monitored = {bn::ObjectType::AnalogInput, 3}, .interval_s = 10, .records = 30}", cpp);
        Assert.Contains("inline constexpr std::size_t trend_records = 30;", cpp);
    }

    [Fact]
    public void Multi_state_output_maps_states_to_register_values_and_objects_are_sorted()
    {
        var cpp = Generate(Header + """
            [ModbusRegion("Licht")]
            public class Light
            {
                [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 100)]
                [BacnetObject(BacnetObjectType.MultiStateOutput, 1, RelinquishDefault = 1, States = ["Aus", "An", "Einzeln"], StateValues = [0, 1, 0xFFFF])]
                public ushort Pattern;

                [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 20)]
                [BacnetObject(BacnetObjectType.BinaryOutput, 1, ActiveText = "offen", InactiveText = "zu")]
                public ushort Valve;
            }
            """);
        Assert.Contains("pattern_states{\"Aus\", \"An\", \"Einzeln\"}", cpp);
        Assert.Contains("pattern_state_values{0, 1, 65535}", cpp);
        Assert.Contains(".states = pattern_states, .state_values = pattern_state_values, .relinquish_default = 1.0f", cpp);
        Assert.True(cpp.IndexOf("// Valve", StringComparison.Ordinal) < cpp.IndexOf("// Pattern", StringComparison.Ordinal),
                    "Object_List order: binary outputs before multi-state outputs");
    }

    [Theory]
    [InlineData("[ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.AnalogOutput, 1)]", "ReadWrite")]
    [InlineData("[ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.MultiStateInput, 1)]", "States")]
    [InlineData("[ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.AnalogInput, 1, Units = \"Furlongs\")]", "Units")]
    [InlineData("[ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.AnalogInput, 1)] [BacnetAlarm(1)]", "HighLimit")]
    [InlineData("[ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.AnalogInput, 1, FaultRegister = \"Nope\")]", "FaultRegister")]
    [InlineData("[ModbusRegister(Access.ReadWrite)] [BacnetObject(BacnetObjectType.BinaryOutput, 1)] [BacnetAlarm(1)]", "nicht unterstuetzt")]
    public void Invalid_definitions_are_schema_errors(string attributes, string message)
    {
        var e = Assert.Throws<SchemaException>(() => Generate(Header + $$"""
            [ModbusRegion("R")]
            public class R
            {
                {{attributes}}
                public ushort Value;
            }
            """));
        Assert.Contains(message, e.Message);
    }

    [Fact]
    public void Object_identifiers_and_names_are_unique()
    {
        var e = Assert.Throws<SchemaException>(() => Generate(Header + """
            [ModbusRegion("R")]
            public class R
            {
                [ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.BinaryInput, 1)]
                public ushort A;
                [ModbusRegister(Access.ReadOnly)] [BacnetObject(BacnetObjectType.BinaryInput, 1)]
                public ushort B;
            }
            """));
        Assert.Contains("gibt es schon", e.Message);
    }

    [Fact]
    public void Device_instance_is_derived_from_the_chip_uid()
    {
        // the board factory-box-303537
        Assert.Equal(3434268u, Stm32HardwareIdentityService.ComputeBacnetInstance([0x00340034, 0x30355108, 0x34303537]));
        Assert.NotEqual(Stm32HardwareIdentityService.ComputeBacnetInstance([1, 2, 3]),
                        Stm32HardwareIdentityService.ComputeBacnetInstance([1, 2, 4]));
        Assert.All(Enumerable.Range(0, 1000).Select(i => Stm32HardwareIdentityService.ComputeBacnetInstance([(uint)i, 7, 9])),
                   v => Assert.True(v < 4194303u));  // 4194303 is the wildcard instance
    }
}

using BestBinaryBuffers;

namespace mqtt;

// The MQTT connection of the device (docs/mqtt.md): its settings and its state (web page "MQTT").
// Answered by the network thread (src/mqtt.cpp).

/// <summary>rtos::net::MqttState</summary>
[BinaryType]
public enum State : byte
{
	Stopped = 0,
	Waiting = 1,
	Resolving = 2,
	Connecting = 3,
	Handshake = 4,
	Online = 5,
}

/// <summary>rtos::net::MqttError: why the last connection (or attempt) ended.</summary>
[BinaryType]
public enum Error : byte
{
	None = 0,
	NoNetwork = 1,
	UnknownHost = 2,
	Unreachable = 3,
	Refused = 4,
	NotAuthorized = 5,
	Timeout = 6,
	ConnectionLost = 7,
	Protocol = 8,
}

[BinaryMessage(MessageKind.Request)]
public class StatusRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class StatusResponse
{
	public State state;
	public Error lastError;
	public uint connections;
	public uint published;
	public uint received;
}

/// <summary>The settings; the password stays in the device.</summary>
[BinaryMessage(MessageKind.Request)]
public class SettingsRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class SettingsResponse
{
	public bool enabled;
	public ushort port;
	public ushort intervalMs;
	public bool hasPassword;
	[BinaryMaxEncodedByteLength(63)] public string host = "";
	[BinaryMaxEncodedByteLength(31)] public string user = "";
	[BinaryMaxEncodedByteLength(47)] public string baseTopic = "";
	/// <summary>Registers to publish when they change: bit (address % 8) of byte (address / 8); 75 bytes =
	/// the addresses 0..599 (fcu::register_space::address_space, src/register_space.hpp).</summary>
	[BinaryMaxItemCount(75)] public byte[] holding = [];
	[BinaryMaxItemCount(75)] public byte[] input = [];
}

/// <summary>Stores the settings and connects again if the connection changed.</summary>
[BinaryMessage(MessageKind.Request)]
public class SetSettingsRequest
{
	public bool enabled;
	public ushort port;
	public ushort intervalMs;
	/// <summary>Keep the stored password; refused when host, port or user differ from the stored ones
	/// (it would go to another broker).</summary>
	public bool keepPassword;
	[BinaryMaxEncodedByteLength(63)] public string host = "";
	[BinaryMaxEncodedByteLength(31)] public string user = "";
	[BinaryMaxEncodedByteLength(63)] public string password = "";
	[BinaryMaxEncodedByteLength(47)] public string baseTopic = "";
	[BinaryMaxItemCount(75)] public byte[] holding = [];
	[BinaryMaxItemCount(75)] public byte[] input = [];
}

[BinaryType]
public enum SetResult : byte
{
	Ok = 0,
	/// <summary>Host, port, base topic or interval are not usable.</summary>
	Invalid = 1,
	/// <summary>The broker or the user changed: the password must be entered again.</summary>
	PasswordNeeded = 2,
}

[BinaryMessage(MessageKind.Response)]
public class SetSettingsResponse
{
	public SetResult result;
}

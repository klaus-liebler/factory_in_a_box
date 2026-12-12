using BestBinaryBuffers;

namespace comm;

// Every communication link of the device for the web UI's page "Kommunikation" (docs/communication-monitor.md):
// one Link per protocol and transport, one Client per open connection. Answered by the network thread
// (src/comm.cpp), only when asked: nothing is sent while the page is closed.

[BinaryType]
public enum Protocol : byte
{
	EtherCat = 0,
	CanOpen = 1,
	OpcUa = 2,
	ModbusTcp = 3,
	ModbusRtu = 4,
	Mqtt = 5,
	Bacnet = 6,
	/// <summary>The web UI: HTTPS requests and WebSocket messages.</summary>
	Https = 7,
}

[BinaryType]
public enum Transport : byte
{
	/// <summary>MQTT without a connection: the route decides once the broker is known.</summary>
	None = 0,
	Ethernet = 1,
	UsbNcm = 2,
	UsbCdc = 3,
	Can = 4,
	/// <summary>The ESC's own ports.</summary>
	EtherCatPorts = 5,
}

[BinaryType]
public enum LinkState : byte
{
	/// <summary>Not on this revision, or switched off.</summary>
	Off = 0,
	/// <summary>No cable, no host, no address.</summary>
	Down = 1,
	/// <summary>Ready, nobody talks to the device.</summary>
	Ready = 2,
	/// <summary>A client is connected; without connections (BACnet, Modbus RTU, CAN, EtherCAT): a message
	/// within the last 10 s.</summary>
	Active = 3,
	/// <summary>CAN bus-off.</summary>
	Error = 4,
}

[BinaryType]
public struct Link
{
	public Protocol protocol;
	public Transport transport;
	public LinkState state;
	/// <summary>The protocol's own state: EtherCAT AL status, CANopen NMT state, mqtt.State; else 0.</summary>
	public byte detail;
	/// <summary>Messages since the start: requests, frames, EtherCAT process data and mailbox.</summary>
	public uint rx;
	public uint tx;
	public uint errors;
	/// <summary>Since the last received message; 0xFFFFFFFF: none yet.</summary>
	public uint idleMs;
	/// <summary>IPv4 address of the last sender (first octet in the top byte), 0: none or not IP.</summary>
	public uint peer;
}

[BinaryType]
public struct Client
{
	public Protocol protocol;
	public Transport transport;
	public ushort port;
	public uint address;
	public uint idleMs;
}

/// <summary>How to show TraceEntry.value.</summary>
[BinaryType]
public enum ValueKind : byte
{
	None = 0,
	Unsigned = 1,
	Signed = 2,
	/// <summary>The bits of a float.</summary>
	Real = 3,
	Boolean = 4,
}

/// <summary>One operation on a link: a request with its result, or an event. The meaning of code, object,
/// item, count and status depends on the protocol: rto5s include/rtos/trace.hpp.</summary>
[BinaryType]
public struct TraceEntry
{
	public Protocol protocol;
	public Transport transport;
	public ValueKind kind;
	/// <summary>1: refused, failed or malformed.</summary>
	public byte error;
	public ushort code;
	public ushort count;
	/// <summary>Device time, as TraceResponse.nowMs.</summary>
	public uint timeMs;
	public uint peer;
	// not "object": a keyword of C#
	public uint target;
	public uint item;
	public uint value;
	public uint status;
	/// <summary>UTF-8, zero-padded: the target's name, topic or path.</summary>
	[BinaryCount(32)] public byte[] text;
}

[BinaryMessage(MessageKind.Request)]
public class StatusRequest
{
}

[BinaryMessage(MessageKind.Response)]
public class StatusResponse
{
	[BinaryMaxItemCount(12)] public Link[] links = [];
	/// <summary>2 OPC UA, 2 Modbus TCP, 2 browsers, the MQTT broker.</summary>
	[BinaryMaxItemCount(7)] public Client[] clients = [];
}

/// <summary>The trace from entry number "from" on (src/comm_trace.hpp). Entries are numbered from 0 at the start
/// of the device; the ring keeps the last 128.</summary>
[BinaryMessage(MessageKind.Request)]
public class TraceRequest
{
	public uint from;
}

[BinaryMessage(MessageKind.Response)]
public class TraceResponse
{
	/// <summary>Number of entries[0]. Larger than "from": those between were overwritten. Smaller: the device
	/// has restarted.</summary>
	public uint first;
	/// <summary>Entries recorded so far: more to fetch while first + entries.length is smaller.</summary>
	public uint total;
	public uint nowMs;
	[BinaryMaxItemCount(18)] public TraceEntry[] entries = [];
}

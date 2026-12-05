// Compatibility shim for the ArmLink asset.
// ArmLink's ArmController.cs uses System.IO.Ports.SerialPort to talk to a physical SO-101 arm.
// That API does not exist under Unity's ".NET Standard 2.1" profile (this project's setting)
// nor on WebGL, which stopped the whole project from compiling. The simulation never opens a
// serial port, so a stub that always reports "not available" is enough.
#if NET_STANDARD || NET_STANDARD_2_0 || NET_STANDARD_2_1 || UNITY_WEBGL
namespace System.IO.Ports
{
    public enum Parity { None, Odd, Even, Mark, Space }
    public enum StopBits { None, One, Two, OnePointFive }

    public class SerialPort : IDisposable
    {
        public SerialPort(string portName, int baudRate, Parity parity, int dataBits, StopBits stopBits)
        {
            PortName = portName;
        }

        public string PortName { get; set; }
        public int ReadTimeout { get; set; }
        public int WriteTimeout { get; set; }
        public bool DtrEnable { get; set; }
        public bool RtsEnable { get; set; }
        public bool IsOpen => false;
        public int BytesToRead => 0;

        public void Open()
        {
            throw new IOException("Serial ports are not available in this build profile (simulation only).");
        }

        public void Close() { }
        public void DiscardInBuffer() { }
        public void Write(byte[] buffer, int offset, int count) { }
        public int Read(byte[] buffer, int offset, int count) => 0;
        public void Dispose() { }
    }
}
#endif

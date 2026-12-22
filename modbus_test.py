
from pymodbus.client import ModbusTcpClient

PLC_IP = "192.168.208.1"
PLC_PORT = 502

client = ModbusTcpClient(
    host=PLC_IP,
    port=PLC_PORT,
    timeout=3
)

print(f"Connecting to OpenPLC at {PLC_IP}:{PLC_PORT}...")

if client.connect():
    print("Connected to OpenPLC Runtime!")

    result = client.read_coils(
        address=0,
        count=1
    )

    if not result.isError():
        print(f"Coil 0 status: {result.bits[0]}")
    else:
        print(f"Modbus read error: {result}")

    client.close()
else:
    print("Connection failed!")

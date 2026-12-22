
from pymodbus.client import ModbusTcpClient
import struct

client = ModbusTcpClient("192.168.208.1", port=502)

try:
    if not client.connect():
        print("Connection failed")
        raise SystemExit

    result = client.read_holding_registers(
        address=0,
        count=6
    )

    if result.isError():
        print("Modbus error:", result)
    else:
        registers = result.registers

        names = [
            "Motor_Speed",
            "Motor_Current",
            "Motor_Voltage"
        ]

        for i, name in enumerate(names):
            value = struct.unpack(
                ">f",
                struct.pack(">HH", *registers[i*2:i*2+2])
            )[0]

            print(f"{name}: {value:.2f}")

finally:
    client.close()

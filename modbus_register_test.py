
from pymodbus.client import ModbusTcpClient
import struct

client = ModbusTcpClient("192.168.208.1", port=502)

def float_to_registers(value):
    return list(struct.unpack(">HH", struct.pack(">f", value)))

try:
    if not client.connect():
        print("Connection failed!")
        raise SystemExit

    values = [321.0, 1.25, 9.0]
    registers = []

    for value in values:
        registers.extend(float_to_registers(value))

    result = client.write_registers(
        address=0,
        values=registers
    )

    if result.isError():
        print("Write error:", result)
    else:
        print("Values sent:", values)

        readback = client.read_holding_registers(
            address=0,
            count=6
        )

        print("Registers read back:", readback.registers)

finally:
    client.close()

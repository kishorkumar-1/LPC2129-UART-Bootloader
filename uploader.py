import serial
import struct
import sys
import time
import math

# Protocol Constants (matches bootloader.c)
START_BYTE      = 0xAA
RESP_ACK        = 0x79
RESP_NACK       = 0x1F

CMD_GET_VERSION = 0x01
CMD_GET_CHIP_ID = 0x02
CMD_FLASH_ERASE = 0x03
CMD_MEM_WRITE   = 0x04
CMD_JUMP_APP    = 0x05

APP_START_ADDR  = 0x00002000

def build_packet(cmd, payload=b''):
    length = len(payload)
    csum = cmd ^ length
    for b in payload:
        csum ^= b
    return bytes([START_BYTE, cmd, length]) + payload + bytes([csum])

def send_command(ser, cmd, payload=b'', resp_extra_bytes=0):
    pkt = build_packet(cmd, payload)
    ser.reset_input_buffer()
    ser.write(pkt)
    ser.flush()

    ack = ser.read(1)
    if len(ack) == 0:
        raise TimeoutError("LPC2129 kitta irundhu reply varala (Timeout)!")
    if ack[0] != RESP_ACK:
        raise RuntimeError(f"Bootloader NACK (0x{ack[0]:02X}) anuppiduchu!")

    if resp_extra_bytes > 0:
        data = ser.read(resp_extra_bytes)
        if len(data) != resp_extra_bytes:
            raise TimeoutError("Full response data varala!")
        return data
    return b''

def get_end_sector(file_size):
    # Sectors 1 to 7 are 8 KB (0x2000) each starting at 0x00002000
    sectors_needed = math.ceil(file_size / 8192)
    return 1 + sectors_needed - 1

def main():
    if len(sys.argv) < 3:
        print("Usage: python uploader.py <COM_PORT> <UserApp.bin>")
        print("Example: python uploader.py COM3 UserApp.bin")
        sys.exit(1)

    port = sys.argv[1]
    bin_path = sys.argv[2]

    with open(bin_path, "rb") as f:
        fw_data = f.read()

    # Pad firmware to a multiple of 256 bytes with 0xFF (Flash empty value)
    orig_size = len(fw_data)
    rem = orig_size % 256
    if rem != 0:
        fw_data += b'\xFF' * (256 - rem)

    print(f"Loaded '{bin_path}': {orig_size} bytes (padded to {len(fw_data)} bytes)")

    with serial.Serial(port, baudrate=9600, timeout=3) as ser:
        time.sleep(0.2)

        # 1. Version Read
        ver = send_command(ser, CMD_GET_VERSION, resp_extra_bytes=2)
        print(f"[1/5] Bootloader Version : v{ver[0]}.{ver[1]}")

        # 2. Chip ID Read
        cid = send_command(ser, CMD_GET_CHIP_ID, resp_extra_bytes=4)
        chip_id = struct.unpack(">I", cid)[0]
        print(f"[2/5] LPC2129 Chip ID    : 0x{chip_id:08X}")

        # 3. Flash Erase (Sector 1 onwards)
        start_sec = 1
        end_sec = get_end_sector(len(fw_data))
        print(f"[3/5] Erasing Sectors {start_sec} to {end_sec}...", end=" ", flush=True)
        send_command(ser, CMD_FLASH_ERASE, bytes([start_sec, end_sec]))
        print("DONE!")

        # 4. Memory Write (128 bytes per packet -> 2 packets = 256-byte Flash page)
        total_chunks = len(fw_data) // 128
        print(f"[4/5] Writing {len(fw_data)} bytes ({total_chunks} packets)...")
        for idx in range(total_chunks):
            addr = APP_START_ADDR + (idx * 128)
            chunk = fw_data[idx * 128 : (idx + 1) * 128]
            payload = struct.pack(">I", addr) + chunk
            send_command(ser, CMD_MEM_WRITE, payload)
            print(f"\r      Progress: {idx + 1}/{total_chunks} packets (0x{addr:08X})", end="", flush=True)
        print("\n      Flash Write DONE!")

        # 5. Jump to UserApp
        print("[5/5] Jumping to UserApp (0x00002000)...", end=" ", flush=True)
        send_command(ser, CMD_JUMP_APP)
        print("SUCCESS! UserApp is now running.")

if __name__ == "__main__":
    main()

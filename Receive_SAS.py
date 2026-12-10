import struct
import numpy as np
import serial
import time

SERIAL_PORT = 'COM4'
BAUD_RATE = 921600

EXPECTED_PINGS = 240
SAMPLES_PER_PING = 512
PACKET_SIZE = 2 + 2 + (SAMPLES_PER_PING * 2) + 2  # 1030 Bytes

HEADER_BYTES = b'\x55\xAA'  
TAIL_BYTES = b'\xAA\x55'  


try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.5)
    print(f"=== Successful open {SERIAL_PORT} (Baudrate: {BAUD_RATE}) ===")
    print("Monitoring...\n")
except Exception as e:
    print(f"Fail to open serial port: {e}")
    exit()

byte_count = 0
start_time = time.time()

received_pings = []
raw_stream = bytearray()


#wait for the first data to record the time last_rx_time
while True:
   waiting = ser.in_waiting
   if waiting > 0:
     raw_stream.extend(ser.read(waiting))
     print(f'\rReceiving... : {len(raw_stream):7d} Bytes', end='')
     break
   time.sleep(0.01)

last_rx_time = time.time()

#continuously receiving data
try:
    while True:
        waiting = ser.in_waiting
        if waiting > 0:
            raw_stream.extend(ser.read(waiting))
            last_rx_time = time.time() 
            print(f"\rReceiving... : {len(raw_stream):7d} Bytes", end='', flush=True)
        else:
            if (time.time() - last_rx_time) > 1.5:
                print("\n\n Motor stop, no new input data for 1.5s, finish receiving！")
                break
            time.sleep(0.005)

except KeyboardInterrupt:
    print("\nManually interrupt the process...")

ser.close()
print(f"Complete! Total raw bytes received: {len(raw_stream)} Bytes\n")


# decode the package by varifying header/tailer

valid_pings = {}
idx = 0
stream_len = len(raw_stream)

while idx <= stream_len - PACKET_SIZE:
    # searching for header 0x55AA
    if raw_stream[idx:idx+2] == HEADER_BYTES:
        packet = raw_stream[idx : idx + PACKET_SIZE]
        # check the tailer 0xAA55
        if packet[-2:] == TAIL_BYTES:
            unpacked = struct.unpack(f'<H{SAMPLES_PER_PING}H', packet[2:-2])
            ping_idx = unpacked[0]
            adc_samples = unpacked[1:]
            
            valid_pings[ping_idx] = adc_samples
            idx += PACKET_SIZE  
            continue
    # if fail, check the next 1 byte to search for the header
    idx += 1

# 4. check whether the Ping index includes 0 ~ 239
expected_set = set(range(EXPECTED_PINGS))
received_set = set(valid_pings.keys())
missing_pings = sorted(list(expected_set - received_set))
extra_pings = sorted(list(received_set - expected_set))

print("\n=== Packet Verification Report ===")
print(f"Valid packets parsed : {len(valid_pings)} / {EXPECTED_PINGS}")

if len(missing_pings) == 0 and len(extra_pings) == 0 and len(valid_pings) == EXPECTED_PINGS:
    print("Verification PASSED! All pings (0 - 239) are intact with valid Header & Tail.")
    
    # remove the header/tailer to save the clean data info .bin file
    clean_matrix = np.array([valid_pings[i] for i in range(EXPECTED_PINGS)], dtype=np.uint16)
    
    output_filename = "raw_echo_stream4.bin"
    clean_matrix.tofile(output_filename)
    print(f"Saved clean ADC matrix ({clean_matrix.shape}, {clean_matrix.nbytes} Bytes) to '{output_filename}'!")
else:
    print("Verification FAILED! File was NOT saved.")
    if missing_pings:
        print(f"Missing Ping indices ({len(missing_pings)}): {missing_pings}")
    if extra_pings:
        print(f"Unexpected Ping indices: {extra_pings}")




#with open("raw_echo_stream4.bin", "wb") as f:
#    f.write(raw_stream)
#print("Save the data into the file 'raw_echo_stream4.bin'！")
#print(f"Complete! Totally received: {len(raw_stream)} Bytes\n")

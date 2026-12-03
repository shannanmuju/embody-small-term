"""View the embedded occupancy map and wheel telemetry over HC-04 or VCP."""
import argparse
import asyncio
import binascii
import csv
import math
import queue
import struct
import threading
import time
import tkinter as tk
from contextlib import nullcontext
from tkinter import ttk


HEADER = struct.Struct("<2sBBHII")
ROBOT = struct.Struct("<7i4IBB")
IMU = struct.Struct("<I6hiiBB")
LOG_HEADER = ("tick_ms", "x_mm", "y_mm", "heading_mrad", "left_mm_s", "right_mm_s",
              "left_duty_per_thousand", "right_duty_per_thousand", "exit_ms", "return_ms",
              "mapped_scans", "icp_updates", "mode", "fault", "imu_tick_ms",
              "gyro_z_centideg_s", "imu_heading_millideg", "imu_flags")
BLE_UART = "0000ffe1-0000-1000-8000-00805f9b34fb"
MODES = ("IDLE", "READY", "GOTO", "EXPLORE", "AT EXIT", "RETURN", "DONE", "STOPPED", "FAULT")
FAULTS = ("", "LiDAR", "encoder", "planning", "timeout", "link", "obstacle", "timing", "off course")
GRID_SIDE = 80
CELL_PIXELS = 6
MAP_BYTES = GRID_SIDE // 2
UNKNOWN, FREE, OCCUPIED = "#d0d8df", "#f6f8f9", "#263744"


class Decoder:
    def __init__(self, events, log=None, on_frame=None):
        self.events = events
        self.buffer = bytearray()
        self.log = log
        self.on_frame = on_frame
        self.imu_sample = ("", "", "", "")

    def receive(self, data):
        self.buffer.extend(data)
        while len(self.buffer) >= HEADER.size:
            start = self.buffer.find(b"\xa5\x5a")
            if start < 0:
                self.buffer[:] = self.buffer[-1:]
                return
            del self.buffer[:start]
            if len(self.buffer) < HEADER.size:
                return
            _, version, kind, count, _, tick_ms = HEADER.unpack_from(self.buffer)
            if version != 1 or count > 224:
                del self.buffer[0]
                continue
            end = HEADER.size + count
            if len(self.buffer) < end + 2:
                return
            crc = int.from_bytes(self.buffer[end:end + 2], "little")
            if binascii.crc_hqx(self.buffer[2:end], 0xFFFF) != crc:
                del self.buffer[0]
                continue
            payload = bytes(self.buffer[HEADER.size:end])
            del self.buffer[:end + 2]
            if self.on_frame is not None:
                self.on_frame(kind, tick_ms, payload)
            if self.events is None:
                continue
            if kind == 2 and self.log is not None and len(payload) == IMU.size:
                imu = IMU.unpack(payload)
                self.imu_sample = (tick_ms, imu[6], imu[7], imu[10])
            elif kind == 4 and len(payload) == ROBOT.size:
                robot = ROBOT.unpack(payload)
                if self.log is not None:
                    self.log.writerow((tick_ms, *robot, *self.imu_sample))
                self.events.put(("robot", robot))
            elif kind == 5 and len(payload) == 5 + MAP_BYTES:
                row = payload[4]
                if row < GRID_SIDE and row % 2 == 0:
                    self.events.put(("map", (int.from_bytes(payload[:4], "little"),
                                             row, payload[5:])))


async def listen_ble(name, stop, commands, decoder, connect_state, *, telemetry_fresh=None):
    from bleak import BleakClient, BleakScanner

    def matches(device, advertisement):
        return name.casefold() in (device.address.casefold(), (device.name or "").casefold(),
                                  (advertisement.local_name or "").casefold())

    device = await BleakScanner.find_device_by_filter(matches, timeout=10)
    if not device:
        raise RuntimeError(f"BLE device {name} was not found")

    async with BleakClient(device, timeout=15) as client:
        characteristic = client.services.get_characteristic(BLE_UART)
        if characteristic is None:
            raise RuntimeError("The HC-04 FFE1 characteristic was not found")
        with_response = "write-without-response" not in characteristic.properties
        await client.start_notify(characteristic, lambda _, data: decoder.receive(data))
        connect_state(True, f"BLE connected to {device.name or device.address}")
        next_heartbeat = 0.0
        while not stop.is_set() and client.is_connected:
            if telemetry_fresh is not None and not telemetry_fresh():
                raise TimeoutError("蓝牙已连接，但连续 6 秒未收到 STM32 遥测")
            pending = next_command(commands)
            if pending:
                for start in range(0, len(pending), 20):
                    await asyncio.wait_for(client.write_gatt_char(
                        characteristic, pending[start:start + 20], response=with_response), timeout=3)
            now = time.monotonic()
            if now >= next_heartbeat:
                await asyncio.wait_for(client.write_gatt_char(
                    characteristic, b"VIEW\n", response=with_response), timeout=3)
                next_heartbeat = now + 2.0
            await asyncio.sleep(0.025)


def next_command(commands):
    try:
        return commands.get_nowait()
    except queue.Empty:
        return None


def listen_serial(port, stop, commands, decoder, connect_state):
    from serial import Serial

    with Serial(port, 115200, timeout=0.03, write_timeout=0.5) as connection:
        connect_state(True, f"Serial connected to {port}")
        next_heartbeat = 0.0
        while not stop.is_set():
            pending = next_command(commands)
            if pending:
                connection.write(pending)
            now = time.monotonic()
            if now >= next_heartbeat:
                connection.write(b"VIEW\n")
                next_heartbeat = now + 2.0
            decoder.receive(connection.read(256))


def run_transport(args, stop, commands, events):
    def connect_state(connected, status):
        events.put(("connection", (connected, status)))

    try:
        output = open(args.log, "x", encoding="utf-8", newline="", buffering=1) if args.log else nullcontext()
        with output as stream:
            log = csv.writer(stream) if stream is not None else None
            if log is not None:
                log.writerow(LOG_HEADER)
            decoder = Decoder(events, log)
            if args.port:
                listen_serial(args.port, stop, commands, decoder, connect_state)
            else:
                asyncio.run(listen_ble(args.ble or "HC-04", stop, commands, decoder, connect_state))
            connect_state(False, "Disconnected")
    except Exception as exc:
        connect_state(False, str(exc))


def main_window(args):
    root = tk.Tk()
    root.title("AMR Monitor")
    size = GRID_SIDE * CELL_PIXELS
    canvas = tk.Canvas(root, width=size, height=size, bg=UNKNOWN, highlightthickness=0)
    canvas.pack(padx=10, pady=(10, 4))
    cells = [
        [canvas.create_rectangle(x * CELL_PIXELS, (GRID_SIDE - 1 - y) * CELL_PIXELS,
                                 (x + 1) * CELL_PIXELS, (GRID_SIDE - y) * CELL_PIXELS,
                                 outline="", fill=UNKNOWN)
         for x in range(GRID_SIDE)]
        for y in range(GRID_SIDE)
    ]
    grid = bytearray(GRID_SIDE * GRID_SIDE)
    trajectory = canvas.create_line(0, 0, 0, 0, fill="#19758d", width=2)
    robot = canvas.create_polygon(0, 0, 0, 0, 0, 0, fill="#cb532f", state="hidden")
    trail = []
    status = tk.StringVar(value="Connecting")
    motion = tk.StringVar(value="Waiting for robot telemetry")
    ttk.Label(root, textvariable=motion, padding=(10, 2)).pack(anchor="w")
    ttk.Label(root, textvariable=status, padding=(10, 2), wraplength=size).pack(anchor="w")
    bar = ttk.Frame(root, padding=10)
    bar.pack(fill="x")
    command = ttk.Entry(bar)
    command.pack(side="left", fill="x", expand=True)
    commands, events = queue.SimpleQueue(), queue.SimpleQueue()
    stop = threading.Event()
    connected = False
    session = 0
    colors = (UNKNOWN, FREE, OCCUPIED, "#f3cc95")

    def send(text):
        if not connected:
            return
        line = text.strip()
        try:
            packet = (line + "\n").encode("ascii")
        except UnicodeEncodeError:
            status.set("Commands must be ASCII")
            return
        if not line or len(packet) > 64 or "\n" in line or "\r" in line:
            status.set("Enter a single command of at most 63 characters")
            return
        if line == "STOP":
            while next_command(commands) is not None:
                pass
        commands.put(packet)

    ttk.Button(bar, text="Send", command=lambda: send(command.get())).pack(side="left")
    ttk.Button(bar, text="STOP", command=lambda: send("STOP")).pack(side="left")
    command.bind("<Return>", lambda _: send(command.get()))

    def refresh():
        nonlocal connected, session
        for _ in range(120):
            try:
                kind, value = events.get_nowait()
            except queue.Empty:
                break
            if kind == "connection":
                connected, label = value
                status.set(label)
            elif kind == "map":
                next_session, row, packed = value
                if session != next_session:
                    session = next_session
                    for index, cell in enumerate(grid):
                        if cell:
                            canvas.itemconfigure(cells[index // GRID_SIDE][index % GRID_SIDE],
                                                 fill=UNKNOWN)
                    grid[:] = bytes(len(grid))
                    trail.clear()
                    canvas.coords(trajectory, 0, 0, 0, 0)
                for byte_index, byte in enumerate(packed):
                    for shift in range(4):
                        index = row * GRID_SIDE + byte_index * 4 + shift
                        cell = (byte >> (2 * shift)) & 3
                        if cell != grid[index]:
                            grid[index] = cell
                            canvas.itemconfigure(cells[index // GRID_SIDE][index % GRID_SIDE],
                                                 fill=colors[cell])
            else:
                x, y, heading, left, right, _, _, out, back, scans, icp, mode, fault = value
                mode_text = MODES[mode] if mode < len(MODES) else str(mode)
                fault_text = f" ({FAULTS[fault]})" if 0 < fault < len(FAULTS) else ""
                motion.set(f"{mode_text}{fault_text}  L {left / 10:.1f}  R {right / 10:.1f} cm/s"
                           f"  Scans {scans}  ICP {icp}\n"
                           f"Exit {out / 1000:.2f} s    Return {back / 1000:.2f} s")
                px = (x + 250) / 50 * CELL_PIXELS
                py = size - (y + 250) / 50 * CELL_PIXELS
                angle = heading / 1000
                if session and mode in (3, 4, 5, 6):
                    if not trail or math.hypot(px - trail[-2], py - trail[-1]) >= 1.5:
                        trail.extend((px, py))
                        if len(trail) > 2000:
                            del trail[:2]
                        if len(trail) >= 4:
                            canvas.coords(trajectory, *trail)
                canvas.coords(robot, *(coordinate for offset, radius in
                              ((0, 11), (2.5, 8), (-2.5, 8))
                              for coordinate in (px + radius * math.cos(angle + offset),
                                                 py - radius * math.sin(angle + offset))))
                canvas.itemconfigure(robot, state="normal")
        root.after(40, refresh)

    threading.Thread(target=run_transport, args=(args, stop, commands, events), daemon=True).start()
    root.after(40, refresh)
    try:
        root.mainloop()
    finally:
        stop.set()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--ble", help="HC-04 advertised name or Bluetooth address")
    transport.add_argument("--port", help="COM port with firmware USB telemetry enabled")
    parser.add_argument("--log", help="Save wheel speed, PWM and heading to a new CSV file")
    main_window(parser.parse_args())

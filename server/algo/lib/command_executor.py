import threading
import time
from typing import List, Optional
import serial


class SerialUltrasonicReader:
    def __init__(self, port: str, baudrate: int = 115200, read_timeout: float = 0.1):
        self.port = port
        self.baudrate = baudrate
        self.read_timeout = read_timeout

        self._ser: Optional[serial.Serial] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self._latest_distance_lock = threading.Lock()
        self._latest_distance_value: Optional[int] = None

        # Event that signals completion of the last command from STM
        self._done_event = threading.Event()

    def start(self) -> None:
        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.read_timeout,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            bytesize=serial.EIGHTBITS,
        )
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser and self._ser.is_open:
            self._ser.close()

    def write_line(self, line: str) -> None:
        if not self._ser:
            return
        # Clear any previous DONE before issuing a new command
        self._done_event.clear()
        payload = (line.rstrip("\r\n") + "\n").encode("utf-8", errors="ignore")
        self._ser.write(payload)
        self._ser.flush()

    def wait_for_done(self, timeout: Optional[float] = None) -> bool:
        """
        Block until a 'DONE' line is received from STM or timeout elapses.
        Returns True if DONE was observed, False on timeout.
        """
        ok = self._done_event.wait(timeout)
        if ok:
            # Prepare for next command
            self._done_event.clear()
        return ok

    def get_latest_distance(self) -> Optional[int]:
        with self._latest_distance_lock:
            return self._latest_distance_value

    def _read_loop(self) -> None:
        buffer = bytearray()
        while self._running:
            try:
                data = self._ser.read(256)
                if data:
                    buffer.extend(data)
                    while b"\n" in buffer:
                        line, _, remainder = buffer.partition(b"\n")
                        buffer = bytearray(remainder)
                        decoded = line.decode("utf-8", errors="ignore").strip().strip("\r")
                        if not decoded:
                            continue
                        # Special handshake from STM indicates command completion
                        if decoded.startswith("DONE"):
                            self._done_event.set()
                            print(f"DONE: {decoded}")
                            continue
                        # Distance lines are expected to be integers
                        try:
                            value = decoded.replace("cm", "")
                            value = value.strip()
                            value = int(value)
                            with self._latest_distance_lock:
                                self._latest_distance_value = value
                        except ValueError:
                            pass
                else:
                    time.sleep(0.01)
            except Exception:
                time.sleep(0.05)


def _prompt_yes_no(prompt: str) -> bool:
    while True:
        # response = input(f"{prompt} [Y/n]: ").strip().lower()
        response = "y"
        if response in ("y", "yes", ""):
            return True
        if response in ("n", "no"):
            return False
        print("Please answer Y or N.")


def _prompt_override_instruction() -> str:
    while True:
        new_instr = input("Enter new instruction to send: ").strip()
        if new_instr:
            return new_instr
        print("Instruction cannot be empty.")


def process_instructions(
    instructions: List[str],
    serial_port: str = "/dev/ttyACM0",
    baud_rate: int = 115200,
) -> None:
    reader = SerialUltrasonicReader(serial_port, baud_rate)
    reader.start()
    try:
        # Always start with a small nudge
        print("About to execute: go 1")
        if _prompt_yes_no("Proceed?"):
            reader.write_line("go 1")
            # Wait until STM reports completion before continuing
            reader.wait_for_done(timeout=10.0)
        else:
            override = _prompt_override_instruction()
            reader.write_line(override)
            reader.wait_for_done(timeout=10.0)

        for raw_instruction in instructions:
            instr = raw_instruction.strip()
            if not instr:
                continue

            print(f"Waiting for 1 second before executing: {instr}")
            time.sleep(1)

            if instr.startswith("TAKEIMAGE"):
                # Skip TAKEIMAGE per requirement
                continue

            if instr.upper().startswith("UVBACK"):
                # Format: UVBACK <target>
                parts = instr.split()
                if len(parts) < 2:
                    print(f"Invalid UVBACK instruction: {instr}")
                    continue
                try:
                    target = int(parts[1])
                except ValueError:
                    print(f"Invalid UVBACK target (not int): {parts[1]}")
                    continue

                print(f"Waiting for 2 seconds before reading distance...")
                time.sleep(1)
                flag = False
                for i in range(10):
                    latest = reader.get_latest_distance()
                    if latest is None or latest > 100:
                        time.sleep(0.1)
                        continue
                    if latest is not None:
                        flag = True
                        break
                if not flag:
                    print("UVBACK error: No ultrasonic reading available yet.")
                    continue

                # If latest is not an integer -> we've ensured it is int when stored; otherwise would be None
                delta = latest - target
                stm_cmd = f"go {delta}"
                print(f"About to execute (UVBACK resolved): {stm_cmd} | current={latest} target={target}")
                if _prompt_yes_no("Proceed?"):
                    reader.write_line(stm_cmd)
                    reader.wait_for_done(timeout=20.0)
                else:
                    override = _prompt_override_instruction()
                    reader.write_line(override)
                    reader.wait_for_done(timeout=20.0)
                continue

            # All other instructions are sent as-is (e.g., tn, go, etc.)
            print(f"About to execute: {instr}")
            if _prompt_yes_no("Proceed?"):
                reader.write_line(instr)
                reader.wait_for_done(timeout=60.0)
            else:
                override = _prompt_override_instruction()
                reader.write_line(override)
                reader.wait_for_done(timeout=60.0)

    finally:
        reader.stop()



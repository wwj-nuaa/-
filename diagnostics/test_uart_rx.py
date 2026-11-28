import unittest

import serial

from uart_rx import receive


class ReceiveTest(unittest.TestCase):
    def test_exact_bytes_across_chunks(self):
        payload = bytes(range(256)) + b"\x00\xff"
        lines = []
        with serial.serial_for_url("loop://", timeout=0.002) as port:
            port.write(payload)
            self.assertEqual(receive(port, 0.05, lines.append), len(payload))
        result = b"".join(bytes.fromhex(line.split("  ")[1]) for line in lines)
        self.assertEqual(result, payload)

    def test_silent_port(self):
        with serial.serial_for_url("loop://", timeout=0.002) as port:
            self.assertEqual(receive(port, 0.01, self.fail), 0)


if __name__ == "__main__":
    unittest.main()


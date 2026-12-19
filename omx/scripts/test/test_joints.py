"""./omx joints: read-only joint and voltage readout (SPEC-100 REQ-STA-012)."""
import math
import os
import sys
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                                'omx_collision_guard'))

import joints  # noqa: E402
from identify_boards import crc16  # noqa: E402
from omx_collision_guard.model import Arm  # noqa: E402


class FakeBoard(threading.Thread):
    """Answers DYNAMIXEL protocol 2.0 packets on a pseudo terminal and records every instruction."""

    def __init__(self, registers):
        super().__init__(daemon=True)
        self.master, slave = os.openpty()
        self.path = os.ttyname(slave)
        self.slave = slave
        self.registers = registers      # {(id, address): value}
        self.instructions = []
        self.running = True

    def run(self):
        buf = b''
        while self.running:
            try:
                buf += os.read(self.master, 256)
            except OSError:
                return
            while True:
                start = buf.find(b'\xff\xff\xfd\x00')
                if start < 0 or len(buf) < start + 7:
                    break
                buf = buf[start:]
                size = buf[5] | buf[6] << 8
                if len(buf) < 7 + size:
                    break
                packet, buf = buf[:7 + size], buf[7 + size:]
                dxl_id, instruction = packet[4], packet[7]
                self.instructions.append(instruction)
                if instruction != 0x02:
                    continue
                address = packet[8] | packet[9] << 8
                length = packet[10] | packet[11] << 8
                if (dxl_id, address) not in self.registers:
                    continue
                data = int(self.registers[(dxl_id, address)]).to_bytes(length, 'little', signed=True)
                body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id]) + (4 + length).to_bytes(2, 'little') \
                    + bytes([0x55, 0x00]) + data
                crc = crc16(body)
                os.write(self.master, body + bytes([crc & 0xFF, crc >> 8]))

    def stop(self):
        self.running = False
        os.close(self.master)
        os.close(self.slave)


class ReadTest(unittest.TestCase):

    def test_reads_only_and_keeps_multi_turn_values(self):
        """REQ-STA-012: only READ instructions; joint1 a turn off stays a turn off."""
        registers = {(11 + k, 132): 2048 for k in range(6)}
        registers[(11, 132)] = 2048 + 4096 + 100          # a full turn plus 100 ticks
        registers.update({(11 + k, 144): 120 for k in range(6)})
        registers[(16, 144)] = 118
        del registers[(15, 132)]                          # one motor does not answer
        board = FakeBoard(registers)
        board.start()
        try:
            reading = joints.read_arm(board.path, 'left', 'follower')
        finally:
            board.stop()
        self.assertTrue(board.instructions)
        self.assertEqual(set(board.instructions), {0x02})
        self.assertEqual(reading.raw['joint1'], 2048 + 4096 + 100)
        self.assertAlmostEqual(reading.q()[0], 2 * math.pi + 100 * joints.RAD_PER_TICK, places=6)
        self.assertIsNone(reading.raw['joint5'])
        self.assertAlmostEqual(min(reading.volts), 11.8)
        self.assertEqual(reading.joint1_verdict(), 'outside +-90 deg')


class TextTest(unittest.TestCase):

    def test_lines(self):
        raw = dict.fromkeys(joints.JOINTS, 2048)
        raw['joint1'] = 2048 + 512                         # +45 deg
        reading = joints.ArmReading('left', 'follower', raw, [12.1, 12.0])
        text = joints.lines(reading, Arm('left', (-0.15, 0, 0), 90.0))
        self.assertIn('공급 전압 12.0 V', text[0])
        self.assertIn('1번 관절: ok', text[0])
        self.assertIn('2560', text[1])
        self.assertIn('+45.0 deg', text[1])
        self.assertIn('방향 +135.0 deg', text[-1])

    def test_no_answer(self):
        reading = joints.ArmReading('right', 'leader', dict.fromkeys(joints.JOINTS), [])
        text = joints.lines(reading)
        self.assertIn('전압 읽기 실패', text[0])
        self.assertIn('no joint state received', text[0])
        self.assertIn('응답 없음', text[1])


if __name__ == '__main__':
    unittest.main()

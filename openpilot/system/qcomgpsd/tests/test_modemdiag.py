import os
import pty
import unittest

from openpilot.common.serial import Serial, SerialException
from openpilot.system.qcomgpsd.modemdiag import ModemDiag, DIAG_LOG_F


class SpinGuard:
  """Wraps the real Serial and fails the test (instead of hanging it) if recv() keeps polling empty reads."""
  def __init__(self, serial, max_empty_reads=1000):
    self._serial = serial
    self.empty_reads = 0
    self.max_empty_reads = max_empty_reads

  def read(self, size):
    data = self._serial.read(size)
    if not data:
      self.empty_reads += 1
      if self.empty_reads >= self.max_empty_reads:
        raise AssertionError(f"recv() spun on {self.empty_reads} empty reads (modem hung up the port)")
    return data

  def __getattr__(self, name):
    return getattr(self._serial, name)


def make_diag(slave_name):
  # a pty slave is a real tty like /dev/ttyUSB0; closing the master hangs it up the same way a modem reset does
  diag = ModemDiag.__new__(ModemDiag)
  diag.serial = SpinGuard(Serial(slave_name, baudrate=115200, timeout=0))
  diag.pend = b''
  return diag


class TestModemDiag(unittest.TestCase):
  def setUp(self):
    self.master, self.slave = pty.openpty()
    self.diag = make_diag(os.ttyname(self.slave))

  def tearDown(self):
    for fd in (self.master, self.slave):
      try:
        os.close(fd)
      except OSError:
        pass

  def test_recv_decodes_frame(self):
    os.write(self.master, self.diag.hdlc_encapsulate(bytes([DIAG_LOG_F]) + b'abc'))
    opcode, payload = self.diag.recv()
    self.assertEqual(opcode, DIAG_LOG_F)
    self.assertEqual(payload, b'abc')

  def test_recv_raises_when_modem_hangs_up(self):
    os.close(self.master)
    with self.assertRaises(SerialException):
      self.diag.recv()
    self.assertEqual(self.diag.serial.empty_reads, 1)

  def test_recv_raises_on_hangup_mid_frame(self):
    os.write(self.master, b'\x10\x01\x02')  # partial frame, no trailer
    os.close(self.master)
    with self.assertRaises(SerialException):
      self.diag.recv()
    self.assertEqual(self.diag.serial.empty_reads, 1)


if __name__ == "__main__":
  unittest.main()

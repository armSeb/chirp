import os
import struct
import unittest

from chirp import chirp_common
from chirp.drivers import icf, icr20
from tests import icom_clone_simulator

IMAGE = os.path.join(os.path.dirname(__file__), '..', 'images',
                     'Icom_IC-R20.img')


class RecordingRadio(icom_clone_simulator.FakeIcomRadio):
    def __init__(self, radio):
        super().__init__(radio)
        self.frames = []

    def write(self, data):
        self.frames.append((data[4], data[5:-1]))
        return super().write(data)


class TestICR20(unittest.TestCase):
    def setUp(self):
        self.radio = icr20.ICR20Radio(IMAGE)

    def test_upload_matches_icom_software(self):
        self.radio.pipe = RecordingRadio(self.radio)
        self.radio.sync_out()
        frames = self.radio.pipe.frames

        self.assertEqual((icf.CMD_CLONE_IN, b'\x26\x99\x00\x00'), frames[2])
        self.assertEqual((icf.CMD_CLONE_END, b'Icom Inc.BC'), frames[-1])

        written = set()
        data = [payload for cmd, payload in frames
                if cmd == icf.CMD_CLONE_DAT]
        self.assertEqual(956, len(data))
        for payload in data:
            raw = bytes.fromhex(payload.decode())
            addr, size = struct.unpack('>IB', raw[:5])
            self.assertEqual(size, len(raw) - 6)
            self.assertEqual(0, sum(raw) & 0xFF)
            written.update(range(addr, addr + size))
        # CS-R20 never writes these
        skipped = set(range(0x729f, 0x7301)) | {0x7667}
        self.assertEqual(set(range(0x7740)) - skipped, written)

    def test_rewrite_is_lossless(self):
        before = self.radio.get_mmap().get_packed()
        for number in list(range(1000)) + sorted(icr20.SPECIALS):
            mem = self.radio.get_memory(number)
            if not mem.empty:
                self.radio.set_memory(mem)
        self.assertEqual(before, self.radio.get_mmap().get_packed())

    def test_known_channels(self):
        # As displayed by CS-R20
        mem = self.radio.get_memory(0)
        self.assertEqual((146600000, 'FM', 5.0, 'LesGets'),
                         (mem.freq, mem.mode, mem.tuning_step, mem.name))
        self.assertEqual('0.1 kHz', str(mem.extra['ssb_step'].value))
        mem = self.radio.get_memory(1)
        self.assertEqual((143987500, 'AM', 0.1, 'VolLibre'),
                         (mem.freq, mem.mode, mem.tuning_step, mem.name))
        self.assertEqual('1 kHz', str(mem.extra['ssb_step'].value))

    def test_channels_programmed_on_radio(self):
        # Bytes 8-13 of channels programmed from the keypad of a real radio
        for raw, expected in [
                ('2204e4000064', ('LSB', '', '', 88.5, 'NN', False)),
                ('2204e4000084', ('USB', '', '', 88.5, 'NN', False)),
                ('2204e40000a4', ('CW', '', '', 88.5, 'NN', False)),
                ('2204e4200004', ('FM', '+', '', 88.5, 'NN', False)),
                ('2204e4040006', ('FM', '', 'TSQL', 100.0, 'NN', False)),
                ('2204e4080006', ('FM', '', 'DTCS', 100.0, 'NN', False)),
                ('2204e4480006', ('FM', '', 'DTCS', 100.0, 'RR', False)),
                ('2204e44e0006', ('FM', '', '', 100.0, 'RR', True)),
                ('2b00e4100004', ('FM', '-', '', 88.5, 'NN', False))]:
            data = (struct.pack('<II', 27275000, 0) + bytes.fromhex(raw) +
                    b' ' * 8)
            self.radio._memobj.memory[0].set_raw(data)
            mem = self.radio.get_memory(0)
            self.assertEqual(expected,
                             (mem.mode, mem.duplex, mem.tmode, mem.ctone,
                              mem.dtcs_polarity,
                              bool(mem.extra['vsc'].value)))
            # Both an unchanged channel and a copy give the same bytes
            self.radio.set_memory(mem)
            self.assertEqual(data, self.radio.get_mmap()[0:22])
            mem.number = 500
            self.radio.set_memory(mem)
            copy = self.radio.get_mmap()[500 * 22:501 * 22]
            self.assertEqual(data[:9] + data[10:], copy[:9] + copy[10:])
            self.radio.erase_memory(500)

    def test_skip_flags(self):
        def flags():
            return (bool(self.radio._memobj.skips[62] & 0x10),
                    bool(self.radio._memobj.pskips[62] & 0x10))

        mem = self.radio.get_memory(0)
        mem.number = 500
        for skip, expected in [('P', (False, True)), ('S', (True, False)),
                               ('P', (False, True)), ('', (False, False))]:
            mem.skip = skip
            self.radio.set_memory(mem)
            self.assertEqual(expected, flags())
            self.assertEqual(skip, self.radio.get_memory(500).skip)

    def test_vsc_and_unknown_squelch(self):
        raw = self.radio._memobj.memory[0]
        mem = self.radio.get_memory(0)
        mem.extra['vsc'].value = True
        self.radio.set_memory(mem)
        self.assertEqual(icr20.TMODE_VSC, int(raw.tmode))
        mem.extra['vsc'].value = False
        self.radio.set_memory(mem)
        self.assertEqual(0, int(raw.tmode))

        raw.tmode = 2
        mem = self.radio.get_memory(0)
        self.assertEqual('', mem.tmode)
        self.radio.set_memory(mem)
        self.assertEqual(2, int(raw.tmode))
        mem.tmode = 'TSQL'
        self.radio.set_memory(mem)
        self.assertEqual(4, int(raw.tmode))

    def test_comment(self):
        settings = self.radio.get_settings()
        settings['basic']['comment'].value = 'Test'
        self.radio.set_settings(settings)
        self.assertEqual(b'Test' + b' ' * 12,
                         self.radio.get_mmap()[0x74ad:0x74bd])

    def test_ssb_limit(self):
        mem = self.radio.get_memory(0)
        mem.mode = 'USB'
        self.assertEqual([], self.radio.validate_memory(mem))
        mem.freq = 1296000000
        self.assertTrue(any(isinstance(m, chirp_common.ValidationError)
                            for m in self.radio.validate_memory(mem)))

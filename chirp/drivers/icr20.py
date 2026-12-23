# Copyright 2012 Sebastien Decourriere
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

import logging

from chirp.drivers import icf
from chirp import chirp_common, directory, bitwise
from chirp.settings import RadioSetting, RadioSettingGroup, \
    RadioSettings, RadioSettingValueBoolean, RadioSettingValueList, \
    RadioSettingValueString

LOG = logging.getLogger(__name__)

# Clone protocol, from captures of the Icom CS-R20 software (issue #201):
#  - 9600 baud, no high speed mode, through the USB port of the radio
#  - the image is only 0x7740 bytes, but data frames have 32-bit addresses
#  - the end frame is "Icom Inc." and the low byte of the number of data
#    frames, in hex
#  - after a download, CS-R20 sends another clone out request, for the
#    address range FFFFFFFF-FFFFFFFF. The radio leaves clone mode without it.
#  - after an upload, CS-R20 sends nothing and the radio stays in clone mode
#    until it is turned off
#
# Memory map:
#  0x0000  1000 memory channels, 22 bytes each
#  0x55f0  50 scan edges (00A, 00B ... 24A, 24B), 22 bytes each
#  0x5a3c  200 auto-write channels, 14 bytes each (no name)     not exposed
#  0x652c  TV channels, 7 bytes each                            not exposed
#  0x6716  empty, skip and pskip flags of channels and scan edges
#  0x6997  bank and bank index of channels and scan edges
#  0x71cb  band defaults, VFO state                             not exposed
#  0x729f  never written by CS-R20, see _ranges
#  0x7301  26 bank names, 8 characters each
#  0x73d1  10 blocks of 22 bytes, probably scan links           not exposed
#  0x74ad  comment, 16 characters
#  0x7540  VFO state and settings, mostly unknown               not exposed
#  0x7730  "IcomCloneFormat3"

MEM_FORMAT = """
struct {
  ul32 freq;
  ul32 offset;
  u8   ssb_step:4,
       fm_step:4;
  u8   unknown1;
  u8   canceller;           // x10 Hz, 228 by default
  u8   unknown2:1,
       dtcs_polarity:1,
       duplex:2,
       tmode:4;
  u8   ctone_lsb:1,
       dtcs:7;
  u8   mode:3,
       ctone_msb:5;
  char name[8];
} memory[1050];

// One bit per channel, LSB first. Set means empty.
#seekto 0x6716;
u8 empty[132];

#seekto 0x679a;
u8 skips[132];

#seekto 0x681e;
u8 pskips[132];

#seekto 0x6997;
struct {
  u8 bank;
  u8 index;
} banks[1050];

#seekto 0x7301;
struct {
  char name[8];
} bank_names[26];

#seekto 0x74ad;
char comment[16];
"""

NUM_CHANNELS = 1000
SPECIALS = {"%02i%s" % (i // 2, "AB"[i % 2]): NUM_CHANNELS + i
            for i in range(50)}
SPECIAL_NAMES = {v: k for k, v in SPECIALS.items()}

TUNING_STEPS = [0.01, 0.1, 1.0, 5.0, 6.25, 8.33, 9.0, 10.0, 12.5, 15.0,
                20.0, 25.0, 30.0, 50.0, 100.0]
SSB_STEPS = ["%g kHz" % x for x in TUNING_STEPS]
MODES = ["FM", "WFM", "AM", "LSB", "USB", "CW"]
SSB_MODES = ["LSB", "USB", "CW"]
# The radio has more squelch types: VSC, which is exposed as an extra
# property, and the pocket beep variants of TSQL and DTCS, which are shown as
# no tone mode and left alone unless a tone mode is set.
TMODES = {0x0: "", 0x4: "TSQL", 0x8: "DTCS"}
TMODE_VALUES = {v: k for k, v in TMODES.items()}
TMODE_VSC = 0xE
DUPLEX = ["", "-", "+"]
DTCS_POLARITY = ["NN", "RR"]

MAX_OFFSET = 159999990
MAX_SSB_FREQ = 470000000
CLONE_FOOTER = b"IcomCloneFormat3"


def _lookup(table, index, default):
    """Return table[index], or @default if the radio has something else"""
    try:
        return table[int(index)]
    except IndexError:
        LOG.warning("Unexpected index %i, using %r", int(index), default)
        return default


class ICR20Bank(icf.IcomNamedBank):
    """ICR20 bank"""
    def get_name(self):
        _bank = self._model._radio._memobj.bank_names[self.index]
        return str(_bank.name).rstrip()

    def set_name(self, name):
        _bank = self._model._radio._memobj.bank_names[self.index]
        _bank.name = name.ljust(8)[:8]


@directory.register
class ICR20Radio(icf.IcomCloneModeRadio):
    """Icom IC-R20"""
    VENDOR = "Icom"
    MODEL = "IC-R20"

    _model = "\x26\x99\x00\x01"
    _memsize = 0x7740

    # These are the ranges (and block boundaries) that the Icom software
    # writes. It never sends 0x729f-0x7300 and 0x7667, so neither do we.
    _ranges = [(0x0000, 0x6716, 32),
               (0x6716, 0x6720, 32),
               (0x6720, 0x6997, 32),
               (0x6997, 0x69a0, 32),
               (0x69a0, 0x71cb, 32),
               (0x71cb, 0x71e0, 32),
               (0x71e0, 0x729f, 32),
               (0x7301, 0x7320, 32),
               (0x7320, 0x7667, 32),
               (0x7668, 0x7680, 32),
               (0x7680, 0x7720, 32),
               (0x7720, 0x7740, 16)]

    _num_banks = 26
    _bank_class = ICR20Bank
    _can_hispeed = False
    _double_ident = True
    _id_query_with_model = True
    _force_32bit_addresses = True

    @classmethod
    def match_model(cls, filedata, filename):
        return (super().match_model(filedata, filename) or
                (len(filedata) == cls._memsize and
                 filedata.endswith(CLONE_FOOTER)))

    @classmethod
    def get_prompts(cls):
        rp = chirp_common.RadioPrompts()
        rp.experimental = (
            "The IC-R20 driver is new. A failed upload makes the radio reset "
            "all of its memories and settings. Before uploading, save a "
            "backup with the Icom CS-R20 software or keep an untouched "
            "CHIRP image of your radio.")
        rp.pre_upload = (
            "1. Use a charged battery or external power.\n"
            "2. Connect the cable and turn the radio on.\n"
            "3. Do not press any key on the radio during the upload.\n"
            "4. When the upload is complete, turn the radio off and on to "
            "leave clone mode.")
        return rp

    def get_clone_request(self):
        # CS-R20 sends the model with the last byte (revision) cleared
        return self.get_model()[:3] + b"\x00"

    def get_endframe(self):
        # The end frame carries the (truncated) number of data frames sent
        count = sum((stop - start + size - 1) // size
                    for start, stop, size in self._ranges)
        return b"Icom Inc.%02X" % (count & 0xFF)

    def get_features(self):
        rf = chirp_common.RadioFeatures()
        rf.memory_bounds = (0, NUM_CHANNELS - 1)
        rf.valid_special_chans = sorted(SPECIALS)
        rf.valid_modes = list(MODES)
        rf.valid_tmodes = list(TMODE_VALUES)
        rf.valid_duplexes = list(DUPLEX)
        rf.valid_dtcs_pols = list(DTCS_POLARITY)
        rf.valid_bands = [(150000, 3305000000)]
        rf.valid_skips = ["", "S", "P"]
        # Usual steps first, because the first one that fits is proposed
        rf.valid_tuning_steps = (TUNING_STEPS[3:5] + TUNING_STEPS[7:9] +
                                 TUNING_STEPS[5:7] + TUNING_STEPS[9:] +
                                 TUNING_STEPS[2::-1])
        rf.valid_characters = chirp_common.CHARSET_ASCII
        rf.valid_name_length = 8
        rf.has_ctone = True
        rf.has_bank = True
        rf.has_bank_index = True
        rf.has_bank_names = True
        rf.has_settings = True
        return rf

    def process_mmap(self):
        self._memobj = bitwise.parse(MEM_FORMAT, self._mmap)

    def _get_bank(self, loc):
        bank = int(self._memobj.banks[loc].bank)
        return bank if bank < self._num_banks else None

    def _set_bank(self, loc, bank):
        _bank = self._memobj.banks[loc]
        if bank is None:
            _bank.bank = 0xFF
            _bank.index = 0
        else:
            _bank.bank = bank

    def _get_bank_index(self, loc):
        return int(self._memobj.banks[loc].index)

    def _set_bank_index(self, loc, index):
        self._memobj.banks[loc].index = index

    def get_raw_memory(self, number):
        return repr(self._memobj.memory[SPECIALS.get(number, number)])

    def _get_extra(self, _mem):
        step = min(int(_mem.ssb_step), len(SSB_STEPS) - 1)
        extra = RadioSettingGroup("extra", "Extra")
        extra.append(RadioSetting(
            "ssb_step", "SSB/CW Tuning Step",
            RadioSettingValueList(SSB_STEPS, current_index=step)))
        extra.append(RadioSetting(
            "vsc", "Voice Squelch Control (VSC)",
            RadioSettingValueBoolean(int(_mem.tmode) == TMODE_VSC)))
        return extra

    def get_memory(self, number):
        number = SPECIALS.get(number, number)
        byte, bit = number // 8, 1 << (number % 8)
        _mem = self._memobj.memory[number]

        mem = chirp_common.Memory()
        mem.number = number
        if number in SPECIAL_NAMES:
            mem.extd_number = SPECIAL_NAMES[number]
            mem.immutable = ["skip"]

        if self._memobj.empty[byte] & bit or int(_mem.freq) == 0:
            mem.empty = True
            return mem

        mem.freq = int(_mem.freq)
        mem.offset = int(_mem.offset)
        mem.duplex = _lookup(DUPLEX, _mem.duplex, "")
        mem.mode = _lookup(MODES, _mem.mode, "FM")
        mem.tuning_step = _lookup(TUNING_STEPS, _mem.fm_step, 5.0)
        mem.tmode = TMODES.get(int(_mem.tmode), "")
        mem.ctone = _lookup(chirp_common.TONES,
                            _mem.ctone_msb << 1 | _mem.ctone_lsb, 88.5)
        mem.dtcs = _lookup(chirp_common.DTCS_CODES, _mem.dtcs, 23)
        mem.dtcs_polarity = DTCS_POLARITY[_mem.dtcs_polarity]
        mem.name = str(_mem.name).rstrip()

        if number < NUM_CHANNELS:
            if self._memobj.pskips[byte] & bit:
                mem.skip = "P"
            elif self._memobj.skips[byte] & bit:
                mem.skip = "S"

        mem.extra = self._get_extra(_mem)
        return mem

    def set_memory(self, mem):
        number = mem.number
        byte, bit = number // 8, 1 << (number % 8)
        _mem = self._memobj.memory[number]
        _empty = self._memobj.empty[byte]
        _skip = self._memobj.skips[byte]
        _pskip = self._memobj.pskips[byte]
        was_empty = bool(_empty & bit) or int(_mem.freq) == 0

        if mem.empty:
            _mem.set_raw(b"\x00" * 14 + b" " * 8)
            _empty |= bit
            _skip |= bit
            _pskip |= bit
            if number < NUM_CHANNELS:
                self._set_bank(number, None)
            return

        if was_empty:
            _mem.set_raw(b"\x00" * 14 + b" " * 8)
            _mem.canceller = 228
            _mem.ssb_step = TUNING_STEPS.index(1.0)
        _empty &= ~bit

        _mem.freq = mem.freq
        _mem.offset = mem.offset
        _mem.duplex = DUPLEX.index(mem.duplex)
        _mem.mode = MODES.index(mem.mode)
        _mem.fm_step = TUNING_STEPS.index(mem.tuning_step)
        # Do not lose a squelch type that we show as none
        if mem.tmode or int(_mem.tmode) in TMODES:
            _mem.tmode = TMODE_VALUES[mem.tmode]
        ctone = chirp_common.TONES.index(mem.ctone)
        _mem.ctone_msb = ctone >> 1
        _mem.ctone_lsb = ctone & 1
        _mem.dtcs = chirp_common.DTCS_CODES.index(mem.dtcs)
        _mem.dtcs_polarity = DTCS_POLARITY.index(mem.dtcs_polarity)
        _mem.name = mem.name.ljust(8)[:8]

        if number >= NUM_CHANNELS:
            # The radio keeps scan edges flagged as skipped
            _skip |= bit
            _pskip &= ~bit
        elif mem.skip == "P":
            # The radio only sets the pskip flag, but channels with both
            # flags exist. Leave those as they are.
            if was_empty or not _pskip & bit:
                _skip &= ~bit
            _pskip |= bit
        else:
            _pskip &= ~bit
            if mem.skip == "S":
                _skip |= bit
            else:
                _skip &= ~bit

        for setting in mem.extra or []:
            if setting.get_name() == "ssb_step":
                _mem.ssb_step = SSB_STEPS.index(str(setting.value))
            elif setting.get_name() == "vsc" and not mem.tmode:
                if setting.value:
                    _mem.tmode = TMODE_VSC
                elif int(_mem.tmode) == TMODE_VSC:
                    _mem.tmode = 0

    def validate_memory(self, mem):
        msgs = super().validate_memory(mem)
        if mem.mode in SSB_MODES and mem.freq >= MAX_SSB_FREQ:
            msgs.append(chirp_common.ValidationError(
                "%s is only available below 470 MHz" % mem.mode))
        if mem.duplex and mem.offset > MAX_OFFSET:
            msgs.append(chirp_common.ValidationError(
                "Offset must be below 160 MHz"))
        return msgs

    def get_settings(self):
        basic = RadioSettingGroup("basic", "Basic")
        comment = "".join(
            c if c in chirp_common.CHARSET_ASCII else " "
            for c in str(self._memobj.comment)).rstrip()
        basic.append(RadioSetting(
            "comment", "Comment",
            RadioSettingValueString(0, 16, comment, False)))
        return RadioSettings(basic)

    def set_settings(self, settings):
        for element in settings:
            if not isinstance(element, RadioSetting):
                self.set_settings(element)
            elif element.get_name() == "comment":
                self._memobj.comment = str(element.value).ljust(16)[:16]

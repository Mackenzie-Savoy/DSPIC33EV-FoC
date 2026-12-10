# Saleae Logic 2 High Level Analyzer for the telemetry frames sent by uart1.c (format in inc/uart1.h).
# Stack it on an Async Serial analyzer: TP4, 3000000 baud, 8 bits, 1 stop, no parity, LSB first.

from saleae.analyzers import HighLevelAnalyzer, AnalyzerFrame

# The Apple: INA240A4 = 200 V/V, 0.5 mOhm shunts, 10-bit ADC on 5 V AVDD -> 48.8 mA per count
AVDD_V = 5.0
SENSE_GAIN = 200.0
SHUNT_OHM = 0.0005
AMPS_PER_COUNT = AVDD_V / 1024.0 / (SENSE_GAIN * SHUNT_OHM)

FRAME_LEN = 21
SYNC = (0xA5, 0x5A)


def _i16(f, i):
    v = f[i] | (f[i + 1] << 8)
    return v - 0x10000 if v & 0x8000 else v


def _u16(f, i):
    return f[i] | (f[i + 1] << 8)


class Hla(HighLevelAnalyzer):
    result_types = {
        'sample': {'format': 'id={{data.id_A}} iq={{data.iq_A}} ia={{data.ia_A}} ic={{data.ic_A}} hall={{data.hall}} fault={{data.fault}}'},
        'bad_checksum': {'format': 'bad checksum'},
    }

    def __init__(self):
        self.buf = []
        self.start = None
        self.last_seq = None

    def decode(self, frame: AnalyzerFrame):
        if frame.type != 'data':
            return None
        if 'error' in frame.data:
            self.buf = []
            return None

        b = frame.data['data'][0]

        # Hunt for the two sync bytes
        if len(self.buf) < 2:
            if b == SYNC[len(self.buf)]:
                if not self.buf:
                    self.start = frame.start_time
                self.buf.append(b)
            else:
                self.buf = [b] if b == SYNC[0] else []
                if self.buf:
                    self.start = frame.start_time
            return None

        self.buf.append(b)
        if len(self.buf) < FRAME_LEN:
            return None

        f, self.buf = self.buf, []
        if (sum(f[2:FRAME_LEN - 1]) & 0xFF) != f[FRAME_LEN - 1]:
            return AnalyzerFrame('bad_checksum', self.start, frame.end_time, {})

        seq = f[2]
        dropped = 0 if self.last_seq is None else (seq - self.last_seq - 1) & 0xFF
        self.last_seq = seq

        ia, ic, i_d, i_q = _i16(f, 6), _i16(f, 8), _i16(f, 10), _i16(f, 12)
        foc = (f[3] >> 6) & 1
        spd = (f[3] >> 5) & 1
        d = {
            'seq': seq,
            'dropped': dropped,
            'tick': _u16(f, 4),
            'hall': f[3] & 0x07,
            'locked': (f[3] >> 3) & 1,
            'fault': (f[3] >> 4) & 1,
            'foc': foc,
            'cal': (f[3] >> 7) & 1,
            'ia': ia,
            'ic': ic,
            'id': i_d,
            'iq': i_q,
            'ia_A': round(ia * AMPS_PER_COUNT, 3),
            'ic_A': round(ic * AMPS_PER_COUNT, 3),
            'id_A': round(i_d * AMPS_PER_COUNT, 3),
            'iq_A': round(i_q * AMPS_PER_COUNT, 3),
            'theta_q_deg': round(_u16(f, 16) * 360.0 / 65536.0, 2),
        }
        if foc:
            # FOC frames carry the voltage command (duty counts, 6000 = supply) instead
            # speed-loop builds send the speed reference (rpm) in place of vd
            d['spd_ref' if spd else 'vd'] = _i16(f, 14)
            d['vq'] = _i16(f, 18)
        else:
            d['theta_f_deg'] = round(_u16(f, 14) * 360.0 / 65536.0, 2)
            d['amp'] = _u16(f, 18)
        return AnalyzerFrame('sample', self.start, frame.end_time, d)

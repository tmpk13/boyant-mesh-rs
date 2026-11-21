"""Write the synthesized GNSS logs, and the fixes every log must produce.

The `.expect` files next to this script hold, for each log here, every
epoch's fix and satellites as the Rust fix accumulator must render them
(proto/tests/gnss_logs.rs compares line by line). They are computed here
independently of the Rust code: a separate NMEA reader, exact rational
arithmetic (fractions.Fraction) for every unit conversion, and the same
epoch rules and AltOS satellite numbering written again from their
documentation in proto/src/gnss/.

    python3 generate.py              rewrite the synthesized logs and
                                     every expectation
    python3 generate.py --gpsd DIR   also cut the L76K excerpts again from
                                     gpsd's test/daemon/quectel-l76k-*.log

gpsd's recordings: https://gitlab.com/gpsd/gpsd/-/tree/master/test/daemon
"""
import math
import random
import sys
from fractions import Fraction as F
from pathlib import Path


def nmea_checksum(body):
    x = 0
    for c in body.encode('ascii'):
        x ^= c
    return '%02X' % x


def sentence(body):
    return '$%s*%s\r\n' % (body, nmea_checksum(body))


# ---------------------------------------------------------------- reading

def round_half_up(x):
    """x >= 0, a Fraction: the nearest integer, halves up."""
    return math.floor(x + F(1, 2))


def signed_round(x):
    return round_half_up(x) if x >= 0 else -round_half_up(-x)


def dec(s):
    """A printed decimal as an exact Fraction (digits past the ninth
    decimal dropped, as the Rust reader does)."""
    neg = s.startswith('-')
    s = s.lstrip('+-')
    if '.' in s:
        i, f = s.split('.')
        f = f[:9]
    else:
        i, f = s, ''
    v = F(int(i or '0')) + (F(int(f), 10 ** len(f)) if f else 0)
    return -v if neg else v


def coord_e7(value, hemi):
    if not value or not hemi:
        return None
    v = dec(value)
    deg = int(v) // 100
    minutes = v - deg * 100
    mag = round_half_up((deg + minutes / 60) * 10 ** 7)
    return -mag if hemi in 'SW' else mag


def time_of(s):
    if not s:
        return None
    h, m, sec = int(s[0:2]), int(s[2:4]), int(s[4:6])
    frac = s[7:] if len(s) > 6 else ''
    ms = int((frac + '000')[:3]) if frac else 0
    return (h, m, sec, ms)


def altos_svid(talker, n):
    """GSV talker and number to the UBX svId numbering, BeiDou past 37 at
    164 + (prn - 38)."""
    if talker in ('GP', 'GN'):
        if 1 <= n <= 32:
            return n
        if 33 <= n <= 64:
            return n + 87
        if 65 <= n <= 96:
            return n
        if 120 <= n <= 158:
            return n
        if 193 <= n <= 202:
            return n
        return None
    if talker == 'GL':
        if 1 <= n <= 32:
            return n + 64
        if 65 <= n <= 96:
            return n
        return None
    if talker in ('BD', 'GB'):
        prn = n - 400 if 401 <= n <= 463 else n
        if 1 <= prn <= 5:
            return 158 + prn
        if 6 <= prn <= 37:
            return prn + 27
        if 38 <= prn <= 63:
            return prn + 126
        return None
    if talker == 'GA':
        prn = n - 300 if 301 <= n <= 336 else n
        return 210 + prn if 1 <= prn <= 36 else None
    if talker in ('GQ', 'QZ'):
        prn = n - 192 if 193 <= n <= 202 else n
        return 192 + prn if 1 <= prn <= 10 else None
    return None


def dop(s):
    return min(round_half_up(dec(s) * 100), 65534) if s else None


def cm(s):
    return signed_round(dec(s) * 100) if s else None


class Epochs:
    """The accumulator's rules: GGA opens, RMC with the same time closes."""

    def __init__(self):
        self.open = None
        self.out = []
        self.dropped = 0
        self.lines = 0

    def feed_line(self, text):
        assert text.startswith('$') and text[-3] == '*', text
        body = text[1:-3]
        assert nmea_checksum(body) == text[-2:].upper(), text
        self.lines += 1
        f = body.split(',')
        addr = f[0]
        if addr.startswith('P'):
            return
        talker, kind = addr[:2], addr[2:]
        if kind == 'GGA':
            if self.open is not None:
                self.dropped += 1
            self.open = dict(gga=f, gsa_fix=None, dops=None, used=0, sats=[], saw_gsv=False, in_view={})
        elif kind == 'GSA' and self.open is not None:
            o = self.open
            fix = int(f[2]) if f[2] else 0
            o['gsa_fix'] = fix if o['gsa_fix'] is None else max(o['gsa_fix'], fix)
            rest = f[3:]
            svs = [x for x in rest[:12] if x]
            o['used'] += len(svs)
            d = (dop(rest[12]), dop(rest[13]), dop(rest[14]))
            if o['dops'] is None and d != (None, None, None):
                o['dops'] = d
        elif kind == 'GSV' and self.open is not None:
            o = self.open
            o['saw_gsv'] = True
            n = int(f[3]) if f[3] else 0
            key = 'BD' if talker == 'GB' else talker
            o['in_view'][key] = max(o['in_view'].get(key, 0), n)
            rest = f[4:]
            for g in range(len(rest) // 4):
                sv, el, az, cn = rest[4 * g:4 * g + 4]
                if not sv or not cn or int(cn) == 0:
                    continue
                svid = altos_svid(talker, int(sv))
                if svid is None:
                    continue
                o['sats'].append((svid, int(cn)))
        elif kind == 'RMC':
            o, self.open = self.open, None
            if o is None or time_of(o['gga'][1]) != time_of(f[1]):
                self.dropped += 1
                return
            self.out.append(self.finish(o, f))

    def finish(self, o, rmc):
        g = o['gga']
        quality = int(g[6]) if g[6] else 0
        lat = coord_e7(g[2], g[3])
        lon = coord_e7(g[4], g[5])
        if lat is None:
            lat = coord_e7(rmc[3], rmc[4])
        if lon is None:
            lon = coord_e7(rmc[5], rmc[6])
        mode = rmc[12] if len(rmc) > 12 and rmc[12] else None
        rmc_ok = rmc[2] == 'A' and mode not in ('N', 'E', 'M', 'S')
        gsa_ok = o['gsa_fix'] is None or o['gsa_fix'] >= 2
        alt = cm(g[9])
        valid = 1 <= quality <= 5 and rmc_ok and gsa_ok and lat is not None and lon is not None
        three_d = valid and o['gsa_fix'] == 3 and alt is not None
        pdop, hdop, vdop = o['dops'] or (None, None, None)
        if hdop is None:
            hdop = dop(g[8])
        t = time_of(g[1])
        date = None
        if rmc[9]:
            dd, mm, yy = int(rmc[9][0:2]), int(rmc[9][2:4]), int(rmc[9][4:6])
            date = (1900 + yy if yy >= 80 else 2000 + yy, mm, dd)
        speed = round_half_up(dec(rmc[7]) * F(463, 9)) if rmc[7] else 0
        course = round_half_up(dec(rmc[8]) * 100) % 36000 if rmc[8] else 0
        # strongest twelve, best C/N0 per satellite, ties in arrival order
        best = {}
        order = []
        for svid, cn in o['sats']:
            if svid not in best:
                order.append(svid)
                best[svid] = cn
            elif cn > best[svid]:
                # A better signal counts as arriving now.
                order.remove(svid)
                order.append(svid)
                best[svid] = cn
        ranked = sorted(order, key=lambda s: -best[s])[:12]
        sats = [(s, best[s]) for s in ranked] if o['saw_gsv'] else None
        return dict(
            time=t, date=date if t else None, valid=valid, three_d=three_d,
            used=int(g[7]) if g[7] else o['used'], lat=lat or 0, lon=lon or 0,
            alt=alt or 0, speed=speed, course=course, pdop=pdop, hdop=hdop, vdop=vdop,
            in_view=min(sum(o['in_view'].values()), 255), sats=sats, geoid=cm(g[11]))


def expect_lines(epochs):
    out = []
    for e in epochs:
        t = e['time']
        ts = '%02d:%02d:%02d.%03d' % t if t else '-'
        ds = '%04d-%02d-%02d' % e['date'] if e['date'] else '-'
        def d(v):
            return '-' if v is None else str(v)
        sats = '-' if e['sats'] is None else ','.join('%d:%d' % s for s in e['sats'])
        out.append('time=%s date=%s valid=%d three_d=%d used=%d lat=%d lon=%d alt=%d speed=%d course=%d '
                   'pdop=%s hdop=%s vdop=%s in_view=%d geoid=%s sats=%s'
                   % (ts, ds, e['valid'], e['three_d'], e['used'], e['lat'], e['lon'], e['alt'],
                      e['speed'], e['course'], d(e['pdop']), d(e['hdop']), d(e['vdop']), e['in_view'],
                      d(e['geoid']), sats))
    return out


def lines_of(data):
    """The NMEA lines of a capture, binary frames and comments skipped."""
    out = []
    i = 0
    n = len(data)
    while i < n:
        b = data[i]
        if b == 0xBA and i + 1 < n and data[i + 1] == 0xCE:
            ln = data[i + 2] | data[i + 3] << 8
            i += 6 + ln + 4
        elif b == ord('$'):
            j = i
            while j < n and data[j] not in (0x0D, 0x0A, 0xBA) and not (j > i and data[j] == ord('$')):
                j += 1
            out.append(data[i:j].decode('ascii'))
            i = j
        elif b == ord('#') and (i == 0 or data[i - 1] == 0x0A):
            while i < n and data[i] != 0x0A:
                i += 1
        else:
            i += 1
    return out


def frames_of(data):
    counts = {}
    i = 0
    while True:
        i = data.find(b'\xba\xce', i)
        if i < 0:
            break
        ln = data[i + 2] | data[i + 3] << 8
        key = '%02x%02x' % (data[i + 4], data[i + 5])
        counts[key] = counts.get(key, 0) + 1
        i += 6 + ln + 4
    return counts


def write_expect(path, title, lines, ep):
    with open(path, 'w') as fh:
        fh.write('# %s\n' % title)
        fh.write('# Generated with exact rational arithmetic, independently of the Rust parser.\n')
        for line in expect_lines(ep.out):
            fh.write(line + '\n')
        fh.write('end lines=%d epochs=%d dropped=%d\n' % (len(lines), len(ep.out), ep.dropped))


def run(lines):
    ep = Epochs()
    for t in lines:
        ep.feed_line(t)
    return ep


# ---------------------------------------------------------------- writing

def fmt_coord(value_deg, is_lat, places):
    """Degrees as ddmm.mmmm with `places` decimals, and the hemisphere."""
    hemi = ('N' if value_deg >= 0 else 'S') if is_lat else ('E' if value_deg >= 0 else 'W')
    scale = 10 ** places
    total = round(abs(value_deg) * 60 * scale)
    deg, rem = divmod(total, 60 * scale)
    mins, frac = divmod(rem, scale)
    width = 2 if is_lat else 3
    s = '%0*d%02d' % (width, deg, mins)
    if places:
        s += '.%0*d' % (places, frac)
    return s, hemi


def gsv_lines(talker, sats, signal):
    """sats: (number, elev, az, cn0 or None)."""
    out = []
    total = max(1, (len(sats) + 3) // 4)
    for k in range(total):
        group = sats[4 * k:4 * k + 4]
        fields = ['%sGSV' % talker, str(total), str(k + 1), '%02d' % len(sats)]
        for (n, el, az, cn) in group:
            fields += ['%02d' % n, '%02d' % el, '%03d' % az, '' if cn is None else '%02d' % cn]
        if signal is not None:
            fields.append(str(signal))
        out.append(sentence(','.join(fields)))
    return out


def gsa_line(talker, fix, svs, pdop, hdop, vdop, system):
    fields = ['%sGSA' % talker, 'A', str(fix)] + ['%02d' % s for s in svs[:12]] + [''] * (12 - min(12, len(svs)))
    fields += [pdop, hdop, vdop]
    if system is not None:
        fields.append(str(system))
    return sentence(','.join(fields))


def sky(rng, count, numbers):
    picks = rng.sample(numbers, count)
    out = []
    for n in picks:
        el = rng.randint(3, 88)
        az = rng.randint(0, 359)
        cn = None if rng.random() < 0.15 else rng.randint(12, 49)
        out.append((n, el, az, cn))
    return out


def flight(out_dir):
    """A flight from Boulder to 35 km and down, NMEA 4.10 style, with the
    balloon's output set: GGA, GSA per system, GSV every fifth epoch, RMC,
    the antenna TXT."""
    rng = random.Random(35000)
    lat0, lon0, ground = 40.0150, -105.2705, 1655.0
    start = 14 * 3600  # 14:00:00 UTC, 2026-06-20
    times = []
    t_burst = round((35000.0 - ground) / 5.0)
    # Falling under a parachute: 5 m/s at the ground, faster as the air
    # thins (density scale height 7.2 km, speed as its inverse square root).
    descent = [35000.0]
    while descent[-1] > ground + 5.0:
        descent.append(descent[-1] - 5.0 * math.exp(descent[-1] / 14400.0))
    t_land = t_burst + len(descent) - 1
    times += list(range(0, t_burst - 15, 120))
    times += list(range(t_burst - 15, t_burst + 15))
    times += list(range(t_burst + 60, t_land, 60)) + [t_land]
    lines = []
    lat, lon = lat0, lon0
    prev = 0
    alt = ground
    for k, t in enumerate(times):
        if t <= t_burst:
            alt = ground + 5.0 * t
        else:
            alt = max(ground, descent[t - t_burst])
        # Wind: a jet near 11 km, light winds above 20 km.
        wind = 6.0 + 38.0 * math.exp(-((alt - 11000.0) / 3500.0) ** 2) + (4.0 if alt > 20000 else 0.0)
        heading = 75.0 + 20.0 * math.sin(alt / 7000.0)
        step = t - prev
        prev = t
        east = wind * math.sin(math.radians(heading)) * step
        north = wind * math.cos(math.radians(heading)) * step
        lat += north / 111_120.0
        lon += east / (111_120.0 * math.cos(math.radians(lat)))
        hh, rem = divmod(start + t, 3600)
        mm, ss = divmod(rem, 60)
        time = '%02d%02d%02d.000' % (hh, mm, ss)
        la, ns = fmt_coord(lat, True, 5)
        lo, ew = fmt_coord(lon, False, 5)
        gps = sky(rng, 10, list(range(1, 33)))
        bds = sky(rng, 6, list(range(1, 47)))
        glo = sky(rng, 7, list(range(65, 89)))
        used = lambda sats: [n for (n, _, _, cn) in sats if cn is not None][:8]
        g_used, b_used, r_used = used(gps), used(bds), used(glo)
        nused = len(g_used) + len(b_used) + len(r_used)
        hdop = '%.1f' % (0.6 + rng.random() * 0.6)
        pdop = '%.1f' % (1.0 + rng.random() * 0.8)
        vdop = '%.1f' % (0.8 + rng.random() * 0.7)
        geoid = '%.1f' % (-17.0 - rng.random())
        lines.append(sentence('GNGGA,%s,%s,%s,%s,%s,1,%02d,%s,%.1f,M,%s,M,,' % (
            time, la, ns, lo, ew, nused, hdop, alt, geoid)))
        lines.append(gsa_line('GN', 3, g_used, pdop, hdop, vdop, 1))
        lines.append(gsa_line('GN', 3, b_used, pdop, hdop, vdop, 4))
        lines.append(gsa_line('GN', 3, r_used, pdop, hdop, vdop, 2))
        if k % 5 == 0:
            lines += gsv_lines('GP', gps, 0)
            lines += gsv_lines('BD', bds, 0)
            lines += gsv_lines('GL', glo, 0)
        knots = wind / 0.514444
        lines.append(sentence('GNRMC,%s,A,%s,%s,%s,%s,%.2f,%.2f,200626,,,A,V' % (
            time, la, ns, lo, ew, knots, heading % 360)))
        lines.append(sentence('GPTXT,01,01,01,ANTENNA OK'))
    text = ''.join(lines)
    (out_dir / 'flight_35km.nmea').write_text(text, newline='')
    plain = [l.rstrip('\r\n') for l in lines]
    write_expect(out_dir / 'flight_35km.expect', 'flight_35km.nmea: Boulder to 35 km and down', plain, run(plain))


def south_east(out_dir):
    """NMEA 4.0 style (GPGSA and BDGSA without a system ID, GSV without a
    signal ID, RMC without the navigation status), four decimals of
    minutes, the southern and eastern hemispheres, and the places where the
    signs and widths turn over."""
    rng = random.Random(1388)
    stops = [
        (-34.9285, 138.6007), (-34.9301, 138.6020), (-34.9318, 138.6044),
        (-0.00004, 0.00004), (0.00004, -0.00004), (0.0, 0.0),
        (-12.5, 179.99996), (-12.5, -179.99996), (-12.5, 180.0),
        (-89.99996, 45.0), (-33.8688, 151.2093),
    ]
    lines = []
    for k, (lat, lon) in enumerate(stops):
        time = '0315%02d.500' % k
        la, ns = fmt_coord(lat, True, 4)
        lo, ew = fmt_coord(lon, False, 4)
        if (lat, lon) == (-12.5, 180.0):
            lo, ew = '18000.0000', 'E'
        gps = sky(rng, 8, list(range(1, 33)))
        bds = sky(rng, 5, list(range(1, 38)))
        used = lambda sats: [n for (n, _, _, cn) in sats if cn is not None]
        g_used, b_used = used(gps), used(bds)
        alt = '%.2f' % (-12.5 + 37.25 * k)
        lines.append(sentence('GNGGA,%s,%s,%s,%s,%s,1,%02d,%s,%s,M,%s,M,,' % (
            time, la, ns, lo, ew, len(g_used) + len(b_used), '1.21', alt, '-0.05' if k % 2 else '17.35')))
        lines.append(gsa_line('GP', 3 if k != 4 else 2, g_used, '2.56', '1.21', '2.25', None))
        lines.append(gsa_line('BD', 3 if k != 4 else 2, b_used, '2.56', '1.21', '2.25', None))
        lines += gsv_lines('GP', gps, None)
        lines += gsv_lines('BD', bds, None)
        lines.append(sentence('GNRMC,%s,A,%s,%s,%s,%s,%.3f,%.3f,%s,,,A' % (
            time, la, ns, lo, ew, 0.009 + 3.1 * k, (75.02 + 31.7 * k) % 360, '020711')))
        lines.append(sentence('GNVTG,75.20,T,,M,0.009,N,0.017,K,A'))
        lines.append(sentence('GNZDA,%s,02,07,2011,00,00' % time))
    (out_dir / 'south_east.nmea').write_text(''.join(lines), newline='')
    plain = [l.rstrip('\r\n') for l in lines]
    write_expect(out_dir / 'south_east.expect', 'south_east.nmea: NMEA 4.0 style, south and east', plain, run(plain))


def cold_start(out_dir):
    """Power-up without a fix: the product notices, epochs with every field
    empty, then the time without a fix, then the first fix. The factory
    output set (all eight sentences, NMEA 4.10)."""
    lines = []
    for notice in ['MA=CASIC', 'IC=AT6558R-5N-32-1C580901', 'SW=URANUS5,V5.3.0.0',
                   'TB=2020-03-26,13:25:12', 'MO=GB']:
        lines.append(sentence('GPTXT,01,01,02,' + notice))

    def epoch(time, date, fix):
        out = []
        if fix is None:
            out.append(sentence('GNGGA,%s,,,,,0,00,25.5,,,,,,' % time))
            out.append(sentence('GNGLL,,,,,%s,V,N' % time))
            out.append(sentence('GNGSA,A,1,,,,,,,,,,,,,25.5,25.5,25.5,1'))
            out.append(sentence('GNGSA,A,1,,,,,,,,,,,,,25.5,25.5,25.5,4'))
            out.append(sentence('GPGSV,1,1,00,0'))
            out.append(sentence('BDGSV,1,1,00,0'))
            out.append(sentence('GNRMC,%s,V,,,,,,,%s,,,N,V' % (time, date)))
            out.append(sentence('GNVTG,,,,,,,,,N'))
            out.append(sentence('GNZDA,%s,,,,00,00' % time))
        else:
            la, ns, lo, ew = fix
            out.append(sentence('GNGGA,%s,%s,%s,%s,%s,1,05,2.1,1650.3,M,-17.4,M,,' % (time, la, ns, lo, ew)))
            out.append(sentence('GNGLL,%s,%s,%s,%s,%s,A,A' % (la, ns, lo, ew, time)))
            out.append(sentence('GNGSA,A,3,10,12,25,,,,,,,,,,3.6,2.1,2.9,1'))
            out.append(sentence('GNGSA,A,3,07,30,,,,,,,,,,,3.6,2.1,2.9,4'))
            out.append(sentence('GPGSV,1,1,04,10,52,325,31,12,20,213,26,25,61,078,35,32,05,144,,0'))
            out.append(sentence('BDGSV,1,1,02,07,40,190,29,30,33,288,27,0'))
            out.append(sentence('GNRMC,%s,A,%s,%s,%s,%s,0.11,201.40,%s,,,A,V' % (time, la, ns, lo, ew, date)))
            out.append(sentence('GNVTG,201.40,T,,M,0.11,N,0.20,K,A'))
            out.append(sentence('GNZDA,%s,20,06,2026,00,00' % time))
        out.append(sentence('GPTXT,01,01,01,ANTENNA OPEN'))
        return out

    for _ in range(3):
        lines += epoch('', '', None)
    lines += epoch('135957.000', '200626', None)
    lines += epoch('135958.000', '200626', None)
    lines.append(sentence('GPTXT,01,01,01,ANTENNA OK'))
    lines += epoch('135959.000', '200626', ('4000.90000', 'N', '10516.23000', 'W'))
    lines += epoch('140000.000', '200626', ('4000.90012', 'N', '10516.22991', 'W'))
    (out_dir / 'cold_start.nmea').write_text(''.join(lines), newline='')
    plain = [l.rstrip('\r\n') for l in lines]
    write_expect(out_dir / 'cold_start.expect', 'cold_start.nmea: power-up without a fix, then the first fix',
                 plain, run(plain))


def excerpt(gpsd_dir, out_dir, name, out_name, epochs, note):
    """Cuts the first `epochs` epochs out of a gpsd recording, keeping its
    header (copyright and license) and saying what was cut."""
    data = (Path(gpsd_dir) / name).read_bytes()
    header, body = split_header(data)
    # Cut just before the GGA that starts epoch number `epochs` + 1 (the
    # recording may open in the middle of an epoch).
    starts = []
    i = 0
    while True:
        i = body.find(b'$GNGGA', i)
        if i < 0:
            break
        starts.append(i)
        i += 1
    cut = starts[epochs] if len(starts) > epochs else len(body)
    notice = EXCERPT + note.encode('ascii') + b'\n'
    (out_dir / out_name).write_bytes(header + notice + body[:cut])


EXCERPT = b'# Excerpt for boyant-mesh-rs: '


def split_header(data):
    """The leading comment lines, and the rest."""
    end = 0
    while data.startswith(b'#', end):
        end = data.index(b'\n', end) + 1
    return data[:end], data[end:]


def expect_recording(out_dir, name):
    """The expectations of a recording excerpt already in `out_dir`."""
    header, body = split_header((out_dir / name).read_bytes())
    note = header[header.index(EXCERPT) + len(EXCERPT):].split(b'\n')[0].decode('ascii')
    lines = lines_of(body)
    expect = out_dir / (name.rsplit('.', 1)[0] + '.expect')
    write_expect(expect, '%s: %s' % (name, note), lines, run(lines))
    frames = frames_of(body)
    if frames:
        with open(expect, 'a') as fh:
            fh.write('frames %s\n' % ' '.join('%s=%d' % kv for kv in sorted(frames.items())))


def main():
    out_dir = Path(__file__).resolve().parent
    args = sys.argv[1:]
    if args[:1] == ['--gpsd'] and len(args) == 2:
        excerpt(args[1], out_dir, 'quectel-l76k-nmea.log', 'l76k_nmea.log', 20,
                'the first 20 whole epochs (5 Hz) and the partial one before them')
        excerpt(args[1], out_dir, 'quectel-l76k-dual.log', 'l76k_dual.log', 6,
                'the first 6 epochs, NMEA and CASIC binary interleaved')
    elif args:
        sys.exit(__doc__)
    flight(out_dir)
    south_east(out_dir)
    cold_start(out_dir)
    expect_recording(out_dir, 'l76k_nmea.log')
    expect_recording(out_dir, 'l76k_dual.log')


if __name__ == '__main__':
    main()

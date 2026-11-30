#!/usr/bin/env python3
"""
vrpn_probe: list what a VRPN server (OptiTrack Motive, VICON Tracker, Qualisys,
PhaseSpace, vrpn_server, ...) is actually publishing.

It opens a plain TCP VRPN connection (no Quanser or ROS needed), reads the
server's device ("sender") names and listens for tracker data for a few
seconds. Use it when vrpn_server reports a tracker as NOT_FOUND:

  * the tracker names printed here are the exact names to put in
    tracker_names (case and spaces matter);
  * "messages" shows whether each tracker is really streaming. A name with no
    data means the rigid body is defined but not tracked / not visible, or
    frame broadcasting is off in the mocap software;
  * if this probe receives data but vrpn_server does not, the network path
    the normal VRPN client uses is blocked (see the hints printed at the end).

Usage:
  ros2 run qdrone2_mission_server vrpn_probe.py 192.168.2.10:3883
  python3 vrpn_probe.py 192.168.2.10 [--time 3]

The protocol details (24-byte cookie, 24-byte message header, 8-byte padding,
sender/type descriptions, Pos_Quat layout) follow vrpn_Connection.C and
vrpn_Tracker.C of the VRPN library.

Protocol summary (as implemented below, all integers big-endian / network order):
  * both sides send a 24-byte cookie: the version string padded with NUL bytes;
  * every message then starts with a 24-byte header: total length (header included), time stamp
    seconds, time stamp microseconds, sender id, message type id (5 x int32 = 20 bytes, plus 4 bytes of
    padding), followed by the payload padded to a multiple of 8 bytes;
  * negative message types are system messages. -1 (sender description) and -2 (type description)
    carry a uint32 string length and a NUL-terminated name, and map the numeric ids used in later
    messages to names;
  * a 'vrpn_Tracker Pos_Quat' payload is int32 sensor, 4 bytes of padding, then 7 doubles:
    position x, y, z and quaternion x, y, z, w.
This module is also imported by vrpn_server.py, which calls probe() and format_report().
"""
import argparse
import socket
import struct
import sys
import time

# Client cookie: the trailing '0' is the "remote log mode" digit (no remote logging).
VRPN_COOKIE = b'vrpn: ver. 07.35  0'
COOKIE_SIZE = 24
HEADER_SIZE = 24          # 5 x int32 (+ sequence number), padded to 8
SENDER_DESCRIPTION = -1
TYPE_DESCRIPTION = -2
POS_QUAT = 'vrpn_Tracker Pos_Quat'


def split_address(address, default_port=3883):
    """Split a VRPN address string into (host, port).

    Accepts 'host', 'host:port', URL prefixes (tcp://, udp://, tcpip://, x-vrpn://), the
    'Device@host:port' form and '[ipv6]:port'. A missing or invalid port gives default_port and an empty
    host gives 'localhost'.
    """
    a = address.strip()
    for prefix in ('tcpip://', 'udp://', 'tcp://', 'x-vrpn://'):
        if a.lower().startswith(prefix):
            a = a[len(prefix):]
    if '@' in a:
        a = a.split('@', 1)[1]
    if a.startswith('['):
        host, _, rest = a[1:].partition(']')
        port = rest.lstrip(':')
    elif a.count(':') == 1:
        host, port = a.split(':')
    else:
        host, port = a, ''
    try:
        port = int(port) if port else default_port
    except ValueError:
        port = default_port
    return host or 'localhost', port


def _recv_exact(sock, n, deadline):
    """Read exactly n bytes from sock before the monotonic time deadline (s).

    TCP may deliver a message in several pieces, so recv() is repeated until n bytes are collected.
    The socket timeout is kept at most 0.5 s per recv() so the deadline is checked regularly.

    Raises:
        socket.timeout: the deadline passed before n bytes arrived.
        ConnectionError: the server closed the connection.
    """
    buf = b''
    while len(buf) < n:
        left = deadline - time.monotonic()
        if left <= 0:
            raise socket.timeout()
        sock.settimeout(min(left, 0.5))
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            continue
        if not chunk:
            raise ConnectionError('server closed the connection')
        buf += chunk
    return buf


def probe(host, port=3883, listen_time=3.0, connect_timeout=2.0):
    """Connect, read sender names and tracker traffic. Returns a result dict.

    result = {
      'ok': bool, 'error': str, 'server_version': str,
      'senders': {name: {'messages': int, 'types': set, 'sensors': {sensor: (pos, quat)}}},
      'types': [type names], 'duration': s
    }

    Also contains 'host' and 'port'. 'error' is empty when 'ok' is True. In 'senders', 'messages' is the
    number of non-system messages received from that device during the listen window, 'types' the
    set of message type names it sent, and 'sensors' the last (pos, quat) per tracker sensor
    (quat in x, y, z, w order, values in the server's own VRPN frame).

    Args:
        host, port: VRPN server address.
        listen_time: seconds to listen for messages after the cookie exchange.
        connect_timeout: TCP connect timeout (s); also added to the overall deadline of the handshake.
    """
    res = {'ok': False, 'error': '', 'server_version': '', 'senders': {}, 'types': [],
           'duration': 0.0, 'host': host, 'port': port}
    try:
        sock = socket.create_connection((host, port), timeout=connect_timeout)
    except ConnectionRefusedError:
        res['error'] = f'connection refused on {host}:{port} (no VRPN server listening on that port)'
        return res
    except socket.timeout:
        res['error'] = f'no answer from {host}:{port} within {connect_timeout:g} s'
        return res
    except OSError as exc:
        res['error'] = f'cannot connect to {host}:{port}: {exc}'
        return res

    # senders: sender id -> device name, types: type id -> type name (from the description messages),
    # stats: sender id -> traffic statistics (filled by data messages).
    senders, types = {}, {}
    stats = {}
    t0 = time.monotonic()
    deadline = t0 + max(0.5, listen_time) + connect_timeout
    try:
        # Handshake: send our cookie, read the server cookie and check the major version.
        sock.sendall(VRPN_COOKIE.ljust(COOKIE_SIZE, b'\0'))
        cookie = _recv_exact(sock, COOKIE_SIZE, deadline)
        res['server_version'] = cookie.split(b'\0', 1)[0].decode('ascii', 'replace').strip()
        if not res['server_version'].startswith('vrpn: ver. 07'):
            res['error'] = f'unexpected reply, not a VRPN 07.x server: {cookie!r}'
            return res
        # Message loop. After the handshake the server sends its sender and type descriptions, then the
        # device data. A header that does not arrive before 'end' ends the listen window normally.
        end = time.monotonic() + listen_time
        while time.monotonic() < end:
            try:
                hdr = _recv_exact(sock, HEADER_SIZE, end)
            except socket.timeout:
                break
            length, _sec, _usec, sender, mtype = struct.unpack('>IIiii', hdr[:20])
            # 'length' includes the header. The payload is followed by padding up to the next multiple
            # of 8 bytes, which must be read (and dropped) to stay aligned with the next header. The
            # body read gets 1 s of grace past 'end' so a message is not cut in the middle.
            payload_len = max(0, length - HEADER_SIZE)
            padded = payload_len + (-payload_len % 8)
            body = _recv_exact(sock, padded, end + 1.0)[:payload_len] if padded else b''
            # For description messages, the header 'sender' field holds the id being described.
            if mtype == SENDER_DESCRIPTION:
                n = struct.unpack('>I', body[:4])[0]
                senders[sender] = body[4:4 + n].split(b'\0', 1)[0].decode('utf-8', 'replace')
            elif mtype == TYPE_DESCRIPTION:
                n = struct.unpack('>I', body[:4])[0]
                types[sender] = body[4:4 + n].split(b'\0', 1)[0].decode('utf-8', 'replace')
            elif mtype >= 0:
                # Device data: count it per sender and decode tracker poses (8 + 7 * 8 = 64 bytes:
                # int32 sensor, 4 padding bytes, pos[3] and quat[4] as big-endian doubles).
                st = stats.setdefault(sender, {'messages': 0, 'types': set(), 'sensors': {}})
                st['messages'] += 1
                tname = types.get(mtype, str(mtype))
                st['types'].add(tname)
                if tname == POS_QUAT and len(body) >= 64:
                    sensor = struct.unpack('>i', body[:4])[0]
                    vals = struct.unpack('>7d', body[8:64])
                    st['sensors'][sensor] = (vals[:3], vals[3:])
        res['ok'] = True
    except (socket.timeout, ConnectionError, OSError, struct.error) as exc:
        # A failure after the device names were received still gives a useful (partial) result.
        if not senders:
            res['error'] = f'connection to {host}:{port} failed during the VRPN handshake: {exc}'
            return res
        res['ok'] = True
    finally:
        sock.close()

    res['duration'] = time.monotonic() - t0
    res['types'] = sorted(set(types.values()))
    for sid, name in senders.items():
        if name.startswith('VRPN ') or name.startswith('vrpn_'):
            continue  # connection / server-control senders, not devices
        st = stats.get(sid, {'messages': 0, 'types': set(), 'sensors': {}})
        res['senders'][name] = st
    return res


def format_report(res, wanted=()):
    """Turn a probe() result into human readable log lines.

    One line per advertised device with its message rate and, for trackers, the last position of each
    sensor. Names in 'wanted' (the expected tracker names) are marked, and any wanted name that is not
    advertised is reported, with a suggestion when it only differs in case or spaces.

    Returns:
        list of str, without trailing newlines.
    """
    lines = []
    if not res['ok']:
        lines.append(f"VRPN probe {res['host']}:{res['port']}: FAILED - {res['error']}")
        return lines
    dur = max(res['duration'], 1e-3)
    lines.append(f"VRPN probe {res['host']}:{res['port']}: connected ({res['server_version']}), "
                 f"{len(res['senders'])} device(s) advertised")
    for name, st in sorted(res['senders'].items()):
        trk = POS_QUAT in st['types']
        if st['messages']:
            desc = f"{st['messages'] / dur:.0f} msg/s"
            if st['sensors']:
                parts = []
                for s, (p, _q) in sorted(st['sensors'].items()):
                    parts.append(f'sensor {s} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}]')
                desc += ', ' + ', '.join(parts)
            elif not trk:
                desc += ' (not tracker data)'
        else:
            desc = 'NO DATA (defined but not tracked / not visible, or frame broadcast off)'
        mark = ''
        if wanted:
            mark = '  <- requested' if name in wanted else ''
        lines.append(f"  '{name}': {desc}{mark}")
    for w in wanted:
        if w not in res['senders']:
            close = [n for n in res['senders'] if n.lower().replace(' ', '') == w.lower().replace(' ', '')]
            hint = f" (did you mean '{close[0]}'?)" if close else ''
            lines.append(f"  requested '{w}' is NOT advertised by this server{hint}")
    return lines


def main():
    """Command line entry point. Returns the process exit code (0 when the probe connected)."""
    ap = argparse.ArgumentParser(description='List the devices a VRPN server publishes and whether they stream.')
    ap.add_argument('address', help='VRPN server host[:port] (default port 3883)')
    ap.add_argument('names', nargs='*', help='tracker names you expect (optional)')
    ap.add_argument('--time', type=float, default=3.0, help='seconds to listen (default 3)')
    args = ap.parse_args()
    host, port = split_address(args.address)
    res = probe(host, port, args.time)
    print('\n'.join(format_report(res, args.names)))
    if res['ok'] and res['senders'] and not any(st['messages'] for st in res['senders'].values()):
        print('\nNo device is sending data: in Motive check that the rigid bodies are tracked (visible '
              'to the cameras) and that "Broadcast Frame Data" / VRPN streaming is enabled.')
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())

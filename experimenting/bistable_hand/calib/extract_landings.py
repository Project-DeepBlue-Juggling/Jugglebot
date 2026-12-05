"""Extract raw series around every Landing in the Hand from a rosbag [measured data].

Usage: python extract_landings.py BAGDIR OUT.npz
Keeps /mocap_data (Platform markers + unlabelled markers), /hand_telemetry and /leg_cmd_executed
inside [landing - PRE, landing + POST] of every /throw_announcements message whose target is the
Hand (self Throws and Ball Butler Feeds), so MISSED Catches are covered as fully as caught ones
(the repo's release_settle probe windows on Memory rows and under-covers misses).
Array layouts match tools/probes/release_settle_bag_probe.py's extract().
Read-only on the bag.  Run under nice; one process at a time.
"""
import sys, glob, os
from array import array
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PRE, POST = 0.7, 1.0
st = lambda s: s.sec + s.nanosec * 1e-9


def main(bag, out):
    topics = ['/leg_cmd_executed', '/hand_telemetry', '/mocap_data', '/throw_announcements', '/clock_diag']
    cmd, ht, plat, unl, ann, clk = (array('d') for _ in range(6))
    labels = {}
    lands = []                       # landing times announced so far (bag is time ordered; announcements lead)
    df = DecoderFactory(); dec = {}

    def inwin(t):
        for L in reversed(lands[-12:]):
            if L - PRE < t < L + POST:
                return True
        return False
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        with open(f, 'rb') as fh:
            for s, c, m in make_reader(fh).iter_messages(topics=topics):
                lt = m.log_time / 1e9; tp = c.topic
                if tp in ('/mocap_data', '/leg_cmd_executed', '/hand_telemetry') and not inwin(lt):
                    continue
                d = dec.get(s.id) or dec.setdefault(s.id, df.decoder_for(c.message_encoding, s))
                d = d(m.data)
                if tp == '/leg_cmd_executed':
                    cmd.extend([lt, st(d.header.stamp)] + list(d.position)[:6])
                elif tp == '/hand_telemetry':
                    bs = getattr(d, 'bridge_stamp', None)
                    ht.extend([lt, st(d.timestamp), d.pos_cmd, d.vel_ff_cmd, d.pos_meas, d.vel_meas, d.iq_meas,
                               float(d.ball_held), st(bs) if bs is not None else 0.0,
                               float(bool(getattr(d, 'bridge_stamp_valid', False))),
                               float(getattr(d, 'ball_held_raw', False)), float(getattr(d, 'ball_held_valid', False)),
                               st(d.ball_held_stamp) if hasattr(d, 'ball_held_stamp') else 0.0])
                elif tp == '/mocap_data':
                    ts = st(d.stamp)
                    for mk in d.markers:
                        p = mk.position
                        if mk.label.startswith('Platform'):
                            k = labels.setdefault(mk.label, len(labels))
                            plat.extend([ts, k, p.x, p.y, p.z, mk.residual])
                        elif mk.label == '' and p.z > 500.0:
                            unl.extend([ts, p.x, p.y, p.z, mk.residual, lt])
                elif tp == '/throw_announcements':
                    tgt = 1.0 if d.target_id == 'jugglebot' else 0.0
                    ann.extend([lt, st(d.header.stamp), 1.0 if d.thrower_name == 'jugglebot' else 0.0,
                                d.initial_position.x, d.initial_position.y, d.initial_position.z,
                                d.initial_velocity.x, d.initial_velocity.y, d.initial_velocity.z,
                                st(d.throw_time), d.predicted_tof_sec,
                                d.landing_position.x, d.landing_position.y, d.landing_position.z,
                                st(d.landing_time), tgt])
                    if tgt:
                        lands.append(st(d.landing_time))
                elif tp == '/clock_diag':
                    v = {kv.key: kv.value for kv in d.values}
                    try:
                        clk.extend([lt, float(v['jetson_wall_us']) / 1e6, float(v['err_us']) / 1e6])
                    except Exception:
                        pass
    A = lambda x, w: np.frombuffer(x, float).reshape(-1, w) if len(x) else np.zeros((0, w))
    np.savez_compressed(out, cmd=A(cmd, 8), ht=A(ht, 13), plat=A(plat, 6), unl=A(unl, 6), ann=A(ann, 16), clk=A(clk, 3),
                        plat_labels=np.array(sorted(labels, key=labels.get)),
                        bag=np.array(os.path.basename(os.path.normpath(bag))))
    print('extract', os.path.basename(os.path.normpath(bag)), dict(cmd=len(cmd) // 8, ht=len(ht) // 13,
          plat=len(plat) // 6, unl=len(unl) // 6, ann=len(ann) // 16, clk=len(clk) // 3), flush=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])

"""视觉识别.py 的整模块离线仿真测试。

和 test_k230_tracking.py 不同，这里不是只抽纯函数，而是把整个
视觉识别.py 在 PC 上 exec 一遍（__name__ 设成非 __main__，跳过主循环），
用桩替换掉 CanMV 的硬件模块，然后真构造 PersonKeyPointApp、真调用
update()，从假 UART 上抓 ICAN,TK / ICAN,HB 行做判据。

覆盖：双人入册、边缘入场、主角单帧漏检、重锁同时清第二人（A1 回归）、
两人对穿、路人横穿、3~4 人、框抖动、UART 写异常、ticks 回绕、
单人模式路人干扰（含主角漏检遮挡）与单人走动/急停主锁保持。

    python 测试/test_k230_sim.py
"""

import os
import pathlib
import random
import re
import sys
import types

SRC = pathlib.Path(os.environ.get("VISION_SRC") or
                   (pathlib.Path(__file__).resolve().parent.parent / "视觉识别.py"))
text = SRC.read_text(encoding="utf-8")


# ---------------------------------------------------------------- 硬件桩

def _align_up(x, a):
    return (x + a - 1) // a * a


class _ScopedTiming(object):
    def __init__(self, *a, **k):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


class _PipeLine(object):
    def __init__(self, *a, **k):
        pass


class _AIBase(object):
    def __init__(self, *a, **k):
        pass


class _Ai2d(object):
    def __init__(self, *a, **k):
        pass

    def set_ai2d_dtype(self, *a, **k):
        pass

    def pad(self, *a, **k):
        pass

    def resize(self, *a, **k):
        pass


_uart_instances = []


class FakeUART(object):
    """记录所有写；fail_every>0 时每 fail_every 次写抛一次异常。"""

    def __init__(self, uid, baudrate=115200):
        self.uid = uid
        self.baudrate = baudrate
        self.out = []
        self.n = 0
        self.fail_every = 0
        _uart_instances.append(self)

    def any(self):
        return 0

    def read(self, n):
        return b""

    def write(self, data):
        self.n += 1
        if self.fail_every and (self.n % self.fail_every) == 0:
            raise OSError("simulated uart fault")
        if isinstance(data, str):
            data = data.encode("ascii")
        self.out.append(data)
        return len(data)


class _FPIOA(object):
    UART1_TXD = 9
    UART1_RXD = 10

    def set_function(self, *a):
        pass


class _UTime(object):
    """MicroPython 的 30 位 ticks：回绕安全。"""

    PERIOD = 1 << 30

    @staticmethod
    def ticks_ms():
        return 0

    @staticmethod
    def ticks_diff(a, b):
        return ((a - b + 0x20000000) & 0x3FFFFFFF) - 0x20000000

    @staticmethod
    def sleep_ms(ms):
        pass


class _NP(object):
    uint8 = "uint8"


def _install_stubs():
    libs = types.ModuleType("libs")
    pl = types.ModuleType("libs.PipeLine")
    pl.PipeLine = _PipeLine
    pl.ScopedTiming = _ScopedTiming
    ab = types.ModuleType("libs.AIBase")
    ab.AIBase = _AIBase
    a2 = types.ModuleType("libs.AI2D")
    a2.Ai2d = _Ai2d
    libs.PipeLine, libs.AIBase, libs.AI2D = pl, ab, a2

    media = types.ModuleType("media")
    media_media = types.ModuleType("media.media")
    media_media.ALIGN_UP = _align_up
    media_media.__all__ = ["ALIGN_UP"]
    media.media = media_media

    machine = types.ModuleType("machine")
    machine.UART = FakeUART
    machine.FPIOA = _FPIOA

    nn = types.ModuleType("nncase_runtime")
    nn.ai2d_format = types.SimpleNamespace(NCHW_FMT=0)
    nn.interp_method = types.SimpleNamespace(tf_bilinear=0)
    nn.interp_mode = types.SimpleNamespace(half_pixel=0)

    aidemo = types.ModuleType("aidemo")
    aidemo.person_kp_postprocess = lambda *a, **k: None

    image = types.ModuleType("image")

    ulab = types.ModuleType("ulab")
    ulab_numpy = types.ModuleType("ulab.numpy")
    ulab_numpy.uint8 = "uint8"
    ulab.numpy = ulab_numpy

    utime = types.ModuleType("utime")
    utime.ticks_ms = _UTime.ticks_ms
    utime.ticks_diff = _UTime.ticks_diff
    utime.sleep_ms = _UTime.sleep_ms

    import json
    mods = {
        "libs": libs, "libs.PipeLine": pl, "libs.AIBase": ab, "libs.AI2D": a2,
        "media": media, "media.media": media_media,
        "machine": machine, "nncase_runtime": nn, "aidemo": aidemo,
        "image": image, "ulab": ulab, "ulab.numpy": ulab_numpy,
        "ujson": json, "utime": utime,
    }
    sys.modules.update(mods)


_install_stubs()
ns = {"__name__": "vision_sim"}
exec(compile(text, str(SRC), "exec"), ns)

App = ns["PersonKeyPointApp"]
SET_DUAL = App._set_mode
STEP_MS = 50
W = 1280
H = 720

g_fail = 0


def check(cond, msg):
    global g_fail
    if not cond:
        print("FAIL:", msg)
        g_fail += 1


# ---------------------------------------------------------------- 造人

def person(cx, h=300, w=80, bottom=600):
    return (cx - w / 2.0, bottom - h, cx + w / 2.0, bottom)


def kps_for(box):
    x1, y1, x2, y2 = box
    cx = (x1 + x2) / 2.0
    w = x2 - x1
    h = y2 - y1
    sh = y1 + 0.25 * h
    hip = y1 + 0.55 * h
    ank = y2 - 8
    pts = [
        (cx, y1 + 0.10 * h), (cx - 0.10 * w, y1 + 0.08 * h),
        (cx + 0.10 * w, y1 + 0.08 * h), (cx - 0.18 * w, y1 + 0.10 * h),
        (cx + 0.18 * w, y1 + 0.10 * h), (cx - 0.20 * w, sh),
        (cx + 0.20 * w, sh), (cx - 0.30 * w, y1 + 0.42 * h),
        (cx + 0.30 * w, y1 + 0.42 * h), (cx - 0.35 * w, y1 + 0.52 * h),
        (cx + 0.35 * w, y1 + 0.52 * h), (cx - 0.12 * w, hip),
        (cx + 0.12 * w, hip), (cx - 0.13 * w, y1 + 0.75 * h),
        (cx + 0.13 * w, y1 + 0.75 * h), (cx - 0.12 * w, ank),
        (cx + 0.12 * w, ank),
    ]
    return [(x, y, 0.90) for (x, y) in pts]


# ---------------------------------------------------------------- 仿真器

class Sim(object):
    def __init__(self, dual=False, fail_every=0, t0=0):
        self.app = App("dummy", (320, 320))
        self.uart = _uart_instances[-1]
        self.uart.fail_every = fail_every
        if dual:
            SET_DUAL(self.app, True, t0)
        self.t = t0
        self.mark = 0
        self.app.last_hb_ms = t0

    def step(self, boxes, now=None):
        if now is None:
            now = self.t
        kps = [kps_for(b) for b in boxes]
        self.app.update((list(boxes), kps), now)
        self.t = now + STEP_MS
        return now


def _xor_ok(body, ck):
    c = 0
    for ch in body:
        c ^= ord(ch) & 0xFF
    return c == int(ck, 16)


_TK_RE = re.compile(r"(ICAN,TK[^\n]*)\n")
_HB_RE = re.compile(r"(ICAN,HB[^\n]*)\n")


def _lines(chunk):
    s = chunk.decode("ascii", "replace")
    return [m.group(1) for m in _TK_RE.finditer(s)], \
           [m.group(1) for m in _HB_RE.finditer(s)]


def take(sim):
    """取自上帧以来新产生的 (TK 行列表, HB 行列表)，并校验异或。"""
    chunk = b"".join(sim.uart.out[sim.mark:])
    sim.mark = len(sim.uart.out)
    tks, hbs = _lines(chunk)
    for line in tks + hbs:
        body, _, ck = line.rpartition("*")
        check(_xor_ok(body, ck), "checksum mismatch: " + line)
    return tks, hbs


def parse_tk(line):
    body = line.rpartition("*")[0]
    p = body.split(",")
    assert p[0] == "ICAN" and p[1] == "TK", body
    n = int(p[2])
    out = []
    i = 3
    for _ in range(n):
        out.append((int(p[i]), int(p[i + 1]), int(p[i + 2]),
                    int(p[i + 3]), int(p[i + 4])))
        i += 6
    return out


def ids_of(tks):
    return [t[0] for t in parse_tk(tks[0])] if tks else []


# ---------------------------------------------------------------- 场景

def test_dual_enroll_and_hold():
    """1) 两人相距 ~15°，2.2 s 后入册；主角始终不变。"""
    sim = Sim(dual=True)
    A, B = person(480), person(660)
    pid = None
    ids = []
    for _ in range(46):
        sim.step([A, B])
        tks, _ = take(sim)
        if tks:
            ids = ids_of(tks)
        if sim.app._primary_id is not None and pid is None:
            pid = sim.app._primary_id

    check(sim.app.last_rep == 2, "scenario1: expected rep=2, got %d"
          % sim.app.last_rep)
    check(pid is not None, "scenario1: no primary")
    check(sim.app._primary_id == pid, "scenario1: primary changed")
    check(sim.app._second_id is not None, "scenario1: second not enrolled")
    check(sim.app._second_id != sim.app._primary_id,
          "scenario1: second == primary")
    check(ids and sorted(ids) == sorted([sim.app._primary_id,
                                         sim.app._second_id]),
          "scenario1: TK ids wrong: %r" % ids)


def test_edge_entry_slow_enroll():
    """2) 从画面边缘进入：<2 s 不入册；走进场内且满 2 s 才入册；不当主角。"""
    sim = Sim(dual=True)
    A = person(480)
    pid = None
    # 0.0~1.5 s：B 在左侧边缘带内
    for i in range(30):
        B = person(100)
        sim.step([A, B])
        take(sim)
        if sim.app._primary_id is not None:
            pid = sim.app._primary_id
        check(sim.app._second_id is None,
              "scenario2: enrolled while still at edge (frame %d)" % i)
    # 1.5~2.5 s：以 20 px/帧走进场内
    for i in range(20):
        B = person(100 + 20 * (i + 1))
        sim.step([A, B])
        take(sim)
    check(sim.app._primary_id == pid, "scenario2: primary changed")
    check(sim.app._second_id is not None, "scenario2: second never enrolled")
    check(sim.app._second_id != sim.app._primary_id,
          "scenario2: second == primary")


def test_primary_one_frame_miss_does_not_emit_second():
    """3) 主角漏检 1 帧、第二人在场：不得只上报第二人；主角回来 ID 不变。"""
    sim = Sim(dual=True)
    A, B = person(480), person(700)
    for _ in range(46):
        sim.step([A, B])
        take(sim)
    pid = sim.app._primary_id
    sid = sim.app._second_id
    check(pid is not None and sid is not None, "scenario3: setup failed")

    sim.step([B])                      # A 漏检一帧
    tks, _ = take(sim)
    for line in tks:
        ids = [t[0] for t in parse_tk(line)]
        check(not (len(ids) == 1 and ids[0] == sid),
              "scenario3: emitted lone second %r" % ids)

    for _ in range(3):
        sim.step([A, B])
        take(sim)
    check(sim.app._primary_id == pid, "scenario3: primary id changed")
    check(sim.app.last_sent and sim.app.last_sent[0].id == pid,
          "scenario3: primary did not recover")


def test_relock_clears_second():
    """4) 重锁分支必须把旧入册的第二人一起清掉（A1 回归）。

    正常流程里"主角死了 + 第二人可见"会先触发晋升，due 分支很难自然跑到；
    这里直接把主锁对象置成已丢弃、重锁计时置成刚满，构造出 due 触发时
    第二人仍在滑行的那一帧。修好前 _second_id 会留着旧号，下一帧那个人
    回来就会被当成"搭档"重新上报。"""
    sim = Sim(dual=True)
    A, B, C_box = person(480), person(700), person(900)
    for _ in range(46):
        sim.step([A, B, C_box])
        take(sim)
    sid = sim.app._second_id
    c_id = [tr.id for tr in sim.app.tracks if abs(tr.cx - 900) < 1][0]
    check(sid is not None and sid != c_id, "scenario4: setup failed")

    now = sim.t
    sim.app._primary_ref = None        # 主角轨迹已经丢了
    sim.app._primary_id = 99           # 但 has_lock 仍为真
    sim.app._relock_ms = now - ns["PRIMARY_RELOCK_MS"]
    sim.step([C_box], now=now)         # 第二人 B 这一帧滑行
    take(sim)

    check(sim.app._second_id is None,
          "scenario4: second not cleared on relock (A1 regression)")
    check(sim.app._primary_id == c_id,
          "scenario4: relock did not pick the only visible person")
    check(len(sim.app.last_sent) == 1,
          "scenario4: relock frame reported %d targets"
          % len(sim.app.last_sent))


def test_crossing_keeps_two_ids():
    """5) 两人对穿：rep=2、两个 ID 不合并、不出现第三人。"""
    sim = Sim(dual=True)
    A, B = person(380), person(880)
    for _ in range(46):
        sim.step([A, B])
        take(sim)
    check(sim.app._second_id is not None, "scenario5: setup: second missing")
    for i in range(26):
        a_cx = 380 + 20 * i
        b_cx = 880 - 20 * i
        sim.step([person(a_cx), person(b_cx)])
        tks, _ = take(sim)
        if i >= 3:
            ids = ids_of(tks)
            check(len(ids) == 2 and sorted(ids) == [1, 2],
                  "scenario5: frame %d ids=%r (expected [1,2])" % (i, ids))
        check(len(sim.app.tracks) == 2,
              "scenario5: frame %d track count=%d" % (i, len(sim.app.tracks)))


def test_passerby_does_not_steal():
    """6) 路人从两人前方横穿 1.3 s：主角/第二人不变，路人不进 TK。"""
    sim = Sim(dual=True)
    A, B = person(480), person(760)
    for _ in range(46):
        sim.step([A, B])
        take(sim)
    pid, sid = sim.app._primary_id, sim.app._second_id
    check(pid is not None and sid is not None, "scenario6: setup failed")

    for i in range(26):
        p_cx = 200 + (1080 - 200) * i / 25.0
        P = person(p_cx, h=380, bottom=650)    # 更近、更大
        sim.step([A, B, P])
        tks, _ = take(sim)
        ids = ids_of(tks)
        check(sorted(ids) == sorted([pid, sid]),
              "scenario6: frame %d ids=%r" % (i, ids))
    check(sim.app._primary_id == pid, "scenario6: primary changed")
    check(sim.app._second_id == sid, "scenario6: second changed")


def test_three_or_four_people_cap_two():
    """7) 画面 3~4 人：双人最多报 2 个，第三/第四人永不上报。"""
    sim = Sim(dual=True)
    A, B = person(400), person(700)
    for _ in range(46):
        sim.step([A, B])
        take(sim)
    pid, sid = sim.app._primary_id, sim.app._second_id
    C, D = person(950), person(1180)
    for i in range(60):
        sim.step([A, B, C, D])
        tks, _ = take(sim)
        ids = ids_of(tks)
        check(len(ids) <= 2, "scenario7: frame %d reported %d" % (i, len(ids)))
        check(sorted(ids) == sorted([pid, sid]),
              "scenario7: frame %d ids=%r" % (i, ids))


def test_jitter_is_stable():
    """8) 框随机抖动 ±5 px、走动 30 帧：ID 稳定、无异常、数值有限。"""
    rng = random.Random(7)
    sim = Sim()
    pid = None
    for i in range(40):
        cx = 480 + i * 4
        x1, y1, x2, y2 = person(cx)
        j = lambda: rng.randint(-5, 5)
        box = (x1 + j(), y1 + j(), x2 + j(), y2 + j())
        sim.step([box])
        take(sim)
        if sim.app._primary_id is not None and pid is None:
            pid = sim.app._primary_id
        for tr in sim.app.tracks:
            check(tr.cx == tr.cx and tr.cy == tr.cy,
                  "scenario8: NaN center at frame %d" % i)
    check(sim.app._primary_id == pid, "scenario8: primary id changed")
    check(sim.app.last_rep == 1, "scenario8: rep != 1")


def test_uart_fault_does_not_break_frame():
    """9) UART 每 3 次写抛一次：update 不抛，后续帧继续出 TK，errs>0。"""
    sim = Sim(fail_every=3)
    A, B = person(480), person(660)
    tk_count = 0
    for _ in range(40):
        sim.step([A, B])
        tks, _ = take(sim)
        tk_count += len(tks)
    check(sim.app.uart_errs > 0, "scenario9: uart_errs not counted")
    check(tk_count >= 5, "scenario9: too few TK frames (%d)" % tk_count)
    check(sim.app.last_rep == 1, "scenario9: reporting stopped")


def test_ticks_wraparound():
    """10) ticks 跨 2^30 回绕：心跳、TK、2 s 入册判定均正常。"""
    t0 = (1 << 30) - 600
    sim = Sim(dual=True, t0=t0)
    A, B = person(480), person(660)
    hb = 0
    tk = 0
    for i in range(46):
        sim.step([A, B], now=t0 + STEP_MS * i)
        tks, hbs = take(sim)
        tk += len(tks)
        hb += len(hbs)
    check(hb > 0, "wraparound: no heartbeat")
    check(tk > 0, "wraparound: no TK")
    check(sim.app._second_id is not None,
          "wraparound: enrollment across wrap failed")
    check(sim.app.last_rep == 2, "wraparound: rep != 2")


def test_solo_passerby_does_not_steal():
    """11) 单人模式：同尺寸路人趁主角漏检横穿，主锁不得转给路人。

    锚点闸回归：路人走到训练位 A 附近、主角恰好被挡住时，位置/尺寸都和
    主角一样，只有"训练锚点 + 主角近期静止"这一条能把它挡在外面。"""
    sim = Sim()                                   # 单人模式
    A = person(480)
    for _ in range(60):                           # 3 s 建立锁定
        sim.step([A])
        take(sim)
    pid = sim.app._primary_id
    check(pid is not None, "scenario11: no primary")

    worst = 0.0
    for i in range(23):                           # 路人 200→1080，40 px/帧
        p_cx = 200 + 40 * i
        P = person(p_cx)                          # 与主角同尺寸
        boxes = [P] if abs(p_cx - 480) < 70 else [A, P]
        sim.step(boxes)
        take(sim)
        check(sim.app._primary_id == pid,
              "scenario11: frame %d primary stolen (id=%r)"
              % (i, sim.app._primary_id))
        prim = sim.app.last_sent[0] if sim.app.last_sent else None
        if prim is not None:
            worst = max(worst, abs(prim.cx - 480))
    check(worst <= 25.0,
          "scenario11: lock drifted %.1f px from trainee" % worst)

    for _ in range(20):                           # 路人离开，主角恢复
        sim.step([A])
        take(sim)
    prim = sim.app.last_sent[0] if sim.app.last_sent else None
    check(sim.app._primary_id == pid,
          "scenario11: primary changed after pass")
    check(prim is not None and abs(prim.cx - 480) < 25,
          "scenario11: lock not back on trainee (cx=%r)"
          % (prim.cx if prim is not None else None))


def test_solo_walking_trainee_keeps_lock():
    """12) 单人模式：主角走动/急停时锚点闸不得误杀主锁。

    静止时按训练锚点拦截，走动时靠"近期位移"自动放行；停步后锚点要
    跟上新位置，否则下一次静止又会被自己误杀。"""
    for speed in (4, 8, 16):
        sim = Sim()
        for _ in range(30):
            sim.step([person(360)])
            take(sim)
        pid = sim.app._primary_id
        check(pid is not None, "scenario12: no primary (speed %d)" % speed)
        gaps = 0
        cx = 360
        for i in range(40):
            cx = 360 + speed * (i + 1)
            sim.step([person(cx)])
            take(sim)
            if sim.app.last_rep == 0:
                gaps += 1
        check(sim.app._primary_id == pid,
              "scenario12: primary changed (speed %d)" % speed)
        check(gaps == 0,
              "scenario12: %d frames with no report (speed %d)"
              % (gaps, speed))
        prim = sim.app.last_sent[0] if sim.app.last_sent else None
        check(prim is not None and abs(prim.cx - cx) < 25,
              "scenario12: lock off walker (speed %d, cx=%r)"
              % (speed, prim.cx if prim is not None else None))

    # 站定后突然侧移 25 px：锚点应跟着人走，主锁不丢
    sim = Sim()
    for _ in range(40):
        sim.step([person(480)])
        take(sim)
    pid = sim.app._primary_id
    for _ in range(4):
        sim.step([person(505)])
        take(sim)
        check(sim.app._primary_id == pid,
              "scenario12: sideways step changed primary")
    prim = sim.app.last_sent[0] if sim.app.last_sent else None
    check(prim is not None and abs(prim.cx - 505) < 25,
          "scenario12: sideways step lock cx=%r"
          % (prim.cx if prim is not None else None))


# ---------------------------------------------------------------- 入口

def main():
    test_dual_enroll_and_hold()
    test_edge_entry_slow_enroll()
    test_primary_one_frame_miss_does_not_emit_second()
    test_relock_clears_second()
    test_crossing_keeps_two_ids()
    test_passerby_does_not_steal()
    test_three_or_four_people_cap_two()
    test_jitter_is_stable()
    test_uart_fault_does_not_break_frame()
    test_ticks_wraparound()
    test_solo_passerby_does_not_steal()
    test_solo_walking_trainee_keeps_lock()

    if g_fail == 0:
        print("K230 SIM TESTS PASSED (12 scenarios)")
    else:
        print("%d K230 SIM CHECK(S) FAILED" % g_fail)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
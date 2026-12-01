"""视觉识别.py 里轨迹关联逻辑的离线测试。

只抽取模块级的纯逻辑部分（_Track / _associate / _free_id / _pick_primary），
不需要 K230 硬件、也不需要 MicroPython。跑：
    python tests/test_k230_tracking.py
"""

import pathlib

SRC = pathlib.Path(__file__).resolve().parent.parent / "视觉识别.py"
text = SRC.read_text(encoding="utf-8")
start = text.index("# ---------------- 轨迹关联用的小工具")
end = text.index("# 自定义人体关键点检测业务类")
class _UTimeShim(object):
    """模块级 _reacquire_due 用 utime.ticks_diff；PC 上没有 utime。"""

    @staticmethod
    def ticks_diff(a, b):
        return ((a - b + 0x20000000) & 0x3FFFFFFF) - 0x20000000


ns = {"utime": _UTimeShim}
exec(text[start:end], ns)

_Track = ns["_Track"]
_associate = ns["_associate"]
_free_id = ns["_free_id"]
_pick_primary = ns["_pick_primary"]
_match_cost = ns["_match_cost"]
_kps_ok = ns["_kps_ok"]
_ghost_of = ns["_ghost_of"]
_anchor_cost = ns["_anchor_cost"]
_is_still = ns["_is_still"]
_anchor_near = ns["_anchor_near"]
_recently_still = ns["_recently_still"]
_primary_anchor_ok = ns["_primary_anchor_ok"]
_spread_ratio = ns["_spread_ratio"]
_still_only = ns["_still_only"]
_pick_second = ns["_pick_second"]
_second_registered = ns["_second_registered"]
_center_of = ns["_center_of"]
_learn_torso_ratio = ns["_learn_torso_ratio"]
_lock_alive = ns["_lock_alive"]
_reacquire_due = ns["_reacquire_due"]
_predict_at = ns["_predict_at"]
_adopt_candidate = ns["_adopt_candidate"]
_take_over_id = ns["_take_over_id"]
W_POS = ns["W_POS"]
W_SIZE = ns["W_SIZE"]
W_DEPTH = ns["W_DEPTH"]
DEPTH_CAP = ns["DEPTH_CAP"]
TORSO_DROP_RATIO = ns["TORSO_DROP_RATIO"]
PRIMARY_RELOCK_MS = ns["PRIMARY_RELOCK_MS"]
KPS_COUNT = ns["KPS_COUNT"]
HIST_MIN = ns["HIST_MIN"]
PRIMARY_RECENT_N = ns["PRIMARY_RECENT_N"]

GRACE = ns["MISS_GRACE_MS"]    # 滑行窗口现在是毫秒
STEP_MS = 50                   # 每帧 50 ms ≈ 20 FPS
STEPS = GRACE // STEP_MS       # 滑行窗口折合多少帧
GATE = ns["MATCH_GATE"]
CFG = (2, GATE, 3, GRACE)      # (max_tracks, gate, min_hits, miss_grace_ms)
ALPHA = 0.35


def kps_center(_kps):
    """测试里不模拟关键点，一律回退到框中心。"""
    return None


def frame(boxes):
    """把一帧的框列表变成 _associate 要的 dets（按面积降序）。"""
    dets = []
    for i, b in enumerate(boxes):
        x1, y1, x2, y2 = b
        dets.append([(x2 - x1) * (y2 - y1), i, b])
    n = len(dets)
    for i in range(1, n):
        k = i
        while k > 0 and dets[k][0] > dets[k - 1][0]:
            dets[k], dets[k - 1] = dets[k - 1], dets[k]
            k -= 1
    return dets


class World(object):
    def __init__(self, cfg=CFG):
        self.cfg = cfg
        self.tracks = []
        self.next_id = 1
        self.t = 0

    def step(self, boxes, reuse=None, ghosts=None, primary_id=None,
             frame_w=None, ghost_trust=False):
        dets = frame(boxes)
        kps = [None] * len(boxes)
        self.tracks, reported, self.next_id = _associate(
            self.tracks, dets, kps, self.next_id, ALPHA, self.cfg, kps_center,
            reuse, ghosts, primary_id, frame_w, self.t, ghost_trust)
        self.t += STEP_MS
        return reported


g_fail = 0


def check(cond, msg):
    global g_fail
    if not cond:
        print("FAIL:", msg)
        g_fail += 1


# 两个人在画面里的稳定框（A 在左，B 在右，互不重叠）
A = (100, 100, 200, 400)
B = (400, 100, 500, 400)


def test_single_stable():
    w = World()
    ids = []
    for _ in range(5):
        rep = w.step([A])
        ids.append([t.id for t in rep])
    # 前两帧 hits 不足，不上报；第 3 帧起上报
    check(ids[0] == [], "第1帧不该上报")
    check(ids[1] == [], "第2帧不该上报")
    check(ids[2] == [1], "第3帧应上报 id=1")
    check(ids[4] == [1], "第5帧仍应是 id=1")
    check(w.tracks[0].hits == 5, "hits 应累计到 5")

    # 单目标时 ID 不能变（原省赛 max_area 会因为位置变化而"换人"）
    check(len(w.tracks) == 1, "应只有一条轨迹")


def test_two_people():
    w = World()
    for _ in range(5):
        rep = w.step([A, B])
    ids = sorted(t.id for t in rep)
    check(ids == [1, 2], "两人应拿到 id 1 和 2，实际 %s" % (ids,))
    check(len(rep) == 2, "应上报两条轨迹")


def test_passerby_two_frames():
    """路人只出现 2 帧：hits < 3，永远进不了上报列表。"""
    w = World()
    for _ in range(5):
        w.step([A])                       # 先锁定 A
    passer = (600, 100, 700, 400)
    for _ in range(2):
        rep = w.step([A, passer])
        check([t.id for t in rep] == [1], "主角 A 应仍在报，实际 %s"
              % ([t.id for t in rep],))
        check(all(t.id != 3 for t in rep), "路人不该被上报")
    rep = w.step([A])                     # 路人走了
    check([t.id for t in rep] == [1], "只剩主角 A")


def test_misses_grace():
    """短暂漏检要能扛住，超过 miss_grace 才丢。"""
    w = World()
    for _ in range(5):
        w.step([A])
    for i in range(STEPS):
        w.step([])
        check(len(w.tracks) == 1, "第%d帧漏检不该丢轨迹" % (i + 1))
    w.step([])                            # 再一帧，超窗口
    check(len(w.tracks) == 0, "超过 miss_grace 应丢弃")


def test_id_not_reused():
    """丢掉的人回来时必须拿新 ID，不能继承旧 ID。"""
    w = World()
    for _ in range(5):
        w.step([A])
    for _ in range(STEPS + 3):
        w.step([])
    check(len(w.tracks) == 0, "应已丢弃")
    for _ in range(5):
        rep = w.step([A])
    check([t.id for t in rep] == [2], "应拿到 id=2，实际 %s" % ([t.id for t in rep],))


def test_max_tracks():
    """三个人同时出现时最多跟踪 MAX_TRACKS 条。"""
    w = World()
    C = (700, 100, 800, 400)
    for _ in range(5):
        w.step([A, B, C])
    check(len(w.tracks) == 2, "最多 2 条，实际 %d" % len(w.tracks))


def test_fast_move_breaks_iou():
    """位移太大导致 IoU 低于门槛：视为新目标，开新轨迹。"""
    w = World()
    for _ in range(5):
        w.step([A])
    far = (400, 100, 500, 400)            # 完全不重叠
    rep = w.step([far])
    check([t.id for t in rep] == [], "新目标 hits 不够，不该上报")
    check(len(w.tracks) == 2, "应同时存在旧轨迹（miss 中）和新轨迹")


def test_motion_keeps_track_when_iou_breaks():
    """低帧率下人大幅移动：框几乎不重叠，但中心位移仍小，必须继续同一条
    轨迹。这是"站定能识别、一动就没了"的直接回归测试。"""
    w = World()
    for _ in range(5):
        w.step([A])
    moved = (180, 100, 280, 400)          # 同尺寸框右移 80 px，IoU 只有 0.11
    rep = []
    for _ in range(3):
        rep = w.step([moved])
    ids = [t.id for t in rep]
    check(ids == [1], "位移在门限内，应继续是 id=1，实际 %s" % (ids,))
    check(len(w.tracks) == 1, "不该另开轨迹，实际 %d 条" % len(w.tracks))


def test_crossing_keeps_identity():
    """两人横向交错走过：ID 必须跟着人走，不能跟着位置走。

    靠速度预测区分——A 的预测点在继续往右，B 的在继续往左。"""
    w = World()
    a = (100, 100, 200, 400)
    b = (400, 100, 500, 400)
    for _ in range(6):
        w.step([a, b])

    by_id = dict((t.id, t) for t in w.tracks)
    check(len(by_id) == 2, "应建立两条轨迹")
    check(by_id[1].ema_cx < by_id[2].ema_cx, "id=1 起手在左边")

    for i in range(1, 8):
        w.step([(100 + 40 * i, 100, 200 + 40 * i, 400),
                (400 - 40 * i, 100, 500 - 40 * i, 400)])

    by_id = dict((t.id, t) for t in w.tracks)
    check(len(by_id) == 2, "交错后仍应是两条，实际 %d" % len(by_id))
    check(by_id[1].ema_cx > by_id[2].ema_cx,
          "id=1 应已走到右边（跟着人而不是跟着位置）")


def test_free_id_prefers_reusable():
    """冷却过的旧 ID 优先复用，ID 才不会随时间一路涨到三位数。"""
    class T(object):
        def __init__(self, i):
            self.id = i

    check(_free_id(50, [], [3, 7]) == 3, "应优先复用池里最小的")
    check(_free_id(50, [T(3)], [3, 7]) == 7, "跳过仍在跟踪的 ID")
    check(_free_id(50, [], []) == 50, "池子空时退回单调递增")
    check(_free_id(255, [], []) == 1, "到 255 且无池可复用时回绕到 1")


def test_associate_uses_reuse_pool():
    """轨迹过期后，回收池里的 ID 会被重新发出去。"""
    w = World()
    for _ in range(5):
        w.step([A])
    for _ in range(STEPS + 3):
        w.step([])                        # 轨迹过期
    check(len(w.tracks) == 0, "应已过期")
    w.step([A], reuse=[1])
    ids = [t.id for t in w.tracks]
    check(ids == [1], "应复用 id=1，实际 %s" % (ids,))


# 两人前后站：back 更远（框底 380），front 更近（框底 470）。
# 脚踝或框底在画面里越靠下 = 离相机越近，这是重叠时唯一的可靠判据。
BACK = (140, 100, 240, 380)
FRONT = (320, 120, 470, 470)
BACK_OVERLAP = (240, 100, 340, 380)
FRONT_OVERLAP = (250, 120, 400, 470)


def test_overlap_keeps_identity_by_depth():
    """两人相向走到框重叠，ID 不能交换。"""
    w = World()
    for _ in range(5):
        w.step([BACK, FRONT])

    by_id = dict((t.id, t) for t in w.tracks)
    check(len(by_id) == 2, "应建立两条轨迹")
    check(by_id[1].box[3] == FRONT[3], "先建的那条（面积大）应是前面的人")

    for _ in range(4):
        w.step([BACK_OVERLAP, FRONT_OVERLAP])

    by_id = dict((t.id, t) for t in w.tracks)
    check(len(by_id) == 2, "重叠后仍应是两条，实际 %d" % len(by_id))
    check(by_id[1].box[3] == FRONT_OVERLAP[3],
          "id=1 应仍是前面的人（框底 470），实际 %s" % (by_id[1].box[3],))
    check(by_id[2].box[3] == BACK_OVERLAP[3],
          "id=2 应仍是后面的人（框底 380），实际 %s" % (by_id[2].box[3],))


def test_match_cost_prefers_depth():
    """框完全重合时，位置和尺寸都给不出信息，只有脚踝能判前后。

    这一条单独测代价函数，是因为整条链路里它是"重叠不换号"最后的依据。"""
    box = (250, 120, 400, 470)
    det = [52500, 0, box]
    tr = _Track(1, det, None, None)
    tr.ankle_raw = 470.0               # 这条轨迹是前面的人

    near = _match_cost(tr, det, 470.0)
    far = _match_cost(tr, det, 380.0)
    check(near < far, "同一位置时，脚踝接近的检测代价必须更小（%.3f vs %.3f）"
          % (near, far))
    check(far - near > 0.3, "景深项必须占足够权重，差值只有 %.3f" % (far - near))


def test_single_detection_goes_to_nearer():
    """后面那个人被完全挡住、模型只回一个框时，这个框必须给前面的人。

    另一条轨迹进入滑行（misses>0），保留身份等人分开，但不是被"打"的那个。"""
    w = World()
    for _ in range(5):
        w.step([BACK, FRONT])

    w.step([FRONT_OVERLAP])

    by_id = dict((t.id, t) for t in w.tracks)
    check(by_id[1].box[3] == FRONT_OVERLAP[3], "近的人应拿到这个框")
    check(by_id[1].misses == 0, "近的人不该记 miss")
    check(by_id[2].misses == 1, "远的人应进入滑行")


def test_occluder_does_not_steal_identity():
    """有人挡到镜头前面：他的框比被挡的人大一大截，轨迹不能改跟这个人。

    单人模式（max_tracks = 1）下这条尤其致命——只有一个槽位，改跟就等于换人。
    原目标进入滑行，滑行窗口内保持身份。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    for _ in range(5):
        w.step([A])

    occluder = (0, 0, 400, 480)          # 近得多，框面积是 A 的六倍
    rep = w.step([occluder])

    check(rep == [], "遮挡者不该被当成原目标上报")
    check(len(w.tracks) == 1, "单人模式只保留一条轨迹，实际 %d" % len(w.tracks))
    check(w.tracks[0].id == 1, "身份必须是原来那条")
    check(w.tracks[0].misses == 1, "原目标应进入滑行，实际 misses=%d" % w.tracks[0].misses)


def test_size_gate_rejects_only_big_jumps():
    """近距离小幅走动仍然要能匹配上，别把尺寸门限收得太死。"""
    w = World()
    for _ in range(5):
        w.step([A])
    near = (100, 95, 200, 405)           # 同样的框，上下各撑开 5 px
    rep = w.step([near])
    check([t.id for t in rep] == [1], "小幅尺寸变化应继续同一条轨迹")
    check(len(w.tracks) == 1, "不该另开轨迹")


def test_kps_guard_uses_keypoint_count():
    """画骨架的门槛是"关键点个数"，不是"骨架连线条数"。

    写成 len(kps) >= len(SKELETON)（17 >= 19）会永远不成立，画面上只剩一个
    中心点、骨架和关键点全不见。"""
    check(KPS_COUNT == 17, "COCO 关键点应为 17 个，实际 %d" % KPS_COUNT)
    check(_kps_ok([(0.0, 0.0, 0.0)] * 17), "17 个关键点必须允许绘制")
    check(not _kps_ok([(0.0, 0.0, 0.0)] * 16), "不足 17 个不画")
    check(not _kps_ok(None), "None 不画")


def test_occlusion_by_passerby_keeps_identity():
    """同距离的人横穿过去挡住目标：不能抢走，目标回来还是同一个 ID。

    这种情况尺寸门限拦不住（两个人框差不多大），靠的是位置项：横穿的人位移
    接近一整个框宽，代价已经接近门限；滑行期间门限再收紧一档。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    for _ in range(5):
        w.step([A])

    passer = (300, 90, 420, 410)          # 尺寸和 A 相近，位置偏右
    for i in range(6):
        w.step([passer])
        check(len(w.tracks) == 1, "第%d帧后不该另开轨迹" % (i + 1))
        check(w.tracks[0].id == 1, "第%d帧身份就被换了" % (i + 1))

    check(w.tracks[0].misses == 6,
          "应一直在滑行，实际 misses=%d" % w.tracks[0].misses)

    rep = []
    for _ in range(3):
        rep = w.step([A])
    check([t.id for t in rep] == [1],
          "目标回来应是同一个 ID，实际 %s" % ([t.id for t in rep],))


def test_steady_walk_keeps_track():
    """匀速走动要能一直跟住。门限收紧后这条必须仍然成立，否则就成了
    "站定能认、一动就丢"。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    x = 100
    for _ in range(12):
        w.step([(x, 100, x + 100, 400)])
        x += 40

    check(len(w.tracks) == 1, "匀速走动不该丢轨迹，实际 %d 条" % len(w.tracks))
    check(w.tracks[0].id == 1, "ID 应保持不变")
    check(w.tracks[0].misses == 0, "不该有漏检，实际 misses=%d" % w.tracks[0].misses)


# 远处目标 + 站到镜头前的大个子（HUD 上 det=2 trk=1 id=2 那个场景）
FAR = (250, 120, 350, 400)
NEAR = (300, 20, 620, 470)


def test_occluded_subject_reattaches_when_visible_again():
    """远处目标被挡住若干帧后重新出现在画面里：轨迹要接回他身上，
    而不是改跟挡在前面的那个人。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    check(w.tracks[0].box == FAR, "起手应锁住远处目标")

    for _ in range(STEPS):                # 目标看不见，只剩前面的大个子
        w.step([NEAR])
        check(len(w.tracks) == 1, "滑行中不该新建轨迹")
        check(w.tracks[0].box == FAR, "滑行中身份不能变")

    # 两个人都回到画面里：轨迹必须接回远处那个人
    hint = [_ghost_of(w.tracks[0], 0)]
    rep = w.step([NEAR, FAR], ghosts=hint)

    check(len(w.tracks) == 1, "单人模式只有一条轨迹")
    check(w.tracks[0].box == FAR,
          "应接回远处的原目标，实际 %s" % (w.tracks[0].box,))
    check([t.id for t in rep] == [1], "身份和 hits 都应保留，实际 %s"
          % ([t.id for t in rep],))


def test_new_track_uses_memory_not_largest():
    """轨迹已经丢了、新轨迹要重建时，记忆优先于"面积最大"。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    hint = [_ghost_of(w.tracks[0], 0)]
    w.tracks = []                         # 假装轨迹已经被丢弃

    w.step([NEAR, FAR], ghosts=hint)
    check(len(w.tracks) == 1, "应建出一条轨迹")
    check(w.tracks[0].box == FAR,
          "记忆里的人是远处的那个，新轨迹必须建在他身上，实际 %s"
          % (w.tracks[0].box,))


def test_reacquire_falls_back_to_biggest_when_memory_misses():
    """记忆对不上任何人（目标真走了）时，退回按面积取最大——不能因为记性
    把画面里的人全拒了。"""
    w = World(cfg=(1, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    hint = [_ghost_of(w.tracks[0], 0)]

    for _ in range(STEPS + 1):
        w.step([(0, 0, 10, 10)])          # 画面里几乎没有有效目标
    w.tracks = []

    w.step([NEAR], ghosts=hint)
    check(len(w.tracks) == 1, "应建出一条轨迹")
    check(w.tracks[0].box == NEAR, "记忆对不上，应退回取最大的人")


def test_associate_flags_ghost_reacquire():
    """以"记忆"重建的那条轨迹要被打标记，且只有它一条。"""
    w = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    hint = [_ghost_of(w.tracks[0], 0)]
    w.tracks = []

    w.step([NEAR, FAR], ghosts=hint)
    flagged = [tr for tr in w.tracks if tr.ghost_hit]
    check(len(flagged) == 1, "应恰好有一条被标记，实际 %d" % len(flagged))
    check(flagged and flagged[0].box == FAR, "被标记的必须是记忆里的人")


def test_visible_primary_beats_ghost():
    """当前主角这一帧还看得见：ghost 轨迹绝不能把锁定抢走。

    这是"目标跳动"的直接回归：新轨迹恰好在旧位置出现（被标成 ghost），
    如果先判 ghost，可见的主角就会被它顶掉。"""
    w = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR, NEAR])

    far_id = [t.id for t in w.tracks if t.box == FAR][0]
    near_id = [t.id for t in w.tracks if t.box == NEAR][0]

    for t in w.tracks:
        if t.id == far_id:
            t.ghost_hit = True

    primary, pid = _pick_primary(w.tracks, w.tracks, near_id)
    check(primary is not None and pid == near_id,
          "可见主角应保持锁定，实际 id=%d" % pid)


def test_dead_primary_ghost_reacquire():
    """锁定轨迹已经死了（不只是滑行）：记忆里的原目标回来要拿回锁定。"""
    ghost = _Track(5, [0, 0, FAR], None, None)
    ghost.ghost_hit = True

    primary, pid = _pick_primary([ghost], [ghost], 1, hold=True,
                                 current_dead=True)
    check(primary is not None and pid == 5,
          "ghost 轨迹应接管锁定，实际 %s" % (pid,))


def test_lock_alive_ignores_reused_id():
    """ID 会从回收池发给新人：同一个号不等于还是同一个人。"""
    ref = _Track(5, [0, 0, FAR], None, None)
    other = _Track(5, [0, 0, NEAR], None, None)
    check(_lock_alive(ref, [ref]), "同一个对象应判为活着")
    check(not _lock_alive(ref, [other]), "同号的另一条轨迹不算主角还活着")
    check(not _lock_alive(None, [ref]), "没有锁定引用时不算活着")


def test_reacquire_due_after_death():
    """锁定轨迹已死：连续有人可上报满 PRIMARY_RELOCK_MS 才允许重锁。"""
    due, since = _reacquire_due(False, True, 0, 1000, PRIMARY_RELOCK_MS)
    check(not due and since == 1000, "首帧只开始计时，实际 %s" % ((due, since),))
    due, since = _reacquire_due(False, True, 1000,
                                1000 + PRIMARY_RELOCK_MS - 1, PRIMARY_RELOCK_MS)
    check(not due and since == 1000, "未满 2 s 不能重锁")
    due, since = _reacquire_due(False, True, 1000,
                                1000 + PRIMARY_RELOCK_MS, PRIMARY_RELOCK_MS)
    check(due and since == 0, "满 2 s 应允许重锁")
    due, since = _reacquire_due(True, True, 1000, 99999, PRIMARY_RELOCK_MS)
    check(not due and since == 0, "主角还活着时计时清零")
    due, since = _reacquire_due(False, False, 1000, 99999, PRIMARY_RELOCK_MS)
    check(not due and since == 0, "画面里没人时计时清零")


def test_single_mode_keeps_two_tracks():
    """单人有 4 个槽（主角 + 3 个路人），双人有 3 个（两学员 + 1 个路人），
    对外单人仍只上报主角。

    槽位太少时，主角轨迹一死，路人就把位置占满，主角回来只能拿新 ID——
    身份守不住。"""
    src = SRC.read_text(encoding="utf-8")
    check("SINGLE_MAX_TRACKS = 4" in src,
          "单人模式内部必须留 4 条轨迹")
    check("MAX_TRACKS = 3" in src,
          "双人模式内部必须留 3 条轨迹（两个学员 + 路人槽）")
    check("self.max_tracks = self.MAX_TRACKS if self.dual_mode else self.SINGLE_MAX_TRACKS" in src,
          "max_tracks 必须根据单人/双人模式切换")
    check("self.max_tracks = self.MAX_TRACKS if dual else self.SINGLE_MAX_TRACKS" in src,
          "切换模式时必须同步 max_tracks")
    check("sent = [primary]" in src,
          "单人对外仍只上报主角一个目标")
    check("ghost_trust=(not self.dual_mode)" in src,
          "单人 ghost 重捕必须本帧就能上报")
    check("draw_tracks = [(1, primary.kps, (primary.cx, primary.cy))]" in src,
          "绘制必须用原始关键点与原始中心（不能再用 EMA 拖影）")


def test_single_mode_never_auto_promotes_stranger():
    """单人模式：主角轨迹彻底没了之后，画面里的路人不能被自动锁定。

    必须靠"他回来"（ghost_hit）或者操作员说"换人"。这是"路人在前面站久了
    就被当成训练对象"的直接回归测试。"""
    w = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    primary, pid = _pick_primary(w.tracks, w.tracks, 1)
    check(pid == 1, "起手应锁定远处目标")

    rep = []
    for _ in range(STEPS + 5):            # 主角早就不见了，只剩路人
        rep = w.step([NEAR])

    ids = [t.id for t in w.tracks]
    check(1 not in ids, "原主角轨迹应已丢弃，实际 %s" % (ids,))

    primary, pid = _pick_primary(w.tracks, rep, 1, hold=True)
    check(primary is None, "单人模式不该把路人提升为主角")
    check(pid == 1, "锁定 ID 应原样保持，实际 %d" % pid)

    # 没有 hold（双人语义）时才会退回最低 ID —— 说明差别只在语义，不在数据
    primary, pid = _pick_primary(w.tracks, rep, 1)
    check(primary is not None and pid != 1, "没有 hold 时应退回现存的轨迹")


def test_first_lock_still_works_when_id_is_none():
    """还没锁定过（_primary_id = None）时必须照常挑一个，不能一直沉默。"""
    w = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        rep = w.step([FAR])
    primary, pid = _pick_primary(w.tracks, rep, None, hold=True)
    check(primary is not None, "首次必须能锁定")
    check(pid == 1, "应锁定最先出现的那条")


def test_first_lock_prefers_non_edge():
    """首次锁定 / 重锁时优先中间出现的人，边缘进场的路人号再小也不选。"""
    edge = _Track(1, [0, 0, (0, 120, 90, 400)], None, None)
    edge.edge_born = True
    mid = _Track(2, [0, 0, FAR], None, None)

    primary, pid = _pick_primary([edge, mid], [edge, mid], None,
                                 prefer_settled=True)
    check(primary is mid and pid == 2,
          "应优先非边缘出生的轨迹，实际 %s" % (pid,))

    primary, pid = _pick_primary([edge], [edge], None, prefer_settled=True)
    check(primary is edge and pid == 1, "画面里只有边缘出生的人时仍需锁定")


# 位置 A：主角最后被确认时所在的地方
ANCHOR_A = (300.0, 260.0, 190.0, 400.0)     # 与 FAR 的框中心/尺寸一致


def test_anchor_picks_person_near_A():
    """位置锚点：谁在 A 附近谁是主角，跟 ID / 面积无关。

    有锚点就必须攒够驻留才上位——包括主角 ID 刚好被 _handle_miss 清掉的时候，
    否则那一瞬间路人可以直接顶进来。"""
    tr_far = _Track(1, [0, 0, FAR], None, None)
    tr_near = _Track(2, [0, 0, NEAR], None, None)
    both = [tr_far, tr_near]

    primary, pid = _pick_primary(both, both, None, True, ANCHOR_A)
    check(primary is None, "驻留没攒够时谁都不上位")

    primary, pid = _pick_primary(both, both, None, True, ANCHOR_A, 1)
    check(pid == 1, "攒够驻留后应选 A 附近的那条，实际 id=%d" % pid)
    check(_anchor_cost(ANCHOR_A, tr_far.box, tr_far.ankle_y) < 0.1, "A 就在原目标身上")


def test_anchor_silent_when_nobody_near_A():
    """没人靠近 A（路人都走到别处了）：沉默，不拿路人凑数。"""
    walker = (0, 0, 80, 420)                # 走到画面左侧，尺寸也不对
    tr = _Track(2, [0, 0, walker], None, None)

    primary, pid = _pick_primary([tr], [tr], 1, True, ANCHOR_A)
    check(primary is None, "不在 A 附近就不能当主角")
    check(pid == 1, "锁定 ID 应原样保持")
    check(_anchor_cost(ANCHOR_A, tr.box, tr.ankle_y) >= 0.9, "这条离 A 确实很远")


def test_visible_primary_never_replaced_by_anchor():
    """主角还在画面里、只是走离了锚点 A：谁都不能把锁定抢走。

    A 跟着主角慢速移动，走动时必然落后；拿落后的 A 去判"主角不在 A 上"，
    就会把可见的主角交给旁边恰好停在 A 的路人——现场路人抢锁的直接原因。"""
    tr_passer = _Track(2, [0, 0, FAR], None, None)     # 停在旧 A 上（A 就是 FAR 的位置）
    tr_subject = _Track(3, [0, 0, (500, 130, 600, 400)], None, None)
    both = [tr_passer, tr_subject]

    # 主角走动中（当前可见），路人已满足锚点驻留条件
    primary, pid = _pick_primary(both, both, 3, True, ANCHOR_A, 2)
    check(primary is not None and pid == 3,
          "可见主角必须保持锁定，实际 id=%s" % (pid,))

    # 即使主角 ID 恰好在 reported 里排最后也一样
    primary, pid = _pick_primary([tr_subject, tr_passer],
                                 [tr_subject, tr_passer], 3, True,
                                 ANCHOR_A, 2)
    check(primary is tr_subject and pid == 3,
          "可见主角永远优先于锚点/eligible，实际 %s" % (pid,))


def test_anchor_dwell_blocks_passerby():
    """路人横穿：他在 A 附近只停留几帧，驻留永远攒不够，所以上不了位。

    这正是"被遮挡时认错人、然后 A 被带跑"的根因——锚点驻留把它堵死了。"""
    tr_near = _Track(2, [0, 0, NEAR], None, None)      # 路过的人
    tr_far = _Track(3, [0, 0, FAR], None, None)        # 主角
    both = [tr_near, tr_far]

    primary, pid = _pick_primary(both, both, 1, True, ANCHOR_A, None)
    check(primary is None, "驻留没攒够，谁都不能上位")
    check(pid == 1, "锁定停在原来的 ID 上")


def test_anchor_keeps_subject_when_it_is_barely_nearer():
    """当前主角就在 A 附近，别为了"新来的稍微更近一点"来回跳。"""
    a = _Track(1, [0, 0, FAR], None, None)
    b = _Track(2, [0, 0, (260, 130, 360, 400)], None, None)   # 比 A 略近一点

    primary, pid = _pick_primary([a, b], [a, b], 1, True, ANCHOR_A)
    check(pid == 1, "差得不多就保持原主角，实际 id=%d" % pid)


def test_primary_rejects_passerby_size_jump():
    """有人贴近镜头/挡在前面时，主角轨迹宁可滑行，也不能改接到大框上。

    轨迹号还是 1、人已经换了，是最难从 HUD 上看出来的错误。尺寸硬门限
    专门拦这个；同一个人小幅走动仍要能匹配。"""
    w = World(cfg=(4, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR], primary_id=1)
    check(w.tracks[0].box == FAR, "起手应锁住远处目标")

    w.step([NEAR], primary_id=1)          # 框面积大一大截、脚踝也更低
    by_id = dict((t.id, t) for t in w.tracks)
    check(by_id[1].box == FAR,
          "主角轨迹不能被大框替换，实际 %s" % (by_id[1].box,))
    check(by_id[1].misses == 1, "主角应进入滑行，实际 misses=%d"
          % by_id[1].misses)

    moved = (270, 120, 370, 400)          # 同一个人往右走了 20 px
    w.step([moved], primary_id=1)
    by_id = dict((t.id, t) for t in w.tracks)
    check(by_id[1].box == moved, "正常走动必须重新匹配，实际 %s"
          % (by_id[1].box,))
    check(by_id[1].misses == 0, "重新匹配后不该继续滑行")


def test_ghost_rescues_coasting_primary():
    """主角换了位置重新出现：ghost 轨迹本帧就接管锁定，不等旧轨迹过期。

    等旧轨迹过期的那 0.9 s 里画面没有骨架，之后还要换 ID——现场看起来
    就是"走两步人没了"。ghost_trust 让重捕轨迹当帧达标。"""
    w = World(cfg=(4, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR])
    hint = [_ghost_of(w.tracks[0], 0)]

    moved = (400, 130, 500, 410)          # 同尺寸，离旧位置够远，普通关联失败
    rep = w.step([moved], ghosts=hint, primary_id=1, ghost_trust=True)

    ghost = [t for t in rep if t.ghost_hit]
    check(len(ghost) == 1, "重捕轨迹本帧就应上报，实际 reported=%s"
          % ([t.id for t in rep],))
    primary, pid = _pick_primary(w.tracks, rep, 1, hold=True)
    check(primary is ghost[0], "重捕轨迹应立即接管锁定")
    check(pid != 1, "新轨迹此时还是新 ID（ID 延续由 update() 完成），实际 %s"
          % (pid,))


def test_ghost_trust_forwarded_by_update_source():
    """ghost_trust 必须在单人模式传 True，否则重捕要白等 MIN_HITS 帧。"""
    src = SRC.read_text(encoding="utf-8")
    check("ghost_trust=(not self.dual_mode)" in src,
          "单人模式必须启用 ghost 本帧接管")


def test_is_still_uses_position_history():
    """时间维度判据：主角位置范围有限，路人一直在变。

    这是单帧位置完全重合时唯一能分开两者的东西。"""
    det = [30000, 0, (100, 100, 200, 400)]

    # 原地小幅晃动：横向摆 10 px，身体宽 100 px
    still = _Track(1, det, None, None)
    for i in range(20):
        x = 100 + (10 if i % 2 else 0)
        still.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)
    check(_is_still(still), "小幅晃动应判为稳定，实际范围 %.2f"
          % _spread_ratio(still))

    # 一直往右走：20 帧跨了 380 px
    mover = _Track(2, det, None, None)
    for i in range(20):
        x = 100 + 20 * i
        mover.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)
    check(not _is_still(mover), "持续横穿应判为在移动，实际范围 %.2f"
          % _spread_ratio(mover))
    check(_spread_ratio(mover) > 2.0, "横穿的范围应明显超过阈值")


def test_is_still_allows_short_history():
    """样本还没攒够时不判"在动"，交给锚点驻留把关——否则刚出现的人永远
    上不了位。"""
    det = [30000, 0, (100, 100, 200, 400)]
    tr = _Track(1, det, None, None)
    for i in range(3):
        x = 100 + 50 * i
        tr.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)
    check(_is_still(tr), "样本不足时应放行")


def test_anchor_near_gate_scales_with_body_size():
    """锚点闸：位置误差按平均框尺寸归一，体格越大容差越大。"""
    anchor = (480.0, 340.0, 260.0, 560.0)   # (cx, cy, size, ankle_y)
    small = (440, 100, 520, 600)            # 均值≈275，门限≈49.5 px
    big = (400, 20, 560, 720)               # 均值≈345，门限≈62.1 px
    check(_anchor_near(anchor, (510.0, 340.0), small), "小体格 30 px 应放行")
    check(not _anchor_near(anchor, (535.0, 340.0), small),
          "小体格 55 px 应拦下")
    check(_anchor_near(anchor, (535.0, 340.0), big), "大体格 55 px 应放行")
    check(_anchor_near(None, (900.0, 300.0), small), "无锚点应放行")
    check(_anchor_near(anchor, None, small), "无中心应放行")


def test_recently_still_notices_started_walking():
    """近期静止只看最近几帧：一开始走就立刻放行，不必等整段历史撑大。"""
    det = [30000, 0, (100, 100, 200, 400)]  # 宽 100，门限 20 px
    tr = _Track(1, det, None, None)
    for i in range(HIST_MIN):
        x = 100 + (6 if i % 2 else 0)       # 原地摆 6 px
        tr.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)
    check(_recently_still(tr), "小幅晃动应算静止")
    for i in range(PRIMARY_RECENT_N):
        x = 100 + 20 * (i + 1)              # 最近几帧一步 20 px
        tr.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)
    check(not _recently_still(tr), "最近 4 帧跨 60 px 应判为在走")


def test_primary_anchor_ok_only_guards_still_track():
    """锚点闸只在主角静止且历史足够时生效，走动/年轻轨迹一律放行。"""
    anchor = (480.0, 340.0, 260.0, 560.0)
    det = [30000, 0, (440, 100, 520, 600)]
    tr = _Track(1, det, None, None)
    far = (580.0, 340.0)
    check(_primary_anchor_ok(tr, anchor, far), "样本不足应放行")
    for _ in range(HIST_MIN):
        tr.update(det, None, None, ALPHA)
    check(not _primary_anchor_ok(tr, anchor, far), "静止主角远离 A 应拦下")
    for i in range(PRIMARY_RECENT_N):
        x = 440 + 20 * (i + 1)
        tr.update([30000, 0, (x, 100, x + 80, 600)], None, None, ALPHA)
    check(_primary_anchor_ok(tr, anchor, far), "走动中应放行")


def test_edge_born_marks_passerby():
    """从画面最左/最右出现的轨迹是路过的，打标记后不能当主角。

    新人进场一定从边缘进来；主角已经在场，不会从中间凭空出现。"""
    w = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR], frame_w=640)          # 主角在中间，不该被标记

    by_id = dict((t.id, t) for t in w.tracks)
    check(not by_id[1].edge_born, "中间的人不该被标成路过的")

    # 路人从最左边进来（中心 x=45，640 的 12% 是 76.8）
    w.step([FAR, (0, 120, 90, 400)], frame_w=640)
    by_id = dict((t.id, t) for t in w.tracks)
    check(by_id[2].edge_born, "从左边进来的应被标记")

    # 右边同理
    w2 = World(cfg=(2, GATE, 3, GRACE))
    for _ in range(5):
        w2.step([FAR], frame_w=640)
    w2.step([FAR, (560, 120, 640, 400)], frame_w=640)
    by_id = dict((t.id, t) for t in w2.tracks)
    check(by_id[2].edge_born, "从右边进来的应被标记")


def test_still_only_filters_passersby():
    """双人模式同样要挡路人：F407 会在上报的两个人之间轮流发球，
    路人被当成第二个学员就会被打到。"""
    det = [30000, 0, (100, 100, 200, 400)]

    stander = _Track(1, det, None, None)
    for i in range(20):
        x = 100 + (10 if i % 2 else 0)
        stander.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    walker = _Track(2, det, None, None)
    for i in range(20):
        x = 100 + 20 * i
        walker.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    fresh = _Track(3, det, None, None)      # 刚出现，样本不足

    kept = _still_only([stander, walker, fresh])
    ids = [tr.id for tr in kept]
    check(ids == [1], "只应留下站定的人，实际 %s" % (ids,))


def test_still_only_keeps_primary():
    """双人模式下锁定主角哪怕在走动也必须继续上报，只滤掉别的走动者。

    否则主角和另一个人对穿时，站定的那个人被单独留下，整帧的上报口径就乱了。"""
    det = [30000, 0, (100, 100, 200, 400)]

    mover = _Track(2, det, None, None)
    for i in range(20):
        x = 100 + 20 * i
        mover.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    stander = _Track(1, det, None, None)
    for i in range(20):
        x = 400 + (10 if i % 2 else 0)
        stander.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    check(_still_only([mover]) == [], "没有 keep_id 时走动的轨迹仍应被滤掉")
    kept = _still_only([mover, stander], keep_id=2)
    check([tr.id for tr in kept] == [2, 1],
          "主角在走动也要保留，路人照常滤掉，实际 %s"
          % ([tr.id for tr in kept],))


def test_full_exchange_keeps_identity():
    """两人完全对穿（各自走到对方的起点）：ID 必须跟着人，不是跟着位置。

    双人模式下这一点尤为重要——F407 是按 ID 轮转发球的，ID 一换，轮转顺序就
    落到另一个人身上了。靠的是速度预测：交错那一帧两个人的预测点方向相反。"""
    w = World()
    for f in range(13):
        ax = 100 + 30 * f
        bx = 400 - 30 * f
        w.step([(ax, 100, ax + 100, 400), (bx, 100, bx + 100, 400)])

    by_id = dict((t.id, t) for t in w.tracks)
    check(len(by_id) == 2, "全程应保持两条轨迹，实际 %d" % len(by_id))
    check(by_id[1].ema_cx > by_id[2].ema_cx,
          "id=1 应已走到右边（跟着人走，没跟着位置交换）")
    check(by_id[1].misses == 0 and by_id[2].misses == 0,
          "对穿过程中两条轨迹都不该断")


def test_pick_second_enrolls_and_sticks():
    """双人第二人按"在场时长"入册：待够 2 s 就有资格，走不走进来无所谓；
    入册后保持粘性；第三人永远不能顶替。"""
    det = [30000, 0, (100, 100, 200, 400)]
    primary = _Track(1, det, None, None, now_ms=0)
    stander = _Track(2, [30000, 0, (560, 100, 660, 400)], None, None,
                     now_ms=0)
    walker = _Track(3, [30000, 0, (700, 100, 800, 400)], None, None, now_ms=0)

    check(_pick_second([primary, stander, walker], 1, None, 1900, 1280) is None,
          "在场不足 2 s 的人不能入册")
    check(_pick_second([primary, stander, walker], 1, None, 2100, 1280)
          is stander,
          "两人都够 2 s 时选在场最久的（stander 先建轨）")
    check(_pick_second([primary, stander, walker], 1, 2, 2100, 1280)
          is stander,
          "入册后走动也继续上报")
    check(_pick_second([primary, walker], 1, 2, 2100, 1280) is None,
          "入册的人不在画面里时不能拿第三人凑数")


def test_pick_second_allows_moving_and_oldest_wins():
    """来回走动不是排除条件；多人合格时按在场最久选，而不是 ID 最小。"""
    primary = _Track(1, [30000, 0, (100, 100, 200, 400)], None, None,
                     now_ms=0)
    late = _Track(3, [30000, 0, (600, 100, 700, 400)], None, None,
                  now_ms=1000)          # ID 更小，但进场更晚
    mover = _Track(5, [30000, 0, (400, 100, 500, 400)], None, None, now_ms=0)
    for i in range(40):                 # 横向走动（不要求站定）
        x = 300 + 8 * i
        mover.update([30000, 0, (x, 100, x + 100, 400)], None, None,
                     ALPHA, 50 * (i + 1))

    check(_pick_second([primary, late, mover], 1, None, 2500, 1280)
          is mover,
          "走动中的第二人要能入册，且按在场最久选（不是 ID 最小）")

    edge = _Track(2, [30000, 0, (20, 100, 120, 400)], None, None, now_ms=0)
    edge.edge_born = True
    check(_pick_second([primary, edge], 1, None, 2500, 1280) is None,
          "人还在画面两侧边缘带内，不能入册")
    edge.update([30000, 0, (400, 100, 500, 400)], None, None, ALPHA, 2600)
    check(_pick_second([primary, edge], 1, None, 2600, 1280) is edge,
          "走进画面且在场够久，即使出生在边缘也可以入册")


def test_second_registration_survives_miss_not_death():
    """第二人漏检一帧（轨迹还在滑行）不能清入册；只有轨迹真的被丢弃才清。

    以前一 miss 就清，第二人身份每掉一帧就重建一次，双人模式因此锁不住
    两个人。"""
    stander = _Track(2, [30000, 0, (400, 100, 500, 400)], None, None)
    check(_second_registered(2, stander, [stander]) == (2, stander),
          "轨迹还在（哪怕正滑行）时必须保留入册")
    check(_second_registered(2, stander, []) == (None, None),
          "轨迹真的被丢弃才允许清空入册")
    check(_second_registered(None, None, []) == (None, None),
          "未入册时应保持未入册")


def test_second_enrollment_never_substitutes_after_miss():
    """入册后第二人漏检一帧：这一帧宁可只报主角（或全不报），也绝不能
    拿旁边的第三人顶上；下一帧他回来仍是同一个 ID。"""
    det = [30000, 0, (100, 100, 200, 400)]
    primary = _Track(1, det, None, None)
    stander = _Track(2, [0, 0, (400, 100, 500, 400)], None, None)
    stranger = _Track(3, [0, 0, (700, 100, 800, 400)], None, None)
    for i in range(20):
        stranger.update([30000, 0, (700 + (10 if i % 2 else 0), 100,
                                    800 + (10 if i % 2 else 0), 400)],
                        None, None, ALPHA)

    # 漏检帧：reported 里没有 id=2
    check(_pick_second([primary, stranger], 1, 2, 2100, 1280) is None,
          "入册的人漏检时不能拿第三人凑数")
    # 回来：同一 ID 继续上报
    check(_pick_second([primary, stander, stranger], 1, 2, 2100, 1280)
          is stander,
          "入册的人回来时必须还是同一个人")


def test_prediction_uses_raw_center():
    """中心必须紧跟本帧原始框：EMA 只给旧字符和锚点用，不能进时序路径。"""
    det = [30000, 0, (100, 100, 200, 400)]
    tr = _Track(1, det, None, None)
    x = 100
    for i in range(6):
        x += 40
        tr.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA,
                  50 * (i + 1))

    check(abs(tr.cx - (x + 50)) < 0.01,
          "cx 必须等于最新框的中心，实际 %.1f 应为 %.1f" % (tr.cx, x + 50))
    check(tr.ema_cx < tr.cx,
          "EMA 会落后于原始中心（只允许用于分区/锚点）")
    px, py = tr.predict()
    check(px > tr.cx, "快速右移时预测点应在当前中心右侧，实际 %.1f vs %.1f"
          % (px, tr.cx))


def test_relock_prefers_still():
    """首次锁定/重锁：站定的人优先，横穿的路人排最后；同级取最小 ID。"""
    det = [30000, 0, (100, 100, 200, 400)]

    mover = _Track(1, det, None, None)
    for i in range(20):
        x = 100 + 20 * i
        mover.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    stander = _Track(2, det, None, None)
    for i in range(20):
        x = 400 + (10 if i % 2 else 0)
        stander.update([30000, 0, (x, 100, x + 100, 400)], None, None, ALPHA)

    primary, pid = _pick_primary([mover, stander], [mover, stander], None,
                                 prefer_settled=True)
    check(primary is stander and pid == 2,
          "应优先站定的人，实际 %s" % (pid,))

    # 都站定、都不是边缘出生：取最小 ID（先来者优先）
    t5 = _Track(5, det, None, None)
    t3 = _Track(3, det, None, None)
    primary, pid = _pick_primary([t5, t3], [t5, t3], None,
                                 prefer_settled=True)
    check(pid == 3, "同级应取最小 ID，实际 %s" % (pid,))


def test_primary_is_lowest_id():
    """还没有锁定时，主角取当前可见者里 ID 最小的那条（先来者优先）。"""
    w = World()
    for _ in range(5):
        w.step([B])                       # B 先来，拿 id=1
    for _ in range(5):
        rep = w.step([A, B])
    primary, new_id = _pick_primary(w.tracks, rep, None)
    check(primary is not None and primary.id == 1,
          "先锁定的应是主角，实际 id=%s" % (primary.id,))
    check(new_id == 1, "锁定 ID 应为 1")


def test_free_id_skips_alive():
    """ID 到 254 回绕，且绝不与活着的轨迹撞号。

    F407 那边 sat_u8 会把 255 以上的 ID 全压成 255，两个人同时拿 255 时
    perception.c 会把它们当成同一个候选。"""
    class T(object):
        def __init__(self, i):
            self.id = i

    alive = [T(1), T(2)]
    check(_free_id(254, []) == 254, "254 直接可用")
    check(_free_id(255, []) == 1, "到 255 应回绕到 1")
    check(_free_id(255, alive) == 3, "回绕要跳过活着的 ID，实际 %s" % (_free_id(255, alive),))
    check(_free_id(1, alive) == 3, "1/2 都被占用时取 3")


def test_id_wraparound_keeps_two_people_distinct():
    w = World()
    for _ in range(5):
        w.step([A])
    w.next_id = 255                       # 模拟长时间运行后 ID 涨到头
    for _ in range(5):
        rep = w.step([A, B])
    ids = sorted(t.id for t in rep)
    check(ids == [1, 2], "回绕后两人 ID 必须仍然不同，实际 %s" % (ids,))


def test_primary_sticky_on_single_miss():
    """主角漏检一帧、旁边有人时，不能把主角换成旁边那个人。

    原文从 reported 里挑最小 ID，这一帧 A 不在 reported 里就会把单字符分区
    切给 B，下一帧 A 回来又切回去。"""
    w = World()
    for _ in range(5):
        w.step([A, B])
    rep = w.step([B])                     # A 漏检一帧，仍在滑行窗口内
    primary, new_id = _pick_primary(w.tracks, rep, 1, hold=True)
    check(primary is None, "主角滑行中，这一帧不该换人")
    check(new_id == 1, "锁定 ID 不能变，实际 %s" % (new_id,))

    rep = w.step([A, B])                  # A 回来了
    primary, new_id = _pick_primary(w.tracks, rep, 1, hold=True)
    check(primary is not None and primary.id == 1, "A 回来应继续当主角")
    check(new_id == 1, "锁定 ID 不变")


def test_primary_switches_when_subject_gone():
    """锁定的人真的消失后，才换给还在场的人。"""
    w = World()
    for _ in range(5):
        w.step([A, B])
    for _ in range(STEPS + 3):            # A 彻底离开，超过 miss_grace
        rep = w.step([B])
    ids = [t.id for t in w.tracks]
    check(ids == [2], "只剩 B，实际 %s" % (ids,))
    primary, new_id = _pick_primary(w.tracks, rep, 1)
    check(primary is not None and primary.id == 2, "应换给 B")
    check(new_id == 2, "锁定 ID 应更新为 2")


def test_center_uses_high_confidence_torso_points():
    """躯干四点可信时，中心不能被低置信度的四肢带跑。"""
    kps = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    # 双肩 5/6、双胯 11/12，围成一个稳定的躯干中心 (100, 200)
    kps[5] = [80.0, 180.0, 0.9]
    kps[6] = [120.0, 180.0, 0.9]
    kps[11] = [80.0, 220.0, 0.9]
    kps[12] = [120.0, 220.0, 0.9]
    kps[0] = [900.0, 900.0, 0.05]     # 低置信度头部飞点，不应参与
    c = _center_of(kps)
    check(c is not None, "躯干四点应能算中心")
    check(abs(c[0] - 100.0) < 0.01 and abs(c[1] - 200.0) < 0.01,
          "中心应只由可信躯干点决定，实际 %s" % (c,))


def test_center_full_torso_still_mean():
    """四点齐全时与旧算法完全一致——F407 的 7 区俯仰表按这个值标定。"""
    kps = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps[5] = [80.0, 180.0, 0.9]
    kps[6] = [120.0, 180.0, 0.9]
    kps[11] = [80.0, 220.0, 0.9]
    kps[12] = [120.0, 220.0, 0.9]
    c = _center_of(kps)
    check(c == (100.0, 200.0), "四点均值必须与旧算法一致，实际 %s" % (c,))


def test_center_shoulders_support_torso_when_hips_missing():
    """近距离胯/腿出画：由肩线中点向下推 ratio×肩宽，不能被脸拉到头。"""
    box = (60.0, 40.0, 140.0, 600.0)
    kps = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps[0] = [100.0, 60.0, 0.95]
    kps[1] = [90.0, 55.0, 0.95]
    kps[2] = [110.0, 55.0, 0.95]
    kps[3] = [80.0, 65.0, 0.95]
    kps[4] = [120.0, 65.0, 0.95]
    kps[5] = [50.0, 180.0, 0.9]           # 肩宽 100
    kps[6] = [150.0, 180.0, 0.9]

    c = _center_of(kps, TORSO_DROP_RATIO, box)
    check(c is not None, "双肩可信时应能估值")
    check(abs(c[0] - 100.0) < 0.01, "横向取肩线中点，实际 %s" % (c,))
    check(abs(c[1] - (180.0 + TORSO_DROP_RATIO * 100.0)) < 0.01,
          "纵向应为肩线 + ratio×肩宽，实际 %s" % (c,))
    check(c[1] > 180.0, "中心必须落在肩线以下")

    tr = _Track(1, [0, 0, box], kps, None)
    check(tr.cy > 180.0, "轨迹中心应在躯干，实际 %.1f" % tr.cy)


def test_center_learns_ratio_across_frames():
    """比例按全身可见的帧学习，胯出画后按当前肩宽重新缩放。"""
    kps = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps[5] = [50.0, 100.0, 0.9]
    kps[6] = [150.0, 100.0, 0.9]          # span=100
    kps[11] = [50.0, 180.0, 0.9]
    kps[12] = [150.0, 180.0, 0.9]         # 测量值 (180-100)/100 = 0.8

    r = _learn_torso_ratio(kps, TORSO_DROP_RATIO)
    check(abs(r - (0.25 * 0.8 + 0.75 * TORSO_DROP_RATIO)) < 1e-9,
          "学习后比例应为 EMA 值，实际 %.3f" % r)
    check(r > TORSO_DROP_RATIO, "测量值 0.8 应把比例抬高")

    kps2 = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps2[5] = [0.0, 100.0, 0.9]
    kps2[6] = [200.0, 100.0, 0.9]         # span 翻倍到 200
    c = _center_of(kps2, r, (0.0, 0.0, 400.0, 1000.0))
    check(c is not None and abs(c[1] - (100.0 + r * 200.0)) < 0.01,
          "下推距离必须随肩宽缩放，实际 %s" % (c,))

    # 侧身把肩宽压到 8 px 以下时不能污染比例
    kps3 = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps3[5] = [100.0, 100.0, 0.9]
    kps3[6] = [105.0, 100.0, 0.9]
    kps3[11] = [100.0, 400.0, 0.9]
    kps3[12] = [105.0, 400.0, 0.9]
    check(_learn_torso_ratio(kps3, r) == r, "肩宽太小时比例应保持不变")


def test_center_hips_only_and_box_fallback():
    """只有胯时取胯中点；躯干全丢时退回框顶 + 45% 框高。"""
    hips = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    hips[11] = [80.0, 300.0, 0.9]
    hips[12] = [120.0, 300.0, 0.9]
    c = _center_of(hips)
    check(c == (100.0, 300.0), "只有双胯时应取胯中点，实际 %s" % (c,))

    box = (60.0, 40.0, 140.0, 600.0)      # 40 + 0.45×560 = 292
    face = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    face[0] = [100.0, 60.0, 0.95]
    face[15] = [90.0, 580.0, 0.8]
    face[16] = [110.0, 580.0, 0.8]
    c = _center_of(face, TORSO_DROP_RATIO, box)
    check(c is not None and abs(c[1] - 292.0) < 0.01,
          "应取框顶 + 45%% 框高，实际 %s" % (c,))

    box2 = (80.0, 100.0, 920.0, 300.0)    # h=200，肩线就在框顶
    wide = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    wide[5] = [280.0, 100.0, 0.9]
    wide[6] = [680.0, 100.0, 0.9]         # span=400
    c2 = _center_of(wide, TORSO_DROP_RATIO, box2)
    check(c2 is not None and abs(c2[1] - 300.0) < 0.01,
          "下推距离必须被框底钳住，实际 %s" % (c2,))

    check(_center_of(None, TORSO_DROP_RATIO, box) is None,
          "整帧无关键点时交回框中心兜底")


def test_track_keeps_ratio_when_hips_disappear():
    """从远走到近、胯出画的瞬间：比例沿用，中心不能向上跳回头脸。"""
    box = (0.0, 0.0, 640.0, 480.0)
    full = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    full[5] = [270.0, 100.0, 0.9]
    full[6] = [370.0, 100.0, 0.9]
    full[11] = [270.0, 180.0, 0.9]
    full[12] = [370.0, 180.0, 0.9]

    tr = _Track(1, [0, 0, box], full, None)
    r0 = tr.torso_ratio
    check(abs(tr.cy - 140.0) < 0.01, "全身可见时取四点均值，实际 %.1f" % tr.cy)

    near = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    near[0] = [320.0, 40.0, 0.95]
    near[5] = [270.0, 100.0, 0.9]
    near[6] = [370.0, 100.0, 0.9]
    tr.update([0, 0, box], near, None, ALPHA, 50)

    check(tr.torso_ratio == r0, "胯不可见时比例必须保持，实际 %.3f" % tr.torso_ratio)
    check(abs(tr.cy - (100.0 + r0 * 100.0)) < 0.01,
          "应继续按肩线 + 比例估躯干，实际 %.1f" % tr.cy)
    check(tr.cy >= 140.0, "丢掉胯后中心不能向上跳，实际 %.1f" % tr.cy)


def test_visible_primary_survives_anchor():
    """主角离开旧锚点但仍在画面里：必须继续上报，不能返回 None。"""
    moved = (500, 100, 600, 400)
    tr = _Track(1, [0, 0, moved], None, None)
    primary, pid = _pick_primary([tr], [tr], 1, True, ANCHOR_A, None)
    check(primary is not None and pid == 1,
          "当前主角可见时应继续上报，实际 %s" % (pid,))


def test_first_miss_is_ghost_rescued_same_frame():
    """主角第一次没关联上就该当帧 ghost 接管，而不是等 3 帧 / 0.9 s / 2 s。

    现场 HUD det=2 trk=3 rep=0 就是这一帧：主角检测被建成普通新轨迹
    （hits=1），锁不住就掉骨架，最后换 ID。"""
    tr = _Track(1, [0, 0, FAR], None, None)
    tr.hits = 5
    tr.vx = 130.0                        # 一直在快速往右走
    w = World(cfg=(4, GATE, 3, GRACE))
    w.tracks = [tr]
    w.next_id = 1
    back = (120, 120, 220, 400)          # 急转身：预测在 +130，检测在 -130
    rep = w.step([back], primary_id=1, ghost_trust=True)

    ghost = [t for t in rep if t.ghost_hit]
    check(len(ghost) == 1, "首帧漏检应被 ghost 当帧接回，实际 rep=%s"
          % ([t.id for t in rep],))
    check(ghost[0].hits == 3, "ghost 轨迹应直接记满 hits，实际 %d"
          % ghost[0].hits)
    primary, pid = _pick_primary(w.tracks, rep, 1, hold=True)
    check(primary is ghost[0], "ghost 轨迹应立即接管锁定，实际 id=%s" % (pid,))


def test_no_ghost_tag_when_primary_matches():
    """主角这一帧匹配上了，旧记忆就不能给旁边的人贴 ghost 标记。"""
    extra = (600, 120, 700, 400)
    mem = _Track(9, [0, 0, extra], None, None)
    w = World(cfg=(4, GATE, 3, GRACE))
    for _ in range(4):
        w.step([FAR], primary_id=1)

    rep = w.step([FAR, extra], ghosts=[_ghost_of(mem, 0)],
                 primary_id=1, ghost_trust=True)
    new = [t for t in w.tracks if t.id != 1]
    check(len(new) == 1, "应给第二个检测建一条普通轨迹，实际 %s"
          % ([t.id for t in w.tracks],))
    check(not new[0].ghost_hit, "主角可见时不许贴 ghost 标记")
    check([t.id for t in rep] == [1], "只该上报主角，实际 %s"
          % ([t.id for t in rep],))


def test_live_ghost_rejects_size_jump():
    """ghost 重捕也要挡"突然变大"的人：尺寸差 >45% 不许继承主角 ID。"""
    tr = _Track(1, [0, 0, FAR], None, None)
    tr.hits = 5
    tr.vx = 130.0
    w = World(cfg=(4, GATE, 3, GRACE))
    w.tracks = [tr]
    w.next_id = 1
    big = (90, -48, 250, 400)            # 反向 130 px，框大 60%
    rep = w.step([big], primary_id=1, ghost_trust=True)

    check(rep == [], "大框不该被当成主角重捕，实际 rep=%s"
          % ([t.id for t in rep],))
    check(all(not t.ghost_hit for t in w.tracks), "大框不许贴 ghost 标记")


def test_ghost_flag_does_not_persist():
    """上一帧贴过的 ghost 标记不能留到下一帧把锁定抢走。"""
    w = World()
    w.step([FAR])
    w.tracks[0].ghost_hit = True
    w.step([FAR])
    check(not w.tracks[0].ghost_hit, "匹配上之后 ghost 标记必须清掉")


def test_primary_recovers_while_coasting():
    """主角漏一帧后，下一帧代价在 0.495–0.72 之间的检测仍要接回原轨迹。

    S3 对滑行中的主角套 COAST_GATE_SCALE，门限从 0.72 掉到 0.495，
    越漏越难回来；S4 全程 0.72。"""
    w = World(cfg=(4, GATE, 3, GRACE))
    for _ in range(5):
        w.step([FAR], primary_id=1)
    w.step([], primary_id=1)             # 滑行一帧，misses=1
    check(w.tracks[0].misses == 1, "应进入滑行，实际 misses=%d"
          % w.tracks[0].misses)

    moved = (370, 120, 470, 400)         # 中心偏移 120 / 平均尺寸 190 ≈ 0.63
    rep = w.step([moved], primary_id=1)
    by_id = dict((t.id, t) for t in w.tracks)
    check(list(by_id) == [1], "不该新建轨迹，实际 %s" % (list(by_id),))
    check(by_id[1].box == moved, "0.63 的代价在 0.72 门限内，应接回原轨迹")
    check(by_id[1].misses == 0, "接回后不该继续滑行")
    check([t.id for t in rep] == [1], "本帧应重新上报，实际 %s"
          % ([t.id for t in rep],))


def test_primary_detection_ignores_ankle_flip():
    """脚踝在关键点和框底边之间切换造成的跳变，不能把主角判成漏检。"""
    tr = _Track(1, [0, 0, FAR], None, None)
    tr.hits = 5
    tr.ankle_raw = 520.0                 # 比框底高 120 px ≈ 0.43 框高
    tr.ankle_y = 520.0
    w = World(cfg=(4, GATE, 3, GRACE))
    w.tracks = [tr]
    w.next_id = 1

    rep = w.step([FAR], primary_id=1)
    check(w.tracks[0] is tr and tr.misses == 0,
          "景深跳变不该让主角漏检，实际 misses=%d" % tr.misses)
    check([t.id for t in rep] == [1], "主角本帧应继续上报，实际 %s"
          % ([t.id for t in rep],))


def test_center_three_points_prefer_shoulders():
    """双肩 + 一个胯（另一个胯丢了）不能再按三点均值把中心往肩膀上拽。"""
    kps = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    kps[5] = [50.0, 180.0, 0.9]
    kps[6] = [150.0, 180.0, 0.9]         # span=100
    kps[11] = [100.0, 240.0, 0.9]        # 与 ratio 对齐的胯
    box = (40.0, 100.0, 160.0, 600.0)

    c = _center_of(kps, TORSO_DROP_RATIO, box)
    old_mean_y = (180.0 + 180.0 + 240.0) / 3.0
    check(c is not None, "三点应能算出中心")
    check(abs(c[1] - (180.0 + TORSO_DROP_RATIO * 100.0)) < 0.01,
          "应走肩线 + ratio×肩宽，实际 %s" % (c,))
    check(c[1] > old_mean_y, "应比三点均值更低（y 更大），实际 %.1f" % c[1])


def test_center_crouch_moves_down():
    """蹲低时中心要跟着下移：蹲下常丢一个胯点，肩线分支不能被短框钳住。"""
    box_stand = (40.0, 40.0, 160.0, 640.0)
    stand = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    stand[5] = [50.0, 180.0, 0.9]
    stand[6] = [150.0, 180.0, 0.9]
    stand[11] = [50.0, 300.0, 0.9]
    stand[12] = [150.0, 300.0, 0.9]
    tr = _Track(1, [0, 0, box_stand], stand, None)
    check(abs(tr.cy - 240.0) < 0.01, "站立时四点均值，实际 %.1f" % tr.cy)

    # 蹲下：肩下移 80、胯下移 120，右胯丢失，框高缩 25%
    box_crouch = (40.0, 40.0, 160.0, 490.0)
    crouch = [[0.0, 0.0, 0.0] for _ in range(KPS_COUNT)]
    crouch[5] = [50.0, 260.0, 0.9]
    crouch[6] = [150.0, 260.0, 0.9]
    crouch[11] = [100.0, 420.0, 0.9]
    tr.update([0, 0, box_crouch], crouch, None, ALPHA, 50)

    check(tr.cy - 240.0 >= 0.5 * (420.0 - 300.0),
          "蹲低后中心应明显下移，实际 %.1f" % tr.cy)


def test_live_ghost_uses_prediction():
    """快走时首帧漏检：live ghost 要按速度外推去找，不能只看最后位置。"""
    tr = _Track(1, [0, 0, FAR], None, None)
    tr.hits = 5
    tr.vx = 120.0                        # 一直在往右快走
    w = World(cfg=(4, GATE, 3, GRACE))
    w.tracks = [tr]
    w.next_id = 1
    ahead = (530, 120, 630, 400)         # 离预测 160 px≈0.82，离最后位置 280 px
    rep = w.step([ahead], primary_id=1, ghost_trust=True)

    ghost = [t for t in rep if t.ghost_hit]
    check(len(ghost) == 1, "按预测外推应接回快走的主角，实际 rep=%s"
          % ([t.id for t in rep],))
    check(ghost and ghost[0].hits == 3, "ghost 轨迹应直接记满 hits")


def test_adopt_reported_track_while_coasting():
    """主角滑行时，画面里已有一条跟着他走的达标轨迹：直接接管，别等过期。"""
    ref = _Track(1, [0, 0, FAR], None, None)
    ref.hits = 10
    ref.misses = 1
    cand = _Track(2, [0, 0, (330, 120, 430, 400)], None, None)
    cand.hits = 4

    primary, pid = _pick_primary([ref, cand], [cand], 1, True,
                                 None, None, False, True, ref)
    check(primary is cand, "滑行时应接管已在场轨迹")
    check(pid == 1, "接管后锁定 ID 必须还是 1，实际 %s" % (pid,))


def test_adopt_requires_min_hits():
    """候选还没站稳（hits 不足）时不许接管，否则一闪而过的误检能偷锁。"""
    ref = _Track(1, [0, 0, FAR], None, None)
    ref.hits = 10
    ref.misses = 1
    cand = _Track(2, [0, 0, (330, 120, 430, 400)], None, None)
    cand.hits = 2

    primary, pid = _pick_primary([ref, cand], [cand], 1, True,
                                 None, None, False, True, ref)
    check(primary is None and pid == 1, "hits 未达标不许接管，实际 %s" % (pid,))


def test_adopt_rejects_far_or_big():
    """接管也要挡路人：离预测太远或尺寸差 >45% 都不认。"""
    ref = _Track(1, [0, 0, FAR], None, None)
    ref.hits = 10
    ref.misses = 1

    far = _Track(2, [0, 0, (600, 120, 700, 400)], None, None)
    far.hits = 4
    primary, pid = _pick_primary([ref, far], [far], 1, True,
                                 None, None, False, True, ref)
    check(primary is None and pid == 1, "离预测太远的候选不许接管")

    big = _Track(3, [0, 0, (170, 60, 430, 440)], None, None)
    big.hits = 4
    primary, pid = _pick_primary([ref, big], [big], 1, True,
                                 None, None, False, True, ref)
    check(primary is None and pid == 1, "尺寸差 >45% 的候选不许接管")


def test_adopt_ignores_edge_born():
    """从画面边缘进场的是路过的，哪怕位置尺寸都对上也不接管。"""
    ref = _Track(1, [0, 0, FAR], None, None)
    ref.hits = 10
    ref.misses = 1
    edge = _Track(2, [0, 0, (330, 120, 430, 400)], None, None)
    edge.hits = 4
    edge.edge_born = True

    primary, pid = _pick_primary([ref, edge], [edge], 1, True,
                                 None, None, False, True, ref)
    check(primary is None and pid == 1, "边缘进场的候选不许接管")


def test_take_over_id_moves_old_track():
    """接管时旧 ID 转给新轨迹、滑行的老轨迹删掉；锚点换人不能偷旧 ID。"""
    old = _Track(1, [0, 0, FAR], None, None)
    old.hits = 10
    old.misses = 2
    cand = _Track(2, [0, 0, (330, 120, 430, 400)], None, None)
    tracks = [old, cand]

    got = _take_over_id(tracks, cand, old, 1)
    check(got == 1, "接管后应延续旧 ID，实际 %s" % (got,))
    check(tracks == [cand], "滑行的老轨迹必须删掉，实际 %d 条" % len(tracks))
    check(cand.id == 1, "接管轨迹应拿到旧 ID")

    dead = _Track(1, [0, 0, FAR], None, None)
    other = _Track(5, [0, 0, NEAR], None, None)
    got = _take_over_id([other], other, dead, 1)
    check(got == 5 and other.id == 5, "锚点替换是换人，不能偷旧 ID")


def test_match_cost_caps_depth_outlier():
    """脚踝来源切换造成的离群跳变必须封顶，不能单独把代价顶穿门限。"""
    box = (250, 120, 350, 400)
    det = [0, 0, box]
    tr = _Track(1, det, None, None)
    tr.ankle_raw = 470.0

    c = _match_cost(tr, det, 470.0 - 700.0)   # 差 2.5 倍框高
    check(c <= W_DEPTH * DEPTH_CAP + 1e-6,
          "景深离群值必须封顶，实际 %.3f" % c)
    check(c > W_DEPTH * DEPTH_CAP - 0.01,
          "封顶后景深项仍应保留 %.2f 的权重" % W_DEPTH)


def test_update_passes_adopt_ref_only_in_single():
    """双人绝不接管；单人才把滑行中的主角对象传给接管逻辑。"""
    src = SRC.read_text(encoding="utf-8")
    check("adopt_ref = None if self.dual_mode else self._primary_ref" in src,
          "单人滑行时 update 必须把主角对象传给接管逻辑")
    check("new_id = _take_over_id(" in src,
          "ID 延续/接管必须走 _take_over_id")


def test_associate_caps_dets():
    """检测数超过 MAX_ASSIGN_DETS 时只留面积最大的几个，配对仍正确。"""
    old = ns["MAX_ASSIGN_DETS"]
    try:
        ns["MAX_ASSIGN_DETS"] = 2
        w = World(cfg=(4, GATE, 1, GRACE))
        big1 = (0, 100, 100, 400)      # 面积 30000
        big2 = (200, 100, 300, 400)
        small = (400, 100, 420, 220)   # 面积 2400
        w.step([big1, big2, small])
        check(len(w.tracks) == 2, "cap=2 时应只跟 2 条轨迹，得到 %d"
              % len(w.tracks))
    finally:
        ns["MAX_ASSIGN_DETS"] = old

    # 默认上限下，10 个检测也不该影响已有的两条大轨迹的配对
    w = World(cfg=(3, GATE, 3, GRACE))
    for _ in range(3):
        w.step([A, B])
    ids_before = sorted(t.id for t in w.tracks)
    smalls = [(600 + i * 20, 50, 620 + i * 20, 100) for i in range(8)]
    rep = w.step([A, B] + smalls)
    ids_after = sorted(t.id for t in w.tracks)
    check(ids_before == [1, 2], "前置轨迹 ID 应为 [1, 2]，得到 %r" % ids_before)
    check([t.id for t in rep] == [1, 2],
          "10 个检测时两条大轨迹仍须同时上报，得到 %r"
          % [t.id for t in rep])
    check(len(w.tracks) <= 3, "轨迹数不应超过 max_tracks")
    check(set(ids_before) <= set(ids_after), "已有轨迹的 ID 不能变")


def test_reacquire_due_across_wrap():
    """重锁计时跨 2^30 回绕仍然准确：刚好 2000 ms 才算 due。"""
    base = (1 << 30) - 1000
    due, since = _reacquire_due(False, True, 0, base, PRIMARY_RELOCK_MS)
    check(not due and since == base, "计时起点应记在回绕前的时刻")
    due, since = _reacquire_due(False, True, since, base + 1999,
                                PRIMARY_RELOCK_MS)
    check(not due, "未满 2000 ms 不应重锁")
    due, since = _reacquire_due(False, True, since, base + 2001,
                                PRIMARY_RELOCK_MS)
    check(due, "跨 2^30 回绕后满 2000 ms 应允许重锁")
    # 主角还活着 / 画面没人时，计时必须清零，不能把旧起点留到回绕后
    due, since = _reacquire_due(True, True, base, base + 2500,
                                PRIMARY_RELOCK_MS)
    check(not due and since == 0, "主角活着时重锁计时应清零")


if __name__ == "__main__":
    test_single_stable()
    test_two_people()
    test_passerby_two_frames()
    test_misses_grace()
    test_id_not_reused()
    test_max_tracks()
    test_fast_move_breaks_iou()
    test_crossing_keeps_identity()
    test_motion_keeps_track_when_iou_breaks()
    test_overlap_keeps_identity_by_depth()
    test_match_cost_prefers_depth()
    test_single_detection_goes_to_nearer()
    test_occluder_does_not_steal_identity()
    test_size_gate_rejects_only_big_jumps()
    test_kps_guard_uses_keypoint_count()
    test_occlusion_by_passerby_keeps_identity()
    test_steady_walk_keeps_track()
    test_occluded_subject_reattaches_when_visible_again()
    test_new_track_uses_memory_not_largest()
    test_associate_flags_ghost_reacquire()
    test_visible_primary_beats_ghost()
    test_dead_primary_ghost_reacquire()
    test_lock_alive_ignores_reused_id()
    test_reacquire_due_after_death()
    test_single_mode_keeps_two_tracks()
    test_single_mode_never_auto_promotes_stranger()
    test_first_lock_still_works_when_id_is_none()
    test_first_lock_prefers_non_edge()
    test_anchor_picks_person_near_A()
    test_anchor_silent_when_nobody_near_A()
    test_visible_primary_never_replaced_by_anchor()
    test_anchor_dwell_blocks_passerby()
    test_primary_rejects_passerby_size_jump()
    test_ghost_rescues_coasting_primary()
    test_ghost_trust_forwarded_by_update_source()
    test_is_still_uses_position_history()
    test_is_still_allows_short_history()
    test_anchor_near_gate_scales_with_body_size()
    test_recently_still_notices_started_walking()
    test_primary_anchor_ok_only_guards_still_track()
    test_edge_born_marks_passerby()
    test_still_only_filters_passersby()
    test_still_only_keeps_primary()
    test_full_exchange_keeps_identity()
    test_pick_second_enrolls_and_sticks()
    test_pick_second_allows_moving_and_oldest_wins()
    test_second_registration_survives_miss_not_death()
    test_second_enrollment_never_substitutes_after_miss()
    test_prediction_uses_raw_center()
    test_relock_prefers_still()
    test_anchor_keeps_subject_when_it_is_barely_nearer()
    test_reacquire_falls_back_to_biggest_when_memory_misses()
    test_primary_is_lowest_id()
    test_free_id_skips_alive()
    test_free_id_prefers_reusable()
    test_associate_uses_reuse_pool()
    test_id_wraparound_keeps_two_people_distinct()
    test_primary_sticky_on_single_miss()
    test_primary_switches_when_subject_gone()
    test_center_uses_high_confidence_torso_points()
    test_center_full_torso_still_mean()
    test_center_shoulders_support_torso_when_hips_missing()
    test_center_learns_ratio_across_frames()
    test_center_hips_only_and_box_fallback()
    test_track_keeps_ratio_when_hips_disappear()
    test_visible_primary_survives_anchor()
    test_first_miss_is_ghost_rescued_same_frame()
    test_no_ghost_tag_when_primary_matches()
    test_live_ghost_rejects_size_jump()
    test_ghost_flag_does_not_persist()
    test_primary_recovers_while_coasting()
    test_primary_detection_ignores_ankle_flip()
    test_center_three_points_prefer_shoulders()
    test_center_crouch_moves_down()
    test_live_ghost_uses_prediction()
    test_adopt_reported_track_while_coasting()
    test_adopt_requires_min_hits()
    test_adopt_rejects_far_or_big()
    test_adopt_ignores_edge_born()
    test_take_over_id_moves_old_track()
    test_match_cost_caps_depth_outlier()
    test_update_passes_adopt_ref_only_in_single()
    test_associate_caps_dets()
    test_reacquire_due_across_wrap()

    if g_fail == 0:
        print("K230 TRACKING TESTS PASSED")
    else:
        print("%d K230 TRACKING TEST(S) FAILED" % g_fail)
        raise SystemExit(1)

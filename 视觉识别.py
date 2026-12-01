from libs.PipeLine import PipeLine, ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
import os
import ujson
from media.media import *
from time import *
import nncase_runtime as nn
import ulab.numpy as np
import time
import utime
import image
import random
import gc
import sys
import aidemo
from machine import UART, FPIOA

VISION_VERSION = "2026-11-26-S7"

# 顶层 OSD 开关。关掉后 draw_result 和 show_image 都跳过（只关 show_image
# 仍要付绘图开销）。比赛/测帧率时设为 False。
SHOW_OSD = True

# ---------------- 轨迹关联用的小工具 ----------------

# 匹配代价的各项权重。三项都是无量纲的比值。
# 重叠时"框位置"会失真，所以景深项权重最高——它只在两人站在地面上时才成立，
# 但那正是本项目的使用场景。
W_POS = 1.0      # 预测中心距 / 平均框尺寸
W_SIZE = 0.5     # 框尺寸差的相对量
W_DEPTH = 1.5    # 脚踝 y 差 / 框高
# 代价门限。W_POS 是 1.0，门限要是也给到 1.2，等于"位移一整个框宽还算同一个人"，
# 同距离的人横穿过去（位置项 ≈1.0、尺寸项 ≈0.05）就能过——目标当场被抢。
# 稳态走动不吃亏：cost 用的是对**预测位置**的偏差，匀速走动时预测是准的，
# 位置项接近 0。所以收紧门限对正常移动影响很小，对横穿的人则是一道硬墙。
MATCH_GATE = 0.9

# 框尺寸相对变化超过这个就直接拒绝匹配。权重项是软的，挡不住"有人走到镜头
# 前面"：那个人框大得多、位置又差不多，加权之后总分仍然可能过门限，于是轨迹
# 当场改跟遮挡者——单人模式下就是"前面过个人，目标就变了"。
SIZE_GATE = 0.60

# 滑行中的轨迹（这一帧没被检出）匹配要更严：这时它最容易被路过的人顶替。
COAST_GATE_SCALE = 0.55

# 主角轨迹的"连续性"门限。主角被挡住时，画面里只剩遮挡者，按普通门限
# 去比很可能当场改跟——轨迹号没变，人已经换了。所以主角的匹配额外加一道
# 硬门：代价更低、框尺寸变化更小。宁可让主角滑行一帧，也不把路人接成
# 主角；真正是主角换位置时由 ghost 记忆同帧接回并延续 ID。
PRIMARY_GATE_SCALE = 0.8   # 主角的代价门限 = MATCH_GATE * 这个值（滑行时也一样）
PRIMARY_SIZE_GATE = 0.45   # 框尺寸相对变化超过这个就不是主角

# 静止主角的"训练位置"门限：归一化中心距（除以平均框尺寸），按躯干中心算，
# 与锚点 A 同一坐标系。
#
# 尺寸门挡不住同身高的人：目标站着训练时，路人从前面走过的那几帧目标会漏检，
# 只剩路人一个框；他的框尺寸、脚踝高度都和目标差不多，预测位置也近，普通
# 门限当场把主角轨迹改接到路人身上——轨迹号不变、人已经换了，锁定随后跟着
# 路人走出画面，这才是场上"过个人目标就没了"的真正来源。
#
# 主角站着时他的位置只会在 A 附近抖动；每一帧的检测都必须还落在这个半径内。
# 主角真在走动（近期横向范围超过 STILL_SPREAD）时这道闸自动让开，交给速度
# 预测门限——不然会把边走边打的正常训练也挡成漏检。
PRIMARY_ANCHOR_GATE = 0.18

# "最近在动吗"的判据：最近 PRIMARY_RECENT_N 个横向样本的范围 / 身体宽度。
# 锚点 A 是慢 EMA，主角持续走动时它天然落后几个身位；若这时还拿 A 卡人，
# 走动的主角会被当成"离开了 A 的路人"而丢掉，所以站定判据只看最近几帧。
# 一旦判定在走，A 直接贴到当前位置（见 _update_anchor），停下后不留滞后。
PRIMARY_RECENT_N = 4
PRIMARY_RECENT_SPAN = 0.20
# 不再给主角加脚踝景深硬门限：_ankle_y 在关键点脚踝和框底边之间切换，
# 人站着不动也会跳一截，硬门限会把真主角误杀成漏检。景深仍以 W_DEPTH
# 的软权重参与代价。

# 主角滑行时允许"接管"画面里已经在场的轨迹（仅单人）。他这一帧没关联上，
# 但同一个人的检测已经建成另一条达标轨迹——继续沉默就是现场那 0.5~1 s 的
# 掉目标。候选必须尺寸接近、位置在最后位置或速度外推附近，并且已经连续
# 上报；否则宁可沉默，也不把路人接成主角。
ADOPT_POS_GATE = 0.8    # 候选中心距 / 平均框尺寸
ADOPT_MIN_HITS = 3      # 与实例的 MIN_HITS 一致：先在画面里站稳

# 景深项封顶。脚踝在关键点与框底边之间切换会产生离群跳变，不让它单独把
# 代价顶穿门限。真实本人相邻帧不可能移动 35% 身高。
DEPTH_CAP = 0.35

# 连续漏检多久才丢弃轨迹（毫秒，不是帧数）。
#
# 用帧数是个坑：同样的 25 帧，20 FPS 是 1.25 s、10 FPS 是 2.5 s。
# 这个窗口只用来保住"身份"（轨迹对象还活着、ghost 还能接回），不往 F407
# 发旧坐标——上报只在 misses==0 时发生。0.9 s 能扛过路人从前面横穿的遮挡。
MISS_GRACE_MS = 900

# 锁定轨迹确认死亡后，画面里连续有人可上报满这么久才允许重锁。
# 太短等于"路人一出现就上位"；太长主角真的换人后机器会一直等。
PRIMARY_RELOCK_MS = 2000

# 旧单字符协议里"多久没目标才发一次 '7'"——这是给手机 App 看的告警节奏，
# 和上面的轨迹过期是两件事，仍按帧数计。
MISS_NOTIFY_FRAMES = 4

# 轨迹丢掉之后还能"记住"多久（毫秒）。
#
# 这一条解决的是单人模式的致命场景：目标在远处，有人走到镜头前面。门限会把
# 轨迹按在原目标身上（滑行），但滑行窗口一过轨迹就死了；而新轨迹是按"面积
# 最大"建的，也就是建在挡在镜头前的那个人身上——目标就这么被换掉了。
# 有了这份记忆，新轨迹会优先建在"刚才丢的那个人"附近，对不上才退回取最大。
GHOST_MS = 2500

# 单人模式的位置锚点：主角最后被确认时所在的位置 A。
# 判据不是"长得像不像"，而是"在不在 A 附近"——路人走过去时在远离 A，
# 主角一直在 A 附近，这个差别比任何外观/尺寸判据都稳。
ANCHOR_ALPHA = 0.30   # A 跟着主角缓慢移动
ANCHOR_GATE = 0.9     # 到 A 的归一化代价上限，超过就算"不在 A 附近"
ANCHOR_MARGIN = 0.25  # 当前主角不比新来的明显差时，不折腾

# 想上位的人必须在 A 附近连续待够这么多帧。
#
# 这是防路人干扰的最后一道闸。锚点是空间判据，而"挡在主角前面"恰恰是一次
# 空间重合——路人在主角正前方时，他的位置、尺寸都和 A 很接近，单看一帧分不出
# 来。但路人会**离开**：他在 A 附近只停留两三帧，而主角一直站在那儿。
# 所以真正的判据是时间，不是空间。
ANCHOR_DWELL = 10

# 锚点也要能失效。主角被彻底跟丢之后如果又走动了（比如走近镜头），A 就变成
# 一个永远对不上的死点，机器会一直沉默。连续这么久没有任何人在 A 附近，就认为
# 主角已经换人或离场，释放锚点、重新开始。
ANCHOR_RELEASE_MS = 3000

# 位置历史长度（帧）与"是否基本没动"的判据。
#
# 主角在训练时位置总体稳定在一个区间内——他可以小幅走动、晃动，但范围有限。
# 路人不同：他一直在变，横穿一趟就跨过好几个身位。单看一帧两人可能完全重合，
# 只有放到**时间**里看才分得开。这一条就是用过去这段时间做判断。
HIST_N = 20        # 记最近 20 个横向位置样本
HIST_MIN = 10      # 样本不足就先不判，交给锚点驻留把关
STILL_SPREAD = 1.2  # 近期横向范围 / 身体宽度，超过这个就算"一直在动"

# 从画面最左/最右这么近的地方出现的轨迹，判定为"路过的"。
# 新人进场一定是从画面边缘进来的；主角已经在场，不存在"从中间凭空出现"。
# 这个标记只影响"能不能当主角"，不影响跟踪和绘制。
EDGE_FRAC = 0.12

# 双人第二人的入册判据：持续在场多久才算"学员"，而不是路过的。
# 路人横穿画面一趟只有 1~2 s；学员会一直待在场上（走不走进来无所谓）。
# 不再要求"站定"——两人来回移动本来就是正常用法。
DUAL_ENROLL_MS = 2000
# 入册时如果中心还在画面两侧边缘带内，说明人还没真正走进来。用 1.5 倍
# 带宽做滞回，免得人在边缘徘徊时反复进出。
DUAL_EDGE_FRAC = EDGE_FRAC * 1.5

# 全局配对是穷举单射：检测数一多，组合数会爆炸。取面积最大的几个已经
# 覆盖"两个学员 + 若干路人"，多出来的小框对锁定没有价值。
MAX_ASSIGN_DETS = 6

# UART 写失败后的日志限频：前几次全打，之后每这么多次打一次。
UART_ERR_LOG_EVERY = 100

# 垃圾回收周期。按帧数算的话帧率一变周期就变，而且 1 s 一次太密。
GC_PERIOD_MS = 5000

VEL_ALPHA = 0.5   # 速度估计的平滑系数
PRED_GAIN = 1.0   # 预测位置 = 当前原始中心 + gain × 速度

KPS_COUNT = 17    # COCO 人体关键点个数

# ---- 关键点 ----------------------------------------------------------------
# 不做逐关节时间滤波：EMA 会让骨架、上报中心、速度预测一起晚 3~5 帧，
# 人一走动就能看到骨架拖在身后，预测也跟着失准。只在画线和中心计算时按
# 置信度丢掉低分点，位置一律用模型本帧的输出。
KP_SCORE_MIN = 0.25     # 低于这个分数的关节不参与画线/中心计算

# ---- 躯干中心 B ---------------------------------------------------------------
# 全躯干可见时仍取四点均值，与旧算法完全一致——F407 的 7 区俯仰表就是按
# 这个值标定的，不能动。胯/腿出画时只剩双肩，用肩线中点 A 向下推
# ratio×肩宽得到躯干中心 B。ratio 在全身可见的帧里按
# (胯中点 y - 肩中点 y) / 肩宽 在线学习，比写死常数更能适应不同人和机位。
# 面部关键点一律不参与纵向平均。
TORSO_DROP_RATIO = 0.60
TORSO_RATIO_MIN = 0.30
TORSO_RATIO_MAX = 1.20
TORSO_RATIO_ALPHA = 0.25
TORSO_MIN_SPAN_PX = 8.0
TORSO_BOX_FRAC = 0.45

# 上电默认模式：单人。双人只通过命令（语音「双人模式」/ 0x15 DUAL_MODE）临时开启，
# 免得演示时忘了改回来、行为和答辩脚本对不上。
# 需要台架常驻双人调试时再临时改 True。
START_IN_DUAL = False


def _ankle_y(kps, box):
    """景深先验：脚踝在画面里的 y，越大越靠近相机。

    固定机位、两人都站在地面上时，这个序是稳的；而框的位置和大小在两人
    重叠时都不可信。所以两人相向走到重叠时，靠它判断谁在前谁在后。"""
    ys = []
    if kps is not None and len(kps) > 16:
        for i in (15, 16):        # COCO 左脚踝 / 右脚踝（0 起始）
            if kps[i][2] >= KP_SCORE_MIN:
                ys.append(kps[i][1])
    if not ys:
        return box[3]             # 看不见脚踝就退回框底边
    return max(ys)


def _kps_ok(kps):
    """关键点列表够不够画。

    拿 len(SKELETON) 去比是个很容易犯的错：那是骨架连线的条数（19），
    而模型给的是 17 个关键点，条件永远不成立，画面上就只剩一个中心点。"""
    return kps is not None and len(kps) >= KPS_COUNT


def _learn_torso_ratio(kps, prev):
    """用全身可见的帧更新"肩线→躯干中心"的比例，返回 EMA 后的值。

    比例 = (胯中点 y - 肩中点 y) / 肩宽。它是尺度无关的：人走近时肩宽和
    躯干长度一起变大，比值近似不变，所以胯出画后还能按当前肩宽推 B。
    侧身时肩宽会缩得很小、比值发散，所以只在比值落在合理区间时才接受。
    """
    if not kps or len(kps) < KPS_COUNT:
        return prev
    sh = [kps[i] for i in (5, 6) if kps[i][2] >= KP_SCORE_MIN]
    hp = [kps[i] for i in (11, 12) if kps[i][2] >= KP_SCORE_MIN]
    if len(sh) != 2 or len(hp) != 2:
        return prev
    span = abs(sh[0][0] - sh[1][0])
    if span < TORSO_MIN_SPAN_PX:
        return prev
    r = ((hp[0][1] + hp[1][1]) - (sh[0][1] + sh[1][1])) * 0.5 / span
    if r < TORSO_RATIO_MIN or r > TORSO_RATIO_MAX:
        return prev
    return TORSO_RATIO_ALPHA * r + (1.0 - TORSO_RATIO_ALPHA) * prev


def _center_of(kps, ratio=TORSO_DROP_RATIO, box=None):
    """人物躯干中心 B（不是"可见关节平均"）。

    躯干四点（双肩 5/6 + 双胯 11/12）全部可信时取四点均值——这与旧算法
    完全一致，F407 的 7 区俯仰表按它标定。少一个点就不再拿剩下的点取
    均值：蹲低、遮挡、出画时常见的"双肩 + 一个胯"会让双肩占 2/3 权重，
    把中心往上拽，人压低了中心却不动。这时改用肩线中点向下推
    ratio×肩宽得到 B，下推上限是框底而不是 45% 框高——框变矮不会把
    下推距离越压越小。只有双胯时取胯中点；连躯干都没有才用框顶 +
    45% 框高。面部关键点（鼻/眼/耳）不参与纵向平均——近距离胯出画时
    正是它们把中心拉到头上，让"走近/弯腰"在俯仰上看不出来。
    """
    if not kps or len(kps) < KPS_COUNT:
        return None
    torso = [kps[i] for i in (5, 6, 11, 12) if kps[i][2] >= KP_SCORE_MIN]
    if len(torso) == 4:
        return (sum(kp[0] for kp in torso) / 4.0,
                sum(kp[1] for kp in torso) / 4.0)

    sh = [kps[i] for i in (5, 6) if kps[i][2] >= KP_SCORE_MIN]
    if len(sh) == 2:
        span = abs(sh[0][0] - sh[1][0])
        if span >= TORSO_MIN_SPAN_PX:
            smy = (sh[0][1] + sh[1][1]) * 0.5
            drop = ratio * span
            if box is not None:
                # 下推最多到框底：框被裁短时不能把中心推到人脚以下。
                drop = min(drop, max(0.0, box[3] - smy))
            return ((sh[0][0] + sh[1][0]) * 0.5, smy + drop)

    hp = [kps[i] for i in (11, 12) if kps[i][2] >= KP_SCORE_MIN]
    if len(hp) == 2:
        return ((hp[0][0] + hp[1][0]) * 0.5,
                (hp[0][1] + hp[1][1]) * 0.5)

    if box is not None:
        return ((box[0] + box[2]) * 0.5,
                box[1] + TORSO_BOX_FRAC * (box[3] - box[1]))
    return None


class _Track(object):
    """一条人体轨迹。ID 单调递增，254 之后回绕（见 _free_id）；
    回绕时跳过仍活着的 ID，所以同一时刻不会有两条轨迹共用一个 ID。

    除了位置，还记速度（用预测位置去匹配，两人相向走时预测点天然分开）和
    脚踝高度（景深序，重叠时唯一的可用判据）。"""

    __slots__ = ('id', 'box', 'kps', 'area', 'hits', 'misses',
                 'born_ms', 'last_ms', 'ema_cx', 'ema_cy', 'cx', 'cy',
                 'vx', 'vy', 'ankle_y', 'ankle_raw', 'ghost_hit', 'xs',
                 'edge_born', 'torso_ratio')

    def __init__(self, tid, det, kps, center, now_ms=0):
        self.id = tid
        self.box = det[2]
        self.kps = kps
        self.area = det[0]
        self.hits = 1
        self.misses = 0
        self.born_ms = now_ms     # 建轨时刻：双人第二人入册的"在场时长"依据
        self.last_ms = now_ms     # 最后一次匹配成功的时刻，滑行过期的依据
        self.vx = 0.0
        self.vy = 0.0
        self.ankle_raw = _ankle_y(kps, det[2])
        self.ankle_y = self.ankle_raw    # EMA 只给锚点用，匹配用 raw
        self.torso_ratio = _learn_torso_ratio(kps, TORSO_DROP_RATIO)
        if center is None:
            center = _center_of(kps, self.torso_ratio, det[2])
        if center is None:
            self.cx = (self.box[0] + self.box[2]) * 0.5
            self.cy = (self.box[1] + self.box[3]) * 0.5
        else:
            self.cx, self.cy = center
        self.ema_cx = self.cx
        self.ema_cy = self.cy
        self.ghost_hit = False   # 是否是"记忆里的那个人回来了"
        self.xs = [self.cx]      # 最近的横向位置，见 HIST_N
        self.edge_born = False   # 出生在画面边缘 = 路过的，见 EDGE_FRAC

    def update(self, det, kps, center, alpha, now_ms=0):
        self.box = det[2]
        self.kps = kps
        self.area = det[0]
        self.last_ms = now_ms
        self.hits = 255 if self.hits >= 255 else self.hits + 1
        self.torso_ratio = _learn_torso_ratio(kps, self.torso_ratio)
        if center is None:
            center = _center_of(kps, self.torso_ratio, det[2])
        if center is None:
            cx = (self.box[0] + self.box[2]) * 0.5
            cy = (self.box[1] + self.box[3]) * 0.5
        else:
            cx, cy = center

        # 速度用本帧原始中心。位置一旦先过一道 EMA，速度就是滞后信号的
        # 差分，走动时预测会系统性地落在人后面。
        self.vx = VEL_ALPHA * (cx - self.cx) + (1.0 - VEL_ALPHA) * self.vx
        self.vy = VEL_ALPHA * (cy - self.cy) + (1.0 - VEL_ALPHA) * self.vy
        self.cx = cx
        self.cy = cy

        self.xs.append(cx)
        if len(self.xs) > HIST_N:
            del self.xs[0]

        self.ema_cx = alpha * cx + (1 - alpha) * self.ema_cx
        self.ema_cy = alpha * cy + (1 - alpha) * self.ema_cy

        a = _ankle_y(kps, self.box)
        self.ankle_raw = a
        self.ankle_y = alpha * a + (1 - alpha) * self.ankle_y

    def predict(self):
        """下一帧的中心。"""
        return (self.cx + PRED_GAIN * self.vx, self.cy + PRED_GAIN * self.vy)


def _free_id(start, alive, reuse=None):
    """下一个可用的轨迹 ID。

    优先复用"已经冷却"的旧 ID（reuse，从小到大），其次单调递增，到 254 回绕。
    两种来源都要跳过当前活着的 ID——F407 的 perception.c 按 ID 认候选，两个人
    同时拿到同一个号会被当成同一个人，第二个人的方位直接覆盖第一个人的。

    冷却的必要性：F407 的候选在 ROBOT_PERC_HOLD_MS(2 s) 内还记着这个 ID。
    换个新人立刻继承旧号，会被当成"已经驻留够久"而瞬间锁定。"""
    if reuse:
        for tid in reuse:
            taken = False
            for tr in alive:
                if tr.id == tid:
                    taken = True
                    break
            if not taken:
                return tid

    tid = start
    while True:
        if tid > 254:
            tid = 1
        taken = False
        for tr in alive:
            if tr.id == tid:
                taken = True
                break
        if not taken:
            return tid
        tid += 1


def _lock_alive(ref, tracks):
    """锁定轨迹是否还活着——按对象身份判断，不能只看 ID。

    ID 会从回收池发给新人（见 _reusable_ids），同一个号过一会儿就可能是
    另一个人。只比 ID 会把新人当成原主角，直接锁到路人身上。"""
    if ref is None:
        return False
    for tr in tracks:
        if tr is ref:
            return True
    return False


def _reacquire_due(primary_alive, any_reported, since_ms, now_ms, wait_ms):
    """锁定轨迹死了以后，画面里连续有人可上报满 wait_ms 才允许重锁。

    返回 (due, since_ms)。主角还活着、或者画面里一个人都没有时，计时清零：
    只有"真丢了 + 有候选"同时成立才计时，避免空画面把时间白白耗掉。"""
    if primary_alive or not any_reported:
        return False, 0
    if since_ms == 0:
        return False, now_ms
    if utime.ticks_diff(now_ms, since_ms) >= wait_ms:
        return True, 0
    return False, since_ms


def _predict_at(tr):
    """滑行 n 帧之后的位置估计。misses 已含本帧；没有滑行就是下一帧。"""
    n = tr.misses if tr.misses > 0 else 1
    return (tr.cx + tr.vx * n, tr.cy + tr.vy * n)


def _pick_primary(tracks, reported, current_id, hold=False, anchor=None,
                  eligible=None, current_dead=False, prefer_settled=False,
                  adopt_ref=None):
    """决定这一帧的主角。返回 (primary, new_id)。

    primary = None 表示"这一帧不换人、也不上报"：已锁定的人还在滑行窗口里，
    而且在画面里找不到他——宁可不发球，也不把路人当成新的训练对象。

    hold = 单人模式的语义：锁定的人一旦确立，就只能由"他自己回来"或操作员
    明确换人来改变。绝不因为画面里出现了别人就自动上位。

    anchor / eligible 只用于"锁定轨迹已经不在画面里"的情况：主角确实走了，
    有人在他最后的位置 A 附近连站 ANCHOR_DWELL 帧，才允许替换。主角还看得见
    时锚点不得参与——A 跟着主角缓慢移动，走动时必然落后，拿落后的 A 去判定
    "主角不在 A 上"会把可见的主角交给旁边恰好路过的人。

    current_dead：锁定轨迹已经被 _associate 丢弃（不只是滑行）。ID 可能已经
    回收给新人，所以不能再按 ID 找"当前主角"——调用方用对象身份判断后传进来。

    prefer_settled：首次锁定/重锁时先选"站定且不是从画面边缘进场"的人；
    这类排序保证 2 s 重锁不会先挑到横穿的路人。

    adopt_ref：单人模式下还在滑行的主角对象（双人传 None）。他漏检、但画面里
    已有一条达标轨迹跟着他走时，直接接管那条轨迹，别沉默到旧轨迹过期。"""
    if current_id is not None and not current_dead:
        # 当前主角这一帧还看得见：无条件继续用他。
        for tr in reported:
            if tr.id == current_id:
                return tr, current_id

        # 这一帧没检出，但轨迹还在滑行窗口里。
        if hold:
            # 记忆里的同一个人换了位置又出现（ghost_hit）：本帧就接回锁定，
            # 不要沉默到旧轨迹过期。单人的 ghost 只来自锁定主角，安全。
            for tr in reported:
                if tr.ghost_hit and tr.id != current_id:
                    return tr, tr.id
            # 同一个人的检测已经长成另一条达标轨迹：接管它，而不是让
            # rep 一直掉到老轨迹过期（现场 0.5~1 s 的断档就在这里）。
            adopted = _adopt_candidate(adopt_ref, reported, current_id, anchor)
            if adopted is not None:
                return adopted, current_id
            return None, current_id

    # 轨迹已死 / 当前没有锁定：记忆里的原目标重新出现，优先把锁定还给他。
    for tr in reported:
        if tr.ghost_hit and tr.id != current_id:
            return tr, tr.id

    # 位置锚点：只有攒够驻留（eligible）的人才算"回到 A"。
    if anchor is not None:
        best = None
        best_c = None
        for tr in reported:
            if tr.edge_born:
                continue
            c = _anchor_cost(anchor, tr.box, tr.ankle_y)
            if c >= ANCHOR_GATE:
                continue
            if best_c is None or c < best_c:
                best_c = c
                best = tr
        if best is None:
            return None, current_id
        if eligible is None or best.id != eligible:
            return None, current_id
        return best, best.id

    if hold and current_id is not None:
        return None, current_id

    # 首次锁定 / 重锁超时后：站定且非边缘 > 站定 > 非边缘 > 任意，同级取
    # 最小 ID。横穿的路人排最后，不会因为 ID 小就先被选上。
    tiers = []
    if prefer_settled:
        tiers.append([tr for tr in reported
                      if not tr.edge_born and _is_still(tr)])
        tiers.append([tr for tr in reported if _is_still(tr)])
        tiers.append([tr for tr in reported if not tr.edge_born])
    tiers.append(list(reported))
    for tier in tiers:
        if not tier:
            continue
        best = tier[0]
        for tr in tier:
            if tr.id < best.id:
                best = tr
        return best, best.id
    return None, current_id


def _take_over_id(tracks, primary, old, prev_pid):
    """同一个人换了轨迹后，把旧锁定 ID 转给新轨迹；返回该轨迹最终 ID。

    ghost 重捕（记忆里的他回来了）和滑行时的在场接管都要延续旧号；锚点替换
    和重锁是"换了个人"，保持新 ID 不变。旧轨迹还在时必须删掉，否则它会继续
    滑行、和接管轨迹抢同一个检测，还会按对象身份让锁定"复活"回旧轨迹。"""
    if prev_pid is None or primary.id == prev_pid:
        return primary.id

    old_live = old is not None and old is not primary and old in tracks
    if not primary.ghost_hit and not (old_live and old.misses > 0):
        return primary.id

    if old_live:
        tracks.remove(old)
    primary.id = prev_pid
    return prev_pid


def _match_cost(tr, det, det_ankle_y):
    """一条轨迹匹配一个检测的代价，越小越可能是同一个人。全部是比值，无量纲。"""
    bx1, by1, bx2, by2 = det[2]
    dcx = (bx1 + bx2) * 0.5
    dcy = (by1 + by2) * 0.5
    px, py = tr.predict()

    dx = px - dcx
    dy = py - dcy
    dist = (dx * dx + dy * dy) ** 0.5

    dsize = ((bx2 - bx1) + (by2 - by1)) * 0.5
    tsize = ((tr.box[2] - tr.box[0]) + (tr.box[3] - tr.box[1])) * 0.5
    mean = (dsize + tsize) * 0.5
    if mean <= 0.0:
        return MATCH_GATE + 1.0

    pos = dist / mean
    size = abs(dsize - tsize) / mean
    if size > SIZE_GATE:
        # 大小差太多，不是同一个人。有人挡到镜头前面时，他的框会比被挡的人
        # 大一大截，正是这一条把轨迹按在原目标身上，而不是改跟遮挡者。
        return MATCH_GATE + 1.0

    height = by2 - by1
    if height < 1.0:
        height = 1.0
    depth = abs(tr.ankle_raw - det_ankle_y) / height
    if depth > DEPTH_CAP:
        depth = DEPTH_CAP

    return (W_POS * pos
            + W_SIZE * size
            + W_DEPTH * depth)


def _spread_ratio(tr):
    """最近这段时间的横向范围，除以身体宽度。越小越"待在原地"。"""
    if len(tr.xs) < 2:
        return 0.0

    width = tr.box[2] - tr.box[0]
    if width < 1.0:
        width = 1.0
    return (max(tr.xs) - min(tr.xs)) / width


def _is_still(tr):
    """这条轨迹最近一段时间是不是基本待在同一个区间里。

    主角会小幅走动、晃动，但横向范围有限；路人横穿一趟会跨过好几个身位。
    这一条就是"用过去的时间做判断"——单帧位置重合时唯一的可靠依据。"""
    if len(tr.xs) < HIST_MIN:
        return True              # 样本太少，交给锚点驻留去把关
    return _spread_ratio(tr) <= STILL_SPREAD


def _recently_still(tr):
    """最近几帧是不是基本没动。锚点闸用这一条：它要能立刻察觉"开始走动"，
    而不是等 HIST_N 个样本的历史把范围撑大（那时锚点已经落后一大截）。"""
    n = PRIMARY_RECENT_N
    if len(tr.xs) < n:
        return True
    width = (tr.box[2] - tr.box[0]) if (tr.box[2] - tr.box[0]) > 1.0 else 1.0
    xs = tr.xs[-n:]
    return (max(xs) - min(xs)) / width <= PRIMARY_RECENT_SPAN


def _still_only(reported, keep_id=None):
    """只留下"这段时间没在走动"的人。

    双人模式同样要防路人：F407 会在上报的两个人之间**轮流发球**，如果路人
    被当成第二个学员上报，机器就会对着路过的人开炮。所以双人也要过这一关，
    只是不要求锚点——两个学员站位本来就不同。

    keep_id 是当前锁定主角：他走路/转身时不能因为"横向范围大"就被滤掉，
    否则另一个站定的人会被单独留下，整帧的上报口径就乱了。

    新出现的轨迹在攒够 HIST_MIN 个样本之前不算数，正好也当成预热。"""
    out = []
    for tr in reported:
        if tr.id == keep_id:
            out.append(tr)
        elif len(tr.xs) >= HIST_MIN and _is_still(tr):
            out.append(tr)
    return out


def _pick_second(reported, primary_id, second_id, now_ms=0, frame_w=None):
    """双人模式的第二人。返回轨迹或 None。

    第二人用"入册"制：一旦选定就不自动换——走路、转身、对穿都不换人，
    只要他这一帧还在 reported 里就继续上报。没入册时才从"在场够久、
    已经走进画面、非主角"的人里挑。

    这里刻意不再要求"站定"（_still_only）：两个学员来回走动是正常用法，
    横向范围必然超过 STILL_SPREAD。防路人的依据改成时间——路人横穿一趟
    1~2 s 就走，学员会一直在场（DUAL_ENROLL_MS）。纯位置/尺寸判据分不开
    "走动的学员"和"横穿的路人"。"""
    if second_id is not None:
        for tr in reported:
            if tr.id == second_id:
                return tr
        return None
    best = None
    for tr in reported:
        if tr.id == primary_id:
            continue
        if utime.ticks_diff(now_ms, tr.born_ms) < DUAL_ENROLL_MS:
            continue
        if frame_w:
            if (tr.cx < DUAL_EDGE_FRAC * frame_w or
                    tr.cx > (1.0 - DUAL_EDGE_FRAC) * frame_w):
                continue
        if (best is None or tr.born_ms < best.born_ms or
                (tr.born_ms == best.born_ms and tr.id < best.id)):
            best = tr
    return best


def _second_registered(second_id, second_ref, tracks):
    """一帧结束后第二人的入册状态：漏检（轨迹还在滑行）时保留，轨迹真的
    被丢弃才清空。以前一漏检就清，第二人身份每掉一帧就重建一次。"""
    if second_ref is not None and second_ref in tracks:
        return second_id, second_ref
    return None, None


def _anchor_cost(anchor, box, ankle_y):
    """一个框离位置 A 多远。判据和 _match_cost 一致，只是位置固定成 A。"""
    acx, acy, asize, aankle = anchor
    bx1, by1, bx2, by2 = box
    size = ((bx2 - bx1) + (by2 - by1)) * 0.5
    mean = (size + asize) * 0.5
    if mean <= 0.0:
        return MATCH_GATE + 1.0

    sdiff = abs(size - asize) / mean
    if sdiff > SIZE_GATE:
        return MATCH_GATE + 1.0

    cx = (bx1 + bx2) * 0.5
    cy = (by1 + by2) * 0.5
    dx = cx - acx
    dy = cy - acy
    pos = (dx * dx + dy * dy) ** 0.5 / mean

    height = by2 - by1
    if height < 1.0:
        height = 1.0
    depth = abs(aankle - ankle_y) / height

    return W_POS * pos + W_SIZE * sdiff + W_DEPTH * depth


def _ghost_cost(ghost, det, det_ankle_y):
    """一条已丢弃轨迹的"记忆"与某个检测的匹配代价。判据和 _match_cost 一样，
    只是没有速度和 EMA，用的是丢弃那一刻的位置。"""
    cx, cy, gsize, gankle = ghost[0], ghost[1], ghost[2], ghost[3]
    bx1, by1, bx2, by2 = det[2]
    dsize = ((bx2 - bx1) + (by2 - by1)) * 0.5
    mean = (dsize + gsize) * 0.5
    if mean <= 0.0:
        return MATCH_GATE + 1.0

    size = abs(dsize - gsize) / mean
    if size > SIZE_GATE:
        return MATCH_GATE + 1.0

    dcx = (bx1 + bx2) * 0.5
    dcy = (by1 + by2) * 0.5
    dx = dcx - cx
    dy = dcy - cy
    pos = (dx * dx + dy * dy) ** 0.5 / mean

    height = by2 - by1
    if height < 1.0:
        height = 1.0
    depth = abs(gankle - det_ankle_y) / height
    if depth > DEPTH_CAP:
        depth = DEPTH_CAP

    return W_POS * pos + W_SIZE * size + W_DEPTH * depth


def _ghost_of(tr, now_ms):
    """把一条轨迹压成"记忆"。位置用最后被看见的原始中心（不能用滞后
    的 EMA，否则人走得快时记忆点落在身后），尺寸用外框的均值。"""
    size = ((tr.box[2] - tr.box[0]) + (tr.box[3] - tr.box[1])) * 0.5
    return (tr.cx, tr.cy, size, tr.ankle_raw, now_ms)


def _track_gate(tr, gate):
    """这条轨迹这一帧允许的匹配代价上限。

    正在滑行的轨迹（上一帧没被检出）最容易被路过的人顶替：目标被挡住时，
    画面里只剩遮挡者，如果按普通门限去比，比分够了就当场改跟。所以滑行中的
    轨迹要求更严——宁可继续等，也不认一个不像的人。"""
    return gate * COAST_GATE_SCALE if tr.misses > 0 else gate


def _size_close(ref_size, box, frac):
    """框尺寸相对 ref_size 的偏差是否在 frac 以内。"""
    size = ((box[2] - box[0]) + (box[3] - box[1])) * 0.5
    mean = (size + ref_size) * 0.5
    if mean <= 0.0:
        return False
    return abs(size - ref_size) / mean <= frac


def _adopt_candidate(ref, reported, current_id, anchor=None):
    """主角滑行时，从已在场并达标的轨迹里找"还是他"的那一条。

    只看尺寸和位置。位置取"最后位置"与"按速度外推"中更近的一个：快走靠
    外推、急停/转身靠最后位置。景深在这时最不可靠（脚踝来源会切换），
    尺寸门已经挡住了镜头前突然变大的路人。"""
    if ref is None or ref.misses <= 0:
        return None

    rsize = ((ref.box[2] - ref.box[0]) + (ref.box[3] - ref.box[1])) * 0.5
    lx, ly = ref.cx, ref.cy
    px, py = _predict_at(ref)

    best = None
    best_c = None
    # 滑行中的主角是不是"站定在训练位置"：是的话接管对象也必须站定在 A
    # 附近。正横穿的路人（以及跟着他走的轨迹）自己一直在移动，就算某一帧
    # 位置和 A 重合，也不能借接管拿走锁定。
    ref_still = (anchor is not None and len(ref.xs) >= HIST_MIN
                 and _recently_still(ref))
    for tr in reported:
        if tr is ref or tr.id == current_id:
            continue
        if tr.ghost_hit or tr.edge_born:
            continue
        if tr.hits < ADOPT_MIN_HITS:
            continue
        if not _size_close(rsize, tr.box, PRIMARY_SIZE_GATE):
            continue
        if ref_still:
            if not _primary_anchor_ok(
                    ref, anchor, _center_of(tr.kps, ref.torso_ratio, tr.box)):
                continue
            if _spread_ratio(tr) > STILL_SPREAD:
                continue

        dsize = ((tr.box[2] - tr.box[0]) + (tr.box[3] - tr.box[1])) * 0.5
        mean = (rsize + dsize) * 0.5
        if mean <= 0.0:
            continue
        d1 = ((tr.cx - lx) ** 2 + (tr.cy - ly) ** 2) ** 0.5
        d2 = ((tr.cx - px) ** 2 + (tr.cy - py) ** 2) ** 0.5
        d = (d1 if d1 < d2 else d2) / mean
        if d > ADOPT_POS_GATE:
            continue
        c = W_POS * d + W_SIZE * (abs(dsize - rsize) / mean)
        if best_c is None or c < best_c:
            best_c = c
            best = tr
    return best


def _primary_cont_ok(tr, det):
    """主角轨迹和这个检测"还是不是同一个人"。

    只看框尺寸——位置交给更严的代价门限。路人走到镜头前时框会突然变大，
    这里直接拒绝，让主角轨迹滑行，而不是把轨迹改接到路人身上（轨迹号
    不变、人已经换了，最难查）。"""
    bx1, by1, bx2, by2 = det[2]
    dsize = ((bx2 - bx1) + (by2 - by1)) * 0.5
    tsize = ((tr.box[2] - tr.box[0]) + (tr.box[3] - tr.box[1])) * 0.5
    mean = (dsize + tsize) * 0.5
    if mean <= 0.0:
        return False
    return abs(dsize - tsize) / mean <= PRIMARY_SIZE_GATE


def _anchor_near(anchor, center, box, gate=PRIMARY_ANCHOR_GATE):
    """检测中心离训练位置 A 是否在归一化半径内（按平均框尺寸归一）。"""
    if anchor is None or center is None:
        return True
    size = ((box[2] - box[0]) + (box[3] - box[1])) * 0.5
    mean = (size + anchor[2]) * 0.5
    if mean <= 0.0:
        return True
    dx = center[0] - anchor[0]
    dy = center[1] - anchor[1]
    return (dx * dx + dy * dy) ** 0.5 / mean <= gate


def _primary_anchor_ok(tr, anchor, center):
    """静止主角的这一帧检测是否还落在训练位置 A 附近。

    center 是按躯干中心约定算出的检测中心（与锚点同一坐标系）。锚点缺失、
    历史样本不足或主角本来就在走动时一律放行——这道闸只用来挡"站着的人
    被同尺寸路人顶替"，不负责管正常移动。"""
    if anchor is None or center is None:
        return True
    if len(tr.xs) < HIST_MIN or not _recently_still(tr):
        return True
    return _anchor_near(anchor, center, tr.box)


def _best_assignment(tracks, dets, ankle_ys, gate, primary_id=None,
                     anchor=None, det_centers=None):
    """给每条轨迹挑一个检测，使总代价最小。返回 [(轨迹下标, 检测下标)]。

    轨迹最多 4 条、检测也很少，直接穷举所有单射，总代价最小的那组就是全局
    最优。原来那种"先来先挑"的贪心会把本该属于第二条轨迹的检测抢走，两人
    交错的时候正是这种情况。

    主角轨迹额外用更严的连续门限（见 PRIMARY_*）：宁可让主角滑行一帧，
    也不把路人接成主角。主角已经滑行时也一样用 0.72——他刚漏了一帧，
    再按普通滑行轨迹收紧到 0.495 只会让他更难回来。"""
    best = [None, 0.0]

    def rec(i, used, acc, total):
        if i == len(tracks):
            if best[0] is None or total < best[1]:
                best[0] = list(acc)
                best[1] = total
            return

        # 后续代价非负，已经不比当前最优更便宜就没必要再展开。
        if best[0] is not None and total >= best[1]:
            return

        tr = tracks[i]
        is_primary = (primary_id is not None and tr.id == primary_id)
        g = gate * PRIMARY_GATE_SCALE if is_primary else _track_gate(tr, gate)

        # 这条轨迹也可以选择这一帧不要（代价按门限算，匹配得上就一定更划算）
        rec(i + 1, used, acc, total + g)
        for k in range(len(dets)):
            if k in used:
                continue
            if is_primary and not _primary_cont_ok(tr, dets[k]):
                continue
            if is_primary and not _primary_anchor_ok(
                    tr, anchor, det_centers[k] if det_centers else None):
                continue
            c = _match_cost(tr, dets[k], ankle_ys[k])
            if c >= g:
                continue
            used.add(k)
            acc.append((i, k))
            rec(i + 1, used, acc, total + c)
            acc.pop()
            used.discard(k)

    rec(0, set(), [], 0.0)
    return best[0] if best[0] is not None else []


def _associate(tracks, dets, kps_list, next_id, alpha, cfg, kps_center,
               reuse=None, ghosts=None, primary_id=None,
               frame_w=None, now_ms=0, ghost_trust=False, anchor=None):
    """把本帧检测关联到已有轨迹上。纯逻辑，不碰硬件，可在 PC 上单测。

    dets 已按面积从大到小排好；cfg = (max_tracks, gate, min_hits, miss_grace)。
    reuse 是冷却完毕、可以复用的旧 ID 列表（可为 None）。
    ghosts 是最近丢掉的人的"记忆"（可为 None），用来决定新轨迹建在谁身上。
    primary_id 是当前主角轨迹号，用于对主角加严连续性门限（可为 None）。
    ghost_trust 为真（单人模式）时，ghost 重捕建出的轨迹直接记满 hits，本帧
    即可上报；主角这一帧没匹配上时还会用他最后的位置当帧重捕。
    返回 (存活轨迹, 达标的轨迹, 下一个可用 ID)。
    规则：
      - 用"预测位置 + 框尺寸 + 脚踝景深"算代价，穷举出全局最优配对
      - 匹配不上的轨迹记一次 miss，超过 miss_grace 才丢弃
      - 未匹配的检测开新轨迹，最多 max_tracks 条，ID 见 _free_id
      - 只有 hits >= min_hits 的轨迹才上报
    """
    max_tracks, gate, min_hits, miss_grace_ms = cfg

    # ghost_hit 只表示"本帧新建的重捕轨迹"。上一帧贴过、但没被选中的轨迹
    # 不能一直带着标记，否则它会在之后的某一帧突然把锁定抢走。
    for tr in tracks:
        tr.ghost_hit = False

    ankle_ys = []
    for d in dets:
        ankle_ys.append(_ankle_y(kps_list[d[1]], d[2]))

    # 穷举配对的规模由检测数决定。只留面积最大的几个：多出来的小框
    # （远处的路人、误检）本来也不该参与锁定，却能成倍放大组合数。
    if len(dets) > MAX_ASSIGN_DETS:
        order = sorted(range(len(dets)), key=lambda k: dets[k][0],
                       reverse=True)[:MAX_ASSIGN_DETS]
        dets = [dets[k] for k in order]
        ankle_ys = [ankle_ys[k] for k in order]

    # 主角的躯干中心（检测侧）提前算好，供"静止主角必须仍在 A 附近"这道闸
    # 使用。用主角自己的肩→胯比例把检测框推成同一个坐标系里的中心；不这样
    # 算，框中心和躯干中心差半个身位，锚点距离会整体偏一个常数。
    primary_tr = None
    if primary_id is not None:
        for tr in tracks:
            if tr.id == primary_id:
                primary_tr = tr
                break
    det_centers = None
    if anchor is not None and primary_tr is not None:
        det_centers = [_center_of(kps_list[d[1]], primary_tr.torso_ratio, d[2])
                       for d in dets]

    pairs = _best_assignment(tracks, dets, ankle_ys, gate, primary_id,
                             anchor, det_centers)
    used = set()
    matched = {}

    for ti, k in pairs:
        used.add(k)
        matched[ti] = k

    alive = []
    for ti in range(len(tracks)):
        tr = tracks[ti]
        if ti not in matched:
            tr.misses += 1
            # 过期按时间算，不按帧数——见 MISS_GRACE_MS 的说明。
            # 用 ticks_diff：ticks_ms 会回绕，直接相减在回绕点会误判过期。
            if utime.ticks_diff(now_ms, tr.last_ms) <= miss_grace_ms:
                alive.append(tr)
            continue

        k = matched[ti]
        tr.misses = 0
        kidx = dets[k][1]
        tr.update(dets[k], kps_list[kidx], None, alpha, now_ms)
        alive.append(tr)

    # 新轨迹建在哪个检测上：默认取面积最大的（最近的人），但如果刚丢掉的
    # 那个人还在这帧里，优先建在他身上——否则前面站个人就把目标换掉了。
    unused = [k for k in range(len(dets)) if k not in used]

    order = unused
    ghost_first = False

    # 主角这一帧还在 tracks 里、但没匹配上：用他最后被看见的位置当帧重捕。
    # 第一次漏检的那一帧主角 misses 还是 0，_ghost_hint 的旧记忆里没有他；
    # 不补这一下就要白等 MIN_HITS 帧，再等 0.9 s 过期和 2 s 重锁，rep 掉 0
    # 且 ID 断档。只在单人模式做（ghost_trust），尺寸门比通用 ghost 更严。
    live_idx = None
    if primary_id is not None:
        for ti in range(len(tracks)):
            if tracks[ti].id == primary_id:
                live_idx = ti
                break
    live_matched = live_idx is not None and live_idx in matched
    live_hint = None

    if ghost_trust and live_idx is not None and not live_matched and unused:
        live_tr = tracks[live_idx]
        lsize = ((live_tr.box[2] - live_tr.box[0])
                 + (live_tr.box[3] - live_tr.box[1])) * 0.5
        px, py = _predict_at(live_tr)
        # 两个假设都比一次，取更小的代价：匀速走动时预测准，急停/原地
        # 转身时最后位置准。只押一个都会在现场丢人。
        last = (live_tr.cx, live_tr.cy, lsize, live_tr.ankle_raw, now_ms)
        pred = (px, py, lsize, live_tr.ankle_raw, now_ms)
        best_k = None
        best_c = None
        for k in unused:
            if not _size_close(lsize, dets[k][2], PRIMARY_SIZE_GATE):
                continue
            # 与直接匹配同一条闸：站着的主角只能回到 A 附近。不加这一条，
            # 直连被挡住的路人马上会从"重捕"这里钻回来。
            dc = (det_centers[k] if det_centers else
                  _center_of(kps_list[dets[k][1]], live_tr.torso_ratio,
                             dets[k][2]))
            if not _primary_anchor_ok(live_tr, anchor, dc):
                continue
            c_last = _ghost_cost(last, dets[k], ankle_ys[k])
            c_pred = _ghost_cost(pred, dets[k], ankle_ys[k])
            c = c_last if c_last < c_pred else c_pred
            if c >= gate:
                continue
            if best_c is None or c < best_c:
                best_c = c
                best_k = k
        if best_k is not None:
            order = [best_k] + [k for k in unused if k != best_k]
            ghost_first = True
            live_hint = live_tr

    # 主角这一帧正常匹配上了：旧记忆一律不用来贴标记。否则旁边的人会被
    # 贴成"主角回来了"，下一帧把锁定抢过去。
    if not ghost_first and not live_matched and ghosts and unused:
        def _ghost_rank(k):
            best = None
            for g in ghosts:
                c = _ghost_cost(g, dets[k], ankle_ys[k])
                if best is None or c < best:
                    best = c
            return best if best is not None else (MATCH_GATE + 1.0)

        ranked = sorted(unused, key=_ghost_rank)
        # 单人模式锚点有效时，只有落在 A 附近的检测才配当"主角回来了"。
        # 主角轨迹已经过期（>0.9 s）时，路人早就走过 A 了；不挡这一下，
        # ghost 记忆会把走过场的人接成主角，锁定再跟着他走。
        near = unused
        if anchor is not None:
            near = [k for k in unused
                    if _anchor_near(
                        anchor,
                        _center_of(kps_list[dets[k][1]], TORSO_DROP_RATIO,
                                   dets[k][2]),
                        dets[k][2])]
        if near:
            first = min(near, key=_ghost_rank)
            if _ghost_rank(first) < gate:
                # 确实像刚才丢的那个人：把轨迹接回他身上，而不是建在最近的人身上
                order = [first] + [k for k in ranked if k != first]
                ghost_first = True

    for k in order:
        if len(alive) >= max_tracks:
            break
        kidx = dets[k][1]
        next_id = _free_id(next_id, alive, reuse)
        tr = _Track(next_id, dets[k], kps_list[kidx], None, now_ms)
        if ghost_first:
            tr.ghost_hit = True
            if ghost_trust:
                # 单人模式的 ghost 只可能来自主角，直接当成"已经看够帧"，
                # 本帧就能接管锁定，不用再等 MIN_HITS 帧。
                tr.hits = min_hits
                if live_hint is not None:
                    # 重捕的是同一个人：把他在丢失前的横向历史接过来。
                    # 不接的话新轨迹样本不足，_is_still 默认放行，静止主角
                    # 的锚点闸就失效——路人正好可以借重捕这一帧把锁定带走。
                    tr.xs = list(live_hint.xs[-HIST_N:])
                    tr.torso_ratio = live_hint.torso_ratio
            ghost_first = False
        if frame_w:
            cx = (tr.box[0] + tr.box[2]) * 0.5
            if cx < EDGE_FRAC * frame_w or cx > (1.0 - EDGE_FRAC) * frame_w:
                tr.edge_born = True
        alive.append(tr)
        next_id += 1

    reported = []
    for tr in alive:
        # 只报"本帧真的看见"的轨迹：正在滑行（misses>0）的那条保留身份但不上报，
        # 否则等于把旧坐标当新数据发给 F407。短暂消失由 F407 的感知超时兜底。
        if tr.misses == 0 and tr.hits >= min_hits:
            reported.append(tr)

    return alive, reported, next_id


# 自定义人体关键点检测业务类
class PersonKeyPointApp(AIBase):
    def __init__(self, kmodel_path, model_input_size, confidence_threshold=0.2, nms_threshold=0.5,
                 rgb88p_size=[1280, 720], display_size=[640, 360], debug_mode=0, uart_id=1, baudrate=115200):
        super().__init__(kmodel_path, model_input_size, rgb88p_size, debug_mode)
        self.kmodel_path = kmodel_path
        self.model_input_size = model_input_size
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.rgb88p_size = [ALIGN_UP(rgb88p_size[0], 16), rgb88p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.debug_mode = debug_mode
        self.uart = UART(uart_id, baudrate=baudrate)
        self.uart_errs = 0        # UART 写失败次数（诊断用，不因单次失败停帧）
        self.last_h_char = None   # 横向上次发送的区域字符（变化才发）
        self.last_v_char = None   # 纵向上次发送的区域字符（变化才发）

        # 分区比例（判区与画线共用）
        self.RATIO_LIST = [0.00, 0.18, 0.32, 0.44, 0.54, 0.66, 0.80, 0.98]
        self.hyst = 0.04          # 滞回余量：跨区需越过"当前区边 ± 0.04"（死区 0.08 画幅）
        self.debounce_n = 3       # 连续 3 帧成立才提交区域切换
        self.ema_alpha = 0.35     # 只给旧字符分区和锚点 A 用的中心 EMA；不参与上报/预测
        self.ema_cx = None        # 平滑后的中心 X / Y
        self.ema_cy = None
        self.miss_cnt = 0         # 连续丢失帧计数
        self.miss_grace_ms = MISS_GRACE_MS   # 滑行多久才丢轨迹（时间制）
        self.miss_notify_frames = MISS_NOTIFY_FRAMES  # 发 '7' 的帧数门槛

        # ---- 行协议（国赛固件）：心跳 + 单目标 ----
        # 旧单字符协议继续发送，F407 两套都认；行协议的意义是"沉默有含义"：
        # 旧协议只在值变化时才发，静止目标等于零流量，断链无法检测。
        self.HEARTBEAT_MS = 100   # 10 Hz 无条件发 ICAN,HB
        self.last_hb_ms = 0
        self.draw_tracks = []     # 本帧要画的人：[(序号, 关键点, 中心点)]，主角排第一

        # ---- 多目标跟踪 ----
        # 原省赛逻辑是"选画面里最大的框"，这会让路人（更近=更大）抢走目标。
        # 现在改成按 IoU 关联的轨迹：ID 单调递增、不复用，靠命中数过滤瞬时误检。
        self.MAX_TRACKS = 3       # 双人模式最多 3 条：两个学员 + 一个路人槽
        self.SINGLE_MAX_TRACKS = 4  # 单人内部跟 4 条：主角 + 3 个路人槽，对外仍只报主角
        self.dual_mode = START_IN_DUAL
        self.max_tracks = self.MAX_TRACKS if self.dual_mode else self.SINGLE_MAX_TRACKS
        self.rx_buf = b""         # F407 下行命令的拼行缓冲
        self.MATCH_GATE = MATCH_GATE   # 匹配代价门限，超过就按新目标处理
        self.MIN_HITS = 3         # 连续命中 3 帧才上报（滤掉一闪而过的误检/路人）
        self.tracks = []          # 当前存活轨迹
        self.next_id = 1          # 下一个可用 ID
        # 退场轨迹的回收池 [(id, 退场时刻)]。不回收的话 ID 会一直涨：跑一段
        # 时间就能到三位数，撞上 F407 的 sat_u8 饱和后两个人会并成一个候选。
        self.retired = []
        self.REUSE_COOLDOWN_MS = 3000   # 必须 > F407 的 ROBOT_PERC_HOLD_MS(2 s)
        # 最近丢掉的人 [(cx, cy, size, ankle_y, t_ms)]，见 GHOST_MS
        self.ghosts = []
        # 单人模式的位置锚点 A = (cx, cy, size, ankle_y)，见 ANCHOR_ALPHA
        self.anchor = None
        self._anchor_cand_id = None   # 正在攒"锚点驻留"的候选
        self._anchor_votes = 0
        self._anchor_miss_ms = 0      # A 附近没人的起始时刻，见 ANCHOR_RELEASE_MS
        self.last_still = -1.0        # 锚点候选的横向范围，HUD 用
        self._primary_id = None   # 当前主角 ID（最早锁定的那条）
        self._primary_ref = None  # 主角轨迹对象；ID 会回收，不能只按 ID 认人
        self._second_id = None    # 双人模式第二人 ID（入册制，走动也不换）
        self._second_ref = None   # 第二人轨迹对象，同 _primary_ref
        self._relock_ms = 0       # 锁定轨迹死亡后、连续有候选的起始时刻
        self.last_lock = "-"      # HUD：本帧锁定的来源 S/G/A/F
        self.osd_enable = SHOW_OSD  # 顶层开关：关掉后 LCD 画面不再刷新，仅用于比赛/测帧率
        # HUD 诊断用：本帧检测数 / 上报数。看不到骨架时靠这两个数字区分
        # "模型没检出" 和 "检出了但被关联逻辑滤掉"。
        self.last_det = 0
        self.last_rep = 0
        self.last_sent = []       # 本帧真正上报的人，下标 +1 就是画面上的编号
        self.frame_count = 0      # 低频 gc 用，不在每帧回收

        # 横向 '0'~'6'：已提交下标 / 候选下标 / 候选帧数
        self.last_h_idx = None
        self.cand_h_idx = None
        self.cand_h_cnt = 0
        # 纵向 'a'~'g'：同上
        self.last_v_idx = None
        self.cand_v_idx = None
        self.cand_v_cnt = 0

        self.SKELETON = [(16, 14), (14, 12), (17, 15), (15, 13), (12, 13), (6, 12), (7, 13), (6, 7), (6, 8),
                         (7, 9), (8, 10), (9, 11), (2, 3), (1, 2), (1, 3), (2, 4), (3, 5), (4, 6), (5, 7)]
        self.LIMB_COLORS = [(255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255),
                            (255, 255, 51, 255), (255, 255, 51, 255), (255, 255, 51, 255), (255, 255, 128, 0),
                            (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0),
                            (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0),
                            (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0)]
        self.KPS_COLORS = [(255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0), (255, 0, 255, 0),
                           (255, 0, 255, 0), (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0),
                           (255, 255, 128, 0), (255, 255, 128, 0), (255, 255, 128, 0), (255, 51, 153, 255),
                           (255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255), (255, 51, 153, 255),
                           (255, 51, 153, 255)]
        self.ai2d = Ai2d(debug_mode)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)

        # 6 条纵向分区横线：同色系（红色）渐变，上暗下亮（ARGB 格式：A,R,G,B）
        self.HLINE_COLORS = [(255, 60, 0, 0), (255, 100, 0, 0), (255, 140, 0, 0),
                             (255, 180, 0, 0), (255, 215, 0, 0), (255, 255, 0, 0)]

        # 第 1/2 个人沿用上面那套配色，第三人起改用灰蓝，避免和主角抢注意力
        self.MUTED_LIMB = (255, 110, 140, 170)
        self.MUTED_KP = (255, 110, 140, 170)
        self.LABEL_COLOR = (255, 255, 255, 0)     # 中心点上的编号：青色

    def config_preprocess(self, input_image_size=None):
        with ScopedTiming("set preprocess config", self.debug_mode > 0):
            ai2d_input_size = input_image_size if input_image_size else self.rgb88p_size
            top, bottom, left, right = self.get_padding_param()
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right], 0, [0, 0, 0])
            self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.ai2d.build([1, 3, ai2d_input_size[1], ai2d_input_size[0]],
                            [1, 3, self.model_input_size[1], self.model_input_size[0]])

    def postprocess(self, result):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            res = aidemo.person_kp_postprocess(
                result[0],
                [self.rgb88p_size[1], self.rgb88p_size[0]],
                self.model_input_size,
                self.confidence_threshold,
                self.nms_threshold
            )
            return res

    def _kps_center(self, kps_list):
        """人物躯干中心 B：四点均值；胯出画时由肩线下推；脸不参与。"""
        return _center_of(kps_list)

    @staticmethod
    def _sort_dets(d):
        """按面积从大到小插入排序（检测数很少，不值得用 sort(key=)）"""
        n = len(d)
        for i in range(1, n):
            k = i
            while k > 0 and d[k][0] > d[k - 1][0]:
                d[k], d[k - 1] = d[k - 1], d[k]
                k -= 1

    def _reusable_ids(self, now_ms):
        """冷却完毕、可以重新发放的旧 ID，从小到大。

        冷却时长必须大于 F407 的候选保持窗口，否则新人会继承旧人的状态。
        ★ 同一个 ID 可能被多次退场（新人用完又丢）。按**最近一次**退场
        时间算冷却，不能拿池子里更早的那条记录——否则刚发出去两帧的号
        会被立刻再发给第三个人。"""
        newest = {}
        for tid, t in self.retired:
            prev = newest.get(tid)
            if prev is None or utime.ticks_diff(t, prev) > 0:
                newest[tid] = t

        out = []
        for tid, t in newest.items():
            if utime.ticks_diff(now_ms, t) >= self.REUSE_COOLDOWN_MS:
                out.append(tid)
        out.sort()
        return out

    def _retire(self, tid, now_ms):
        """把刚退场的轨迹放进回收池。池子上限 8 条就够（同时在跟踪的最多 2 条）。

        同一 ID 只保留最新一条退场记录，避免旧记录让冷却提前到期。"""
        self.retired = [(x, y) for (x, y) in self.retired if x != tid]
        self.retired.append((tid, now_ms))
        if len(self.retired) > 8:
            del self.retired[0]

    def _update_anchor(self, tr):
        """用主角当前的位置刷新 A。只有主角被真的检出时才更新——
        被挡住的时候 A 要停在原地，那正是"他应该还在那儿"的意思。"""
        size = ((tr.box[2] - tr.box[0]) + (tr.box[3] - tr.box[1])) * 0.5
        if self.anchor is None:
            self.anchor = (tr.ema_cx, tr.ema_cy, size, tr.ankle_y)
            return

        if not _recently_still(tr):
            # 走动中：A 直接贴到当前位置。慢 EMA 会落后几个身位，等主角停下
            # 后这个滞后反而会把"停在 A 附近的主角"判成离开锚点的路人。
            self.anchor = (tr.cx, tr.cy, size, tr.ankle_y)
            return

        a = ANCHOR_ALPHA
        self.anchor = (a * tr.ema_cx + (1.0 - a) * self.anchor[0],
                       a * tr.ema_cy + (1.0 - a) * self.anchor[1],
                       a * size + (1.0 - a) * self.anchor[2],
                       a * tr.ankle_y + (1.0 - a) * self.anchor[3])

    def _ghost_hint(self):
        """传给 _associate 的记忆列表：只来自已经丢弃的轨迹。

        正在滑行、这一帧也接不上的主角由 _associate 自己用对象身份补进
        重捕候选（见那里的 live memory），不用在这里猜 misses。

        两种模式都只放锁定主角的记忆：路人的记忆如果也参与"建轨迹优先找他"，
        主角一丢就可能把轨迹建在路人身上，再借 ghost 把锁定抢过去（双人
        模式下还会让第三人借着旧 ID 混进上报列表）。"""
        return list(self.ghosts)

    def _remember_lost(self, tr, now_ms):
        """记下刚丢掉的人长什么样、在哪。

        单人不会让新轨迹直接顶掉主角，双人也一样：内部虽然有路人槽，但对外只认
        主角 / 入册的第二人。有了这份记忆，主角丢失后重建的轨迹能优先接回他。

        只记锁定主角：路人的"记忆"没有用处，反而会在主角丢失后被当成
        重锁的依据（双人里还会让第三人借着旧 ID 混进上报列表）。"""
        if tr is not self._primary_ref:
            return
        self.ghosts.append(_ghost_of(tr, now_ms))
        if len(self.ghosts) > 4:
            del self.ghosts[0]

    # ---------------- F407 下行命令（模式 / 换人） ----------------

    def _poll_commands(self, now_ms):
        """非阻塞读 F407 发来的命令。每帧调一次，没数据就立刻返回。"""
        n = self.uart.any()
        if not n:
            return
        try:
            data = self.uart.read(n)
        except Exception:
            return
        if not data:
            return

        self.rx_buf += data
        while True:
            i = self.rx_buf.find(b"\n")
            if i < 0:
                break
            line = self.rx_buf[:i]
            self.rx_buf = self.rx_buf[i + 1:]
            self._handle_command_line(line, now_ms)

        if len(self.rx_buf) > 128:      # 收到半截垃圾行，别一直攒着
            self.rx_buf = b""

    def _handle_command_line(self, line, now_ms):
        try:
            text = line.decode().strip("\r")
        except Exception:
            return
        if len(text) < 9 or not text.startswith("ICAN,"):
            return

        star = text.rfind("*")
        if star < 0 or len(text) < star + 3:
            return
        body = text[:star]
        if "{:02X}".format(self._xor_sum(body)) != text[star + 1:star + 3].upper():
            return

        if body == "ICAN,MD,0":
            self._set_mode(False, now_ms)
        elif body == "ICAN,MD,1":
            self._set_mode(True, now_ms)
        elif body == "ICAN,SW":
            self._switch_target(now_ms)

    def _set_mode(self, dual, now_ms):
        """单人 / 双人。

        两种模式内部都留路人槽位：单人有 4 个槽（主角 + 3 个路人），双人有 3 个
        （两个学员 + 1 个路人）；对外单人就报主角 1 个，双人报 2 个。

        为什么不把单人做成"只跟 1 条轨迹"：槽位只有一个时，目标被挡住超过滑行
        窗口、而画面里恰好站着别人，那个后来者就占住了唯一的槽位——目标回来
        也拿不回去。多留几条轨迹是唯一能守住身份的办法，代价只是一点内存。"""
        if self.dual_mode == dual:
            return

        self.dual_mode = dual
        self.max_tracks = self.MAX_TRACKS if dual else self.SINGLE_MAX_TRACKS
        self.anchor = None        # 换模式等于换口径，旧锚点不再有意义
        self._anchor_cand_id = None
        self._anchor_votes = 0
        self._anchor_miss_ms = 0
        self._relock_ms = 0
        self._second_id = None
        self._second_ref = None

        self._reset_axis_state()
        self._log("模式切换：" + ("双人" if dual else "单人"))

    def _switch_target(self, now_ms):
        """"换人"：两种模式都是重新捕获。

        丢掉当前所有轨迹，下一帧按面积从大到小重新建：单人取最大的 1 个，
        双人取最大的 2 个（面积大 = 离相机近）。新主角一律从零开始攒 hits，
        不继承旧的驻留——这正是"换人"和"轮流"的区别。

        （"轮流"走的是另一条路：不丢轨迹，只在两条轨迹之间挪主角指针，
        已经攒够的驻留保留，下一球立刻可发。）"""
        for tr in self.tracks:
            self._retire(tr.id, now_ms)
        self.tracks = []
        self.ghosts = []          # 换人是"真的重新挑人"，别把旧目标接回来
        self.anchor = None
        self._anchor_cand_id = None
        self._anchor_votes = 0
        self._anchor_miss_ms = 0
        self._primary_id = None
        self._primary_ref = None
        self._second_id = None
        self._second_ref = None
        self._relock_ms = 0
        self._reset_axis_state()
        self._log("换人：重新捕获")

    def _reset_axis_state(self):
        """清空单字符分区的提交状态（换主角或真正丢目标时调用）。
        同时把 last_*_char 清掉，让新的主角能立刻发一次字符。"""
        self.last_h_idx = None
        self.cand_h_idx = None
        self.cand_h_cnt = 0
        self.last_v_idx = None
        self.cand_v_idx = None
        self.cand_v_cnt = 0
        self.last_h_char = None
        self.last_v_char = None

    def _raw_region(self, ratio):
        """无滞回原始判区：返回 0~6（>=0.98 按最右/下区域）"""
        for i in range(7):
            if self.RATIO_LIST[i] <= ratio < self.RATIO_LIST[i + 1]:
                return i
        return 6

    def _region_hyst(self, ratio, cur):
        """带滞回判区：跨区必须越过'当前区边 ± hyst'（首次 cur=None 直接取原始区域）"""
        rl, h = self.RATIO_LIST, self.hyst
        raw = self._raw_region(ratio)
        if cur is None:                       # 首次捕获：立即用原始区域
            return raw
        if raw > cur:                         # 想往右/下跳：越过当前区下边+余量才认
            return raw if ratio >= rl[cur + 1] + h else cur
        if raw < cur:                         # 想往左/上跳：低于当前区上边-余量才认
            return raw if ratio < rl[cur] - h else cur
        return cur

    def _log(self, msg):
        """调试输出。默认关：CanMV 的 print 走 REPL，每帧打一行会明显掉帧。"""
        if self.debug_mode:
            print(msg)

    def _update_axis(self, axis, target_idx):
        """3 帧防抖 + 提交发送（变化才发）；axis: 'h' 横向 / 'v' 纵向"""
        if axis == 'h':
            last, pend, cnt = self.last_h_idx, self.cand_h_idx, self.cand_h_cnt
        else:
            last, pend, cnt = self.last_v_idx, self.cand_v_idx, self.cand_v_cnt

        send_idx = None
        if last is None:                      # 首次捕获：立即提交（不防抖）
            last = target_idx
            pend, cnt = None, 0
            send_idx = target_idx
        elif target_idx == last:              # 仍在已提交区：清候选
            pend, cnt = None, 0
        else:                                 # 累计候选帧数
            if target_idx == pend:
                cnt += 1
            else:
                pend, cnt = target_idx, 1
            if cnt >= self.debounce_n:        # 连续 N 帧成立 → 提交
                last = target_idx
                pend, cnt = None, 0
                send_idx = target_idx

        if axis == 'h':
            self.last_h_idx, self.cand_h_idx, self.cand_h_cnt = last, pend, cnt
            if send_idx is not None:
                send_data = str(send_idx)
                if send_data != self.last_h_char:
                    if self._uart_write(send_data):
                        self.last_h_char = send_data
                        self._log("已通过UART1发送字符: " + send_data)
        else:
            self.last_v_idx, self.cand_v_idx, self.cand_v_cnt = last, pend, cnt
            if send_idx is not None:
                send_data = chr(ord('a') + send_idx)
                if send_data != self.last_v_char:
                    if self._uart_write(send_data):
                        self.last_v_char = send_data
                        self._log("已通过UART1发送纵向字符: " + send_data)

    def _handle_miss(self):
        """连续 miss_grace 帧没有任何"可上报"目标时：发一次 '7'、复位分区状态。

        **不要在这里清 self.tracks**。轨迹过期由 _associate() 的 miss_grace
        负责，两份状态各清一次会把刚建好、下一帧就能接上的轨迹提前扔掉。
        实测表现就是 HUD 上 det=1 却 trk=0，来回震荡，永远攒不满 MIN_HITS。

        **也不要在这里清 _primary_id**。这里只代表"这一帧没人可上报"，几帧
        没人很正常（路人挡一下）。清锁会让下一个被上报的人直接走首次锁定——
        路人最容易在这一步上位。锁的生命周期由 _reacquire_due 的超时计时、
        ghost 和锚点共同决定。"""
        self.miss_cnt += 1
        if self.miss_cnt < self.miss_notify_frames:
            return

        if "7" != self.last_h_char:
            if self._uart_write("7"):
                self._log("已通过UART1发送字符: 7")
                self.last_h_char = "7"     # 写成功才记，失败下一帧重试

        self._reset_axis_state()
        self._log("无目标")

    # ---------------- 行协议：ICAN,HB / ICAN,TK ----------------

    @staticmethod
    def _xor_sum(s):
        c = 0
        for ch in s:
            c ^= ord(ch) & 0xFF
        return c

    def _uart_write(self, data):
        """UART 写保护。一次写失败不能让整帧业务逻辑崩掉，也不能静默。"""
        try:
            self.uart.write(data)
            return True
        except Exception as exc:
            self.uart_errs += 1
            if self.uart_errs <= 5 or (self.uart_errs % UART_ERR_LOG_EVERY) == 0:
                print("uart write err #{}: {}".format(self.uart_errs, exc))
            return False

    def _send_line(self, body):
        """body 不含 '*' 与校验；实际输出 body*HH\\n（HH 为 body 的异或，两位十六进制）"""
        self._uart_write("{:s}*{:02X}\n".format(body, self._xor_sum(body)))

    def _send_heartbeat(self, now_ms):
        if utime.ticks_diff(now_ms, self.last_hb_ms) >= self.HEARTBEAT_MS:
            self.last_hb_ms = now_ms
            self._send_line("ICAN,HB")

    def _send_track(self, tracks, w, h):
        """多目标上报：ICAN,TK,<n>,<id>,<hits>,<u>,<v>,<area>,<conf> 重复 n 次。
        u/v/area 用千分整数，两端都不需要浮点解析。
        conf 恒为 0：person_kp_postprocess 只给框和关键点、不输出置信度，
        这里 0 表示"未上报"，不要当成"置信度为 0"使用。

        ★ 中心报 tr.cx/tr.cy（本帧原始中心），不报 ema_cx/ema_cy。
        EMA 只留给分区字符和锚点；再串一级滤波，F407 的卡尔曼就只能
        追一个晚两三帧的位置，云台会明显慢半拍。"""
        body = "ICAN,TK," + str(len(tracks))
        for tr in tracks:
            u = min(1000, max(0, int(tr.cx * 1000 / w)))
            v = min(1000, max(0, int(tr.cy * 1000 / h)))
            a = min(1000, max(0, int(tr.area * 1000 / (w * h))))
            body += ",{},{},{},{},{},0".format(tr.id, tr.hits, u, v, a)
        self._send_line(body)

    # ---------------- 业务逻辑（与绘图解耦） ----------------

    def update(self, res, now_ms):
        """每帧的业务逻辑：心跳、目标选择、判区、UART 输出。
        必须和 draw_result 分开——原来这些都写在 draw_result 里，
        关掉 OSD 就等于关掉识别。"""
        self._poll_commands(now_ms)
        self._send_heartbeat(now_ms)

        # 没有人时也走完整流程：_associate() 用空的检测列表给所有轨迹记一次
        # miss，过期统一由它的 miss_grace 管。以前这里直接 return，轨迹的
        # misses 不会累加，过期就只能靠 _handle_miss 里那份计数，两套状态
        # 各自为政，正是"det=1 却 trk=0"来回震荡的来源。
        boxes = res[0] if res[0] else []
        kps_list = res[1] if res[1] else []
        self.last_det = len(boxes)

        # 1) 收集本帧检测，按面积从大到小排（只是关联顺序，不再用"最大框"
        #    决定目标——那正是路人抢锁的根源）
        dets = []
        for i in range(len(boxes)):
            x1, y1, x2, y2 = boxes[i]
            dets.append([(x2 - x1) * (y2 - y1), i, (x1, y1, x2, y2)])
        self._sort_dets(dets)

        # 2) 关联 / 新建 / 过滤。纯逻辑在模块级 _associate() 里，PC 上可单测
        prev = [(tr.id, tr) for tr in self.tracks]
        self.ghosts = [g for g in self.ghosts
                       if utime.ticks_diff(now_ms, g[4]) <= GHOST_MS]
        # ghost 记忆两种模式都用：单人只在锁定主角丢失时才允许接管锁定，
        # 具体判定在 _pick_primary 里（主角可见时 ghost 永远排在后面）。
        ghost_hint = self._ghost_hint()

        self.tracks, reported, self.next_id = _associate(
            self.tracks, dets, kps_list, self.next_id, self.ema_alpha,
            (self.max_tracks, self.MATCH_GATE,
             self.MIN_HITS, self.miss_grace_ms),
            self._kps_center, self._reusable_ids(now_ms), ghost_hint,
            # 主角轨迹用更严的连续性门限：尺寸突然变大/变近的检测（路人
            # 贴镜头、遮挡者）宁可不匹配，让主角轨迹滑行，也不要换人。
            primary_id=self._primary_id,
            frame_w=self.rgb88p_size[0], now_ms=now_ms,
            # 单人的 ghost 只来自锁定主角，重捕本帧即可上报接管。
            ghost_trust=(not self.dual_mode),
            # 静止主角的检测必须落在训练位置 A 附近（见 PRIMARY_ANCHOR_GATE）。
            anchor=(None if self.dual_mode else self.anchor))

        # 刚退场的进回收池，同时留一份"记忆"——下次建轨迹时优先找他。
        # 必须放在重锁判断之前：它要用还指向死轨迹的 _primary_ref 来判断
        # "丢的是不是主角"。
        alive_ids = [tr.id for tr in self.tracks]
        for tid, tr in prev:
            if tid not in alive_ids:
                self._retire(tid, now_ms)
                self._remember_lost(tr, now_ms)
        self.retired = [(i, t) for (i, t) in self.retired if i not in alive_ids]

        # 锁定轨迹确认死亡（不是滑行，是整个对象被丢了）：画面里连续有人
        # 可上报满 PRIMARY_RELOCK_MS 才允许重锁。没有这道超时，单人模式在
        # "主角走了、画面里只剩别人"时会按 hold 永远沉默——那正是现场
        # "路人过后一直不出目标"的来源。反过来，超时前绝不上位。
        current_dead = False
        has_lock = (self._primary_ref is not None) or (self._primary_id is not None)
        if has_lock:
            current_dead = not _lock_alive(self._primary_ref, self.tracks)
            # 双人：第一人真的走了、第二人本帧还看得见 → 直接把第二人提为
            # 第一人。身份连续，不需要 2 s 静默，也不会把路人捡成新主角。
            if current_dead and self.dual_mode and self._second_id is not None:
                promoted = None
                for tr in self.tracks:
                    if tr is self._second_ref or tr.id == self._second_id:
                        if tr.misses == 0:
                            promoted = tr
                        break
                if promoted is not None:
                    self._primary_id = promoted.id
                    self._primary_ref = promoted
                    self._second_id = None
                    self._second_ref = None
                    self.anchor = None
                    self._relock_ms = 0
                    current_dead = False
                    self._reset_axis_state()
                    self._log("主角离场，第二人接替")
            due, self._relock_ms = _reacquire_due(
                not current_dead, len(reported) > 0,
                self._relock_ms, now_ms, PRIMARY_RELOCK_MS)
        else:
            due = False
            self._relock_ms = 0
        if due:
            # 重新捕获意味着"之前那套身份都不要了"。第二人必须一起清：
            # 他可能只是滑行中的旧入册，留着会让下一帧的 _pick_second
            # 把一个已经不作数的人当成新主角的搭档。
            if self._second_id is not None:
                self._log("锁定超时，第二人同时出册 #{}".format(self._second_id))
            self._second_id = None
            self._second_ref = None
            self._primary_id = None
            self._primary_ref = None
            self.anchor = None
            self._anchor_cand_id = None
            self._anchor_votes = 0
            self._anchor_miss_ms = 0
            self.ghosts = []          # 重新捕获：不要把旧目标的记忆接回来
            self._reset_axis_state()
            current_dead = False
            self._log("锁定超时，重新捕获")

        # 第二人轨迹已死：清空入册，允许重新挑一个在场够久的。
        # 只是漏检（轨迹还在滑行）不算死，入册必须保留。
        prev_second_id = self._second_id
        self._second_id, self._second_ref = _second_registered(
            self._second_id, self._second_ref, self.tracks)
        if prev_second_id is not None and self._second_id is None:
            self._log("第二人出册 #{}".format(prev_second_id))

        # 锚点失效释放：长时间没人在 A 附近，说明主角已经换了人或走了。
        # 只释放锚点本身，不清 _primary_id——清锁由上面的超时计时负责，
        # 两处各自清一次会把刚重新锁上的身份又打掉。
        if (self.anchor is not None) and (not self.dual_mode):
            near = False
            for tr in reported:
                if _anchor_cost(self.anchor, tr.box, tr.ankle_y) < ANCHOR_GATE:
                    near = True
                    break

            if near:
                self._anchor_miss_ms = 0
            elif self._anchor_miss_ms == 0:
                self._anchor_miss_ms = now_ms
            elif utime.ticks_diff(now_ms, self._anchor_miss_ms) >= ANCHOR_RELEASE_MS:
                self.anchor = None
                self._anchor_cand_id = None
                self._anchor_votes = 0
                self._anchor_miss_ms = 0
                self._log("锚点失效，重新捕获")

        if not reported:
            self.last_rep = 0
            self.last_sent = []
            self.draw_tracks = []
            self.last_lock = "S"
            self._handle_miss()
            return

        self.last_rep = len(reported)
        self.miss_cnt = 0

        # 3) 主角锁定（规则见 _pick_primary）。换人时才复位分区状态，
        #    让新的主角立刻提交一次字符。
        # 锁定的人一旦确立就不自动换：哪怕他这一帧漏检（还在滑行窗口里），
        # 也不会因为画面里还有别人就把锁定交出去。只有他回来（ghost_hit）、
        # 轨迹确认死亡后重锁超时，或操作员换人，才会变。
        hold = self._primary_id is not None
        anchor = None if self.dual_mode else self.anchor

        # 锚点驻留计票：同一个 id 连续多少帧落在 A 附近。
        # 换人、没人靠近 A 都要清零——驻留是"一直在那儿"的意思。
        eligible = None
        if anchor is not None:
            cand = None
            cand_c = None
            for tr in reported:
                if tr.edge_born:
                    continue          # 从画面边缘进来的，是路过的
                c = _anchor_cost(anchor, tr.box, tr.ankle_y)
                if c >= ANCHOR_GATE:
                    continue
                if cand_c is None or c < cand_c:
                    cand_c = c
                    cand = tr

            if cand is None:
                self._anchor_cand_id = None
                self._anchor_votes = 0
                self.last_still = -1.0
            else:
                self.last_still = _spread_ratio(cand)
                if cand.id == self._anchor_cand_id:
                    self._anchor_votes += 1
                else:
                    self._anchor_cand_id = cand.id
                    self._anchor_votes = 1
                if self._anchor_votes >= ANCHOR_DWELL and _is_still(cand):
                    eligible = cand.id

        prev_pid = self._primary_id
        # 单人：主角还在滑行时，允许接管画面里已经达标的同一个人。
        # 双人绝不接管——第二人不能被提成第一人。
        adopt_ref = None if self.dual_mode else self._primary_ref
        primary, new_id = _pick_primary(self.tracks, reported,
                                        prev_pid, hold, anchor,
                                        eligible, current_dead, True,
                                        adopt_ref)
        if primary is None:
            # 主角在这一帧没有可上报的轨迹。
            if self.dual_mode and current_dead:
                # 主角轨迹真的没了：已入册的第二人单独接替一帧。
                # 主角只是滑行时绝不能走这里——把第二人单独发出去，F407
                # 会把"唯一目标"当成瞄准对象，云台甩过去；主角回来又甩
                # 回来。现场看到的"乱切、只瞄一个人"就这么来的。
                second = _pick_second(reported, None, self._second_id,
                                      now_ms, self.rgb88p_size[0])
                if second is not None:
                    self._second_id = second.id
                    self._second_ref = second
                    self.last_sent = [second]
                    self.last_rep = 1
                    self.draw_tracks = [(1, second.kps,
                                         (second.cx, second.cy))]
                    self.last_lock = "K"
                    self._send_track([second], self.rgb88p_size[0],
                                     self.rgb88p_size[1])
                    return
            # 宁可不发球也不打错人。双人主角滑行时用 H 表示"主动保持"，
            # F407 会维持上一次瞄准，不要和 S（真没目标）混为一谈。
            self.last_rep = 0
            self.last_sent = []
            self.draw_tracks = []
            self.last_lock = ("H" if (self.dual_mode and not current_dead)
                              else "S")
            return
        new_id = _take_over_id(self.tracks, primary,
                               self._primary_ref, prev_pid)
        if new_id != self._primary_id:
            self._primary_id = new_id
            self._reset_axis_state()
        self._primary_ref = primary
        if primary.ghost_hit:
            self.last_lock = "G"
        elif prev_pid is not None and primary.id == prev_pid:
            self.last_lock = "K"      # 主角这一帧还看得见，原样保留
        elif anchor is not None and _anchor_cost(anchor, primary.box,
                                                  primary.ankle_y) < ANCHOR_GATE:
            self.last_lock = "A"
        else:
            self.last_lock = "F"

        cx = primary.ema_cx
        cy = primary.ema_cy
        w = self.rgb88p_size[0]
        h = self.rgb88p_size[1]
        tx = self._region_hyst(cx / w, self.last_h_idx)
        ty = self._region_hyst(cy / h, self.last_v_idx)
        self._update_axis('h', tx)
        self._update_axis('v', ty)
        self._log("主角{} 中心X:{:.0f}({:.2f})→{} 中心Y:{:.0f}({:.2f})→{} 轨迹{}".format(
            primary.id, cx, cx / w, self.last_h_idx,
            cy, cy / h, self.last_v_idx, len(reported)))

        if primary.ghost_hit:
            primary.ghost_hit = False    # 记忆只用来把锁定抢回来一次

        # 单人模式：主角被真正看见时才刷新位置锚点 A。他被挡住的时候 A
        # 要停在原地——那正是"他应该还在那儿"的意思。
        if not self.dual_mode:
            self._update_anchor(primary)

        # 4) 画与上报。
        #    单人模式内部跟 4 条是为了守住身份，对外仍然是单目标：画面上只有
        #    主角一副骨架，只上报 1 个目标。双人才画两个、最多报 2 个；
        #    第三个人永远不上报，F407 的轮转只在两个稳定 ID 之间走。
        sent = [primary]
        # 画面上的点必须是发出去的中心（原始 cx/cy），不是给旧协议字符用的
        # EMA；否则 HUD 和 F407 实际收到的 v 对不上，台上没法判断。
        self.draw_tracks = [(1, primary.kps, (primary.cx, primary.cy))]

        if self.dual_mode:
            prev_second = self._second_id
            second = _pick_second(reported, primary.id, self._second_id,
                                  now_ms, w)
            if second is not None:
                self._second_id = second.id
                self._second_ref = second
                if prev_second is None:
                    self._log("第二人入册 #{}".format(second.id))
                sent.append(second)
                self.draw_tracks.append((2, second.kps,
                                         (second.cx, second.cy)))
            # second 为 None 多是一帧漏检（reported 只收 misses==0 的轨迹）。
            # 入册不在这里清：等他回来还是同一个人；轨迹真的死亡由上面
            # "第二人轨迹已死"那段负责清。以前这里一 miss 就清，第二人身份
            # 每掉一帧就重建一次，双人模式因此锁不住两个人。

        self.last_sent = sent
        self.last_rep = len(sent)
        self._send_track(sent, w, h)

    def _draw_hud(self, pl):
        """左上角画一行诊断数字。

        det = 模型这一帧检出几个人；trk = 存活轨迹数；rep = 达上报条件的人数。
        det=0         → 模型根本没检出（离太近/背光/模型或输入尺寸不对）
        det>0 rep=0  → 检出了但关联没过（IoU 门限太高、hits 还没到 3）
        rep>0         → 该画骨架了，没画就是别的问题
        draw_string_advanced 在不同 CanMV 版本上签名不同，_draw_label 会降级，
        绝不能因为一行诊断把整个 OSD 打断。"""
        # 编号是人物序号（1 = 主角，2 = 第二人），# 后面是内部轨迹号。
        # 现场排查双人问题时必须看内部号：两人对穿换号时屏幕上的 1/2
        # 不变，但 # 会跳。
        parts = []
        names = []
        for i in range(len(self.last_sent)):
            tr = self.last_sent[i]
            names.append(str(i + 1))
            # @ 后面是这一帧实际上报的中心 y（原始值）：蹲低/站起时看它
            # 有没有跟着变，比看画面里的点更直接。
            parts.append("{}:#{} {}/{}@{}".format(i + 1, tr.id, tr.hits,
                                                  tr.misses, int(tr.cy)))

        # 沉默时把滑行中的主角显示出来：c=1 只是闪一下，c 一直涨到 18
        # 说明整段 0.9 s 都没接上，和"模型没检出"要分开查。
        if (not self.last_sent and self._primary_ref is not None
                and self._primary_ref in self.tracks):
            parts.append("c={}".format(self._primary_ref.misses))

        # 单人是 "1"，双人是 "1,2"，沉默时是 "-"
        pid = ",".join(names) if names else "-"

        self._draw_label(
            pl, 8, 8,
            "det={} trk={} rep={} id={} md={} lk={} gh={} s={:.2f} | {}".format(
                self.last_det, len(self.tracks), self.last_rep,
                pid, "D" if self.dual_mode else "S",
                self.last_lock, len(self.ghosts),
                self.last_still, " ".join(parts)),
            (255, 255, 255, 0), 24)

    # ---------------- 绘图 ----------------

    def draw_result(self, pl):
        if not self.osd_enable:
            return
        with ScopedTiming("draw osd", self.debug_mode > 0):
            pl.osd_img.clear()
            disp_w = self.display_size[0]
            disp_h = self.display_size[1]
            scale_x = disp_w / self.rgb88p_size[0]
            scale_y = disp_h / self.rgb88p_size[1]

            self._draw_hud(pl)

            ratio_list = self.RATIO_LIST
            for i in range(1, 7):
                line_x = int(ratio_list[i] * disp_w)
                pl.osd_img.draw_line(line_x, 0, line_x, disp_h, (255, 255, 255, 255), 2)   # 白色竖线：横向分区

            for i in range(1, 7):
                line_y = int(ratio_list[i] * disp_h)
                pl.osd_img.draw_line(0, line_y, disp_w, line_y, self.HLINE_COLORS[i - 1], 2)   # 彩色横线：纵向分区

            for rank, kps, center in self.draw_tracks:
                if rank <= 2:
                    limb_colors = self.LIMB_COLORS
                    kp_color = (255, 0, 255, 255)
                    label_color = self.LABEL_COLOR
                else:
                    limb_colors = self.MUTED_LIMB
                    kp_color = self.MUTED_KP
                    label_color = self.MUTED_KP
                self._draw_person(pl, kps, center, str(rank),
                                  limb_colors, kp_color, label_color,
                                  scale_x, scale_y)

    def _draw_person(self, pl, kps, center, label, limb_colors, kp_color,
                     label_color, scale_x, scale_y):
        """画一个人：骨架 + 关键点 + 中心点，中心点旁边标上编号。

        kps 长度不足时直接跳过——画多人的时候，一个人的异常数据不能把整帧
        的 OSD 打断。"""
        # 关键点个数是 17（COCO），别拿 len(self.SKELETON) 去比——那是连线条数
        # 19，永远不成立，会把骨架和关键点全跳过，画面上只剩一个中心点。
        if _kps_ok(kps):
            for k in range(len(self.SKELETON)):
                pt1 = self.SKELETON[k][0] - 1
                pt2 = self.SKELETON[k][1] - 1
                x1, y1, s1 = kps[pt1]
                x2, y2, s2 = kps[pt2]
                if s1 >= KP_SCORE_MIN and s2 >= KP_SCORE_MIN:
                    pl.osd_img.draw_line(int(x1 * scale_x), int(y1 * scale_y),
                                         int(x2 * scale_x), int(y2 * scale_y),
                                         limb_colors[k], 2)
            for kp in kps:
                x, y, s = kp
                if s >= KP_SCORE_MIN:
                    pl.osd_img.draw_circle(int(x * scale_x), int(y * scale_y),
                                           4, kp_color, 3)

        if center is None:
            return

        cx = int(center[0] * scale_x)
        cy = int(center[1] * scale_y)
        pl.osd_img.draw_circle(cx, cy, 6, label_color, 5)
        self._draw_label(pl, cx + 10, cy - 34, label, label_color)

    def _draw_label(self, pl, x, y, text, color, size=32):
        """在画面上写字。

        CanMV 各版本的接口不一样：新的有 draw_string_advanced(x,y,size,str,
        color=)，老的只有 draw_string(x,y,str,color,scale)。按可用性依次降级，
        两个都不可用就不写——绝不能因为一行字把整帧 OSD 打断（那样连骨架都
        看不见，反而更难查）。"""
        try:
            pl.osd_img.draw_string_advanced(x, y, size, text, color=color)
            return
        except Exception:
            pass

        try:
            pl.osd_img.draw_string(x, y, text, color, max(1, size // 16))
        except Exception:
            pass

    def get_padding_param(self):
        dst_w = self.model_input_size[0]
        dst_h = self.model_input_size[1]
        src_w = self.rgb88p_size[0]
        src_h = self.rgb88p_size[1]
        scale_w = dst_w / src_w
        scale_h = dst_h / src_h
        scale = scale_w if scale_w < scale_h else scale_h
        new_w = int(src_w * scale)
        new_h = int(src_h * scale)
        pad_w = dst_w - new_w
        pad_h = dst_h - new_h
        top = int(pad_h / 2 - 0.1)
        bottom = int(pad_h / 2 + 0.1)
        left = int(pad_w / 2 - 0.1)
        right = int(pad_w / 2 + 0.1)
        return top, bottom, left, right

if __name__ == "__main__":
    fpioa = FPIOA()
    fpioa.set_function(9, FPIOA.UART1_TXD)
    fpioa.set_function(10, FPIOA.UART1_RXD)
    display_mode = "lcd"
    rgb88p_size = [640, 480]
    if display_mode == "hdmi":
        display_size = [640, 360]
    else:
        display_size = [640, 480]

    kmodel_path = "/sdcard/kmodel/yolov8n-pose.kmodel"
    conf_thresh = 0.2
    nms_thresh = 0.5
    pl = PipeLine(rgb888p_size=rgb88p_size, display_size=display_size, display_mode=display_mode)
    pl.create()
    person_det = PersonKeyPointApp(
        kmodel_path,
        model_input_size=[320, 320],
        confidence_threshold=conf_thresh,
        nms_threshold=nms_thresh,
        rgb88p_size=rgb88p_size,
        display_size=display_size,
        debug_mode=0,
        uart_id=1,
        baudrate=115200
    )
    person_det.config_preprocess()

    print("=== 程序启动，UART1波特率115200 ===")  # 启动提示
    print("=== VISION " + VISION_VERSION + " | 单人单目标 + raw kps ===")
    print("=== 协议：旧单字符 + ICAN,HB(10Hz) + ICAN,TK(单目标) ===")

    frame_errors = 0
    fps_ms = utime.ticks_ms()
    gc_ms = utime.ticks_ms()
    while True:
        # 第二个参数是"是否输出"，不是次数。开成 1 会每帧往 REPL 打一行计时，
        # 串口输出阻塞，实测是掉帧最大的一项——而要测帧率时再临时改回 1。
        #
        # 单帧异常绝不能跳出循环：那样 LCD 会冻在最后一帧，看起来就像"不识别了"，
        # 而且没有任何线索。宁可丢一帧、把异常打出来。
        try:
            with ScopedTiming("total", 0):
                img = pl.get_frame()
                res = person_det.run(img)
                person_det.update(res, utime.ticks_ms())
                if person_det.osd_enable:
                    person_det.draw_result(pl)
                    pl.show_image()
                person_det.frame_count += 1
                if utime.ticks_diff(utime.ticks_ms(), gc_ms) >= GC_PERIOD_MS:
                    gc.collect()
                    gc_ms = utime.ticks_ms()
                # 每 100 帧打一次实测帧率（只走 REPL，不写 UART1）。
                if (person_det.frame_count % 100) == 0:
                    now_fps = utime.ticks_ms()
                    dt_fps = utime.ticks_diff(now_fps, fps_ms)
                    if dt_fps > 0:
                        print("FPS {:.1f}".format(100000.0 / dt_fps))
                    fps_ms = now_fps
                frame_errors = 0   # 只统计连续异常，偶发一帧不压掉后续日志
        except Exception as exc:
            frame_errors += 1
            # 前 5 次全打；之后每 100 次留一行。绝不能永久静默——
            # 现场"看起来卡死"时必须还有线索。
            if frame_errors <= 5 or (frame_errors % 100) == 0:
                print("frame error #{}: {}".format(frame_errors, exc))
            utime.sleep_ms(10)
    person_det.deinit()
    pl.destroy()

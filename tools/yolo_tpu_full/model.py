"""裁剪版 Tiny-YOLO 的训练定义:网络结构、RepVGG 重参数化、2 的幂量化感知训练(QAT)、YOLOv2 式损失.

========================= 这个文件在整条流水线里的位置 =========================
train.py 的主流程按下面的顺序调用这里的类/函数:

  ① TinyYolo(RepBlock × 8 + 1×1 检测头)   ← 浮点训练 100~120 轮(多分支, 好训练)
  ② TinyYolo.fused_layers()               ← 把每个 RepBlock 折成单个 3×3 卷积(等价变换, 不是近似)
  ③ calibrate_fouts(融合后的层, 校准图)    ← 统计每层输出幅度, 定每层的小数位数 Fout
  ④ QNet(融合后的层, fouts)               ← 按硬件整数语义做伪量化, 再微调 25~30 轮(QAT)
  ⑤ QNet.export_int()                     ← 导出 int8 权重 / int32 偏置 / 每层 shift, 交给 export.py

为什么非要走 ②③④ 这三步? 因为 TPU 只认一种运算:

      acc = Σ (int8 激活 × int8 权重) + int32 偏置
      y   = clamp( round(acc / 2^shift), 0~127 或 -128~127 )

也就是"普通卷积 + 一次右移 + 钳位":没有 BN、没有并联分支、没有浮点。
所以训练时怎么好用怎么来(多分支、BN), 部署前必须精确改写成上面这一种形式。

========================= 数值约定(全文件统一, 先看懂这个) =========================
用 q 表示整数, F 表示"小数位数", 两者关系:

      真实值 v ≈ q / 2^F        反过来 q = round(v × 2^F)

- 网络输入 F = 7:  x = (像素 - 128) / 128 ∈ [-1, 0.992], 乘 2^7 = 128 后正好是 -128..127 的整数,
  这就是硬件"输入 8 位有符号"的来历, 不需要额外缩放(见 train.to_input)。
- 每层权重有自己的 Fw, 由"该层当前最大绝对值"反推(见 QNet.fws)。
- 每层输出有固定的 Fout, 由校准数据统计决定(见 calibrate_fouts)。
- 一次卷积的累加结果 acc 量纲是 2^-(Fin+Fw); 要变成输出量纲 2^-Fout, 只能除以 2^(Fin+Fw-Fout),
  这个指数就是每层的 shift。它必须是非负整数(右移), 这是"2 的幂缩放"方案的核心约束。
- 偏置和 acc 同量纲, 所以偏置的定点小数位是 Fin+Fw(不是它自己的 Fw)。

硬件约束原文(TPU v10):只有 3×3 / 1×1 普通卷积 + ReLU, 逐层一个右移 shift, int8 激活和权重、
int32 偏置; 检测头不带 ReLU, 输出饱和到 [-128, 127]。
"""
import math

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

import common as K


# =====================================================================================
# 第 1 部分: 浮点模型(训练用)
# -------------------------------------------------------------------------------------
# 结构来源是 RepVGG 的 block 形式:训练时一层 = "3×3 卷积分支 + 1×1 卷积分支 + 恒等分支",
# 每支后面各接一个 BN, 三支相加。分支多 → 梯度通路多 → 收敛快、精度高。
# 但硬件只会算一个普通卷积, 所以推理前必须等价合并成单个带 bias 的 3×3 卷积, 见 fused()。
# =====================================================================================
class RepBlock(nn.Module):
    """RepVGG block:训练 3×3+BN / 1×1+BN / 恒等 BN 三支相加;部署 fused() 合成单个 3×3 卷积(带 bias)。

    为什么要三分支? 这是"结构重参数化"的核心思想 —— 训练时用一个复杂的、容易优化的结构,
    部署时把它代数等价地压成一个简单结构。注意"等价"二字:合并后输出数值不变(浮点范围内),
    所以训练集上的精度不会因为合并而掉。
    """

    def __init__(self, cin, cout, stride):
        super().__init__()
        self.cin, self.cout, self.stride = cin, cout, stride

        # --- 分支 1: 3×3 卷积 + BN(提供空间邻域信息, 是主力) ---
        # bias=False: BN 自带 beta, 卷积再带 bias 是重复的(合并时也只需一个偏置)
        self.c3 = nn.Conv2d(cin, cout, 3, stride, 1, bias=False)   # k=3, stride=stride, pad=1(尺寸规则)
        self.b3 = nn.BatchNorm2d(cout)

        # --- 分支 2: 1×1 卷积 + BN(只有通道混合, 没有空间混合) ---
        self.c1 = nn.Conv2d(cin, cout, 1, stride, 0, bias=False)   # k=1, stride 与分支 1 一致, 输出尺寸才对得上
        self.b1 = nn.BatchNorm2d(cout)

        # --- 分支 3: 恒等支(输入直接过 BN, 什么都不算) ---
        # 只有"输入输出通道数相同 且 步长为 1"时才能直接相加(尺寸和通道数都得对得上)。
        # 本项目 8 层里, stride=2 的层(下采样)和 cin≠cout 的层都没有这一支:
        #   L0~L4 无(尺寸或通道数变了), L5~L7 有(128→128, stride 1)。
        # 所以严格讲是"后三层的三支相加, 前五层只有两支"。
        self.bid = nn.BatchNorm2d(cout) if (cin == cout and stride == 1) else None

    def forward(self, x):
        # 训练时就是老老实实三支各算一遍再相加, BN 处于训练态(用当前 batch 的均值方差)
        y = self.b3(self.c3(x)) + self.b1(self.c1(x))
        if self.bid is not None:
            y = y + self.bid(x)
        return y

    @staticmethod
    def _fold(kernel, bn):
        """把 BN 折进卷积核: (k, b) -> (k', b')。

        BN 在推理时是逐通道的仿射变换:  y = (x - μ)/σ · γ + β  =  x·(γ/σ) + (β - μγ/σ)
        它紧跟在卷积后面, 而卷积本身也是线性:  y = conv(x, k) + b
        两层线性叠在一起就能合并成一个卷积:
            k' = k · (γ/σ)      ← 每个输出通道的核整体乘一个标量
            b' = b + (β - μγ/σ)
        这里 b 传 0(前面卷积 bias=False), 所以只算 (β - μγ/σ)。

        std 用 sqrt(var + eps) 而不是 sqrt(var): 与 PyTorch BN 前向的 eps 保持一致, 否则差一点点。
        """
        std = torch.sqrt(bn.running_var + bn.eps)
        t = (bn.weight / std).reshape(-1, 1, 1, 1)          # (cout,) -> (cout,1,1,1), 便于广播到核上
        return kernel * t, bn.bias - bn.running_mean * bn.weight / std

    @torch.no_grad()
    def fused(self):
        """把三支合并成一组 (k3x3, bias)。返回形状: (cout, cin, 3, 3), (cout,)。

        三步:
          ① 3×3 支: 直接把 BN 折进核
          ② 1×1 支: 先折 BN, 再把它"补零成一个 3×3 核" —— 1×1 卷积等价于
             "只有中心点非零的 3×3 卷积", 所以 F.pad(...,[1,1,1,1]) 在四周各补一圈 0
          ③ 恒等支: 单位核(只有中心 = 1, 即"每个通道原样输出自己")再折 BN
        最后核相加、偏置相加 —— 因为 conv(x,k1)+conv(x,k2) = conv(x, k1+k2), 这是严格等式。
        """
        k3, b3 = self._fold(self.c3.weight, self.b3)        # 分支 1
        k1, b1 = self._fold(self.c1.weight, self.b1)        # 分支 2
        k = k3 + F.pad(k1, [1, 1, 1, 1])                    # 1×1 核四周补 0 -> 变成 3×3
        b = b3 + b1
        if self.bid is not None:
            # 构造单位核: idk[i, i, 1, 1] = 1 —— 第 i 个输出通道只取第 i 个输入通道的中心点
            idk = torch.zeros_like(k3)
            for i in range(self.cin):
                idk[i, i, 1, 1] = 1.0
            ki, bi = self._fold(idk, self.bid)
            k, b = k + ki, b + bi
        return k.clone(), b.clone()                         # clone: 避免调用方改动影响到参数


class TinyYolo(nn.Module):
    """整网: 8 个 RepBlock(3×3) + 1 个 1×1 检测头。

    层形状不写死在这里, 全部来自 common.BACKBONE(set_arch 生成), 保证训练结构与硬件层序一致。
    输入 (B, 8, H, W): 前 3 通道是 RGB 减 128 的值, 后 5 通道恒 0(硬件只有 8 路输入, 补满而已)。
    """

    def __init__(self, ncls):
        super().__init__()
        self.ncls = ncls
        # 8 个 RepBlock, 每层 (h, w, cin, cout, k, stride, pad, relu) 从 BACKBONE 里取
        self.blocks = nn.ModuleList([RepBlock(cin, cout, s) for (_, _, cin, cout, k, s, p, r) in K.BACKBONE])
        # 检测头: 1×1 卷积, 把最后一层特征直接映射成 (3 个 anchor × (5 + 类别数)) 个通道。
        # 这个 1×1 不参与 RepVGG 融合(它本来只有一支), 带 bias 因为它就是最终输出层。
        self.head = nn.Conv2d(K.BACKBONE[-1][3], K.head_cout(ncls), 1, 1, 0, bias=True)
        nn.init.normal_(self.head.weight, 0, 0.01)          # 小方差初始化, 一开始输出接近 0
        nn.init.zeros_(self.head.bias)
        with torch.no_grad():
            # 置信度(objectness)的初始 logit 设成 -4: sigmoid(-4)≈0.018。
            # 训练初期所有格子都倾向"这里没有物体", 避免一开始就把满屏背景当正样本, 收敛更稳。
            # 索引 a*(5+ncls)+4 是第 a 个 anchor 的前 5 个数里的第 5 个(前 4 个是 tx,ty,tw,th)
            for a in range(K.NA):
                self.head.bias[a * (5 + ncls) + 4] = -4.0

    def forward(self, x):
        # x: (B, 8, H, W)。全卷积、无全连接, 所以同一套权重能吃 128×128 也能吃 256×144
        for b in self.blocks:
            x = F.relu(b(x))                                # 每个 3×3 层后统一 ReLU(硬件只支持 ReLU)
        return self.head(x)                                 # 输出 (B, head_cout, H/8, W/8), 无激活

    def fused_layers(self):
        """-> [(W, b, stride, pad, relu)] 浮点, 与硬件层一一对应。

        这是训练结构到部署结构的"换装"动作: 8 个 RepBlock 各压成一个 3×3 卷积, 检测头原样保留。
        返回列表的顺序 = 硬件执行顺序 = export.py 写进 model.bin 的顺序。
        """
        out = []
        for blk, (_, _, cin, cout, k, s, p, r) in zip(self.blocks, K.BACKBONE):
            w, b = blk.fused()                              # 三分支 -> 单个 3×3
            out.append([w, b, s, p, 1])                     # 每个隐藏层后面都有 ReLU
        out.append([self.head.weight.detach().clone(), self.head.bias.detach().clone(), 1, 0, 0])
        # 检测头: stride 1, pad 0, relu=0(输出要保留负值, 置信度 logit 可以为负)
        out[0][0][:, 3:] = 0.0                              # 输入后 5 个补零通道的权重清零(硬件输入恒 0)
        return out


# =====================================================================================
# 第 2 部分: 量化感知(QAT)模型
# -------------------------------------------------------------------------------------
# 目的: 让网络在"只能用整数算"的条件下仍然准确。
# 做法: 前向按硬件的取整/移位/钳位语义做"伪量化"(值仍是 float, 但等价于整数), 反向用 STE 传梯度。
# =====================================================================================
def round_ste(x):
    """取整 + 直通梯度(Straight-Through Estimator)。

    torch.round 的梯度处处为 0, 直接用它训练, 梯度回传不到前层, 网络就学不动了。
    技巧: 输出用 round(x), 但反向时假装是恒等函数 —— 即 d/dx ≈ 1。
    写法 x + (round(x) - x).detach(): 前向 = round(x); 反向时 detach 部分不贡献梯度, 等于 dx/dx = 1。
    """
    return x + (torch.round(x) - x).detach()


class QNet(nn.Module):
    """融合后的整网, 前向按硬件整数语义做伪量化。

    每层做四件事(顺序与硬件一致):
      1. 权重定点化: wq = clamp(round(w × 2^Fw), -127, 127) / 2^Fw
         —— 等价于"权重存成 int8", 除以 2^Fw 只是让后续仍是浮点运算, 方便反向传播
      2. 偏置定点化: bq = round(b × 2^(Fin+Fw)) / 2^(Fin+Fw)
         —— 偏置与卷积累加结果同量纲, 所以用它的小数位, 不是 Fw
      3. 卷积: y = conv(x, wq, bq) —— 此时 y 的量纲是 2^-(Fin+Fw)
      4. 输出定点化: x = clamp(round(y × 2^Fout), lo, 127) / 2^Fout
         —— 等价于"右移 shift = Fin+Fw-Fout 位 + 饱和", lo 由 ReLU 决定(0 或 -128)

    参数:
      layers: [(W, b, stride, pad, relu)] —— TinyYolo.fused_layers() 的输出
      fouts:  每层输出的 Fout 列表 —— calibrate_fouts() 算出来的
    """

    def __init__(self, layers, fouts):
        super().__init__()
        # 用 Parameter 包起来, 才能在 QAT 阶段继续微调权重
        self.w = nn.ParameterList([nn.Parameter(l[0].clone()) for l in layers])
        self.b = nn.ParameterList([nn.Parameter(l[1].clone()) for l in layers])
        self.meta = [(l[2], l[3], l[4]) for l in layers]    # (stride, pad, relu), 不参与训练
        self.fouts = list(fouts)

    def fws(self):
        """为每层选权重小数位 Fw, 返回 [Fw0, Fw1, ...]。

        规则: 取最大的 Fw, 使 max|w| × 2^Fw ≤ 127 —— 也就是"把权重尽量撑满 int8 的 [-127,127] 但不溢出"。
        Fw 越大, 权重量化越精细(用满位宽), 这是最简单的对称 per-tensor 量化。
        额外两个夹取, 保证 shift 落在硬件能接受的范围内(shift = fin + fw - fout):
          · 上界: fw ≤ 31 - fin + fout  →  shift ≤ 31(硬件移位量 5 位, 最大 31)
          · 下界: fw ≥ fout - fin       →  shift ≥ 0(只能右移, 不能左移)
        注意 fin 是逐层往下传的: 本层输出的小数位就是下一层输入的小数位。
        """
        res, fin = [], 7                                    # 第一层的输入是图像, F=7
        for i, w in enumerate(self.w):
            m = float(w.detach().abs().max()) + 1e-12       # +1e-12 防止全零层出现 log2(inf)
            fw = int(math.floor(math.log2(127.0 / m)))      # 127 / m = 2^fw  →  fw = floor(log2(127/m))
            fw = max(0, min(fw, 31 - fin + self.fouts[i]))  # 夹到 [0, 31-fin+fout]
            fw = max(fw, self.fouts[i] - fin)               # 保证 shift >= 0
            res.append(fw)
            fin = self.fouts[i]                             # 本层输出小数位 -> 下一层输入小数位
        return res

    def forward(self, x, fws=None):
        # x: 已经是定点语义的输入((像素-128)/128, 即 F=7 的整数除以 2^7)
        fws = fws or self.fws()
        fin = 7
        for i, (w, b) in enumerate(zip(self.w, self.b)):
            s, p, relu = self.meta[i]
            fw, fo = fws[i], self.fouts[i]

            # --- ① 权重: 乘 2^Fw 取整 -> 钳到 int8 -> 除回来(只为保持浮点可导) ---
            wq = torch.clamp(round_ste(w * (2.0 ** fw)), -127, 127) / (2.0 ** fw)
            # --- ② 偏置: 与累加结果同量纲 2^-(fin+fw), 所以乘 2^(fin+fw) 取整 ---
            bq = round_ste(b * (2.0 ** (fin + fw))) / (2.0 ** (fin + fw))
            # --- ③ 卷积(此处 acc 的"真实小数位"是 fin+fw) ---
            y = F.conv2d(x, wq, bq, s, p)
            # --- ④ 输出: 乘 2^fo 取整 = 硬件右移 shift 位; 再按 relu 决定下界, 上界恒 127 ---
            lo = 0.0 if relu else -128.0
            x = torch.clamp(round_ste(y * (2.0 ** fo)), lo, 127.0) / (2.0 ** fo)
            fin = fo                                        # 本层输出小数位成为下一层的输入小数位
        return x

    @torch.no_grad()
    def export_int(self):
        """把 QAT 后的模型真正转成整数(给 export.py 打包)。

        与 forward 的伪量化一一对应, 只是这里不再"除回来", 直接留下整数:
          wq: int8 整数(存 -127..127, 打包时按补码写)
          bq: int32 整数, 量纲 2^-(fin+fw)
          shift = fin + fw - fo: 硬件算完 acc 后右移这么多位
        另外做一次 int32 溢出检查: 最坏情况 |bias| + 128×Σ|w| 必须 < 2^31,
        不满足说明某层累加可能溢出, 直接报错(而不是悄悄算错)。
        """
        fws = self.fws()
        layers, fin = [], 7
        for i, (w, b) in enumerate(zip(self.w, self.b)):
            s, p, relu = self.meta[i]
            fw, fo = fws[i], self.fouts[i]
            wq = torch.clamp(torch.round(w * (2.0 ** fw)), -127, 127).cpu().numpy().astype(np.int64)
            bq = torch.round(b * (2.0 ** (fin + fw))).cpu().numpy().astype(np.int64)
            shift = fin + fw - fo
            assert 0 <= shift <= 31, (i, shift)
            # 最坏情况累加上界: 每项 |a·w| ≤ 128 × |w|(激活被钳在 -128..127, 绝对值最大 128)
            worst = np.abs(bq) + 128 * np.abs(wq).reshape(wq.shape[0], -1).sum(1)
            assert worst.max() < 2 ** 31, ('int32 累加可能溢出', i)
            layers.append(dict(w=wq, b=bq, s=s, p=p, relu=relu, shift=int(shift), fw=fw, fin=fin, fout=fo))
            fin = fo
        return layers


HEAD_FOUT_MIN = 3


@torch.no_grad()
def calibrate_fouts(fused, loader_fn, device, pct=99.99):
    """用浮点融合模型跑校准数据, 统计每层输出幅度, 定 Fout = floor(log2(127 / 分位数))。

    直觉: Fout 决定这一层"小数点在第几位"。Fout 太大 → 输出容易超过 127 被钳掉(饱和丢信息);
    Fout 太小 → 数值被压成个位数, 小数全丢(精度差)。取 99.99% 分位数而不是最大值,
    是为了不让极少数离群值把整层精度拉低 —— 那些离群点饱和掉影响很小。

    参数:
      fused:      TinyYolo.fused_layers() 的结果(浮点、已融合、无 BN)
      loader_fn:  无参函数, 每次 yield 一批输入 (B, 8, H, W)
      pct:        分位数, 默认 99.99%
    """
    stats = [[] for _ in fused]
    for x in loader_fn():
        x = x.to(device)
        for i, (w, b, s, p, relu) in enumerate(fused):
            y = F.conv2d(x, w.to(device), b.to(device), s, p)   # 逐层前向(浮点), 顺带记录输出分布
            if relu:
                y = F.relu(y)                                   # 记录的是"真正送给下一层"的值, 所以先 ReLU
            stats[i].append(y.abs().flatten()[::7].cpu())        # 每 7 个取 1 个, 省内存, 统计上够用
            x = y
    fouts = []
    for i, st in enumerate(stats):
        v = torch.cat(st)
        q = float(torch.quantile(v.float()[:2_000_000], pct / 100.0)) + 1e-6   # 最多取 200 万个数, 控耗时
        fouts.append(int(np.clip(math.floor(math.log2(127.0 / q)), 0, 12)))    # Fout 夹在 0..12
    # 检测头特殊: 强制至少 3 位小数。
    # 背景格的置信度 logit 通常非常负(比如 -20), 它饱和到 -128 完全无害(sigmoid 后都是 0),
    # 但坐标 tx/ty/tw/th 多一位小数就差很多 —— 用"允许 logit 饱和"换"坐标精度", 稳赚。
    # 原注释记录实测: mean IoU 0.79 -> 0.87, mAP50 0.945 -> 0.975。
    fouts[-1] = max(fouts[-1], HEAD_FOUT_MIN)
    return fouts


# =====================================================================================
# 第 3 部分: YOLOv2 式损失
# -------------------------------------------------------------------------------------
# 检测头输出被理解成 (3 个 anchor) × (tx, ty, tw, th, obj, cls0..clsN)。
# 每个物体只由"它中心落在的那个格子 + 与它最匹配的一个 anchor"负责预测, 其余格子算负样本。
# =====================================================================================
def kmeans_anchors(wh, k=K.NA, iters=50, seed=0):
    """对训练集所有框的宽高做 k-means, 得到 3 个 anchor(单位: 网格格数, 不是像素)。

    为什么用 IoU 距离而不是欧氏距离? 因为要的是"形状匹配": 一个大框一个小框的欧氏距离很大,
    但若形状比例相同, 用同一个 anchor 缩放也能拟合得很好。IoU 距离天然只看形状。
    聚类中心用中位数而不是均值: 对离群框更稳。
    返回按面积从小到大排序, 保证 anchor 顺序稳定(否则每次训练 anchor 索引会乱)。
    """
    if len(wh) < k:
        # 样本太少时退化成本项目的经验值(小/中/大三个尺度)
        return [(2.5, 2.5), (4.5, 4.5), (7.5, 7.5)]
    rng = np.random.default_rng(seed)
    cen = wh[rng.choice(len(wh), k, replace=False)].copy()   # 随机选 k 个框当初始中心
    for _ in range(iters):
        # 每个框与每个中心的"交集面积" -> IoU(wh 和 cen 都是 (宽, 高), 在网格单位下算)
        inter = np.minimum(wh[:, None, 0], cen[None, :, 0]) * np.minimum(wh[:, None, 1], cen[None, :, 1])
        iou = inter / (wh[:, None, 0] * wh[:, None, 1] + cen[None, :, 0] * cen[None, :, 1] - inter)
        a = iou.argmax(1)                                   # 每个框归到 IoU 最大的中心
        for j in range(k):
            if (a == j).any():
                cen[j] = np.median(wh[a == j], 0)           # 用中位数更新中心
    cen = cen[np.argsort(cen[:, 0] * cen[:, 1])]            # 按面积排序: 小 -> 大
    return [tuple(map(float, c)) for c in cen]


CLS_IGN_W = 0.5     # ignore 区域(预测框与 GT 的 IoU>0.5, 不算负样本)里的格子也学类别, 权重 CLS_IGN_W;
                    # 否则这些格子的类别没人教, 会输出相似类别(如限速 120 上报 limit_20, 置信度同样很高). 0 = 旧行为


def yolo_loss(out, targets, anchors, ncls):
    """YOLOv2 式损失。返回 (总损失, 各项明细 dict)。

    参数:
      out:     (B, head_cout, GH, GW) —— head_cout 是补到 16 倍数的 3*(5+ncls), 多出来的通道不用
      targets: 长度 B 的列表, 每项 [(cls, x0, y0, x1, y1 像素)] 或 None(纯背景图)
      anchors: kmeans_anchors() 的结果, 单位是网格格数
    返回的 dict 里各项就是损失的五个组成部分, 训练日志中能直接看到谁在涨。

    张量形状约定(下面全程按这个理解):
      p[b, a, 0:5] = tx, ty, tw, th, obj        (第 a 个 anchor)
      p[b, a, 5:]  = 各类别的 logit
      GH, GW 由 out 决定: 128×128 图 -> 16×16, 256×144 图 -> 32×18
    """
    B, A = out.shape[0], K.NA
    GH, GW = out.shape[2], out.shape[3]                            # 16x16(128 图)或 32x18(256x144 图)
    dev = out.device
    # 只取前 A*(5+ncls) 个通道, 重排成 (B, A, 5+ncls, GH, GW) —— 后面一切都按这个维度操作
    p = out[:, :A * (5 + ncls)].reshape(B, A, 5 + ncls, GH, GW)
    # 中心偏移过 sigmoid 压到 (0,1)(表示"在格子内的相对位置"); 宽高、置信度、类别保持 logit 原值
    px, py = torch.sigmoid(p[:, :, 0]), torch.sigmoid(p[:, :, 1])
    pw, ph, po, pc = p[:, :, 2], p[:, :, 3], p[:, :, 4], p[:, :, 5:]
    anc = torch.tensor(anchors, device=dev, dtype=out.dtype)        # (A,2)

    # ---- 标签容器: obj=1 的格子是正样本, noobj=1 的格子算负样本(背景), 初始全是负样本 ----
    obj = torch.zeros(B, A, GH, GW, device=dev)
    noobj = torch.ones(B, A, GH, GW, device=dev)
    tx = torch.zeros_like(obj); ty = torch.zeros_like(obj)          # 目标: 格内相对中心
    tw = torch.zeros_like(obj); th = torch.zeros_like(obj)          # 目标: log(框尺寸 / anchor 尺寸)
    tc = torch.zeros(B, A, GH, GW, dtype=torch.long, device=dev)    # 目标: 类别下标
    ign_iou = torch.zeros(B, A, GH, GW, device=dev)                 # ignore 格子: 最重合的 GT 的 IoU 与类别
    ign_c = torch.full((B, A, GH, GW), -1, dtype=torch.long, device=dev)
    scale = torch.ones_like(obj)                                    # 每个正样本的坐标损失权重

    # ---- 先把当前预测框算出来(网格单位), 只用于判定 ignore 区域, 所以 detach 掉不带梯度 ----
    gy, gx = torch.meshgrid(torch.arange(GH, device=dev), torch.arange(GW, device=dev), indexing='ij')
    bx = (gx + px.detach()); by = (gy + py.detach())                # 中心 = 格子坐标 + 偏移
    bw = anc[:, 0].view(1, A, 1, 1) * torch.exp(pw.detach().clamp(-6, 4))   # 宽 = anchor 宽 × e^tw
    bh = anc[:, 1].view(1, A, 1, 1) * torch.exp(ph.detach().clamp(-6, 4))

    # ---- 逐个 GT 分配负责格子 ----
    for b, t in enumerate(targets):
        if t is None:
            continue                                                # 纯背景图: 所有格子都是负样本
        for (k, x0, y0, x1, y1) in t:
            # 像素 -> 网格单位(stride=8): 中心、宽高都除 8
            cx, cy = (x0 + x1) / 2 / K.STRIDE, (y0 + y1) / 2 / K.STRIDE
            w, h = max(x1 - x0, 1) / K.STRIDE, max(y1 - y0, 1) / K.STRIDE
            gi, gj = min(int(cx), GW - 1), min(int(cy), GH - 1)     # 中心落在哪一格, 就由哪一格负责
            # 选 anchor: 与 GT 宽高"只看形状"的 IoU 最大者
            inter = torch.minimum(anc[:, 0], torch.tensor(w, device=dev)) * torch.minimum(anc[:, 1], torch.tensor(h, device=dev))
            a = int(torch.argmax(inter / (anc[:, 0] * anc[:, 1] + w * h - inter)))

            # ---- ignore 判定: 与该 GT 的 IoU>0.5 的预测框, 不算负样本 ----
            # 为什么 ignore? 一个物体往往被好几个格子同时"看出一点", 这些框位置其实是对的;
            # 若强行当负样本压制, 会把正确的定位一起压掉, 训练反而不稳(YOLOv2 的经典做法)。
            ix = (torch.minimum(bx[b] + bw[b] / 2, torch.tensor(cx + w / 2, device=dev)) -
                  torch.maximum(bx[b] - bw[b] / 2, torch.tensor(cx - w / 2, device=dev))).clamp(min=0)
            iy = (torch.minimum(by[b] + bh[b] / 2, torch.tensor(cy + h / 2, device=dev)) -
                  torch.maximum(by[b] - bh[b] / 2, torch.tensor(cy - h / 2, device=dev))).clamp(min=0)
            iou = ix * iy / (bw[b] * bh[b] + w * h - ix * iy)
            noobj[b][iou > 0.5] = 0                                 # 不压制
            upd = (iou > 0.5) & (iou > ign_iou[b])                  # 每个格子只记"最重合的那个 GT"
            ign_iou[b][upd] = iou[upd]
            ign_c[b][upd] = k

            # ---- 正样本赋值 ----
            obj[b, a, gj, gi] = 1
            noobj[b, a, gj, gi] = 0
            tx[b, a, gj, gi] = cx - gi                              # 相对格子左上角的偏移, 范围 (0,1)
            ty[b, a, gj, gi] = cy - gj
            tw[b, a, gj, gi] = math.log(w / anchors[a][0] + 1e-9)    # 学"相对 anchor 的对数缩放"
            th[b, a, gj, gi] = math.log(h / anchors[a][1] + 1e-9)
            tc[b, a, gj, gi] = k
            # 小框权重大: 面积占画面越小, 权重越接近 2。分母固定用 GRID²(256),
            # 这样 128×128 和 256×144 两种图尺寸下, 同一物理大小的物体权重一致, 混训不会偏心。
            scale[b, a, gj, gi] = 2.0 - w * h / (K.GRID * K.GRID)

    # ---- 五项损失 ----
    m = obj > 0                                                     # 正样本掩码
    n = max(1, int(m.sum()))                                        # 正样本数(至少 1, 防除零)
    # ① 中心: sigmoid 后的值与 (0,1) 偏移做平方误差 —— 等价于"格内位置"回归
    l_xy = (scale[m] * ((px[m] - tx[m]) ** 2 + (py[m] - ty[m]) ** 2)).sum() / n
    # ② 宽高: 在 log 空间回归, 大框小框的误差量级才可比
    l_wh = (scale[m] * ((pw[m] - tw[m]) ** 2 + (ph[m] - th[m]) ** 2)).sum() / n
    # ③ 正样本置信度: 目标 1(逐元素 BCE, sum 后除以正样本数)
    l_obj = F.binary_cross_entropy_with_logits(po[m], torch.ones_like(po[m]), reduction='sum') / n
    # ④ 负样本置信度: 目标 0。注意除的是 B 而不是格子总数 —— 这是经验缩放:
    #    背景格子有几千个, 若逐个平均, 这一项会主导总损失, 网络就只会学"什么都没有"
    l_noobj = F.binary_cross_entropy_with_logits(po[noobj > 0], torch.zeros_like(po[noobj > 0]), reduction='sum') / B
    # ⑤ 类别: 正样本格子的多分类交叉熵(permute 把类别维挪到最后才能喂 cross_entropy)
    if m.any():
        l_cls = F.cross_entropy(pc.permute(0, 1, 3, 4, 2)[m], tc[m], reduction='sum') / n
    else:
        l_cls = out.sum() * 0                                       # 没有正样本时给 0(且连着计算图, 不会报错)
    # ⑥ ignore 区域也学类别(权重 CLS_IGN_W): 这些格子的框位置基本正确, 但类别若没人教,
    #    网络会自由发散到"看起来像"的相似类(限速 120 → limit_20, 置信度照样很高)
    mi = (ign_c >= 0) & ~m                                          # 是 ignore 格子、但不是正样本
    if CLS_IGN_W > 0 and mi.any():
        l_cls = l_cls + CLS_IGN_W * F.cross_entropy(pc.permute(0, 1, 3, 4, 2)[mi], ign_c[mi], reduction='sum') / n
    # 加权求和: 坐标两项权重 5(定位重要), 负样本置信度 0.5(别压太狠), 类别权重 1
    loss = 5.0 * l_xy + 5.0 * l_wh + l_obj + 0.5 * l_noobj + l_cls
    return loss, dict(xy=float(l_xy), wh=float(l_wh), obj=float(l_obj), noobj=float(l_noobj), cls=float(l_cls))

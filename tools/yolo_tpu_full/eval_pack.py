"""用整数推理(= 板上 TPU)在同一份测试集上比较几个模型包,按测试场景分别统计,并列出认错的类别.

    认错 = 和某个真实标志重叠(IoU>=0.3)、但类别不对的框;板上固件只做同类别去重,这样的框会和正确的框一起显示.
    加 --cross-nms 看改成跨类别去重后还剩多少.

    py -3.13 eval_pack.py --data D:/riscv/dataset_sign4,D:/riscv/dataset_sign_full --test-sessions t1,ft ^
        --pack A=D:/riscv/yolo_sign4_wide/model_pack/model.bin --pack B=D:/riscv/yolo_sign_full_wide/model_pack/model.bin
"""
import argparse
from collections import Counter

import common as K
import train as T
from label_full import load_pack, IntNet


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True)
    ap.add_argument('--test-sessions', required=True)
    ap.add_argument('--pack', action='append', required=True, help='名字=模型包路径,可给多个')
    ap.add_argument('--thresh', type=float, default=0.5, help='与板上一致的置信度门限')
    ap.add_argument('--cross-nms', action='store_true', help='再做一次跨类别 NMS(IoU>0.45 只留分数最高的框),模拟固件改成跨类别去重后的效果')
    a = ap.parse_args()
    packs = [(p.split('=', 1)[0], load_pack(p.split('=', 1)[1])) for p in a.pack]
    classes = packs[0][1]['classes']
    sessions = [s for s in a.test_sessions.split(',') if s]
    _, te = T.load_split(a.data, classes, set(sessions))
    for name, pk in packs:
        assert pk['classes'] == classes, '%s 的类别和 %s 不同' % (name, packs[0][0])
        net = IntNet(pk)
        print('\n==== %s' % name)
        for sess in sessions + ['全部']:
            sub = [x for x in te if sess == '全部' or x[2].split('/')[0] == sess]
            if not sub:
                continue
            dets = [K.decode(net(x[0]), pk['head_F'], pk['anchors'], pk['ncls'], a.thresh) for x in sub]
            if a.cross_nms:
                def xnms(d):
                    keep = []
                    for q in sorted(d, key=lambda q: -q[0]):
                        if all(K.iou(q[2:6], k[2:6]) <= 0.45 for k in keep):
                            keep.append(q)
                    return keep
                dets = [xnms(d) for d in dets]
            r = T.evaluate(dets, [x[1] for x in sub], len(classes))
            print('  %-6s %s' % (sess, {k: (round(float(v), 4) if isinstance(v, float) or hasattr(v, 'item') else v) for k, v in r.items()}))
            if sess == '全部':
                conf = Counter()
                for d, (_, tg, _) in zip(dets, sub):
                    for c, x0, y0, x1, y1 in tg:
                        best = max(d, key=lambda q: K.iou(q[2:6], (x0, y0, x1, y1)), default=None)
                        if best is not None and K.iou(best[2:6], (x0, y0, x1, y1)) >= 0.3 and best[1] != c:
                            conf['%s -> %s' % (classes[c], classes[best[1]])] += 1
                print('  认错:', dict(conf.most_common(10)) or '无')


if __name__ == '__main__':
    main()

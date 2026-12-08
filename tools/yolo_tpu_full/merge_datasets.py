"""把板上实拍数据(autolabel 之后)和网上合成数据合成一个训练集.

    python merge_datasets.py --real D:/riscv/dataset_fruit --synth D:/riscv/dataset_f4 --out D:/riscv/dataset_mix --test s3

* 实拍的训练场景复制 --real-repeat 份(默认 3),让实拍图在训练里占的比重不被合成图淹没;
  测试场景(--test)只放一份,训练时用 train.py --test-sessions <同名> 留作测试。
* 合成数据的场景改名加前缀 syn_(syn_s1 ... syn_t1),全部当训练数据。
* 文件优先用硬链接(不占额外空间),不支持时复制。输出目录每次重建。
"""
import argparse
import json
import os
import shutil
from pathlib import Path


def put(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(src, dst)
    except OSError:
        shutil.copyfile(src, dst)


def add(labels, index, src_root, rel, v, sess_new):
    parts = rel.split('/')
    new_rel = '/'.join([sess_new] + parts[1:])
    put(Path(src_root) / rel, out / new_rel)
    labels[new_rel] = v
    index.setdefault(sess_new, []).append(json.dumps(dict(file='/'.join(parts[1:]), label=v['label'], session=sess_new),
                                                     ensure_ascii=False))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--real', required=True, help='实拍数据目录(已跑过 autolabel.py,有 labels.json)')
    ap.add_argument('--synth', required=True, help='make_fruit360.py 生成的目录')
    ap.add_argument('--out', required=True)
    ap.add_argument('--test', default='s3', help='实拍里留作测试的场景,逗号分隔')
    ap.add_argument('--real-repeat', type=int, default=3)
    ap.add_argument('--classes', default='', help='只保留这些类别(逗号分隔),默认实拍里出现的全部类别')
    ap.add_argument('--holdout', type=int, default=0,
                    help='还没有单独测试场景时:实拍每 N 张留 1 张放进测试场景 hold(同场景,结果偏乐观)')
    a = ap.parse_args()

    real = json.loads((Path(a.real) / 'labels.json').read_text(encoding='utf-8'))
    syn = json.loads((Path(a.synth) / 'labels.json').read_text(encoding='utf-8'))
    test = [s for s in a.test.split(',') if s]
    classes = [c for c in a.classes.split(',') if c] or sorted({v['label'] for v in real.values() if v['label'] != 'background'})
    keep = set(classes) | {'background'}
    real_sess = sorted({k.split('/')[0] for k in real})
    if a.holdout:
        test = ['hold']
    miss = [s for s in test if s not in real_sess and not a.holdout]
    if miss:
        raise SystemExit('实拍数据里没有测试场景 %s(现有 %s)' % (miss, real_sess))

    out = Path(a.out)
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    labels, index = {}, {}
    n = dict(real_train=0, real_test=0, synth=0)
    seen = {}
    for rel, v in sorted(real.items()):
        if v['label'] not in keep:
            continue
        s = rel.split('/')[0]
        if a.holdout:
            kk = (s, v['label']); seen[kk] = seen.get(kk, 0) + 1
            if seen[kk] % a.holdout == 0:
                add(labels, index, a.real, rel, v, 'hold'); n['real_test'] += 1
                continue
        if s in test:
            add(labels, index, a.real, rel, v, s); n['real_test'] += 1
        else:
            for r in range(a.real_repeat):
                add(labels, index, a.real, rel, v, s if r == 0 else '%s_r%d' % (s, r + 1))
            n['real_train'] += 1
    for rel, v in syn.items():
        if v['label'] not in keep:
            continue
        add(labels, index, a.synth, rel, v, 'syn_' + rel.split('/')[0]); n['synth'] += 1
    for s, lines in index.items():
        (out / s / 'index.jsonl').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    (out / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
    print('类别', classes)
    print('实拍训练 %d 张(x%d)  实拍测试 %d 张(%s)  合成 %d 张  -> %s 共 %d 条' % (
        n['real_train'], a.real_repeat, n['real_test'], ','.join(test), n['synth'], out, len(labels)))
    for c in ['background'] + classes:
        tr = sum(1 for k, v in labels.items() if v['label'] == c and k.split('/')[0] not in test and not k.startswith('syn_'))
        te = sum(1 for k, v in labels.items() if v['label'] == c and k.split('/')[0] in test)
        sy = sum(1 for k, v in labels.items() if v['label'] == c and k.startswith('syn_'))
        print('  %-10s 实拍训练(含重复) %4d  实拍测试 %3d  合成 %4d' % (c, tr, te, sy))
        if c != 'background' and te == 0:
            print('  [!] %s 在测试场景里一张都没有' % c)

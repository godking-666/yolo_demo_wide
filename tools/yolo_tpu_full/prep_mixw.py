"""把白纸场景 s1(dataset_fruit)和木桌面混合场景(dataset/live 里的 mix_* / background)拼成一个实拍数据目录.
木桌面混合图的框是人工点种子 + 颜色分割得到的(mixw_labels.json),每种组合隔一张放进测试场景 mixw_t.

    python prep_mixw.py --fruit D:/riscv/dataset_fruit --live D:/riscv/dataset/live --labels mixw_labels.json --out D:/riscv/dataset_real2
"""
import argparse, json, shutil
from pathlib import Path
ap = argparse.ArgumentParser()
ap.add_argument('--fruit', required=True); ap.add_argument('--live', required=True)
ap.add_argument('--labels', required=True); ap.add_argument('--out', required=True)
a = ap.parse_args()
out = Path(a.out)
if out.exists():
    shutil.rmtree(out)
labels = {}
fr = json.loads((Path(a.fruit) / 'labels.json').read_text(encoding='utf-8'))
for k, v in fr.items():
    dst = out / k; dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(Path(a.fruit) / k, dst); labels[k] = v
mx = json.loads(Path(a.labels).read_text(encoding='utf-8'))
for k, v in mx.items():
    sess, folder, name = k.split('/')
    src = Path(a.live) / folder / name
    if not src.exists():
        raise SystemExit('缺文件 %s' % src)
    dst = out / k; dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src, dst); labels[k] = v
(out / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
n = {}
for k in labels: n[k.split('/')[0]] = n.get(k.split('/')[0], 0) + 1
print('写到', out, n)

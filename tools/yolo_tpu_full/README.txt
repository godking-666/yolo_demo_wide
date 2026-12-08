yolo_tpu_full:全画面(256x144)训练工具   2026-11-15

由 D:\riscv\ooo_riscv_ddr3\yolo_demo\tools\yolo_tpu 复制改出,原目录未改动。
导出的模型包格式与原版完全相同(包头仍记 128x128,固件加载时照旧换算到 256x144)。

改动:
  common.py   读图按长度认 128x128 / 256x144;整数推理和解码的网格取自实际尺寸(16x16 或 32x18)
  model.py    损失函数的网格取自输出尺寸
  train.py    --data 可给多个目录(逗号分隔,目录后 *N = 重复 N 次);同尺寸成批,两种尺寸交替训练;
              数据增强支持非正方形(--rot 时 256x144 图只转 180 度)
  export.py   测试集可含 256x144;板上自检 golden 取 128x128 图(没有就取中央 128x128)
  label_full.py  新增:手持采集的全画面图用现有模型包自动出框,类别按文件夹强制改正

已验证(云端合成数据):两种尺寸混合训练能收敛,256x144 和 128x128 测试图上整数模型(=TPU)都正确;
label_full.py 解析模型包后的整数推理与导出时的整数模型逐位一致。真实数据还没跑过。

用法:
  1. 采集(yolo_demo_wide):cap apple 60 1.5 等,每张只放一种水果
  2. 出框:py -3.13 label_full.py --captures <采集场景目录> --pack <加宽模型包> --out D:/riscv/dataset_full1
  3. 看 D:/riscv/dataset_full1/_check/ 拼图,框错的文件名写进 D:/riscv/dataset_full1_drop.txt 后重跑第 2 步
  4. 训练:py -3.13 train.py --data D:/riscv/dataset_mix_w,D:/riscv/dataset_full1*3 --test-sessions mixw_t,full1_t --arch wide --out D:/riscv/yolo_fruit4_full_wide

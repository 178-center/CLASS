# CALSS 装甲板识别

## 环境
Ubuntu 22.04 / OpenCV4 / onnxruntime

## 编译运行
cmake -S . -B build_student
cmake --build build_student -j
cd build_student && ./Yang

## 实现说明
- 检测：颜色阈值 → 轮廓 → 灯条配对 → 装甲板
- 位姿：solvePnP + 距离
- 滤波：卡尔曼（状态 x,y,vx,vy,ax,ay），预测未来75帧
- 调参：Q=..., R=4 与 R=36 对比
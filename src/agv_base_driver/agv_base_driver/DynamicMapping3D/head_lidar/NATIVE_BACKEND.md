# 进库点云计算后端

本工程使用 C++17、Eigen 和板卡系统 LAPACK/BLAS。LAPACK 使用与 NumPy 相同的 SVD／特征值分解驱动；SciPy 优化器、边界、损失函数及终止条件保留。pybind11 以整帧 NumPy 数组传递数据，计算循环释放 GIL，不增加 ROS 节点或网络接口。

加速范围：实时候选生成、残差投票、TLS、覆盖、双墙组合评分；起点扫描的极坐标转换、ROI、地图坐标转换、体素质心、候选墙线和三墙模型残差。随机采样仍由 NumPy 按原来的种子和调用顺序提供，候选投票的排序仍使用 NumPy 原顺序。

墙线参考管理、轮式预测、居中控制、稳定确认、减速和停车逻辑继续使用原 Python 代码。起点的独立扫描编排位于 `startup_scan.py`，从本次板卡版本复制，只替换投影和 ROI 调用；其几何函数仅在原隔离启动子进程中安装，不修改原六箱工程文件或入口。

## 选择与回退

独立配置增加 `"compute_backend": "cpp"` 或 `"python"`。命令行 `--compute-backend` 可覆盖配置，例如在原运行命令末尾追加：

```bash
--compute-backend python
```

它只切换计算实现，不切换前墙识别模式。C++ 加载失败、API／源码构建版本不一致或计算异常，会明确报错并使用原停止路径，运行中不自动退回 Python。主入口、控制器和起点子进程均先检查后端，再允许硬件动作。

## 在板卡构建

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
/usr/bin/python3 -B DynamicMapping3D/head_lidar/native/build_native.py \
  --build-dir /tmp/head_lidar_native_build
```

依赖已有的 Python 开发头、pybind11 头文件、Eigen、LAPACK/BLAS 和 CMake。编译使用 `-O3 -ffp-contract=off`，禁用 Eigen 内部并行，没有 `fast-math`。二进制与板卡架构、Python ABI 对应，不可直接在 Windows 运行。`native/build_manifest.json` 保存源码和二进制 SHA256、构建版本、架构和 Python 版本。

## 验证

在板卡工作空间运行同一套测试：

```bash
HEAD_TEST_BACKEND=python /usr/bin/python3 -B -m pytest -q DynamicMapping3D/head_lidar/tests
HEAD_TEST_BACKEND=cpp /usr/bin/python3 -B -m pytest -q DynamicMapping3D/head_lidar/tests
```

原有 22 项兼容回归也应保留，两种后端分别执行：

```bash
HEAD_TEST_BACKEND=cpp /usr/bin/python3 -B -m pytest -q \
  src/agv_base_driver/test/test_mapping_wall.py \
  src/agv_base_driver/test/test_scan_map_transform.py \
  src/agv_base_driver/test/test_latest_scan.py
```

将上面的 cpp 改为 python 可执行 Python 对照。本次独立工程 671 项加兼容回归 22 项，每种后端共 693 项通过。

`tests/validate_native_recordings.py` 使用保存的原始扫描和轮式位姿对比两种后端；`tests/replay_native_startup.py` 用保存的激光／位姿应答走完整起点流程，保留采集总数与丢弃数；`tests/benchmark_native_pipeline.py` 用相同模拟雷达输入和实际日志进程测量更新频率、延迟及 CPU／内存。三者均不执行车辆动作。

观测日志增加 `compute.backend`、`compute.build_version` 和 `compute.api_version`，保留原有点云、内点索引、诊断和耗时字段。旧日志和网页接口不变。性能报告与部署前备份放在 `artifacts/`，实车下坡及运动仍按现场原流程验证。

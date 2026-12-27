# 动态建图统一入口：代码与部署完成

日期：2026-11-08（北京时间）。本轮用户明确暂不实车验证，已完成本地修改、板卡隔离回归、备份、正式部署及部署后验证。未运行新的建图、切图、行驶或货叉测试。

## 正式源码与入口

- 本地：`DynamicMapping3D/`；头顶雷达内部实现：`DynamicMapping3D/head_lidar/`。
- 板卡：`/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/DynamicMapping3D/`。
- 统一启动：`python3 -B -u -m DynamicMapping3D.main --profile head-lidar`，完整命令见 `DynamicMapping3D/HEAD_LIDAR_GUIDE.md`。
- 所有运行代码、C++内核和网页资源均位于正式包内。正式导入检查没有加载任何 `experiments.*` 模块。旧实验目录、地图及会话保留。

## 已实现

1. 保留本次唯一对正完成标志、子进程退出码校验和连续停稳检查，控制器空闲不能替代对正代码完成。记录全局S后开始建图，移动前记录局部S，执行S→A→S，保存三维图及二维投影，保存后/结束前记录原始E，再结束建图。
2. 局部初始化实际发送E的x/y/roll/pitch/yaw及局部S.z；原始E和实际发送值分开记录。
3. 配对的全局/局部完整六维S建立SE(3)关系，使用米、弧度和现有carriage_model的RzRyRx约定。地图、批次、时间、原始锚点和双向矩阵均持久保存。旧会话缺少六维关系时不自动升级放行。
4. 人工退出车厢、在原图覆盖区域停稳后，以同一会话手动执行restore-global；无需回S、不发送驾驶动作。读取当前局部六维位姿转换，完整计算结果另外保留，仅将发送z替换为本批次全局S.z。
5. 两次初始化均在目标三维定位进程就绪后发送initPos3d，以接口受理结束本阶段。匹配度/当前位姿仅显示记录，无反馈显示“暂无反馈”；quality_evaluated=false。LOCALIZED/GLOBAL_RESTORED阶段名称仅兼容，不代表定位效果通过。
6. 地图不符、位姿缺失、切图期间移动、接口失败或ACK丢失均报告错误并保留现场，全局初始化不自动重发。头顶雷达配置不提供自动搬货、自动返程、full或删图调度；保留legacy入口。
7. 递归打包正式内部源码、C++扩展及网页资源，排除settings、运行记录、缓存和备份。按实际板卡快照记录合并基线，拒绝覆盖快照以后的并发修改，支持备份回滚。

## 验证结果

- 本地相关回归：262通过，1项历史固定哈希基线断言排除。
- 板卡隔离Python回归：933通过，1项历史断言排除；最终C++回归：933通过，1项历史断言排除。
- Python全量通过后只增加了坐标预览中的global_S_6d展示、更新提示文字和项目背景；最终C++回归覆盖这些最终源码。
- 正式目录关键回归：115通过，使用C++后端，包括对正完成标志、停车等待、原始E/固定起始z、任意出口位姿转换、错误接口、移动、缺失反馈和全局初始化不重发。
- 99份部署文件哈希完全一致；90份共享源码与安装前一致。正式模块路径、帮助入口、C++自检均通过。
- 运动、几何、控制、计算、前墙融合、诊断、预测居中、参考、扫描、起始扫描及终端输出共11份核心Python文件，C++源码及原ARM二进制均与板卡快照逐字节一致。
- 数学测试含独立SciPy旋转对照、100组非交换旋转/平移、角度跨界、正负90°俯仰、变换方向、起点对应及往返计算。

历史 `legacy_baseline.json` 在本轮前已与既有源码不符，保留原断言和基线，不为本轮改写；本轮另用实时快照和安装器protected前后校验。额外Windows网页/多进程测试出现平台绑定及stdin spawn限制；同组测试在板卡Linux全量回归中通过，未为Windows更改板卡运行逻辑。

## 部署与回滚

- C++全量回归及正式关键回归记录：`/tmp/unified_mapping_20261107_169522fa`；最终打包暂存目录：`/tmp/unified_mapping_20261107_e1a76257`。
- 最终部署包SHA256：`021db85b759be1b374a5e4d8cd6f02c49871a0b04a71e86fdd82f23aa6d1e08c`。全量通过后只修正NATIVE_BACKEND.md中的历史编译/测试路径；最终运行源码与通过C++全量回归的版本完全一致。
- 原始代码部署前备份：`/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/DynamicMapping3D/_backups/20261107T160806_983716Z`。
- 编译说明路径补充发布备份：`/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/DynamicMapping3D/_backups/20261107T161225_905718Z`。完整退回本轮前时，先按该目录remote_installer.py的rollback命令退回说明修订，再按原始代码备份中的同一命令退回功能整合；不要跳过文件并发修改检查。
- 正式收据：`DynamicMapping3D/_deploy/receipt.json`，包含回滚命令；备份中的restore_manifest记录逐文件替换前后哈希。
- 本地部署证据：`deployment.json`、`formal_integrity.json`、`tests_python.json`、`tests_cpp.json`、`tests_formal_cpp.json`、`local_tests.xml`及`static_and_core.json`。

## 留待现场验证

本轮不自动验收定位质量。保存地图是否保持完整历史坐标关系、实际全局/局部对应精度以及非S出口切图后的匹配效果，均仍标记未独立实测验证。

后续按操作说明先原地完整接口，再S→A→S及局部初始化，最后出口外非S位置手动切回全局。使用新批次会话，保留地图。开始前须恢复原全局图正确定位并满足原停车、故障检查。本轮起始只读查询曾报告10032/电机码124，未清故障或放宽运动检查。

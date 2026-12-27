# 第二箱直接坐标缩框（2026-11-11）

本页取代第二箱测试入口中旧的 rolling/immediate 里程计补偿说明。历史采样和分析工具仍保留，第二箱测试不再启动它们。

## 启动

    ./scripts/test_second_box_dynamic.sh --point20 X Y YAW

X/Y 单位为米，YAW 为弧度，使用本次实际点20。需要指定接近方向时增加 --point18 X Y YAW。不传点20会交互询问。准备完仍由原有调度发送路线。

坐标服务默认24Hz。独立启动时可通过 ROS 参数设置读取频率，例如：

    ros2 run mid360_obstacle_avoidance mid360_dynamic_input.py --ros-args -p sample_hz:=50.0 -p status_hz:=2.0

同一 ROS 域只能保留一个坐标发布者。已有 mid360-live-input.service 时，在服务的启动参数上设置频率并重启该服务，不能再并行启动上述节点。launch 使用 start_dynamic_input:=true sample_hz:=50.0 status_hz:=2.0。50Hz 为可配置读取上限，实际吞吐取决于控制器响应；本次未把在线车辆输入服务切换至50Hz。

旧的 --motion-compensation on/shadow、--motion-start immediate、--motion-input native 现在会明确报错。历史采样入口不变。

## 数据流与行为

- 共用 mid360_dynamic_input.py 使用两个长连接：24Hz 读取 TABLE 0x100 的 x/y/yaw，2Hz 读取地图/定位状态；每连接只有一个未完成请求。耗时超过周期时不补发积压请求。
- sample_hz 支持有限的 0～50Hz（不含0），默认24；status_hz 默认2。launch 同名参数会传给读取节点，systemd 输入服务使用脚本默认值。真实速率受控制器响应和网络影响。
- 第二箱独立测试通过 LoadingRoiContext.direct_pose=true 选择直接输入；默认字段为 false，第4、6箱及原有任务公式不变。
- 有符号剩余距离：d=(point20-pose)·normalize(point20-point18)；max_x=min(2.205,1.52+d)。到点1.52m，过冲0.05m时1.47m；后退会恢复边界。继续沿用现有合法ROI尺寸限制。
- 每个有效坐标立即重算，下一帧点云使用最新框；直接任务忽略 SecondBoxMotion 消息，不做轮式传播、预测或点云时间插值。
- 普通读取失败或缺少新坐标保持最后有效框，不更新最后有效坐标的接收时间；下一有效坐标即恢复。首次启动/切换目标必须收到本任务的新坐标。
- 真正的地图/定位绑定变化、任务心跳故障、障碍检测及底盘急停仍走现有逻辑。坐标保持不等于隐藏这些故障。

## 网页与性能

现有 WebSocket 增加 roi_update，只在几何/距离/模式发生变化时发送，最多15Hz。消息带任务、版本、源序号、框集合、剩余距离、holding_pose。轻量消息不刷新完整状态和点云接收时间。

完整状态仍5Hz，多个客户端共享序列化缓存；轻量JSON只在有客户端读取新版本时生成。同帧点云的背景抽样结果和二进制发送包按显示模式缓存并复用，普通点与障碍点共用一次解码和有限值过滤。点云普通10Hz/公网3Hz不变。框与编辑手柄复用，图形按需绘制且不超过30FPS；折叠的诊断不重复格式化。隐藏页面停止高频框和点云推送，恢复只取最新值。网页限频不参与检测节点的坐标计算，也不改写点云实际用框快照。

页面分开显示最新坐标框和最近点云实际使用的框；缺坐标显示“保持上次框，等待坐标”。最近点云框附原点云时间，不当作实时新检测。

## 验证工具

    python3 scripts/benchmark_direct_pose_web.py --seconds 60 --output /tmp/direct-pose-web.json

按0、1、3个页面等效 WebSocket 客户端，各测60秒；仅发送读取、显示配置及点云ACK，无车辆/检测控制写入。CPU的100%表示占满一个核。该测试覆盖板卡服务负载，不包含远程浏览器渲染CPU。

浏览器实际页面验证需要可用的 X11 DISPLAY；当前板卡Chromium不支持headless平台：

    python3 scripts/check_direct_pose_browser.py --display :97
    python3 scripts/check_direct_pose_browser.py --display :97 --url http://127.0.0.1:8090/ --workbench

隔离ROS直接坐标用例覆盖断流保持、恢复、目标重绑定和旧补偿隔离；C++ geometry 用例覆盖24/50Hz、斜向、到点、过冲及后退。

接口已新增字段，更新时需重建 mid360_obstacle_avoidance 并同时重启使用这些消息的检测、网页、输入和监控进程。服务切换应在第二箱测试退出、监控关闭时进行。

本次构建、测试、CPU与读取速率实测见 [验证记录](DIRECT_POSE_VALIDATION_20261111.md)。

## 2026-11-12 性能增量

主货箱网页显式开启 web_lazy_cloud:=true，其他实例默认false。有可见、已配置且未等待ACK的点云客户端时，单个后台工作单元处理最新原始帧；无客户端或隐藏时不解码。ROS接收回调保留一份原始点云，不将大数据数组展开为Python对象；二进制和抽样结果共享。回调接收、后台解码及发送时间分开，恢复不伪造新鲜度。

可选 timing_enabled:=true 分别在输入、检测或网页节点启动时开启，默认false。诊断输出为小型std_msgs/String：/mid360_dynamic_input/timing、/mid360_obstacle_avoidance/timing、/mid360_web_editor/timing。记录单调时间和原坐标序号／点云时间戳，不改业务消息接口。

只读链路采样：source环境后运行 /usr/bin/python3 scripts/profile_dynamic_pipeline.py --seconds 60 --output /tmp/pipeline.json。该工具使用固定executor，只订阅，不增加控制器读取。状态重发不当新点云；端到端观察延迟包含ROS订阅者调度，不等于纯算法处理耗时。实际服务CPU和缺帧结论以同负载实测报告为准。

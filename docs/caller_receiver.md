# 呼叫器接收模块（仅通讯，不派车）

板卡目录：`/home/neardi/ws_livox/src/agv_base_driver`。调用示例：

```python
from agv_base_driver.caller_receiver import CallerReceiver
with CallerReceiver(caller=2, button=1) as receiver:
    print(receiver.status())
    event = receiver.get_event(timeout=30)
    if event:
        print(event.event_id, event.caller_id, event.button, event.action, event.received_at)
        # 未来任务程序先持久记录接单，再明确调用此接口。
        print(receiver.acknowledge(event.event_id))
```

`status()` 的 `baseline` 表示启动或重连时已有状态，不作为新事件；由业务明确调用 `reset_baseline()` 才会复位。`acknowledge()` 对事件写一次并读回，回执丢失后只读核对，确认不了不自动重写。进程重启不能恢复旧事件ID，设备没有按键序号，快速连按可能合并。注意先取得串口锁；无权限、设备离线或GPIO初始化失败时启动报错。`close()`不复位按钮或发车辆指令。

测试需板卡终端：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
sudo /usr/bin/python3 lora_caller.py --caller 2 --button 1 --test
```

启动若提示残留，现场核对后在该终端输入 `r` 回车明确清除；然后等“可以按键”。每按一次请松开，等“回读确认复位”再按下一次，实体灯是否熄灭需现场观察。Ctrl+C退出。可以加 `--log /绝对路径/文件.jsonl` 保存事件。自动复位仅在测试模式，非测试的 `--button 1` 只接收并保留待确认事件，业务应通过Python接口显式确认。没有传 `--button` 的旧命令保持原有行为；旧 `--test` 会清除所有启动残留，应了解旧行为后使用。模块尚未接入六箱或自动派车。

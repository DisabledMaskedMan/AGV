# 呼叫器忙碌提示预留接口

当前六箱程序不读写任务标志，也不会启动呼叫器。下面是独立接口，留待未来任务调度程序接入；标志不能反映车辆真实状态，其他独立控制程序也不受它覆盖。

普通测试沿用原行为：

```bash
cd ~/ws_livox/src/agv_base_driver
sudo env PYTHONPATH=. python3 -u -m agv_base_driver.lora_caller --caller 2 --button 1 --test
```

需要单独测试预留的忙碌提示时，可显式添加 `--busy-aware`。它读取 `~/ws_livox/.six_box_task_state.json`；busy 为 1 或文件缺失、损坏时，收到按键会记录、忽略呼叫并快闪约 3 秒；busy 为 0 则正常确认复位。它不会派车或排队。测试前确认实体灯及按钮环境，启动残留需要核对后输入 `r` 回车复位。

```bash
cd ~/ws_livox/src/agv_base_driver
sudo env PYTHONPATH=. python3 -u -m agv_base_driver.lora_caller --caller 2 --button 1 --test --busy-aware
```

监听须持续运行；Ctrl+C 退出，没有设置开机自启。忙碌提示模式日志默认追加到 `~/ws_livox/logs/caller_events.jsonl`，也可通过 `--log` 指定。

未来调度程序可以使用 `agv_base_driver.task_busy` 的 `read_state()`、`begin()` 和 `complete(run_id)` 管理持久化状态。首次使用时状态不存在并视为未知，`begin()` 要求先确认空闲；`complete` 需要匹配本次 run_id。下面的状态查看和人工复位操作也是独立工具，不会启动或控制车辆：

```bash
cd ~/ws_livox/src/agv_base_driver
PYTHONPATH=. python3 -m agv_base_driver.task_busy status
# 仅在现场核对车辆和任务状态后执行：
PYTHONPATH=. python3 -m agv_base_driver.task_busy reset --confirm
```

人工复位检查现有六箱批次锁，六箱运行时拒绝复位。将来接入时，需由调度程序负责在任务开始、完成、异常和重启时正确维护标志；目前没有任何任务自动调用这个接口。

`CallerReceiver.acknowledge_busy(event_id)` 提供忙碌事件确认与快闪，串口读写由接收工作线程统一处理。按键和灯状态位于同一个寄存器，无法原子比较写入；快速连按或写入期间再次按键可能丢失，无法保证每次按键都被识别。写入结果不明不会盲目重发。3 秒从寄存器确认后计时，实际实体灯受无线延迟和设备休眠影响，需现场验证。

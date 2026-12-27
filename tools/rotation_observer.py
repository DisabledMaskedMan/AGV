#!/usr/bin/env python3
"""只读记录独立掉头。默认等一轮，--check 只采样，--replay FILE 离线分析。

1202 只旁听本机发出的 cmd_vel，不建立控制连接。6060 只读 TABLE 和状态。
输出 JSONL 使用板卡单调时钟（秒），命令时间为网卡抓取时间换算值，
反馈时间为收到应答的时刻，并非定位计算时间。角度单位为度。
"""
import argparse
import datetime as dt
import json
import math
import os
from pathlib import Path
import queue
import struct
import subprocess
import threading
import time

HOST = "192.168.31.7"
LOGS = Path.home() / "ws_livox/logs/rotation_observer"
TABLE = {"cmd": "table", "command": "get", "reads": [
    {"address": addr, "len": n, "type": "float", "cmd": "read"}
    for addr, n in (("100", 12), ("60", 12), ("24", 4), ("20", 4), ("40", 16))]}
STATUS = {"cmd": "getAgvStatus"}
CAPTURE = ["sudo", "-n", "/usr/bin/tcpdump", "-p", "-nn", "-i", "eth1",
           "-Q", "out", "--immediate-mode", "-U", "-s", "4096", "-w", "-",
           "tcp and dst host " + HOST + " and dst port 1202"]
clock = time.monotonic


def number(v):
    x = float(v)
    if not math.isfinite(x):
        raise ValueError("non-finite")
    return x


def deg(v):
    return math.degrees(number(v))


def delta(a, b):
    return (b - a + 180) % 360 - 180


def parse_feedback(data, is_table):
    if is_table:
        rows = {str(r["address"]).lower().removeprefix("0x"): r["value"] for r in data}
        p, o = rows["100"], rows["60"]
        return dict(kind="table", x=number(p[0]), y=number(p[1]), yaw=deg(p[2]),
                    ox=number(o[0]), oy=number(o[1]), odom=deg(o[2]), wheel=deg(rows["24"][0]),
                    speed20_mps=number(rows["20"][0]),
                    control40=[number(x) for x in rows["40"]])
    p, v = data["pos"], data["agvSpeed"]
    return dict(kind="status", x=number(p["x"]), y=number(p["y"]), yaw=deg(p["theta"]),
                omega=deg(v["t"]), vx=number(v["x"]), prob=number(data["pose_probability"]),
                movement=data.get("movement"), odomhz=data.get("odomhz"), scanhz=data.get("scanhz"),
                map=p.get("mapname"), version=data.get("version"))


def read_one(ws, is_table):
    start = clock()
    ws.send(json.dumps(TABLE if is_table else STATUS))
    expected = "table_reads_result" if is_table else "agvStatus_result"
    for _ in range(8):
        ws.settimeout(max(.01, start + .45 - clock()))
        reply = json.loads(ws.recv())
        now = clock()
        if reply.get("cmd") == expected and reply.get("code", 0) in (0, "0", None):
            return dict(t=now, rtt_ms=round(1000*(now-start), 3),
                        **parse_feedback(reply["data"], is_table))
    raise ValueError("没有匹配应答")


class Stream:
    """仅还原本机 websocket-client 发出的无压缩文本帧。跳过重传，断流明确标记。"""
    def __init__(self):
        self.buf = bytearray()
        self.seq = None
        self.upgrade = True

    def feed(self, seq, payload):
        if self.seq is not None:
            skip = (self.seq - seq + 2**31) % 2**32 - 2**31
            if skip < 0:
                raise ValueError("TCP gap")
            payload = payload[skip:]
        if not payload:
            return
        self.seq = ((self.seq if self.seq is not None else seq) + len(payload)) % 2**32
        b = self.buf
        b.extend(payload)
        if self.upgrade:
            if len(b) < 4:
                return
            if b.startswith(b"GET "):
                end = b.find(b"\r\n\r\n")
                if end < 0:
                    if len(b) > 16384:
                        raise ValueError("oversize header")
                    return
                del b[:end+4]
            self.upgrade = False
        while len(b) >= 2:
            op, n = b[0], b[1] & 127
            if not b[1] & 128 or op not in (129, 136, 137, 138):
                raise ValueError("unsupported websocket frame")
            extra = 0 if n < 126 else (2 if n == 126 else 8)
            if len(b) < 2 + extra:
                return
            if extra:
                n = int.from_bytes(b[2:2+extra], "big")
            if n > 16384:
                raise ValueError("oversize frame")
            k = 2 + extra
            if len(b) < k + 4 + n:
                return
            raw = bytes(b[k+4+i] ^ b[k+i%4] for i in range(n))
            del b[:k+4+n]
            if op != 129:
                continue
            msg = json.loads(raw)
            pkt = msg.get("packet", {})
            if (pkt.get("cmd"), pkt.get("region"), pkt.get("index")) != ("region", "cmd_vel", 1):
                continue
            v = msg["msg"]
            yield dict(kind="cmd", xvel=number(v["xvel"]), target_wheel=deg(v["wheelTheta"]),
                       thetavel=number(v["thetavel"]), isRemote=v.get("isRemote"))


def packets(pipe, events, offset):
    streams = {}
    try:
        header = pipe.read(24)
        endian = {bytes.fromhex("d4c3b2a1"): "<", bytes.fromhex("a1b2c3d4"): ">"}[header[:4]]
        if struct.unpack_from(endian+"I", header, 20)[0] != 1:
            raise ValueError("expected Ethernet")
        events.put(dict(kind="ready", t=clock()))
        while True:
            h = pipe.read(16)
            if not h:
                break
            sec, us, n, size = struct.unpack(endian+"IIII", h)
            if n > 65536:
                raise ValueError("pcap length")
            frame = pipe.read(n)
            if frame[12:14] != b"\x08\x00" or len(frame) < 54 or frame[23] != 6:
                continue
            tcp = 14 + (frame[14] & 15)*4
            port, dest, seq = struct.unpack_from("!HHI", frame, tcp)
            if dest != 1202 or frame[30:34] != bytes(map(int, HOST.split("."))):
                continue
            flags = frame[tcp+13]
            if flags & 2:
                streams.pop(port, None)
            data = frame[tcp+(frame[tcp+12] >> 4)*4:14+int.from_bytes(frame[16:18], "big")]
            stamp = sec + us/1e6 - offset
            if data:
                try:
                    if size > n:
                        raise ValueError("truncated")
                    stream = streams.setdefault(port, Stream())
                    for item in stream.feed(seq, data):
                        events.put(dict(t=stamp, port=port, **item))
                except (ValueError, TypeError, KeyError, AttributeError) as exc:
                    streams.pop(port, None)
                    events.put(dict(kind="gap", t=stamp, port=port, error=type(exc).__name__))
            if flags & 5:
                streams.pop(port, None)
    except Exception as exc:
        events.put(dict(kind="capture_error", t=clock(), error=str(exc)[:100]))
    finally:
        events.put(dict(kind="capture_end", t=clock()))


def standalone(port):
    """只认独立测试进程实际持有的 1202 连接，避免将别的任务误记为掉头。"""
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            if path.stat().st_uid != os.getuid():
                continue
            args = path.read_bytes().split(b"\0")
            if not any(a.split(b"/")[-1] == b"rotate_in_place_test.py" for a in args):
                continue
            sockets = set()
            for fd in (path.parent/"fd").iterdir():
                try:
                    sockets.add(os.readlink(fd))
                except OSError:
                    pass
            for line in Path("/proc/net/tcp").read_text().splitlines()[1:]:
                f = line.split()
                if (int(f[1].split(":")[1], 16) == port and int(f[2].split(":")[1], 16) == 1202
                        and "socket:["+f[9]+"]" in sockets):
                    angle = next((a.split(b"=",1)[1] for a in args if a.startswith(b"--angle=")), None)
                    if b"--angle" in args:
                        angle = args[args.index(b"--angle")+1]
                    return dict(pid=int(path.parent.name), angle=number(angle) if angle else None)
        except (OSError, ValueError, IndexError):
            continue
    return None


def summarize(rows):
    rows = sorted(rows, key=lambda a:a["t"])
    tab, st, cmd = ([a for a in rows if a["kind"] == k] for k in ("table","status","cmd"))
    meta = next((a for a in rows if a["kind"] == "start"), {})
    start = meta.get("t", rows[0]["t"] if rows else 0)
    out = dict(start_local=meta.get("local"), mode=meta.get("mode"), angle=meta.get("angle"), table_n=len(tab),
               status_n=len(st), cmd_n=len(cmd), errors=sum(a["kind"] in ("gap","read_error","capture_error","capture_end") for a in rows),
               events={}, intervals={}, warnings=[])
    def first(seq, after, ok):
        return next((a["t"] for a in seq if after is not None and a["t"] >= after and ok(a)), None)
    def nearest(seq, t):
        if seq and t is not None:
            a = min(seq, key=lambda v:abs(v["t"]-t))
            if abs(a["t"]-t) <= .15:
                return a
    move = first(cmd, start, lambda a:abs(a["xvel"])>.0001)
    stop = first(cmd, move, lambda a:abs(a["xvel"])<=.0001 and abs(a["target_wheel"])>70)
    ret = first(cmd, stop, lambda a:abs(a["target_wheel"])<5)
    home = first(tab, ret, lambda a:abs(a["wheel"])<=math.degrees(.06))
    end = first(tab, home+5 if home is not None else None, lambda a:True)
    settled = angular_quiet = None
    if stop is not None:
        for a in tab:
            t = a["t"]
            if t < stop:
                continue
            win = [b for b in tab if t <= b["t"] <= t+.24]
            if len(win)<3 or win[-1]["t"]-t<.15:
                continue
            rates = [b for b in st if t<=b["t"]<=win[-1]["t"]]
            if (len(rates)<2 or max(abs(b["omega"]) for b in rates)>=1.2
                    or max(abs(delta(a["odom"],b["odom"])) for b in win)>=.18
                    or max(v["t"]-u["t"] for u,v in zip(win,win[1:]))>=.12):
                continue
            if angular_quiet is None:
                angular_quiet = rates[0]["t"]
            # 角速度回零后仍可能沿回正的舵轮方向滑行。等待速度、运动标志及里程计共同确认。
            if (all(abs(b["vx"])<.01 and b.get("movement") in (0,"0") for b in rates)
                    and all("ox" in b and "oy" in b for b in win)
                    and max(math.hypot(b["ox"]-a["ox"],b["oy"]-a["oy"]) for b in win)<.003):
                settled = rates[0]["t"]
                break
    # 反馈速度仅用于诊断。连续 0.30 秒近零且采样完整才标记，不能替代人工确认。
    if stop is not None and any("speed20_mps" in a for a in tab):
        trace = out["braking_20"] = {"samples": [], "near_zero_s": None}
        for rel in (-3,-2,-1,-.5,0,.25,.5,1,1.5,2,2.5,3,4,5):
            a = nearest(tab, stop+rel)
            if a and "speed20_mps" in a:
                entry = dict(s=round(a["t"]-stop,4), speed20_mps=a["speed20_mps"])
                b = nearest(tab, a["t"]-.25)
                if b and .15 <= a["t"]-b["t"] <= .35:
                    entry["odom_deg_s"] = round(delta(b["odom"],a["odom"])/(a["t"]-b["t"]),2)
                trace["samples"].append(entry)
        begin = last = None
        for a in tab:
            if a["t"] < stop:
                continue
            if last is None or a["t"]-last > .12:
                begin = None
            last = a["t"]
            if abs(a.get("speed20_mps",math.inf)) >= .01:
                begin = None
                continue
            if begin is None:
                begin = last
            if last-begin >= .30:
                trace["near_zero_s"] = round(begin-stop,4)
                break
        if ret is not None and (begin is None or trace["near_zero_s"] is None or begin+.3>ret):
            out["warnings"].append("回舵前未观察到连续 0.30 秒 0x20 速度低于 0.01 m/s")
    if any(row["kind"] == "next_turn" for row in rows):
        out["warnings"].append("下一轮已启动，上一轮只统计到交接前")
    marks = dict(steer=start if cmd else None, rotate=move, zero_cmd=stop, still_estimate=settled,
                 angular_quiet=angular_quiet, return_cmd=ret, wheel_home=home, after_5s=end)
    if stop is not None:
        tail = [a for a in cmd if a["t"]>=stop]
        out["cmds_from_zero"] = len(tail)
        out["max_abs_xvel_from_zero"] = max(abs(a["xvel"]) for a in tail)
    for label,t in marks.items():
        if t is None:
            continue
        event = out["events"][label] = dict(s=round(t-start,4))
        for key, seq, cols in (("table",tab,("yaw","odom","wheel","x","y")),
                               ("status",st,("yaw","omega","prob","vx"))):
            b = nearest(seq,t)
            if b:
                event[key] = {k:round(b[k],5) for k in cols}
                if key == "table" and "speed20_mps" in b:
                    event[key]["speed20_mps"] = b["speed20_mps"]
                    event[key]["control40"] = b.get("control40")
                event[key]["dt_ms"] = round(1000*(b["t"]-t),2)
    for left,right in [("steer","rotate"),("rotate","zero_cmd"),("zero_cmd","still_estimate"),
                       ("zero_cmd","return_cmd"),("return_cmd","wheel_home"),("wheel_home","after_5s"),
                       ("zero_cmd","after_5s"),("steer","after_5s")]:
        a,b = nearest(tab,marks[left]),nearest(tab,marks[right])
        if a and b:
            chunk = [r for r in tab if a["t"]<=r["t"]<=b["t"]]
            def turn(k):
                return round(sum(delta(u[k],v[k]) for u,v in zip(chunk,chunk[1:])),4)
            out["intervals"][left+"__"+right] = dict(
                yaw_deg=turn("yaw"), odom_deg=turn("odom"),
                xy_m=round(math.hypot(a["x"]-b["x"],a["y"]-b["y"]),4))
            if all("ox" in r and "oy" in r for r in (a,b)):
                out["intervals"][left+"__"+right]["odom_xy_m"] = round(
                    math.hypot(a["ox"]-b["ox"],a["oy"]-b["oy"]),4)
    if meta.get("angle") is not None and move is not None and tab and tab[0]["t"] < move:
        out["target_estimate_deg"] = round(delta(0,tab[0]["yaw"]+meta["angle"]),4)
        for event in out["events"].values():
            if "table" in event:
                event["error_estimate_deg"] = round(delta(event["table"]["yaw"],out["target_estimate_deg"]),4)
    if out["errors"]:
        out["warnings"].append("存在缺帧或读取错误，请核对原始记录")
    if meta.get("mode")=="observe" and end is None:
        out["warnings"].append("阶段不完整，不能据此判断完整掉头")
    if ret is not None and (settled is None or settled>ret):
        out["warnings"].append("回舵前未观察到足够的停稳证据")
    if st:
        out["min_prob"] = round(min(a["prob"] for a in st),5)
    if tab:
        active = [a for a in tab if move is not None and move<=a["t"] and (stop is None or a["t"]<=stop)]
        for name,seq in (("table_rate",tab),("drive_window",active)):
            if len(seq)<2:
                continue
            duration = seq[-1]["t"]-seq[0]["t"]
            if duration<=0:
                continue
            rate = out[name] = dict(samples=len(seq),duration_s=round(duration,4),
                                    read_hz=round((len(seq)-1)/duration,2))
            for field in ("yaw","odom"):
                steps = [abs(delta(a[field],b[field])) for a,b in zip(seq,seq[1:])]
                rate[field+"_changes_hz"] = round(sum(d>1e-5 for d in steps)/duration,2)
                rate[field+"_max_step_deg"] = round(max(steps),5)
        out["max_table_gap_ms"] = round(1000*max((b["t"]-a["t"] for a,b in zip(tab,tab[1:])),default=0),2)
        out["max_rtt_ms"] = max(a["rtt_ms"] for a in tab+st)
        if out["max_table_gap_ms"]>150:
            out["warnings"].append("TABLE 采样间隔超过 150 ms，请检查通信和调度")
    # 保留停滞窗口的起止、里程计增量和下一次更新。间断采样不能算作定位冻结。
    out["stale_candidates"],out["steps"] = [],[]
    anchor = None
    for a,b in zip(tab,tab[1:]):
        if b["t"]-a["t"]>.15:
            anchor = None
            continue
        if anchor is None:
            anchor = a
        dy = delta(a["yaw"],b["yaw"])
        if abs(dy)>=5:
            out["steps"].append(dict(s=round(b["t"]-start,4),dt_ms=round(1000*(b["t"]-a["t"]),2),
                                     yaw_deg=round(dy,3),odom_deg=round(delta(a["odom"],b["odom"]),3)))
        if abs(delta(anchor["yaw"],b["yaw"]))>.05 or b is tab[-1]:
            last = a if abs(delta(anchor["yaw"],b["yaw"]))>.05 else b
            do = delta(anchor["odom"],last["odom"])
            if last["t"]-anchor["t"]>=.15 and abs(do)>=2:
                out["stale_candidates"].append(dict(s=round(anchor["t"]-start,4),
                    duration=round(last["t"]-anchor["t"],4),odom_deg=round(do,3),
                    next_yaw_step=round(dy,3) if last is a else None))
            anchor = b
    return out


def start_identity(a):
    if (a["kind"] == "cmd" and abs(a["xvel"]) < .0001
            and 80 < abs(a["target_wheel"]) < 100):
        return standalone(a["port"])
    return None


def collect(events, first, identity, check, offset, write, fast=False):
    import websocket
    t0 = first["t"]
    local = dt.datetime.fromtimestamp(t0+offset, dt.timezone(dt.timedelta(hours=8)))
    write(dict(kind="start", t=t0, local=local.isoformat(), mode="check" if check else "observe",
               clock_offset=offset, table_requested_hz=100 if fast else 20, **identity))
    if not check:
        write(first)
    ws = None
    moved = stopped = returning = False
    home = None
    failures = 0
    status_due = 0
    until = t0 + (check or 75)
    due = clock()
    try:
        while clock() < until:
            while not events.empty():
                a = events.get_nowait()
                if a["kind"] in ("capture_error", "capture_end"):
                    write(a)
                    raise RuntimeError("指令旁听中断")
                if check:
                    continue
                if a.get("port") != first.get("port"):
                    # A new independent test can start during the previous 5 s tail.
                    next_id = start_identity(a)
                    if next_id:
                        write(dict(kind="next_turn", t=a["t"], pid=next_id["pid"]))
                        return a, next_id
                    continue
                write(a)
                if a["kind"] == "cmd":
                    if abs(a["xvel"])>.0001:
                        moved = True
                    elif moved and abs(a["target_wheel"])>70:
                        stopped = True
                    elif stopped and abs(a["target_wheel"])<5:
                        returning = True
            if not check and not moved and clock()-t0 > 12:
                break
            if clock()<due:
                time.sleep(max(0.0, min(due-clock(), .05)))
                continue
            # 单连接串行，积压时跳过，不补发。高频只用于测量旋转中的反馈变化。
            due = clock()+(.01 if fast else .05)
            try:
                if ws is None:
                    ws = websocket.create_connection("ws://"+HOST+":6060", timeout=.6)
                r = read_one(ws, True)
                write(r)
                if returning and home is None and abs(r["wheel"])<=math.degrees(.06):
                    home = r["t"]
                    until = home + 6
                if clock()>=status_due:
                    status_due = clock()+.10
                    write(read_one(ws, False))
                failures = 0
                if home is not None and r["t"]>=home+5:
                    break
            except (OSError, ValueError, IndexError, KeyError, TypeError, websocket.WebSocketException) as exc:
                write(dict(kind="read_error", t=clock(), error=type(exc).__name__))
                if ws is not None:
                    ws.close(timeout=.1)
                    ws = None
                failures += 1
                if failures>=3:
                    raise RuntimeError("连续三次读取失败，监测结束") from exc
                due = clock()+.2
    finally:
        if ws is not None:
            ws.close(timeout=.1)


def monitor(args):
    import websocket  # 等待之前预加载，避免首次采样时导入耗时
    offset = time.time()-clock()
    events = queue.Queue()
    LOGS.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen(CAPTURE, stdout=subprocess.PIPE, stdin=subprocess.DEVNULL,
                            start_new_session=True)
    thread = threading.Thread(target=packets, args=(proc.stdout,events,offset), daemon=True)
    thread.start()
    try:
        ready = events.get(timeout=5)
        if ready["kind"]!="ready":
            raise RuntimeError("无法旁听 1202，检查 eth1 与 tcpdump 权限")
        deadline = clock() + args.wait
        pending = None
        count = 1 if args.check else args.rounds
        if not args.check:
            print("已就绪，只读等待独立掉头，最多 %d 轮，等待窗口 %d 秒" % (count,args.wait),flush=True)
        for index in range(count):
            if args.check:
                first, identity = dict(t=clock()), {}
            elif pending:
                first, identity = pending
                if first["t"] > deadline:
                    return
            else:
                identity = None
                while clock() < deadline:
                    try:
                        a = events.get(timeout=max(.01,deadline-clock()))
                    except queue.Empty:
                        break
                    if a["kind"] in ("capture_error","capture_end"):
                        raise RuntimeError("旁听中断")
                    identity = start_identity(a)
                    if identity:
                        first = a
                        break
                if not identity or first["t"] > deadline:
                    print("等待窗口结束", flush=True)
                    return
            label = "check" if args.check else "turn"
            tag = dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).strftime("%Y%m%d_%H%M%S_%f")
            path = LOGS / (label+"_"+tag+".jsonl")
            rows = []
            with path.open("x", encoding="utf-8", buffering=1) as log:
                def write(a):
                    log.write(json.dumps(a, ensure_ascii=False, allow_nan=False)+"\n")
                    rows.append(a)
                print("记录文件", path, flush=True)
                try:
                    pending = collect(events,first,identity,args.check,offset,write,args.fast)
                finally:
                    report = summarize(rows)
                    summary = path.with_suffix(".summary.json")
                    summary.write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n", encoding="utf-8")
                    print("摘要文件",summary,flush=True)
                    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    finally:
        # SIGTERM 经 sudo 转发给 tcpdump。脚本本身无须以 root 身份执行。
        if proc.poll() is None:
            proc.terminate()
        proc.wait(timeout=4)
        thread.join(timeout=1)
        proc.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fast",action="store_true",help="以 10 ms 为最短间隔读取 TABLE，记录实际采样率")
    parser.add_argument("--rounds",type=int,default=1,choices=range(1,21),
                        help="最多记录的独立测试轮数，仅读取，不控制车辆")
    g = parser.add_mutually_exclusive_group()
    g.add_argument("--check", type=int, choices=range(1,11), help="只读自检秒数")
    g.add_argument("--wait", type=int, default=600, help="等待独立掉头的总窗口，默认 600 秒")
    g.add_argument("--replay", type=Path, help="离线重算 JSONL 摘要")
    args = parser.parse_args()
    if args.replay:
        with args.replay.open(encoding="utf-8") as f:
            print(json.dumps(summarize([json.loads(line) for line in f if line.strip()]),
                             ensure_ascii=False,indent=2))
        return
    if not 1<=args.wait<=3600:
        parser.error("等待时间应在 1 到 3600 秒之间")
    try:
        monitor(args)
    except KeyboardInterrupt:
        print("监测已退出。")


if __name__=="__main__":
    main()

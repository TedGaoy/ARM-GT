"""One serial owner for telemetry, lossless teaching and explicit replay commands.

The UI polls latest-value poses; recording sees every decoded sample first.
ReadWrite is enabled only by the teaching UI; legacy receive-only users remain supported.
"""
from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time

from PySide6 import QtCore as C
from PySide6.QtSerialPort import QSerialPort

from telemetry import Decoder, device_restarted, elapsed_ms
from teach import Recorder, Trajectory, Sender, frame


class Mailbox:
    def __init__(self):
        self.lock = threading.Lock()
        self.state = "stopped"
        self.error = self.record_error = ""
        self.bytes = self.poses = self.rejected = self.epoch = 0
        self.pose = self.full = self.gc = self.limits = self.info = self.header = None
        self.pose_at = None
        self.previous = None
        self.arrivals = deque(maxlen=200)
        self.gaps = deque(maxlen=200)
        self.raw_path = None
        self.teach = '未录制'; self.trajectory_path = None

    def publish(self, packets, byte_count, rejected):
        now = time.monotonic()
        with self.lock:
            self.bytes += byte_count
            self.rejected = rejected
            for p in packets:
                if self.previous is not None and device_restarted(p, self.previous):
                    self.pose = self.full = self.gc = self.limits = self.info = None
                    self.pose_at = None
                    self.arrivals.clear()
                    self.gaps.clear()
                    self.epoch += 1
                self.previous = self.header = p
                if p.usable:
                    if self.state == "recording":
                        self.error = ""
                    duplicate = self.pose is not None and self.pose.ms == p.ms and self.pose.seq == p.seq
                    if not duplicate:
                        if self.pose is not None:
                            self.gaps.append(elapsed_ms(p.ms, self.pose.ms))
                        self.poses += 1
                        self.arrivals.append(now)
                    self.pose, self.pose_at = p, now
                    if p.kind == "pose":
                        self.full = p
                elif p.kind in ("pose", "fast"):
                    self.pose_at = None
                if p.kind == "gc":
                    self.gc = p
                if p.kind == "limits":
                    self.limits = p
                if p.kind == 'info':
                    self.info = p

    def snapshot(self):
        with self.lock:
            return {"state": self.state, "error": self.error, "record_error": self.record_error,
                    "bytes": self.bytes, "poses": self.poses, "rejected": self.rejected,
                    "epoch": self.epoch, "pose": self.pose, "full": self.full, "gc": self.gc, "limits": self.limits,
                    "header": self.header, "pose_at": self.pose_at, "info": self.info,
                    "arrivals": tuple(self.arrivals), "gaps": tuple(self.gaps), "raw_path": self.raw_path,
                    'teach':self.teach,'trajectory_path':self.trajectory_path}


class Worker(C.QObject):
    def __init__(self, port, root, mailbox, factory=QSerialPort, control=False):
        super().__init__()
        self.port, self.root, self.box, self.factory = port, Path(root), mailbox, factory
        self.serial = None
        self.raw = None
        self.decoder = Decoder()
        self.last_publish = 0.
        self.control=control;self.recorder=None;self.sender=None;self.tr_buffer=b''
        self.tr_status=None;self.tr_at=0.;self.timer=None;self.tx_log=None

    @C.Slot()
    def start(self):
        self.serial = self.factory()
        if isinstance(self.serial, C.QObject):
            self.serial.setParent(self)
        self.serial.setPortName(self.port)
        self.serial.setBaudRate(115200)
        self.serial.setDataBits(QSerialPort.Data8)
        self.serial.setParity(QSerialPort.NoParity)
        self.serial.setStopBits(QSerialPort.OneStop)
        self.serial.setFlowControl(QSerialPort.NoFlowControl)
        self.serial.readyRead.connect(self.receive)
        self.serial.errorOccurred.connect(self.error)
        if not self.serial.open(C.QIODevice.ReadWrite if self.control else C.QIODevice.ReadOnly):
            with self.box.lock:
                self.box.error = self.serial.errorString() + "；端口占用时可改用日志跟随。"
                self.box.state = "error"
            return
        self.serial.setDataTerminalReady(False)
        self.serial.setRequestToSend(False)
        with self.box.lock:
            self.box.state = "recording"
        try:
            directory = self.root / "Logs/Serial"
            directory.mkdir(parents=True, exist_ok=True)
            name = datetime.now().strftime("viewer_%Y%m%d_%H%M%S_%f.log")
            self.box.raw_path = directory / name
            self.raw = self.box.raw_path.open("xb")
        except OSError as error:
            self.box.record_error = f"原始日志未能保存：{error}"
        self.publish_status()
        if self.control:
            if self.box.raw_path is not None:
                try:self.tx_log=self.box.raw_path.with_suffix('.tx.jsonl').open('x',encoding='utf-8')
                except OSError as error:self.box.record_error=f'无法建立下发日志：{error}'
            self.timer=C.QTimer(self);self.timer.timeout.connect(self.control_tick);self.timer.start(20)
            self.write(frame(6))

    def write(self,data):
        if not self.control or self.serial.write(data)!=len(data):
            raise OSError('串口下发未能入队')
        if self.tx_log:
            try:
                self.tx_log.write(json.dumps({'host_s':time.monotonic(),'queued_hex':data.hex()})+'\n');self.tx_log.flush()
            except OSError as error:self.box.record_error=f'下发日志写入失败：{error}'

    def current(self):
        box=self.box.snapshot()
        return (box['pose'].values('angle_deg') if box['pose'] is not None and box['pose_at'] is not None
                and time.monotonic()-box['pose_at']<.5 else None)

    @C.Slot(str)
    def command(self,payload):
        try:
            c=json.loads(payload);op=c['op']
            if op=='record':
                if self.recorder or self.sender:raise ValueError('先结束当前录制或回放')
                pose=self.box.snapshot()['pose']
                if self.current() is None or pose.mode!='GC_ACTIVE':raise ValueError('收到 GC_ACTIVE 实测反馈后才能开始拖动示教')
                self.recorder=Recorder(c['path'],c['mapping']);self.box.trajectory_path=c['path']
                self.box.teach='正在录制'
            elif op=='end':
                if self.recorder:self.recorder.close();self.recorder=None;self.box.teach='示教已保存'
            elif op=='play':
                if self.recorder or self.sender:raise ValueError('先结束当前录制或回放')
                if not self.control or time.monotonic()-self.tr_at>2:raise ValueError('没有 teach3 固件回报；请烧录本轮固件，并确认同一串口可双向通信')
                if self.tr_status.get('v',1)<3:raise ValueError('当前固件仍是旧接收实现，请用原 control 烧录 teach3 后再回放')
                pose=self.box.snapshot()['pose']
                if self.current() is None or pose.mode not in ('GC_ACTIVE','GC_HOLD'):
                    raise ValueError('等待新鲜 GC_ACTIVE / GC_HOLD 反馈后再开始实机回放')
                trajectory=Trajectory(c['path'])
                if trajectory.metadata!=c['mapping']:raise ValueError('轨迹与当前模型参考零点/方向不同')
                # Validate the whole file before asking firmware to leave gravity mode.
                list(trajectory.points(c['speed'],self.current()))
                self.sender=Sender(trajectory,c['speed'],self.write)
            elif op in ('stop','drag'):
                if not self.tr_status or time.monotonic()-self.tr_at>2:raise ValueError('没有新鲜回放协议状态')
                self.write(frame(4 if op=='stop' else 5,self.tr_status['sid']))
                self.sender=None;self.box.teach='已请求停止保持' if op=='stop' else '已请求恢复重力补偿'
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.box.teach=str(error)

    @C.Slot()
    def control_tick(self):
        if self.sender:
            try:
                self.sender.tick();self.box.teach=self.sender.phase
                if self.sender.done:self.sender=None
            except (OSError,ValueError) as error:
                self.box.teach=str(error);self.sender=None

    @C.Slot()
    def receive(self):
        data = bytes(self.serial.readAll())
        if self.raw is not None:
            try:
                self.raw.write(data)
                self.raw.flush()
            except OSError as error:
                self.box.record_error = f"原始日志写入失败：{error}"
                self.raw.close()
                self.raw = None
        packets=self.decoder.feed(data)
        if self.recorder:
            try:
                self.recorder.feed(packets)
                self.box.teach=f'正在录制 · {self.recorder.ms/1000:.1f} s · {self.recorder.count} 点'
                if self.recorder.error:
                    self.box.teach=self.recorder.error;self.recorder.close();self.recorder=None
            except OSError as error:
                self.box.teach=f'轨迹写入失败：{error}'
                self.recorder.file.close();self.recorder=None
        self.box.publish(packets, len(data), self.decoder.rejected)
        self.tr_buffer+=data
        while b'\n' in self.tr_buffer:
            line,self.tr_buffer=self.tr_buffer.split(b'\n',1)
            if line.startswith(b'TR1 '):
                try:
                    status={k:int(v) for k,v in (item.split('=') for item in line.decode().split()[1:])}
                    if (not set(('sid','state','ack','free','ms','err')).issubset(status) or
                        not 0<=status['free']<=12 or not 0<=status['state']<=6 or
                        not all(0<=status[k]<=65535 for k in ('sid','ack')) or
                        not all(0<=v<=0xffffffff for v in status.values())):raise ValueError('回放状态字段无效')
                    self.tr_status=status;self.tr_at=time.monotonic()
                    if self.sender:self.sender.status(status,self.current())
                except (ValueError,UnicodeDecodeError,OSError) as error:
                    if self.sender:
                        try:self.write(frame(4,self.sender.session))
                        except OSError:pass
                        self.sender=None;self.box.teach=str(error)
        if len(self.tr_buffer)>8192:self.tr_buffer=b''
        if time.monotonic() - self.last_publish >= 1:
            self.publish_status()

    @C.Slot(QSerialPort.SerialPortError)
    def error(self, error):
        if error in (QSerialPort.NoError, QSerialPort.NotOpenError):
            return
        with self.box.lock:
            self.box.error = "串口：" + self.serial.errorString()
        if error in (QSerialPort.ResourceError, QSerialPort.DeviceNotFoundError):
            self.stop()

    def publish_status(self):
        self.last_publish = time.monotonic()
        box = self.box.snapshot()
        if box["raw_path"] is None:
            return
        record = {"state": box["state"], "receive_only": not self.control, "port": self.port,
                  "raw_log": str(box["raw_path"]), "bytes_received": box["bytes"],
                  "valid_poses": box["poses"], "rejected": box["rejected"],
                  "updated_utc": datetime.now(timezone.utc).isoformat(),
                  "last_error": box["error"] or box["record_error"]}
        path = box["raw_path"].parent / "viewer_latest.json"
        temporary = path.with_suffix(".tmp")
        try:
            temporary.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
            temporary.replace(path)
        except OSError as error:
            self.box.record_error = f"日志索引更新失败：{error}"

    @C.Slot()
    def stop(self):
        if self.timer:self.timer.stop()
        if self.recorder:self.recorder.close('串口关闭，录制中断');self.recorder=None
        if self.sender:
            try:
                self.write(frame(4,self.sender.session));self.serial.waitForBytesWritten(100)
            except OSError:pass
            self.sender=None
        if self.serial is not None:
            self.serial.close()
        if self.raw is not None:
            self.raw.close()
            self.raw = None
        if self.tx_log:self.tx_log.close();self.tx_log=None
        with self.box.lock:
            self.box.state = "stopped"
        self.publish_status()


class SerialLink:
    def __init__(self):
        self.box = Mailbox()
        self.thread = self.worker = None

    def isOpen(self):
        return self.box.snapshot()["state"] in ("opening", "recording")

    def start(self, port, root, control=False):
        self.close()
        self.box = Mailbox()
        self.box.state = "opening"
        self.thread = C.QThread()
        self.worker = Worker(port, root, self.box, control=control)
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.start)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.start()

    def command(self,op,**values):
        if self.worker is None or not self.isOpen():raise ValueError('请先连接实时串口')
        C.QMetaObject.invokeMethod(self.worker,'command',C.Qt.QueuedConnection,
                                  C.Q_ARG(str,json.dumps({'op':op,**values})))

    def close(self):
        if self.thread is not None and self.thread.isRunning():
            C.QMetaObject.invokeMethod(self.worker, "stop", C.Qt.BlockingQueuedConnection)
            self.thread.quit()
            self.thread.wait()
        self.worker = self.thread = None
        self.box = Mailbox()

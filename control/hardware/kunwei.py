"""坤为六维力传感器 TCP 采集。

从 E:\\Force_sensor\\kunwei_sensor.py 拷入。传感器与 UR 机械臂不是同一路网。
六个数是设备原始读数；示例里把 Fz 标成 Kg。力控回路仍使用牛顿，本模块尚未接入。
"""
import socket
import struct
import threading
import time


class KunweiForceSensor:
    def __init__(self, ip='192.168.50.25', port=5152):
        self.ip = ip
        self.port = port
        self.sock = None
        self._running = False

        # 全局共享内存：永远只保存最新的一帧力学数据
        self._latest_force = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        # 互斥锁，防止读写冲突引发数据撕裂
        self._lock = threading.Lock()
        self._recv_thread = None

    def start(self):
        """建立连接、优化底层协议栈并启动后台接收线程"""
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        # 禁用 Nagle，避免 TCP 合并小包造成延迟突变
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(3.0)

        print(f"正在连接传感器 {self.ip}:{self.port} ...")
        self.sock.connect((self.ip, self.port))

        # 1000 Hz 数据流启动命令
        self.sock.sendall(b'\x48\xAA\x0D\x0A')

        self._running = True
        # 守护线程，主程序退出时随进程结束
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._recv_thread.start()
        print("传感器后台采集线程已启动。")

    def _recv_loop(self):
        """处理后台 TCP 粘包，只保留最新一帧。"""
        buffer = b''
        # 短超时，便于 stop() 把 _running 置假后退出循环
        self.sock.settimeout(0.5)

        while self._running:
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    break
                buffer += chunk

                while len(buffer) >= 28:
                    header_idx = buffer.find(b'\x48\xAA')
                    if header_idx == -1:
                        buffer = b''
                        break
                    if header_idx > 0:
                        buffer = buffer[header_idx:]
                    if len(buffer) < 28:
                        break

                    frame = buffer[:28]
                    if frame[26] == 0x0D and frame[27] == 0x0A:
                        forces = struct.unpack('<ffffff', frame[2:26])
                        with self._lock:
                            self._latest_force = forces
                        buffer = buffer[28:]
                    else:
                        buffer = buffer[2:]

            except socket.timeout:
                continue
            except Exception as e:
                if self._running:
                    print(f"底层接收异常: {e}")
                break

    def get_latest_force(self):
        """非阻塞返回最新一帧 (Fx, Fy, Fz, Mx, My, Mz)。"""
        with self._lock:
            return self._latest_force

    def stop(self):
        """停流并断开 TCP。"""
        self._running = False
        if self._recv_thread:
            self._recv_thread.join(timeout=1.0)
        if self.sock:
            try:
                # 停止数据转换和发送
                self.sock.sendall(b'\x43\xAA\x0D\x0A')
            except Exception:
                pass
            self.sock.close()
        print("传感器连接已断开。")


if __name__ == '__main__':
    sensor = KunweiForceSensor()

    try:
        sensor.start()

        print("\n--- 进入主控制循环 ---")
        for i in range(1000):
            loop_start = time.perf_counter()
            fx, fy, fz, mx, my, mz = sensor.get_latest_force()
            if i % 100 == 0:
                print(f"主控周期 {i} 读取 -> Fz: {fz:8.4f} Kg")
            elapsed = time.perf_counter() - loop_start
            time.sleep(max(0, 0.002 - elapsed))
    except KeyboardInterrupt:
        print("\n主控系统触发急停。")
    finally:
        sensor.stop()

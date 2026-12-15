#!/usr/bin/env python3
"""纯 Python 的 socat 替身：把两对 pty 桥接起来。

本机没有 socat（也不允许临时装系统包），但"用虚拟串口空跑串口节点"这件事
只需要两个互通的 pty。实现方式与 `socat pty,link=A pty,link=B` 等价：

    openpty() 两次 -> 把两个 slave 路径 symlink 成 A、B -> 主线程 select 转发 master

用法：
    python3 pty_bridge.py --link-a /tmp/fw --link-b /tmp/pc
    # 另开进程：一端写、另一端读

退出：SIGINT/SIGTERM 时删除 symlink。
"""

import argparse
import os
import pty
import select
import signal
import sys
import threading


class PtyBridge:
    def __init__(self, link_a, link_b):
        self.link_a = link_a
        self.link_b = link_b
        self.master_a, slave_a = pty.openpty()
        self.master_b, slave_b = pty.openpty()
        self._links = []
        for link, slave in ((link_a, slave_a), (link_b, slave_b)):
            if os.path.lexists(link):
                os.unlink(link)
            os.symlink(os.ttyname(slave), link)
            self._links.append(link)
        self._running = True

    def run(self):
        print("READY %s %s" % (self.link_a, self.link_b), flush=True)
        peers = {self.master_a: self.master_b, self.master_b: self.master_a}
        while self._running:
            try:
                readable, _, _ = select.select([self.master_a, self.master_b], [], [], 0.2)
            except (OSError, ValueError):
                break
            for fd in readable:
                try:
                    data = os.read(fd, 4096)
                except OSError:
                    # 对端关闭后 Linux 会返回 EIO；桥接进程继续等新连接
                    continue
                if not data:
                    continue
                try:
                    os.write(peers[fd], data)
                except OSError:
                    pass
        self.close()

    def close(self):
        self._running = False
        for link in self._links:
            if os.path.lexists(link):
                try:
                    os.unlink(link)
                except OSError:
                    pass
        for fd in (self.master_a, self.master_b):
            try:
                os.close(fd)
            except OSError:
                pass


def main():
    parser = argparse.ArgumentParser(description="pty 桥（socat 替身）")
    parser.add_argument("--link-a", required=True, help="固件侧 symlink 路径")
    parser.add_argument("--link-b", required=True, help="上位机侧 symlink 路径")
    args = parser.parse_args()

    bridge = PtyBridge(args.link_a, args.link_b)

    def _stop(signum, frame):  # noqa: ARG001
        bridge.close()
        sys.exit(0)

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    threading.Thread(target=bridge.run, daemon=True).start()
    try:
        signal.pause()
    except AttributeError:  # 非 Unix
        while True:
            threading.Event().wait(1)


if __name__ == "__main__":
    main()

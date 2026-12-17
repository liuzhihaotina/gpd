#!/usr/bin/env python3
"""本机(开发容器)侧文件接收服务：机械臂用 curl -T 把 pcd/png 推进来。

背景：开发容器没装 sshd，也不一定能反向 ssh 机械臂，但两者同局域网。
让容器起一个极简 HTTP 接收端，机械臂主动 PUT 推文件即可，无需密码/sshd。

用法（在本机/容器，pcd 目标目录所在机器上跑）：
    python3 recv_pcd_server.py [--dir DIR] [--port PORT]
默认存到脚本旁的 pcd/，端口 8099。

机械臂侧推送（把 <本机IP> 换成容器 IP，如 192.168.1.45）：
    curl -T /home/ubuntu/gpd/tools/gpd/aurora930_ros2_pcd_bridge/pcd/aurora930_XXX.pcd \
        http://<本机IP>:8099/aurora930_XXX.pcd
    curl -T /home/ubuntu/gpd/tools/gpd/aurora930_ros2_pcd_bridge/pcd/aurora930_XXX.png \
        http://<本机IP>:8099/aurora930_XXX.png

Ctrl-C 停止。文件名取 URL 最后一段的 basename，落到目标目录。
"""
import argparse
import http.server
import os

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=os.path.join(os.path.dirname(os.path.realpath(__file__)), "pcd"))
    ap.add_argument("--port", type=int, default=8099)
    args = ap.parse_args()
    os.makedirs(args.dir, exist_ok=True)

    class Handler(http.server.BaseHTTPRequestHandler):
        def _recv(self):
            name = os.path.basename(self.path.lstrip("/")) or "upload.bin"
            dest = os.path.join(args.dir, name)
            n = int(self.headers.get("Content-Length", 0))
            with open(dest, "wb") as f:
                remaining = n
                while remaining > 0:
                    chunk = self.rfile.read(min(65536, remaining))
                    if not chunk:
                        break
                    f.write(chunk)
                    remaining -= len(chunk)
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"OK\n")
            print(f"[saved] {dest} ({n} bytes)", flush=True)
        do_PUT = _recv
        do_POST = _recv
        def log_message(self, *a):
            pass

    httpd = http.server.HTTPServer(("0.0.0.0", args.port), Handler)
    print(f"[ready] listening 0.0.0.0:{args.port}, dest={args.dir}", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[stop]", flush=True)

if __name__ == "__main__":
    main()

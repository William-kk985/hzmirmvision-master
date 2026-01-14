#!/usr/bin/env python3
"""
Windows 摄像头服务器
在 Windows 上运行，将摄像头画面通过 HTTP 流发送给 WSL

用法:
  python camera_server.py [camera_id] [port]
  
示例:
  python camera_server.py 0 8080
"""

import cv2
import sys
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import threading

class CameraHandler(BaseHTTPRequestHandler):
    camera = None
    
    def do_GET(self):
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-type', 'text/html')
            self.end_headers()
            self.wfile.write(b'<html><body><img src="/stream"></body></html>')
        elif self.path == '/stream':
            self.send_response(200)
            self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            
            while True:
                ret, frame = self.camera.read()
                if not ret:
                    break
                _, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                self.wfile.write(b'--frame\r\n')
                self.wfile.write(b'Content-Type: image/jpeg\r\n\r\n')
                self.wfile.write(jpeg.tobytes())
                self.wfile.write(b'\r\n')
        elif self.path == '/frame':
            # 单帧模式
            ret, frame = self.camera.read()
            if ret:
                _, jpeg = cv2.imencode('.jpg', frame)
                self.send_response(200)
                self.send_header('Content-type', 'image/jpeg')
                self.send_header('Content-length', len(jpeg))
                self.end_headers()
                self.wfile.write(jpeg.tobytes())
    
    def log_message(self, format, *args):
        pass  # 禁用日志

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    pass

def main():
    camera_id = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8080
    
    print(f"[*] 打开摄像头 {camera_id}...")
    cap = cv2.VideoCapture(camera_id, cv2.CAP_DSHOW)  # Windows 使用 DirectShow
    
    if not cap.isOpened():
        print(f"[错误] 无法打开摄像头 {camera_id}")
        sys.exit(1)
    
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[*] 摄像头分辨率: {w}x{h}")
    
    CameraHandler.camera = cap
    
    server = ThreadedHTTPServer(('0.0.0.0', port), CameraHandler)
    print(f"[*] 服务器启动: http://localhost:{port}")
    print(f"[*] WSL 访问地址: http://$(hostname).local:{port}/stream")
    print(f"[*] 按 Ctrl+C 停止")
    
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    
    cap.release()
    print("\n[*] 服务器已停止")

if __name__ == '__main__':
    main()

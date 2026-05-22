#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32 Simulator - Gửi dữ liệu test tới dashboard
Sử dụng để test dashboard mà không cần ESP32 thực tế
"""

import socket
import time
import random
import math
import argparse


class ESP32Simulator:
    def __init__(self, server_ip='localhost', port=9999, device_id=1):
        self.server_ip = server_ip
        self.port = port
        self.device_id = device_id
        self.socket = None
        self.running = True
        self.time = 0
        
    def connect(self):
        """Kết nối tới dashboard server"""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.connect((self.server_ip, self.port))
            print(f"[Device {self.device_id}] Connected to {self.server_ip}:{self.port}")
            return True
        except Exception as e:
            print(f"[Device {self.device_id}] Connection failed: {e}")
            return False
    
    def send_data(self, speed, p, i, d):
        """Gửi dữ liệu theo định dạng: SxPxIxDx"""
        try:
            message = f"S{speed}P{p}I{i}D{d}\n"
            self.socket.send(message.encode('utf-8'))
        except Exception as e:
            print(f"[Device {self.device_id}] Send error: {e}")
            self.running = False
    
    def send_error(self, error_type):
        """Gửi thông báo lỗi: OF hoặc ERR"""
        try:
            message = f"{error_type}\n"
            self.socket.send(message.encode('utf-8'))
        except Exception as e:
            print(f"[Device {self.device_id}] Send error: {e}")
    
    def simulate(self):
        """Mô phỏng dữ liệu từ động cơ"""
        if not self.connect():
            return
        
        try:
            while self.running:
                # Mô phỏng tốc độ động cơ (sin wave + random noise)
                base_speed = 100 + 50 * math.sin(self.time / 10)
                speed = base_speed + random.uniform(-10, 10)
                
                # Mô phỏng hệ số PID (thay đổi chậm)
                p = 1.5 + 0.3 * math.sin(self.time / 20)
                i = 0.8 + 0.2 * math.cos(self.time / 15)
                d = 0.6 + 0.1 * math.sin(self.time / 25)
                
                # Gửi dữ liệu
                self.send_data(
                    round(speed, 2),
                    round(p, 4),
                    round(i, 4),
                    round(d, 4)
                )
                
                # Đôi khi gửi lỗi (10% xác suất)
                if random.random() < 0.02:
                    error = random.choice(["OF", "ERR"])
                    self.send_error(error)
                    print(f"[Device {self.device_id}] Sent error: {error}")
                    time.sleep(1)  # Dừng 1 giây sau lỗi
                
                self.time += 1
                time.sleep(0.5)  # Gửi mỗi 0.5 giây
        
        except KeyboardInterrupt:
            print(f"\n[Device {self.device_id}] Stopped by user")
        except Exception as e:
            print(f"[Device {self.device_id}] Error: {e}")
        finally:
            self.close()
    
    def close(self):
        """Đóng kết nối"""
        self.running = False
        if self.socket:
            try:
                self.socket.close()
                print(f"[Device {self.device_id}] Connection closed")
            except:
                pass


def main():
    parser = argparse.ArgumentParser(
        description='ESP32 Simulator - gửi dữ liệu test tới dashboard'
    )
    parser.add_argument(
        '--server', '-s',
        default='localhost',
        help='IP của dashboard server (default: localhost)'
    )
    parser.add_argument(
        '--port', '-p',
        type=int,
        default=9999,
        help='Port của dashboard server (default: 9999)'
    )
    parser.add_argument(
        '--device', '-d',
        type=int,
        default=1,
        help='Device ID (default: 1)'
    )
    
    args = parser.parse_args()
    
    print(f"Starting ESP32 Simulator #{args.device}")
    print(f"Target: {args.server}:{args.port}")
    print("Press Ctrl+C to stop\n")
    
    simulator = ESP32Simulator(
        server_ip=args.server,
        port=args.port,
        device_id=args.device
    )
    
    simulator.simulate()


if __name__ == '__main__':
    main()
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32 Motor Control Dashboard
Dashboard hiển thị tốc độ động cơ, hệ số PID từ tối đa 4 ESP32
Tối ưu hóa đồ thị bằng QtCharts thuần C++ siêu mượt.
"""

import sys
import json
import socket
import threading
import re
from datetime import datetime
from collections import deque
from pathlib import Path

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QGridLayout, QVBoxLayout, 
    QHBoxLayout, QLabel, QPushButton, QInputDialog
)
from PyQt6.QtCore import Qt, pyqtSignal, QObject, QTimer, QThread, QPointF
from PyQt6.QtGui import QFont, QColor, QIcon, QPixmap, QPen, QPainter
from PyQt6.QtCharts import QChart, QChartView, QLineSeries, QValueAxis


class DataReceiver(QObject):
    """Nhận dữ liệu từ ESP32 qua socket"""
    data_received = pyqtSignal(str, str)  # ip, data
    device_connected = pyqtSignal(str)    # ip
    device_disconnected = pyqtSignal(str) # ip
    
    def __init__(self, port=9999):
        super().__init__()
        self.port = port
        self.server_socket = None
        self.client_sockets = {}
        self.running = True
        
    def start_server(self):
        """Khởi động server socket lắng nghe"""
        try:
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind(('0.0.0.0', self.port))
            self.server_socket.listen(4)
            self.server_socket.settimeout(1.0)
            print(f"Server socket listening on port {self.port}")
        except Exception as e:
            print(f"Error starting server: {e}")
    
    def run(self):
        """Thread chính để lắng nghe kết nối"""
        self.start_server()
        
        while self.running:
            try:
                if self.server_socket:
                    try:
                        client_socket, addr = self.server_socket.accept()
                        ip = addr[0]
                        if ip not in self.client_sockets:
                            self.client_sockets[ip] = client_socket
                            self.device_connected.emit(ip)
                            print(f"New connection from {ip}")
                            
                            recv_thread = threading.Thread(
                                target=self._receive_from_client,
                                args=(ip, client_socket),
                                daemon=True
                            )
                            recv_thread.start()
                    except socket.timeout:
                        pass
            except Exception as e:
                print(f"Server error: {e}")
    
    def _receive_from_client(self, ip, client_socket):
        """Nhận dữ liệu từ một client cụ thể"""
        buffer = ""
        try:
            while self.running:
                try:
                    data = client_socket.recv(1024).decode('utf-8', errors='ignore')
                    if not data:
                        break
                    
                    buffer += data
                    while '\n' in buffer:
                        line, buffer = buffer.split('\n', 1)
                        line = line.strip()
                        if line:
                            self.data_received.emit(ip, line)
                except socket.timeout:
                    continue
                except Exception as e:
                    print(f"Error receiving from {ip}: {e}")
                    break
        finally:
            # Sửa lỗi WinError 10038: Bọc try-catch an toàn khi đóng socket hỏng
            try:
                client_socket.shutdown(socket.SHUT_RDWR)
                client_socket.close()
            except:
                pass
                
            if ip in self.client_sockets:
                del self.client_sockets[ip]
            self.device_disconnected.emit(ip)
            print(f"Disconnected from {ip}")
    
    def stop(self):
        """Dừng server"""
        self.running = False
        for client_socket in list(self.client_sockets.values()):
            try:
                client_socket.close()
            except:
                pass
        if self.server_socket:
            try:
                self.server_socket.close()
            except:
                pass


class ESP32Widget(QWidget):
    """Widget hiển thị thông tin từ 1 ESP32 bằng QtCharts thuần C++"""
    
    def __init__(self, ip_address):
        super().__init__()
        self.ip_address = ip_address
        self.device_name = ip_address
        self.speed = 0
        self.p_value = 0
        self.i_value = 0
        self.d_value = 0
        self.error_message = None
        self.history = deque(maxlen=60)  # Lưu tối đa 60 điểm dữ liệu mẫu
        self.init_ui()
        
    def init_ui(self):
        """Khởi tạo giao diện"""
        self.setStyleSheet("""
            ESP32Widget {
                background-color: #1e1e2e;
                border-radius: 10px;
                border: 2px solid #45475a;
            }
        """)
        
        layout = QVBoxLayout(self)
        layout.setSpacing(10)
        layout.setContentsMargins(15, 15, 15, 15)
        
        # Header với tên device
        header_layout = QHBoxLayout()
        self.title_label = QLabel(self.device_name)
        self.title_label.setFont(QFont("Segoe UI", 13, QFont.Weight.Bold))
        self.title_label.setStyleSheet("color: #89b4fa; border: none;")
        
        self.rename_btn = QPushButton("✎ Đặt tên")
        self.rename_btn.setFont(QFont("Segoe UI", 9))
        self.rename_btn.setStyleSheet("""
            QPushButton {
                background-color: #313244;
                color: #89b4fa;
                border: 1px solid #45475a;
                border-radius: 5px;
                padding: 3px 8px;
            }
            QPushButton:hover {
                background-color: #45475a;
            }
        """)
        self.rename_btn.clicked.connect(self.rename_device)
        
        header_layout.addWidget(self.title_label)
        header_layout.addStretch()
        header_layout.addWidget(self.rename_btn)
        layout.addLayout(header_layout)
        
        # Hiển thị lỗi nếu có
        self.error_label = QLabel("")
        self.error_label.setFont(QFont("Segoe UI", 11, QFont.Weight.Bold))
        self.error_label.setStyleSheet("color: #f38ba8; border: none;")
        self.error_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.error_label.setVisible(False)
        layout.addWidget(self.error_label)
        
        # Giá trị tốc độ
        speed_layout = QHBoxLayout()
        speed_label = QLabel("Tốc độ:")
        speed_label.setFont(QFont("Segoe UI", 11))
        speed_label.setStyleSheet("color: #a6e3a1; border: none;")
        
        self.speed_value = QLabel("0 RPM")
        self.speed_value.setFont(QFont("Segoe UI", 22, QFont.Weight.Bold))
        self.speed_value.setStyleSheet("color: #a6e3a1; border: none;")
        
        speed_layout.addWidget(speed_label)
        speed_layout.addWidget(self.speed_value)
        speed_layout.addStretch()
        layout.addLayout(speed_layout)
        
        # PID values
        pid_layout = QHBoxLayout()
        pid_layout.setSpacing(20)
        
        # P value
        p_container = QVBoxLayout()
        p_label = QLabel("P")
        p_label.setFont(QFont("Segoe UI", 9))
        p_label.setStyleSheet("color: #f38ba8; border: none;")
        self.p_value_label = QLabel("0.00")
        self.p_value_label.setFont(QFont("Segoe UI", 14, QFont.Weight.Bold))
        self.p_value_label.setStyleSheet("color: #f38ba8; border: none;")
        p_container.addWidget(p_label)
        p_container.addWidget(self.p_value_label)
        
        # I value
        i_container = QVBoxLayout()
        i_label = QLabel("I")
        i_label.setFont(QFont("Segoe UI", 9))
        i_label.setStyleSheet("color: #f9e2af; border: none;")
        self.i_value_label = QLabel("0.00")
        self.i_value_label.setFont(QFont("Segoe UI", 14, QFont.Weight.Bold))
        self.i_value_label.setStyleSheet("color: #f9e2af; border: none;")
        i_container.addWidget(i_label)
        i_container.addWidget(self.i_value_label)
        
        # D value
        d_container = QVBoxLayout()
        d_label = QLabel("D")
        d_label.setFont(QFont("Segoe UI", 9))
        d_label.setStyleSheet("color: #89dceb; border: none;")
        self.d_value_label = QLabel("0.00")
        self.d_value_label.setFont(QFont("Segoe UI", 14, QFont.Weight.Bold))
        self.d_value_label.setStyleSheet("color: #89dceb; border: none;")
        d_container.addWidget(d_label)
        d_container.addWidget(self.d_value_label)
        
        pid_layout.addLayout(p_container)
        pid_layout.addLayout(i_container)
        pid_layout.addLayout(d_container)
        pid_layout.addStretch()
        layout.addLayout(pid_layout)
        
        # ---- KHỞI TẠO QT CHARTS ----
        self.chart = QChart()
        self.chart.setBackgroundBrush(QColor("#313244"))
        self.chart.legend().hide()
        self.chart.layout().setContentsMargins(0, 0, 0, 0)
        
        # Đường line dữ liệu
        self.series = QLineSeries()
        pen = QPen(QColor("#a6e3a1"))
        pen.setWidth(2)
        self.series.setPen(pen)
        self.chart.addSeries(self.series)
        
        # Trục X
        self.axis_x = QValueAxis()
        self.axis_x.setRange(0, 60)
        self.axis_x.setLabelsColor(QColor("#a6a6a6"))
        self.axis_x.setGridLineColor(QColor("#45475a"))
        self.axis_x.setTitleText("Thời gian (mẫu)")
        self.axis_x.setTitleBrush(QColor("#a6a6a6"))
        self.chart.addAxis(self.axis_x, Qt.AlignmentFlag.AlignBottom)
        self.series.attachAxis(self.axis_x)
        
        # Trục Y
        self.axis_y = QValueAxis()
        self.axis_y.setRange(0, 100) 
        self.axis_y.setLabelsColor(QColor("#a6a6a6"))
        self.axis_y.setGridLineColor(QColor("#45475a"))
        self.axis_y.setTitleText("RPM")
        self.axis_y.setTitleBrush(QColor("#a6a6a6"))
        self.chart.addAxis(self.axis_y, Qt.AlignmentFlag.AlignLeft)
        self.series.attachAxis(self.axis_y)
        
        # Khung hiển thị đồ thị (ChartView)
        self.chart_view = QChartView(self.chart)
        # SỬA LỖI 3: Thay thế hàm hỏng bằng bộ lọc khử răng cưa chuẩn PyQt6
        self.chart_view.setRenderHint(QPainter.RenderHint.Antialiasing) 
        self.chart_view.setStyleSheet("background-color: transparent; border: none;")
        self.chart_view.setFixedHeight(220)
        
        layout.addWidget(self.chart_view)
        layout.addStretch()
        
    def set_error(self, error_msg):
        """Hiển thị thông báo lỗi"""
        self.error_message = error_msg
        self.error_label.setText(error_msg)
        self.error_label.setVisible(True)
    
    def update_data(self, data_str):
        """Cập nhật dữ liệu vào biến và bộ đệm"""
        if data_str == "OF":
            self.set_error("OF - Overflow Error")
            return
        elif data_str == "ERR":
            self.set_error("ERR - Error")
            return
        
        self.error_message = None
        self.error_label.setVisible(False)
        
        pattern = r'S([-\d.]+)P([-\d.]+)I([-\d.]+)D([-\d.]+)'
        match = re.match(pattern, data_str)
        
        if match:
            try:
                self.speed = float(match.group(1))
                self.p_value = float(match.group(2))
                self.i_value = float(match.group(3))
                self.d_value = float(match.group(4))
                
                self.speed_value.setText(f"{self.speed:.1f} RPM")
                self.p_value_label.setText(f"{self.p_value:.3f}")
                self.i_value_label.setText(f"{self.i_value:.3f}")
                self.d_value_label.setText(f"{self.d_value:.3f}")
                
                self.history.append(self.speed)
            except (ValueError, IndexError):
                self.set_error("Invalid data format")

    def update_chart(self):
        """Cập nhật đồ thị cực nhanh"""
        if len(self.history) == 0:
            return
            
        points = [QPointF(i, val) for i, val in enumerate(self.history)]
        self.series.replace(points)
        
        min_y = min(self.history)
        max_y = max(self.history)
        padding = max(5.0, (max_y - min_y) * 0.1)
        
        self.axis_y.setRange(min_y - padding, max_y + padding)
        
    def rename_device(self):
        """Đặt tên cho thiết bị và lưu file ngay lập tức"""
        new_name, ok = QInputDialog.getText(
            self, "Đặt tên thiết bị", 
            f"Nhập tên cho {self.ip_address}:",
            text=self.device_name
        )
        if ok and new_name:
            self.device_name = new_name
            self.title_label.setText(self.device_name)
            
            main_win = self.window()
            if hasattr(main_win, 'device_names'):
                main_win.device_names[self.ip_address] = new_name
                main_win.save_device_names()


class MainWindow(QMainWindow):
    """Cửa sổ chính của dashboard"""
    
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ESP32 Motor Control Dashboard")
        self.setGeometry(100, 100, 1600, 900)
        self.setStyleSheet("""
            QMainWindow {
                background-color: #0f111b;
            }
            QLabel {
                color: #cdd6f4;
            }
        """)
        
        self.setWindowIcon(self.create_icon())
        
        self.devices = {}  # {ip: widget}
        self.device_names_file = Path.home() / '.esp32_device_names.json'
        self.device_names = self.load_device_names()
        
        # Khởi tạo Data receiver
        self.receiver = DataReceiver(port=9999)
        self.receiver.data_received.connect(self.on_data_received)
        self.receiver.device_connected.connect(self.on_device_connected)
        self.receiver.device_disconnected.connect(self.on_device_disconnected)
        
        # Tạo luồng chạy Socket ngầm
        self.receiver_thread = QThread()
        self.receiver.moveToThread(self.receiver_thread)
        self.receiver_thread.started.connect(self.receiver.run)
        
        self.init_ui()
        
        # SỬA LỖI 1: Hàm refresh_all_charts đã nằm chuẩn vị trí phía dưới
        self.ui_refresh_timer = QTimer()
        self.ui_refresh_timer.timeout.connect(self.refresh_all_charts)
        self.ui_refresh_timer.start(66)
        
        self.receiver_thread.start()
        
    def init_ui(self):
        """Khởi tạo giao diện chính"""
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        main_layout = QGridLayout(central_widget)
        main_layout.setSpacing(15)
        main_layout.setContentsMargins(15, 15, 15, 15)
        
        self.widget_positions = [
            (0, 0),  # Top-left
            (0, 1),  # Top-right
            (1, 0),  # Bottom-left
            (1, 1),  # Bottom-right
        ]
        
        self.placeholder_widgets = {}
        for row, col in self.widget_positions:
            placeholder = QWidget()
            placeholder.setStyleSheet("""
                QWidget {
                    background-color: #1e1e2e;
                    border-radius: 10px;
                    border: 2px dashed #45475a;
                }
            """)
            layout = QVBoxLayout(placeholder)
            label = QLabel("Đợi kết nối...\n(Cổng 9999)")
            label.setFont(QFont("Segoe UI", 12))
            label.setStyleSheet("color: #6c7086; border: none;")
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            layout.addWidget(label)
            
            main_layout.addWidget(placeholder, row, col)
            self.placeholder_widgets[(row, col)] = placeholder
        
        central_widget.setLayout(main_layout)
    
    def refresh_all_charts(self):
        """Hàm gom việc cập nhật đồ thị lại theo chu kỳ cố định"""
        for widget in list(self.devices.values()):
            try:
                widget.update_chart()
            except:
                pass

    def on_device_connected(self, ip):
        """Xử lý khi có ESP32 kết nối"""
        if ip not in self.devices and len(self.devices) < 4:
            device_name = self.device_names.get(ip, ip)
            widget = ESP32Widget(ip)
            widget.device_name = device_name
            widget.title_label.setText(device_name)
            
            self.devices[ip] = widget
            
            main_layout = self.centralWidget().layout()
            for row, col in self.widget_positions:
                if (row, col) in self.placeholder_widgets and self.placeholder_widgets[(row, col)].parent() is not None:
                    self.placeholder_widgets[(row, col)].deleteLater()
                    del self.placeholder_widgets[(row, col)]
                    main_layout.addWidget(widget, row, col)
                    break
            
            print(f"Device connected: {ip} ({device_name})")
    
    def on_device_disconnected(self, ip):
        """Xử lý khi ngắt kết nối"""
        if ip in self.devices:
            widget = self.devices[ip]
            widget.deleteLater()
            del self.devices[ip]
            
            main_layout = self.centralWidget().layout()
            for row, col in self.widget_positions:
                if main_layout.itemAtPosition(row, col) is None:
                    placeholder = QWidget()
                    placeholder.setStyleSheet("""
                        QWidget {
                            background-color: #1e1e2e;
                            border-radius: 10px;
                            border: 2px dashed #45475a;
                        }
                    """)
                    layout = QVBoxLayout(placeholder)
                    label = QLabel("Đợi kết nối...\n(Cổng 9999)")
                    label.setFont(QFont("Segoe UI", 12))
                    label.setStyleSheet("color: #6c7086; border: none;")
                    label.setAlignment(Qt.AlignmentFlag.AlignCenter)
                    layout.addWidget(label)
                    
                    main_layout.addWidget(placeholder, row, col)
                    self.placeholder_widgets[(row, col)] = placeholder
                    break
            
            print(f"Device disconnected: {ip}")
    
    def on_data_received(self, ip, data):
        """Nhận chuỗi data từ socket đổ về"""
        if ip in self.devices:
            self.devices[ip].update_data(data)
            if self.devices[ip].device_name != ip:
                self.device_names[ip] = self.devices[ip].device_name
    
    def load_device_names(self):
        """Tải tên thiết bị đã lưu"""
        if self.device_names_file.exists():
            try:
                with open(self.device_names_file, 'r') as f:
                    return json.load(f)
            except:
                pass
        return {}
    
    def save_device_names(self):
        """Lưu tên thiết bị xuống ổ cứng"""
        try:
            with open(self.device_names_file, 'w') as f:
                json.dump(self.device_names, f)
        except Exception as e:
            print(f"Error saving device names: {e}")
    
    @staticmethod
    def create_icon():
        pixmap = QPixmap(64, 64)
        pixmap.fill(QColor(137, 180, 250))
        return QIcon(pixmap)
    
    def closeEvent(self, event):
        """Giải phóng luồng socket khi tắt app"""
        self.save_device_names()
        self.receiver.stop()
        self.receiver_thread.quit()
        self.receiver_thread.wait()
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
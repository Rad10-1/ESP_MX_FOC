#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32无刷电机FOC调试上位机
功能：串口通信、PID参数调节、模式切换、实时数据显示、波形绘制
"""

import serial
import serial.tools.list_ports
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import matplotlib
matplotlib.use('TkAgg')
# 配置中文字体支持
matplotlib.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'Arial Unicode MS']
matplotlib.rcParams['axes.unicode_minus'] = False
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np
import json
import os

class MotorDebugger:
    def __init__(self, root):
        self.root = root
        self.root.title("ESP32 FOC 电机调试工具 v1.0")
        self.root.geometry("1200x800")
        
        # 串口配置
        self.serial_port = None
        self.serial_connected = False
        self.receive_thread = None
        self.running = True
        
        # 数据存储
        self.data_history = {
            'current': [],
            'angle': [],
            'velocity': [],
            'target': []
        }
        self.max_data_points = 500
        
        # 串口接收缓冲
        self.receive_buffer = ""
        
        # 创建UI
        self.create_widgets()
        
        # 启动数据更新定时器
        self.update_data_display()
        
        # 窗口关闭事件
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
    
    def create_widgets(self):
        # 创建主框架
        main_frame = ttk.Frame(self.root, padding="5")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # 配置权重
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(2, weight=1)
        
        # ========== 顶部：串口连接 ==========
        conn_frame = ttk.LabelFrame(main_frame, text="串口连接", padding="5")
        conn_frame.grid(row=0, column=0, columnspan=3, sticky=(tk.W, tk.E), pady=(0, 5))
        
        ttk.Label(conn_frame, text="串口:").grid(row=0, column=0, padx=5)
        self.com_var = tk.StringVar()
        self.com_combo = ttk.Combobox(conn_frame, textvariable=self.com_var, width=15, state='readonly')
        self.com_combo.grid(row=0, column=1, padx=5)
        self.refresh_ports()
        
        ttk.Label(conn_frame, text="波特率:").grid(row=0, column=2, padx=5)
        self.baud_var = tk.StringVar(value="115200")
        baud_combo = ttk.Combobox(conn_frame, textvariable=self.baud_var, width=10, 
                                   values=['9600', '115200', '256000', '921600'], state='readonly')
        baud_combo.grid(row=0, column=3, padx=5)
        
        self.connect_btn = ttk.Button(conn_frame, text="连接", command=self.toggle_connection, width=10)
        self.connect_btn.grid(row=0, column=4, padx=5)
        
        ttk.Button(conn_frame, text="刷新", command=self.refresh_ports, width=8).grid(row=0, column=5, padx=5)
        
        self.status_label = ttk.Label(conn_frame, text="未连接", foreground="red")
        self.status_label.grid(row=0, column=6, padx=10)
        
        # ========== 左侧：控制面板 ==========
        control_frame = ttk.LabelFrame(main_frame, text="控制面板", padding="5")
        control_frame.grid(row=1, column=0, sticky=(tk.N, tk.W, tk.E), padx=(0, 5))
        
        # 模式选择
        ttk.Label(control_frame, text="运行模式:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.mode_var = tk.StringVar(value="position")
        mode_frame = ttk.Frame(control_frame)
        mode_frame.grid(row=1, column=0, columnspan=2, sticky=tk.W, pady=(0, 10))
        
        modes = [("力矩", "torque"), ("速度", "velocity"), ("三环", "position"), ("力位", "ptorque")]
        for i, (text, value) in enumerate(modes):
            ttk.Radiobutton(mode_frame, text=text, value=value, variable=self.mode_var,
                           command=self.on_mode_changed).grid(row=0, column=i, padx=5)
        
        # 目标值设置
        ttk.Separator(control_frame, orient='horizontal').grid(row=2, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=5)
        ttk.Label(control_frame, text="目标值设置:").grid(row=3, column=0, sticky=tk.W, pady=2)
        
        ttk.Label(control_frame, text="目标值:").grid(row=4, column=0, sticky=tk.W, padx=5)
        self.target_var = tk.StringVar(value="0")
        target_entry = ttk.Entry(control_frame, textvariable=self.target_var, width=12)
        target_entry.grid(row=4, column=1, sticky=tk.W, padx=5)
        
        ttk.Button(control_frame, text="设置目标", command=self.send_target, width=12).grid(row=5, column=0, columnspan=2, pady=5)
        ttk.Button(control_frame, text="停止电机", command=self.send_stop, width=12).grid(row=6, column=0, columnspan=2, pady=2)
        
        # PID参数调节 - 三个环同时显示
        ttk.Separator(control_frame, orient='horizontal').grid(row=7, column=0, columnspan=4, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(control_frame, text="PID参数调节:").grid(row=8, column=0, columnspan=4, sticky=tk.W, pady=(0, 5))
        
        # 创建三个PID环的框架
        pid_frame = ttk.Frame(control_frame)
        pid_frame.grid(row=9, column=0, columnspan=4, sticky=(tk.W, tk.E), pady=5)
        
        # 角度环
        angle_frame = ttk.LabelFrame(pid_frame, text="角度环 (angle)", padding="3")
        angle_frame.grid(row=0, column=0, padx=3)
        
        ttk.Label(angle_frame, text="P:").grid(row=0, column=0, padx=2, pady=1)
        self.angle_p_var = tk.StringVar(value="1.0")
        ttk.Entry(angle_frame, textvariable=self.angle_p_var, width=8).grid(row=0, column=1, padx=2, pady=1)
        
        ttk.Label(angle_frame, text="I:").grid(row=1, column=0, padx=2, pady=1)
        self.angle_i_var = tk.StringVar(value="0.0")
        ttk.Entry(angle_frame, textvariable=self.angle_i_var, width=8).grid(row=1, column=1, padx=2, pady=1)
        
        ttk.Label(angle_frame, text="D:").grid(row=2, column=0, padx=2, pady=1)
        self.angle_d_var = tk.StringVar(value="0.0")
        ttk.Entry(angle_frame, textvariable=self.angle_d_var, width=8).grid(row=2, column=1, padx=2, pady=1)
        
        ttk.Label(angle_frame, text="Ramp:").grid(row=3, column=0, padx=2, pady=1)
        self.angle_ramp_var = tk.StringVar(value="100000")
        ttk.Entry(angle_frame, textvariable=self.angle_ramp_var, width=8).grid(row=3, column=1, padx=2, pady=1)
        
        ttk.Label(angle_frame, text="Limit:").grid(row=4, column=0, padx=2, pady=1)
        self.angle_limit_var = tk.StringVar(value="200")
        ttk.Entry(angle_frame, textvariable=self.angle_limit_var, width=8).grid(row=4, column=1, padx=2, pady=1)
        
        # 速度环
        vel_frame = ttk.LabelFrame(pid_frame, text="速度环 (vel)", padding="3")
        vel_frame.grid(row=0, column=1, padx=3)
        
        ttk.Label(vel_frame, text="P:").grid(row=0, column=0, padx=2, pady=1)
        self.vel_p_var = tk.StringVar(value="0.01")
        ttk.Entry(vel_frame, textvariable=self.vel_p_var, width=8).grid(row=0, column=1, padx=2, pady=1)
        
        ttk.Label(vel_frame, text="I:").grid(row=1, column=0, padx=2, pady=1)
        self.vel_i_var = tk.StringVar(value="0.01")
        ttk.Entry(vel_frame, textvariable=self.vel_i_var, width=8).grid(row=1, column=1, padx=2, pady=1)
        
        ttk.Label(vel_frame, text="D:").grid(row=2, column=0, padx=2, pady=1)
        self.vel_d_var = tk.StringVar(value="0.0")
        ttk.Entry(vel_frame, textvariable=self.vel_d_var, width=8).grid(row=2, column=1, padx=2, pady=1)
        
        ttk.Label(vel_frame, text="Ramp:").grid(row=3, column=0, padx=2, pady=1)
        self.vel_ramp_var = tk.StringVar(value="1000")
        ttk.Entry(vel_frame, textvariable=self.vel_ramp_var, width=8).grid(row=3, column=1, padx=2, pady=1)
        
        ttk.Label(vel_frame, text="Limit:").grid(row=4, column=0, padx=2, pady=1)
        self.vel_limit_var = tk.StringVar(value="1.0")
        ttk.Entry(vel_frame, textvariable=self.vel_limit_var, width=8).grid(row=4, column=1, padx=2, pady=1)
        
        # 电流环
        cur_frame = ttk.LabelFrame(pid_frame, text="电流环 (cur)", padding="3")
        cur_frame.grid(row=0, column=2, padx=3)
        
        ttk.Label(cur_frame, text="P:").grid(row=0, column=0, padx=2, pady=1)
        self.cur_p_var = tk.StringVar(value="1.0")
        ttk.Entry(cur_frame, textvariable=self.cur_p_var, width=8).grid(row=0, column=1, padx=2, pady=1)
        
        ttk.Label(cur_frame, text="I:").grid(row=1, column=0, padx=2, pady=1)
        self.cur_i_var = tk.StringVar(value="100")
        ttk.Entry(cur_frame, textvariable=self.cur_i_var, width=8).grid(row=1, column=1, padx=2, pady=1)
        
        ttk.Label(cur_frame, text="D:").grid(row=2, column=0, padx=2, pady=1)
        self.cur_d_var = tk.StringVar(value="0.0")
        ttk.Entry(cur_frame, textvariable=self.cur_d_var, width=8).grid(row=2, column=1, padx=2, pady=1)
        
        ttk.Label(cur_frame, text="Ramp:").grid(row=3, column=0, padx=2, pady=1)
        self.cur_ramp_var = tk.StringVar(value="100000")
        ttk.Entry(cur_frame, textvariable=self.cur_ramp_var, width=8).grid(row=3, column=1, padx=2, pady=1)
        
        ttk.Label(cur_frame, text="Limit:").grid(row=4, column=0, padx=2, pady=1)
        self.cur_limit_var = tk.StringVar(value="24")
        ttk.Entry(cur_frame, textvariable=self.cur_limit_var, width=8).grid(row=4, column=1, padx=2, pady=1)
        
        # 按钮行
        btn_frame = ttk.Frame(control_frame)
        btn_frame.grid(row=10, column=0, columnspan=4, pady=10)
        ttk.Button(btn_frame, text="应用全部PID", command=self.send_all_pid, width=12).grid(row=0, column=0, padx=5)
        ttk.Button(btn_frame, text="查询当前PID", command=self.query_pid, width=12).grid(row=0, column=1, padx=5)
        
        # 打印开关
        ttk.Separator(control_frame, orient='horizontal').grid(row=17, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(control_frame, text="状态打印:").grid(row=18, column=0, sticky=tk.W, pady=2)
        self.print_var = tk.StringVar(value="on")
        print_frame = ttk.Frame(control_frame)
        print_frame.grid(row=19, column=0, columnspan=2, sticky=tk.W)
        ttk.Radiobutton(print_frame, text="开启", value="on", variable=self.print_var, 
                       command=self.on_print_changed).grid(row=0, column=0, padx=5)
        ttk.Radiobutton(print_frame, text="关闭", value="off", variable=self.print_var,
                       command=self.on_print_changed).grid(row=0, column=1, padx=5)
        
        # WiFi/BLE开关
        ttk.Separator(control_frame, orient='horizontal').grid(row=25, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(control_frame, text="通信控制:").grid(row=26, column=0, sticky=tk.W, pady=2)
        
        comm_frame = ttk.Frame(control_frame)
        comm_frame.grid(row=27, column=0, columnspan=2, sticky=tk.W, pady=5)
        
        # WiFi控制
        wifi_frame = ttk.LabelFrame(comm_frame, text="WiFi", padding="3")
        wifi_frame.grid(row=0, column=0, padx=3)
        self.wifi_var = tk.StringVar(value="off")
        ttk.Radiobutton(wifi_frame, text="开启", value="on", variable=self.wifi_var,
                       command=self.on_wifi_changed).grid(row=0, column=0, padx=3)
        ttk.Radiobutton(wifi_frame, text="关闭", value="off", variable=self.wifi_var,
                       command=self.on_wifi_changed).grid(row=0, column=1, padx=3)
        self.wifi_status_label = ttk.Label(wifi_frame, text="--", foreground="gray")
        self.wifi_status_label.grid(row=1, column=0, columnspan=2, pady=2)
        
        # BLE控制
        ble_frame = ttk.LabelFrame(comm_frame, text="BLE", padding="3")
        ble_frame.grid(row=0, column=1, padx=3)
        self.ble_var = tk.StringVar(value="off")
        ttk.Radiobutton(ble_frame, text="开启", value="on", variable=self.ble_var,
                       command=self.on_ble_changed).grid(row=0, column=0, padx=3)
        ttk.Radiobutton(ble_frame, text="关闭", value="off", variable=self.ble_var,
                       command=self.on_ble_changed).grid(row=0, column=1, padx=3)
        self.ble_status_label = ttk.Label(ble_frame, text="--", foreground="gray")
        self.ble_status_label.grid(row=1, column=0, columnspan=2, pady=2)
        
        # 保存/加载配置
        ttk.Separator(control_frame, orient='horizontal').grid(row=20, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        config_frame = ttk.Frame(control_frame)
        config_frame.grid(row=21, column=0, columnspan=2, pady=5)
        ttk.Button(config_frame, text="保存配置", command=self.save_config, width=10).grid(row=0, column=0, padx=5)
        ttk.Button(config_frame, text="加载配置", command=self.load_config, width=10).grid(row=0, column=1, padx=5)
        
        # ========== 右侧：数据显示和波形 ==========
        right_frame = ttk.Frame(main_frame)
        right_frame.grid(row=1, column=1, sticky=(tk.W, tk.E, tk.N, tk.S))
        right_frame.columnconfigure(0, weight=1)
        right_frame.rowconfigure(1, weight=1)
        
        # 实时数据显示
        display_frame = ttk.LabelFrame(right_frame, text="实时数据", padding="5")
        display_frame.grid(row=0, column=0, sticky=(tk.W, tk.E), pady=(0, 5))
        display_frame.columnconfigure(1, weight=1)
        
        # 电流
        ttk.Label(display_frame, text="电流 (A):").grid(row=0, column=0, sticky=tk.W, padx=5)
        self.current_label = ttk.Label(display_frame, text="0.0000", font=('Arial', 12, 'bold'), foreground='blue')
        self.current_label.grid(row=0, column=1, sticky=tk.W, padx=5)
        
        # 角度
        ttk.Label(display_frame, text="角度 (°):").grid(row=1, column=0, sticky=tk.W, padx=5)
        self.angle_label = ttk.Label(display_frame, text="0.00", font=('Arial', 12, 'bold'), foreground='green')
        self.angle_label.grid(row=1, column=1, sticky=tk.W, padx=5)
        
        # 速度
        ttk.Label(display_frame, text="速度 (rpm):").grid(row=2, column=0, sticky=tk.W, padx=5)
        self.velocity_label = ttk.Label(display_frame, text="0.00", font=('Arial', 12, 'bold'), foreground='orange')
        self.velocity_label.grid(row=2, column=1, sticky=tk.W, padx=5)
        
        # 目标值
        ttk.Label(display_frame, text="目标值:").grid(row=3, column=0, sticky=tk.W, padx=5)
        self.target_label = ttk.Label(display_frame, text="0.00", font=('Arial', 12, 'bold'), foreground='red')
        self.target_label.grid(row=3, column=1, sticky=tk.W, padx=5)
        
        # 波形显示
        wave_frame = ttk.LabelFrame(right_frame, text="实时波形", padding="5")
        wave_frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        wave_frame.columnconfigure(0, weight=1)
        wave_frame.rowconfigure(0, weight=1)
        
        self.fig = Figure(figsize=(8, 5), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=wave_frame)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # 创建4个子图
        self.ax_current = self.fig.add_subplot(2, 2, 1)
        self.ax_angle = self.fig.add_subplot(2, 2, 2)
        self.ax_velocity = self.fig.add_subplot(2, 2, 3)
        self.ax_target = self.fig.add_subplot(2, 2, 4)
        
        # 初始化空的线条对象（用于后续更新）
        self.lines = []
        for ax, title, color in [
            (self.ax_current, '电流 (A)', 'b'),
            (self.ax_angle, '角度 (°)', 'g'),
            (self.ax_velocity, '速度 (rpm)', 'orange'),
            (self.ax_target, '目标值', 'r')
        ]:
            ax.set_title(title)
            ax.set_xlabel('Sample')
            ax.set_ylabel(title.split('(')[0].strip())
            ax.grid(True, alpha=0.3)
            # 创建空线条
            line, = ax.plot([], [], color=color, linewidth=0.8)
            self.lines.append(line)
        
        self.fig.tight_layout()
        
        # 波形更新计数器（控制更新频率）
        self.update_counter = 0
        
        # ========== 底部：日志窗口 ==========
        log_frame = ttk.LabelFrame(main_frame, text="日志", padding="5")
        log_frame.grid(row=2, column=0, columnspan=3, sticky=(tk.W, tk.E, tk.N, tk.S), pady=(5, 0))
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        
        self.log_text = tk.Text(log_frame, height=8, wrap=tk.WORD)
        self.log_text.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        scrollbar = ttk.Scrollbar(log_frame, orient='vertical', command=self.log_text.yview)
        scrollbar.grid(row=0, column=1, sticky=(tk.N, tk.S))
        self.log_text['yscrollcommand'] = scrollbar.set
        
        # 清空日志按钮
        ttk.Button(log_frame, text="清空日志", command=lambda: self.log_text.delete(1.0, tk.END)).grid(
            row=1, column=0, sticky=tk.E, pady=5)
    
    def refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        port_list = [port.device for port in ports]
        self.com_combo['values'] = port_list
        if port_list:
            self.com_combo.current(0)
    
    def toggle_connection(self):
        if self.serial_connected:
            self.disconnect()
        else:
            self.connect()
    
    def connect(self):
        port = self.com_var.get()
        baud = int(self.baud_var.get())
        
        try:
            self.serial_port = serial.Serial(port, baud, timeout=0.1)
            self.serial_connected = True
            self.connect_btn.config(text="断开")
            self.status_label.config(text="已连接", foreground="green")
            self.log(f"成功连接到 {port} @ {baud} bps")
            
            # 启动接收线程
            self.receive_thread = threading.Thread(target=self.receive_data, daemon=True)
            self.receive_thread.start()
            
            # 查询当前PID状态
            self.root.after(500, self.query_pid)
            
        except Exception as e:
            messagebox.showerror("连接错误", f"无法打开串口:\n{str(e)}")
    
    def disconnect(self):
        self.running = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.serial_connected = False
        self.connect_btn.config(text="连接")
        self.status_label.config(text="未连接", foreground="red")
        self.log("串口已断开")
    
    def receive_data(self):
        self.running = True
        while self.running and self.serial_connected:
            try:
                if self.serial_port and self.serial_port.is_open:
                    data = self.serial_port.read(self.serial_port.in_waiting or 1)
                    if data:
                        try:
                            text = data.decode('utf-8', errors='ignore')
                            self.receive_buffer += text
                            
                            # 处理完整的数据行
                            while '\n' in self.receive_buffer:
                                line, self.receive_buffer = self.receive_buffer.split('\n', 1)
                                self.process_line(line.strip())
                        except:
                            pass
            except Exception as e:
                if self.running:
                    pass
            time.sleep(0.001)
    
    def process_line(self, line):
        if not line:
            return
        
        # 在主线程中更新UI
        self.root.after(0, lambda: self.handle_received_line(line))
    
    def handle_received_line(self, line):
        # 解析数据格式: current,angle,velocity,target
        is_data_line = False
        try:
            parts = line.split(',')
            if len(parts) == 4:
                current = float(parts[0])
                angle = float(parts[1])
                velocity = float(parts[2])
                target = float(parts[3])
                
                # 更新历史数据
                self.data_history['current'].append(current)
                self.data_history['angle'].append(angle)
                self.data_history['velocity'].append(velocity)
                self.data_history['target'].append(target)
                
                # 限制数据长度（使用pop更高效）
                for key in self.data_history:
                    while len(self.data_history[key]) > self.max_data_points:
                        self.data_history[key].pop(0)
                
                # 更新显示
                self.current_label.config(text=f"{current:.4f}")
                self.angle_label.config(text=f"{angle:.2f}")
                self.velocity_label.config(text=f"{velocity:.2f}")
                self.target_label.config(text=f"{target:.2f}")
                is_data_line = True
        except:
            pass
        
        # 只记录非数据行的日志（避免刷屏）
        if not is_data_line:
            # 过滤掉ESP_LOG的时间戳格式
            if not line.startswith('I ('):
                self.log(line)
    
    def send_command(self, cmd):
        if self.serial_port and self.serial_port.is_open:
            try:
                self.serial_port.write(f"{cmd}\n".encode('utf-8'))
                self.serial_port.flush()
            except Exception as e:
                self.log(f"发送失败: {e}")
    
    def on_mode_changed(self):
        mode = self.mode_var.get()
        mode_map = {
            'torque': '0',
            'velocity': '1',
            'position': '2',
            'ptorque': '3'
        }
        self.send_command(f"mode {mode_map.get(mode, '2')}")
    
    def send_target(self):
        try:
            target = float(self.target_var.get())
            self.send_command(f"{target}")
        except ValueError:
            messagebox.showwarning("输入错误", "请输入有效的数值")
    
    def send_stop(self):
        self.send_command("stop")
    
    def send_all_pid(self):
        try:
            # 发送角度环PID
            p = float(self.angle_p_var.get())
            i = float(self.angle_i_var.get())
            d = float(self.angle_d_var.get())
            ramp = float(self.angle_ramp_var.get())
            limit = float(self.angle_limit_var.get())
            self.send_command(f"pid_angle {p} {i} {d} {ramp} {limit}")
            self.log(f"角度环: P={p}, I={i}, D={d}, ramp={ramp}, limit={limit}")
            
            # 发送速度环PID
            p = float(self.vel_p_var.get())
            i = float(self.vel_i_var.get())
            d = float(self.vel_d_var.get())
            ramp = float(self.vel_ramp_var.get())
            limit = float(self.vel_limit_var.get())
            self.send_command(f"pid_vel {p} {i} {d} {ramp} {limit}")
            self.log(f"速度环: P={p}, I={i}, D={d}, ramp={ramp}, limit={limit}")
            
            # 发送电流环PID
            p = float(self.cur_p_var.get())
            i = float(self.cur_i_var.get())
            d = float(self.cur_d_var.get())
            ramp = float(self.cur_ramp_var.get())
            limit = float(self.cur_limit_var.get())
            self.send_command(f"pid_cur {p} {i} {d} {ramp} {limit}")
            self.log(f"电流环: P={p}, I={i}, D={d}, ramp={ramp}, limit={limit}")
            
        except ValueError:
            messagebox.showwarning("输入错误", "请输入有效的数值")
    
    def query_pid(self):
        self.send_command("pid")
    
    def on_print_changed(self):
        state = self.print_var.get()
        self.send_command(f"print {state}")
    
    def on_wifi_changed(self):
        state = self.wifi_var.get()
        self.send_command(f"wifi {state}")
        self.wifi_status_label.config(text=f"WiFi {state}", foreground="green" if state == "on" else "gray")
    
    def on_ble_changed(self):
        state = self.ble_var.get()
        self.send_command(f"ble {state}")
        self.ble_status_label.config(text=f"BLE {state}", foreground="green" if state == "on" else "gray")
    
    def update_data_display(self):
        # 更新波形（每3帧更新一次，降低CPU占用）
        self.update_counter += 1
        if self.update_counter >= 3:
            self.update_counter = 0
            
            try:
                data_keys = ['current', 'angle', 'velocity', 'target']
                axes = [self.ax_current, self.ax_angle, self.ax_velocity, self.ax_target]
                
                for i, (key, ax, line) in enumerate(zip(data_keys, axes, self.lines)):
                    data = self.data_history[key]
                    if data:
                        x = range(len(data))
                        line.set_data(x, data)
                        # 动态调整Y轴范围
                        if len(data) > 0:
                            min_val = min(data)
                            max_val = max(data)
                            margin = (max_val - min_val) * 0.1 if (max_val - min_val) > 0 else 1
                            ax.set_ylim(min_val - margin, max_val + margin)
                        # 调整X轴
                        ax.set_xlim(0, len(data))
                
                self.canvas.draw_idle()  # 使用draw_idle而非draw，更高效
            except Exception as e:
                pass
        
        # 继续更新（调整为30ms间隔，更流畅）
        self.root.after(30, self.update_data_display)
    
    def save_config(self):
        config = {
            'mode': self.mode_var.get(),
            'target': self.target_var.get(),
            'print_state': self.print_var.get(),
            'wifi_state': self.wifi_var.get(),
            'ble_state': self.ble_var.get(),
            'angle_pid': {
                'p': self.angle_p_var.get(),
                'i': self.angle_i_var.get(),
                'd': self.angle_d_var.get(),
                'ramp': self.angle_ramp_var.get(),
                'limit': self.angle_limit_var.get()
            },
            'vel_pid': {
                'p': self.vel_p_var.get(),
                'i': self.vel_i_var.get(),
                'd': self.vel_d_var.get(),
                'ramp': self.vel_ramp_var.get(),
                'limit': self.vel_limit_var.get()
            },
            'cur_pid': {
                'p': self.cur_p_var.get(),
                'i': self.cur_i_var.get(),
                'd': self.cur_d_var.get(),
                'ramp': self.cur_ramp_var.get(),
                'limit': self.cur_limit_var.get()
            }
        }
        
        filename = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")]
        )
        
        if filename:
            try:
                with open(filename, 'w', encoding='utf-8') as f:
                    json.dump(config, f, indent=4, ensure_ascii=False)
                self.log(f"配置已保存到: {filename}")
            except Exception as e:
                messagebox.showerror("保存错误", f"无法保存配置:\n{str(e)}")
    
    def load_config(self):
        filename = filedialog.askopenfilename(
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")]
        )
        
        if filename:
            try:
                with open(filename, 'r', encoding='utf-8') as f:
                    config = json.load(f)
                
                # 应用配置
                self.mode_var.set(config.get('mode', 'position'))
                self.target_var.set(config.get('target', '0'))
                self.print_var.set(config.get('print_state', 'on'))
                self.wifi_var.set(config.get('wifi_state', 'off'))
                self.ble_var.set(config.get('ble_state', 'off'))
                
                # 加载角度环PID
                angle_pid = config.get('angle_pid', {})
                self.angle_p_var.set(angle_pid.get('p', '1.0'))
                self.angle_i_var.set(angle_pid.get('i', '0.0'))
                self.angle_d_var.set(angle_pid.get('d', '0.0'))
                self.angle_ramp_var.set(angle_pid.get('ramp', '100000'))
                self.angle_limit_var.set(angle_pid.get('limit', '200'))
                
                # 加载速度环PID
                vel_pid = config.get('vel_pid', {})
                self.vel_p_var.set(vel_pid.get('p', '0.01'))
                self.vel_i_var.set(vel_pid.get('i', '0.01'))
                self.vel_d_var.set(vel_pid.get('d', '0.0'))
                self.vel_ramp_var.set(vel_pid.get('ramp', '1000'))
                self.vel_limit_var.set(vel_pid.get('limit', '1.0'))
                
                # 加载电流环PID
                cur_pid = config.get('cur_pid', {})
                self.cur_p_var.set(cur_pid.get('p', '1.0'))
                self.cur_i_var.set(cur_pid.get('i', '100'))
                self.cur_d_var.set(cur_pid.get('d', '0.0'))
                self.cur_ramp_var.set(cur_pid.get('ramp', '100000'))
                self.cur_limit_var.set(cur_pid.get('limit', '24'))
                
                # 发送配置到设备
                self.on_mode_changed()
                self.on_print_changed()
                self.send_all_pid()
                
                self.log(f"配置已加载: {filename}")
            except Exception as e:
                messagebox.showerror("加载错误", f"无法加载配置:\n{str(e)}")
    
    def log(self, message):
        # 限制日志行数，避免过多导致卡顿
        line_count = int(self.log_text.index('end-1c').split('.')[0])
        if line_count > 1000:
            self.log_text.delete(1.0, '2.0')  # 删除第一行
        
        self.log_text.insert(tk.END, f"{message}\n")
        self.log_text.see(tk.END)
    
    def on_closing(self):
        self.running = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.root.destroy()

def main():
    root = tk.Tk()
    app = MotorDebugger(root)
    root.mainloop()

if __name__ == "__main__":
    main()

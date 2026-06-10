"""
SignalAnalyzer PC 上位机 - 示波器风格界面
功能：实时波形 + 频谱 + 测量参数 + 交互控制
"""

import sys
import re
import struct
import numpy as np
import serial
import serial.tools.list_ports
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button, Slider
from scipy.optimize import curve_fit

# ==================== 配置 ====================
BAUD_RATE   = 115200  # 提高波特率，加快传输
ADC_POINTS  = 1024
SAMPLE_RATE = 48000
ADC_MAX     = 4095
VREF_MV     = 3300
# ===============================================


def find_com_port():
    """自动查找可用的串口"""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("错误：未找到任何串口设备！")
        sys.exit(1)

    print("可用串口：")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device} - {p.description}")

    for p in ports:
        desc = p.description.lower()
        if any(k in desc for k in ["ch340", "st-link", "usb serial", "usb-serial"]):
            print(f"自动选择：{p.device}")
            return p.device

    if len(ports) == 1:
        print(f"自动选择：{ports[0].device}")
        return ports[0].device

    idx = int(input("请输入串口编号："))
    return ports[idx].device


def parse_summary(line):
    """解析测量摘要行"""
    info = {}
    m = re.search(r'Vpp=(\d+)mV', line)
    if m: info['vpp'] = int(m.group(1))
    m = re.search(r'RMS=(\d+)mV', line)
    if m: info['rms'] = int(m.group(1))
    m = re.search(r'Freq=(\d+)Hz', line)
    if m: info['freq'] = int(m.group(1))
    m = re.search(r'THD=([\d.]+)%', line)
    if m: info['thd'] = float(m.group(1))
    return info


def parse_binary_data(ser):
    """解析二进制数据帧：0xAA 0x55 + 1024个uint16(小端)"""
    raw = ser.read(ADC_POINTS * 2)  # 读 2048 字节
    if len(raw) == ADC_POINTS * 2:
        return np.frombuffer(raw, dtype='<u2')  # 小端 uint16
    return None


def sine_model(t, A, f, phi, C):
    """正弦波模型: y = A*sin(2*pi*f*t + phi) + C"""
    return A * np.sin(2 * np.pi * f * t + phi) + C


def fit_sine(voltage_mv, sample_rate, num_points):
    """对采集数据做正弦拟合，返回拟合参数和拟合曲线"""
    t = np.arange(num_points) / sample_rate

    ac = voltage_mv - np.mean(voltage_mv)
    fft_mag = np.abs(np.fft.rfft(ac))
    fft_mag[0] = 0
    peak_bin = np.argmax(fft_mag)
    f_est = peak_bin * sample_rate / num_points

    if f_est < 10:
        return None

    A_est = (voltage_mv.max() - voltage_mv.min()) / 2
    C_est = np.mean(voltage_mv)
    p0 = [A_est, f_est, 0, C_est]

    try:
        popt, _ = curve_fit(sine_model, t, voltage_mv, p0=p0, maxfev=3000)
        A_fit, f_fit, phi_fit, C_fit = popt
        fitted_curve = sine_model(t, *popt)
        return {
            'freq': abs(f_fit),
            'vpp': abs(A_fit) * 2,
            'rms': abs(A_fit) / np.sqrt(2),
            'curve': fitted_curve,
        }
    except Exception:
        return None


def calc_measurements(voltage_mv, sample_rate, num_points):
    """从采集数据直接计算测量参数（不依赖STM32文本输出）"""
    vpp = voltage_mv.max() - voltage_mv.min()
    rms = np.sqrt(np.mean((voltage_mv - np.mean(voltage_mv)) ** 2))
    ac = voltage_mv - np.mean(voltage_mv)
    fft_mag = np.abs(np.fft.rfft(ac))
    fft_mag[0] = 0
    peak_bin = np.argmax(fft_mag)
    freq = peak_bin * sample_rate / num_points

    # THD 计算（在谐波bin ±2范围搜索最大值，防止bin不对齐）
    h1 = fft_mag[peak_bin] if peak_bin > 0 else 1
    harm_sq = 0
    for n in range(2, 10):  # 到9次谐波
        center = peak_bin * n
        if center >= len(fft_mag):
            break
        # 在 center ±2 范围内找最大值
        lo = max(1, center - 2)
        hi = min(len(fft_mag) - 1, center + 2)
        hmax = np.max(fft_mag[lo:hi+1])
        if hmax > h1 * 0.05:  # 噪声门限：低于基频5%的谐波不计入
            harm_sq += hmax ** 2
    thd = np.sqrt(harm_sq) / h1 * 100 if h1 > 1 else 0

    return {'vpp': vpp, 'rms': rms, 'freq': freq, 'thd': thd}


def main():
    port = find_com_port()
    ser = serial.Serial(port, BAUD_RATE, timeout=0.5)
    print(f"已连接：{port} @ {BAUD_RATE}bps")
    print("等待数据...\n")

    # ---- 状态变量 ----
    state = {
        'adc_data': np.zeros(ADC_POINTS, dtype=np.uint16),
        'info': {'vpp': 0, 'rms': 0, 'freq': 0, 'thd': 0.0},
        'data_ready': False,
        'paused': False,
        'auto_scale': True,
        'time_scale': 21.3,
        'freq_max': 12000,
        'fit_enabled': True,
        'smooth_level': 0,  # 0=OFF, 1=LOW, 2=MID, 3=HIGH
    }

    # ---- 深色主题 ----
    plt.style.use('dark_background')
    fig = plt.figure(figsize=(12, 8))
    fig.canvas.manager.set_window_title('SignalAnalyzer - Oscilloscope')
    fig.patch.set_facecolor('#1a1a2e')

    # 上方：测量参数
    ax_info = fig.add_axes([0.05, 0.92, 0.90, 0.06])
    ax_info.set_facecolor('#16213e')
    ax_info.set_xticks([]); ax_info.set_yticks([])
    for spine in ax_info.spines.values():
        spine.set_color('#0f3460')
    txt_info = ax_info.text(0.5, 0.5, '', transform=ax_info.transAxes,
                            fontsize=13, fontfamily='monospace',
                            color='#00ff41', ha='center', va='center')

    # 中间：时域波形
    ax_wave = fig.add_axes([0.08, 0.48, 0.86, 0.40])
    ax_wave.set_facecolor('#0a0a23')
    ax_wave.set_ylabel('Voltage (mV)', color='#e0e0e0')
    ax_wave.set_xlabel('Time (ms)', color='#e0e0e0')
    ax_wave.tick_params(colors='#888888')
    ax_wave.grid(True, alpha=0.2, color='#444444')
    ax_wave.set_title('WAVEFORM', color='#00bcd4', fontsize=11, fontweight='bold')
    for spine in ax_wave.spines.values():
        spine.set_color('#333333')

    time_ms = np.arange(ADC_POINTS) / SAMPLE_RATE * 1000
    line_wave, = ax_wave.plot(time_ms, np.zeros(ADC_POINTS),
                              color='#00e5ff', linewidth=1.2)
    # 拟合曲线（红色虚线）
    line_fit, = ax_wave.plot(time_ms, np.zeros(ADC_POINTS),
                             color='#ff4444', linewidth=1.0, linestyle='--',
                             alpha=0.8, label='Fit')

    # 下方：频谱图（只用线条，不用 fill_between）
    ax_fft = fig.add_axes([0.08, 0.12, 0.86, 0.30])
    ax_fft.set_facecolor('#0a0a23')
    ax_fft.set_xlabel('Frequency (Hz)', color='#e0e0e0')
    ax_fft.set_ylabel('Magnitude', color='#e0e0e0')
    ax_fft.tick_params(colors='#888888')
    ax_fft.grid(True, alpha=0.2, color='#444444')
    ax_fft.set_title('SPECTRUM', color='#ff9800', fontsize=11, fontweight='bold')
    for spine in ax_fft.spines.values():
        spine.set_color('#333333')

    freq_axis = np.arange(ADC_POINTS // 2) * SAMPLE_RATE / ADC_POINTS
    line_fft, = ax_fft.plot(freq_axis, np.zeros(ADC_POINTS // 2),
                            color='#ff6f00', linewidth=1.0)

    # ---- 控制按钮 ----
    btn_color = '#16213e'
    btn_hover = '#0f3460'

    ax_btn_pause = fig.add_axes([0.05, 0.02, 0.10, 0.05])
    btn_pause = Button(ax_btn_pause, 'PAUSE', color=btn_color, hovercolor=btn_hover)
    btn_pause.label.set_color('#ffffff')
    btn_pause.label.set_fontweight('bold')
    def on_pause(event):
        state['paused'] = not state['paused']
        btn_pause.label.set_text('RUN' if state['paused'] else 'PAUSE')
        btn_pause.color = '#4a0000' if state['paused'] else btn_color
    btn_pause.on_clicked(on_pause)

    ax_btn_auto = fig.add_axes([0.17, 0.02, 0.12, 0.05])
    btn_auto = Button(ax_btn_auto, 'AUTO SCALE', color=btn_color, hovercolor=btn_hover)
    btn_auto.label.set_color('#00ff41')
    btn_auto.label.set_fontweight('bold')
    def on_auto(event):
        state['auto_scale'] = True
    btn_auto.on_clicked(on_auto)

    ax_slider_time = fig.add_axes([0.40, 0.03, 0.25, 0.02])
    slider_time = Slider(ax_slider_time, 'Time(ms)', 0.5, 21.3,
                         valinit=21.3, color='#00bcd4')
    slider_time.label.set_color('#e0e0e0')
    slider_time.valtext.set_color('#e0e0e0')
    def on_time_change(val):
        state['time_scale'] = val
        state['auto_scale'] = False
    slider_time.on_changed(on_time_change)

    ax_slider_freq = fig.add_axes([0.40, 0.065, 0.25, 0.02])
    slider_freq = Slider(ax_slider_freq, 'Freq(Hz)', 500, 24000,
                         valinit=12000, color='#ff9800')
    slider_freq.label.set_color('#e0e0e0')
    slider_freq.valtext.set_color('#e0e0e0')
    def on_freq_change(val):
        state['freq_max'] = int(val)
    slider_freq.on_changed(on_freq_change)

    ax_btn_fit = fig.add_axes([0.31, 0.02, 0.08, 0.05])
    btn_fit = Button(ax_btn_fit, 'FIT', color='#2a0a3e', hovercolor='#4a1a6e')
    btn_fit.label.set_color('#ff4444')
    btn_fit.label.set_fontweight('bold')
    def on_fit(event):
        state['fit_enabled'] = not state['fit_enabled']
        btn_fit.label.set_text('FIT ON' if state['fit_enabled'] else 'FIT')
        btn_fit.color = '#4a0020' if state['fit_enabled'] else '#2a0a3e'
    btn_fit.on_clicked(on_fit)

    ax_btn_smooth = fig.add_axes([0.72, 0.02, 0.10, 0.05])
    btn_smooth = Button(ax_btn_smooth, 'SM:OFF', color=btn_color, hovercolor=btn_hover)
    btn_smooth.label.set_color('#4caf50')
    btn_smooth.label.set_fontweight('bold')
    smooth_labels = ['SM:OFF', 'SM:LOW', 'SM:MID', 'SM:HIGH']
    smooth_colors = [btn_color, '#1b3e20', '#1b5e20', '#2e7d32']
    def on_smooth(event):
        state['smooth_level'] = (state['smooth_level'] + 1) % 4
        btn_smooth.label.set_text(smooth_labels[state['smooth_level']])
        btn_smooth.color = smooth_colors[state['smooth_level']]
    btn_smooth.on_clicked(on_smooth)

    ax_status = fig.add_axes([0.90, 0.02, 0.08, 0.05])
    ax_status.set_facecolor('#1a1a2e')
    ax_status.set_xticks([]); ax_status.set_yticks([])
    for spine in ax_status.spines.values():
        spine.set_visible(False)
    txt_status = ax_status.text(0.5, 0.5, 'LIVE', fontsize=11,
                                fontweight='bold', color='#00ff41',
                                ha='center', va='center',
                                transform=ax_status.transAxes)

    def update(frame):
        if not state['paused']:
            # 读取串口，寻找同步头或文本行
            while ser.in_waiting:
                try:
                    # 先尝试读一行文本
                    raw = ser.readline()
                    line = raw.decode('ascii', errors='ignore').strip()
                except Exception:
                    continue
                if not line:
                    continue

                if line.startswith('#B'):
                    # 二进制帧同步头 → 读取 2048 字节
                    arr = parse_binary_data(ser)
                    if arr is not None and len(arr) == ADC_POINTS:
                        state['adc_data'] = arr
                        state['data_ready'] = True
                elif 'Vpp=' in line:
                    state['info'] = parse_summary(line)

        if not state['data_ready']:
            return line_wave, line_fft, txt_info, txt_status

        state['data_ready'] = False
        voltage_mv = state['adc_data'].astype(np.float64) / ADC_MAX * VREF_MV

        # PC端自动计算测量参数（不依赖STM32文本输出）
        meas = calc_measurements(voltage_mv, SAMPLE_RATE, ADC_POINTS)

        # 如果STM32也发了文本参数，优先用STM32的
        info = state['info']
        vpp_show = info.get('vpp', 0) or meas['vpp']
        rms_show = info.get('rms', 0) or meas['rms']
        freq_show = info.get('freq', 0) or meas['freq']
        thd_show = info.get('thd', 0) or meas['thd']

        # 正弦波拟合
        fit_text = ""
        if state['fit_enabled']:
            fit_result = fit_sine(voltage_mv, SAMPLE_RATE, ADC_POINTS)
            if fit_result:
                line_fit.set_ydata(fit_result['curve'])
                line_fit.set_visible(True)
                fit_text = (f"  [FIT] Freq: {fit_result['freq']:.1f} Hz  "
                           f"Vpp: {fit_result['vpp']:.0f} mV  "
                           f"RMS: {fit_result['rms']:.0f} mV")
            else:
                line_fit.set_visible(False)
        else:
            line_fit.set_visible(False)

        # 更新参数显示
        txt_info.set_text(
            f"  Vpp: {vpp_show:>5.0f} mV   |   "
            f"RMS: {rms_show:>5.0f} mV   |   "
            f"Freq: {freq_show:>6.0f} Hz   |   "
            f"THD: {thd_show:>5.1f} %  "
        )

        # 更新波形标题（拟合结果显示在标题上）
        if fit_text:
            ax_wave.set_title(f'WAVEFORM  {fit_text}',
                            color='#00bcd4', fontsize=10, fontweight='bold')
        else:
            ax_wave.set_title('WAVEFORM', color='#00bcd4', fontsize=11, fontweight='bold')

        # 更新波形（自适应平滑，等级越高窗口越大）
        slv = state['smooth_level']
        if slv > 0 and meas['freq'] > 10:
            # LOW=5%, MID=10%, HIGH=20% 的周期采样点作为窗口
            ratio = [0, 0.05, 0.10, 0.20][slv]
            win = max(1, int(SAMPLE_RATE / meas['freq'] * ratio))
            if win > 21: win = 21
            if win > 1:
                kernel = np.ones(win) / win
                voltage_mv = np.convolve(voltage_mv, kernel, mode='same')
        line_wave.set_ydata(voltage_mv)
        ax_wave.set_xlim(0, state['time_scale'])
        if state['auto_scale']:
            v_min, v_max = voltage_mv.min(), voltage_mv.max()
            v_margin = max((v_max - v_min) * 0.15, 20)
            ax_wave.set_ylim(v_min - v_margin, v_max + v_margin)

        # 更新频谱
        ac_signal = voltage_mv - np.mean(voltage_mv)
        fft_mag = np.abs(np.fft.rfft(ac_signal))[:ADC_POINTS // 2]
        line_fft.set_ydata(fft_mag)
        ax_fft.set_xlim(0, state['freq_max'])
        ax_fft.set_ylim(0, max(fft_mag.max() * 1.1, 1))

        # 状态指示
        txt_status.set_text('STOP' if state['paused'] else 'LIVE')
        txt_status.set_color('#ff0000' if state['paused'] else '#00ff41')

        return line_wave, line_fit, line_fft, txt_info, txt_status

    ani = animation.FuncAnimation(fig, update, interval=100,
                                  blit=False, cache_frame_data=False)
    plt.show()
    ser.close()
    print("已断开串口。")


if __name__ == '__main__':
    main()

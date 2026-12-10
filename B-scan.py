import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import hilbert

with open("raw_echo_stream4.bin", "rb") as f:
    raw_data = f.read()

total_bytes = len(raw_data)
print(f"檔案大小: {total_bytes} Bytes")

# 2. 以 1024 Bytes (512 點 uint16) 為一包進行切片
POINTS_PER_PING = 512
BYTES_PER_PING = POINTS_PER_PING * 2  # 1024 Bytes

num_pings = total_bytes // BYTES_PER_PING
print(f"成功識別出: {num_pings} 個 Ping 的回波數據！")

# 1. 載入矩陣並去直流
sonar_matrix = np.load('sonar_raw_matrix.npy')
sonar_ac = sonar_matrix.astype(np.float32) - np.mean(sonar_matrix)

# 2. 計算每一列的解析信號包絡 (Hilbert Transform)
analytic_signal = hilbert(sonar_ac, axis=1)
amplitude_envelope = np.abs(analytic_signal)

# 3. 繪圖：顯示鮮明對比的 B-Scan
plt.figure(figsize=(10, 6))

# 方法 A：原射頻訊號，收窄 vmin/vmax 到真實振幅範圍 (例如 +-800)
plt.subplot(1, 2, 1)
plt.imshow(
    sonar_ac.T,
    aspect='auto',
    cmap='seismic',
    vmin=-800,
    vmax=800,  # 依實際訊號微調，不再是 +-5000
    extent=[0, sonar_ac.shape[0], 512, 0],
)
plt.colorbar(label='Raw RF Amplitude')
plt.title('Raw B-Scan (Contrast Adjusted)')
plt.xlabel('Ping Index')
plt.ylabel('Range Samples')

# 方法 B：包絡檢波圖 (清晰看見反射物體軌跡)
plt.subplot(1, 2, 2)
plt.imshow(
    amplitude_envelope.T,
    aspect='auto',
    cmap='inferno',
    vmin=0,
    vmax=1000,
    extent=[0, sonar_ac.shape[0], 512, 0],
)
plt.colorbar(label='Envelope Amplitude')
plt.title('Envelope B-Scan (Object Path)')
plt.xlabel('Ping Index')
plt.ylabel('Range Samples')

plt.tight_layout()
plt.show()

'''
# 3. 轉成 (79, 512) 矩陣
sonar_matrix = np.frombuffer(raw_data[:num_pings * BYTES_PER_PING], dtype=np.uint16)
sonar_matrix = sonar_matrix.reshape((num_pings, POINTS_PER_PING))

print(f"-> 矩陣形狀: {sonar_matrix.shape}")
print(f"-> 數據平均值(偏置): {np.mean(sonar_matrix):.1f}")
print(f"-> 最小值: {np.min(sonar_matrix)}, 最大值: {np.max(sonar_matrix)}")

# 4. 存檔供後續 SAS 成像使用
np.save("sonar_raw_matrix.npy", sonar_matrix)
print("已成功儲存為 'sonar_raw_matrix.npy'！")

# 載入剛剛解出來的 79x512 矩陣
sonar_matrix = np.load('sonar_raw_matrix.npy')

# 扣除直流偏置
sonar_ac = sonar_matrix.astype(np.float32) - np.mean(sonar_matrix)

plt.figure(figsize=(10, 6))
# 橫軸為 Ping 編號 (0 ~ 78)，縱軸為採樣時間點 (0 ~ 511)
plt.imshow(
    sonar_ac.T,
    aspect='auto',
    cmap='seismic',
    vmin=-np.std(sonar_ac) * 3,
    vmax=np.std(sonar_ac) * 3,
)
plt.colorbar(label='Amplitude')
plt.xlabel('Ping Index (0 to 159)')
plt.ylabel('ADC Sample Points (Time/Range)')
plt.title('Check Continuous Trajectory of Echo')
plt.show()
'''
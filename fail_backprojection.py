import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import hilbert, correlate

# ==========================================
# 0. 系統與實體參數配置
# ==========================================
BIN_FILE = "raw_echo_stream2.bin"
POINTS_PER_PING = 512
BYTES_PER_PING = POINTS_PER_PING * 2  # 1024 Bytes

FS = 100000.0         # ADC 採樣頻率 100 kHz (dt = 10 us)
C = 343.0             # 空氣中聲速 (m/s)
STEP_PITCH = 0.001    # 每 Ping 間隔 1 mm (0.001 m)

# STM32 發射端 Chirp 參數 (對齊你的 TIM2 生成代碼)
F_START = 38000.0     # 起始頻率 38 kHz
F_END = 42000.0       # 終止頻率 42 kHz
T_CHIRP = 0.0005      # Chirp 長度 0.5 ms (50 個採樣點)

# ==========================================
# 1. 讀取 .bin 檔案並重組為 2D 矩陣
# ==========================================
with open(BIN_FILE, "rb") as f:
    raw_bytes = f.read()

num_pings = len(raw_bytes) // BYTES_PER_PING
print(f"成功載入檔案: {BIN_FILE}")
print(f"總 Byte 數: {len(raw_bytes)} | 解析出 Ping 數: {num_pings}")

sonar_raw = np.frombuffer(raw_bytes[:num_pings * BYTES_PER_PING], dtype=np.uint16)
sonar_raw = sonar_raw.reshape((num_pings, POINTS_PER_PING)).astype(np.float32)

# 去除 1.64V 直流偏置
sonar_ac = sonar_raw - np.mean(sonar_raw)

# ==========================================
# 2. 脈衝壓縮 (Matched Filtering)
# ==========================================
# 產生與 STM32 端完全相同的數位參考 Chirp
t_ref = np.arange(0, T_CHIRP, 1.0 / FS)
# 線性調頻相位: phi(t) = 2*pi*(f0*t + 0.5*k*t^2)
k_rate = (F_END - F_START) / T_CHIRP
ref_chirp = np.cos(2.0 * np.pi * (F_START * t_ref + 0.5 * k_rate * t_ref**2))
ref_chirp /= np.linalg.norm(ref_chirp)  # 能量歸一化

compressed_matrix = np.zeros_like(sonar_ac)
for i in range(num_pings):
    # 與參考訊號互相關，模式選 'same' 保持 512 點長度對齊
    compressed_matrix[i, :] = correlate(sonar_ac[i, :], ref_chirp, mode='same')

# ==========================================
# 3. 包絡檢波 (Hilbert Transform)
# ==========================================
analytic_matrix = hilbert(compressed_matrix, axis=1)
envelope_matrix = np.abs(analytic_matrix)

# ==========================================
# 4. 時變增益補償 (TVG, Time-Varying Gain)
# ==========================================
# 距離 R = t * c / 2；空氣中幾何擴散與衰減補償 (正比於 R)
sample_idx = np.arange(POINTS_PER_PING)
time_axis = sample_idx / FS
range_axis = (time_axis * C) / 2.0  # 單位: 公尺

# 避免近場 sample_idx=0 造成除以 0，加入微小偏置
tvg_gain = range_axis + 0.05
tvg_gain = tvg_gain / np.max(tvg_gain)  # 正規化增益曲線
tvg_matrix = envelope_matrix * tvg_gain[np.newaxis, :]

# ==========================================
# 5. 2D 反向投影演算法 (Backprojection, BP)
# ==========================================
print("正在執行 2D 反向投影 (Backprojection) 成像運算...")

# 定義成像網格範圍 (公尺)
# X 軸 (孔徑方位向): 覆蓋馬達走過的路徑
x_motor = np.arange(num_pings) * STEP_PITCH
x_grid = np.linspace(x_motor[0] - 0.05, x_motor[-1] + 0.05, 200)

# Y 軸 (距離向深度): 根據 512 點採樣時間映射 (0 ~ 0.85 m)
y_grid = np.linspace(0.1, np.max(range_axis), 250)

X, Y = np.meshgrid(x_grid, y_grid)
sas_image = np.zeros_like(X, dtype=np.float32)

# 對網格上的每個像素點執行合成孔徑相干累積
for p_idx in range(num_pings):
    x_pos = x_motor[p_idx]
    
    # 計算該 Ping 探頭到所有像素點的雙程幾何距離
    dist_round_trip = 2.0 * np.sqrt((X - x_pos)**2 + Y**2)
    
    # 換算為採樣時間對應的 index
    t_flight = dist_round_trip / C
    idx_float = t_flight * FS
    
    # 邊界保護遮罩
    valid_mask = (idx_float >= 0) & (idx_float < (POINTS_PER_PING - 1))
    
    # 內插取值並疊加
    idx_floor = idx_float.astype(np.int32)
    idx_ceil = idx_floor + 1
    weight = idx_float - idx_floor
    
    # 線性內插
    interp_val = np.zeros_like(X)
    interp_val[valid_mask] = (
        (1.0 - weight[valid_mask]) * tvg_matrix[p_idx, idx_floor[valid_mask]] +
        weight[valid_mask] * tvg_matrix[p_idx, idx_ceil[valid_mask]]
    )
    
    sas_image += interp_val

print("成像處理完成！準備出圖...")

# ==========================================
# 6. 成果可視化
# ==========================================
plt.figure(figsize=(15, 10))

# 1. 原始去偏置 B-scan
plt.subplot(2, 2, 1)
plt.imshow(sonar_ac.T, aspect='auto', cmap='seismic', 
           extent=[0, num_pings, range_axis[-1]*1000, 0])
plt.title("1. Raw B-Scan (DC Removed)")
plt.xlabel("Ping Index")
plt.ylabel("Range (mm)")
plt.colorbar(label="ADC LSB")

# 2. 脈衝壓縮結果
plt.subplot(2, 2, 2)
plt.imshow(compressed_matrix.T, aspect='auto', cmap='seismic',
           extent=[0, num_pings, range_axis[-1]*1000, 0])
plt.title("2. After Pulse Compression (Matched Filter)")
plt.xlabel("Ping Index")
plt.ylabel("Range (mm)")
plt.colorbar(label="Compressed Amplitude")

# 3. 包絡檢波 + TVG
plt.subplot(2, 2, 3)
plt.imshow(tvg_matrix.T, aspect='auto', cmap='inferno',
           extent=[0, num_pings, range_axis[-1]*1000, 0])
plt.title("3. Envelope + TVG Compensation")
plt.xlabel("Ping Index")
plt.ylabel("Range (mm)")
plt.colorbar(label="Magnitude")

# 4. 2D SAS 反向投影最終成像
plt.subplot(2, 2, 4)
# 對影像取 log (dB 尺度) 提高動態對比度
image_db = 20 * np.log10(sas_image / np.max(sas_image) + 1e-6)
plt.imshow(image_db, aspect='auto', cmap='magma', vmin=-25, vmax=0,
           extent=[x_grid[0]*1000, x_grid[-1]*1000, y_grid[-1]*1000, y_grid[0]*1000])
plt.title("4. Final 2D SAS Reconstruction (Backprojection)")
plt.xlabel("Azimuth X (mm)")
plt.ylabel("Range Y (mm)")
plt.colorbar(label="Intensity (dB)")

plt.tight_layout()
plt.show()
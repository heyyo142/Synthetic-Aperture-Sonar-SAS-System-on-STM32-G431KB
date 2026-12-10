import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import correlate, hilbert

BIN_FILE = "raw_echo_stream2.bin"
POINTS_PER_PING = 512
BYTES_PER_PING = POINTS_PER_PING * 2

FS = 100000.0         # 100 kHz 採樣
C = 343.0             # 聲速 (m/s)
STEP_PITCH = 0.001    # 每步 1 mm (0.001 m)

F_START = 38000.0
F_END = 42000.0
T_CHIRP = 0.0005      # 0.5 ms

# 1. 讀取並去直流
with open(BIN_FILE, "rb") as f:
    raw_bytes = f.read()

num_pings = len(raw_bytes) // BYTES_PER_PING
sonar_raw = np.frombuffer(raw_bytes[:num_pings * BYTES_PER_PING], dtype=np.uint16)
sonar_raw = sonar_raw.reshape((num_pings, POINTS_PER_PING)).astype(np.float32)

# 扣除直流偏置
sonar_ac = sonar_raw - np.mean(sonar_raw)

# 2. 脈衝壓縮 (Matched Filtering)
t_ref = np.arange(0, T_CHIRP, 1.0 / FS)
k_rate = (F_END - F_START) / T_CHIRP
ref_chirp = np.cos(2.0 * np.pi * (F_START * t_ref + 0.5 * k_rate * t_ref**2))
ref_chirp /= np.linalg.norm(ref_chirp)

compressed_rf = np.zeros_like(sonar_ac)
for i in range(num_pings):
    # 保留正負相位
    compressed_rf[i, :] = correlate(sonar_ac[i, :], ref_chirp, mode='same')

# 3. 消除前 150 點的直達波盲區 (遮罩處理，防止頂部直達波干擾成像)
compressed_rf[:, :150] = 0.0

# 4. 時變增益 TVG (距離向線性補償)
sample_idx = np.arange(POINTS_PER_PING)
range_axis = (sample_idx / FS * C) / 2.0  # 單位: m
tvg = (range_axis + 0.05)
tvg /= np.max(tvg)
compressed_rf_tvg = compressed_rf * tvg[np.newaxis, :]

# 5. 相位相干 2D 反向投影 (Coherent Backprojection)
print(f"正在執行相位相干 BP 聚焦運算 (Ping 數: {num_pings})...")

x_motor = np.arange(num_pings) * STEP_PITCH  # 探頭 X 座標軌跡 (0 ~ 0.16m)

# 針對你的實際目標區域聚焦 (X: -50mm ~ 250mm, Y: 250mm ~ 700mm)
x_grid = np.linspace(-0.05, 0.22, 250)      # 方位向網格
y_grid = np.linspace(0.25, 0.70, 300)       # 距離向網格
X, Y = np.meshgrid(x_grid, y_grid)

bp_coherent_image = np.zeros_like(X, dtype=np.float32)

# 超聲波探頭開口半角 (約 30 度)
MAX_BEAM_ANGLE = np.radians(32.0)

for p_idx in range(num_pings):
    x_pos = x_motor[p_idx]
    dx = X - x_pos
    
    # 雙程距離
    dist = 2.0 * np.sqrt(dx**2 + Y**2)
    idx_float = (dist / C) * FS
    
    # 波束角限制：不在探頭主要視角內的點不進行投影
    theta = np.abs(np.arctan2(dx, Y))
    angle_mask = theta <= MAX_BEAM_ANGLE
    
    valid_mask = (idx_float >= 0) & (idx_float < (POINTS_PER_PING - 1)) & angle_mask
    
    # 線性內插採樣相干 RF 值 (保留正負半週！)
    idx_floor = idx_float.astype(np.int32)
    weight = idx_float - idx_floor
    
    # 執行相干疊加
    interp_val = np.zeros_like(X)
    interp_val[valid_mask] = (
        (1.0 - weight[valid_mask]) * compressed_rf_tvg[p_idx, idx_floor[valid_mask]] +
        weight[valid_mask] * compressed_rf_tvg[p_idx, idx_floor[valid_mask] + 1]
    )
    
    bp_coherent_image += interp_val

# 6. 成像完成後取空間解析包絡 (空間 Hilbert)
analytic_2d = hilbert(bp_coherent_image, axis=0)
final_focused_image = np.abs(analytic_2d)

# 7. 繪製成像結果
plt.figure(figsize=(12, 6))

plt.subplot(1, 2, 1)
plt.imshow(compressed_rf_tvg.T, aspect='auto', cmap='seismic', vmin=-1500, vmax=1500,
           extent=[0, num_pings, range_axis[-1]*1000, 0])
plt.ylim(700, 200) # 聚焦在 200mm ~ 700mm 區域
plt.title("Filtered RF B-Scan")
plt.xlabel("Ping Index")
plt.ylabel("Range (mm)")

plt.subplot(1, 2, 2)
# 取對數 (dB 尺度，顯示動態範圍 18 dB)
img_norm = final_focused_image / (np.max(final_focused_image) + 1e-9)
img_db = 20 * np.log10(img_norm + 1e-6)

plt.imshow(img_db, aspect='auto', cmap='hot', vmin=-16, vmax=0,
           extent=[x_grid[0]*1000, x_grid[-1]*1000, y_grid[-1]*1000, y_grid[0]*1000])
plt.title("Focused 2D SAS Image (Triangular Reflectors)")
plt.xlabel("Azimuth X (mm)")
plt.ylabel("Range Y (mm)")
plt.colorbar(label="Intensity (dB)")

plt.tight_layout()
plt.show()
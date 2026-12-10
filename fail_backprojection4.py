import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import correlate, hilbert

BIN_FILE = "raw_echo_stream2.bin"
POINTS_PER_PING = 512
BYTES_PER_PING = POINTS_PER_PING * 2

FS = 100000.0         # 100 kHz 採樣率
C = 343.0             # 聲速 (m/s)
STEP_PITCH = 0.001    # 每步 1 mm
FC = 40000.0          # 40 kHz 中心頻率

# 距離向硬體群延遲補償 (將 420mm 校準回真實的 300mm)
RANGE_OFFSET = 0.120  # 單位: 公尺

# 1. 讀取數據與去偏置
with open(BIN_FILE, "rb") as f:
    raw_bytes = f.read()

num_pings = len(raw_bytes) // BYTES_PER_PING
sonar_raw = np.frombuffer(raw_bytes[:num_pings * BYTES_PER_PING], dtype=np.uint16)
sonar_raw = sonar_raw.reshape((num_pings, POINTS_PER_PING)).astype(np.float32)
sonar_ac = sonar_raw - np.mean(sonar_raw)

# 2. 匹配濾波 (Matched Filtering - 保持正負相干射頻 RF)
T_CHIRP = 0.0005
F_START, F_END = 38000.0, 42000.0
t_ref = np.arange(0, T_CHIRP, 1.0 / FS)
k_rate = (F_END - F_START) / T_CHIRP
ref_chirp = np.cos(2.0 * np.pi * (F_START * t_ref + 0.5 * k_rate * t_ref**2))
ref_chirp /= np.linalg.norm(ref_chirp)

compressed_rf = np.zeros_like(sonar_ac)
for i in range(num_pings):
    compressed_rf[i, :] = correlate(sonar_ac[i, :], ref_chirp, mode='same')

# 盲區遮罩 (切除前 130 點直達波)
compressed_rf[:, :130] = 0.0

# 3. 相位相干 2D 反向投影 (Coherent BP)
print("正在執行高解析相位相干聚焦運算...")
x_motor = np.arange(num_pings) * STEP_PITCH

# 空間網格 (覆蓋校準後真實目標區域 200mm ~ 420mm)
x_grid = np.linspace(-0.02, x_motor[-1] + 0.02, 320)
y_grid = np.linspace(0.20, 0.42, 320)
X, Y = np.meshgrid(x_grid, y_grid)

# 宣告相干累積平面 (float32，保留正負抵消特性)
bp_coherent = np.zeros_like(X, dtype=np.float32)

# 波束角限制 (嚴格限制在 15 度以內，防止兩側弧線擴散)
MAX_BEAM_ANGLE = np.radians(15.0)

for p in range(num_pings):
    x_pos = x_motor[p]
    dx = X - x_pos
    
    # 幾何雙程距離 + 延遲校準
    dist_true = 2.0 * np.sqrt(dx**2 + Y**2)
    dist_calc = dist_true + 2.0 * RANGE_OFFSET
    idx_float = (dist_calc / C) * FS
    
    theta = np.abs(np.arctan2(dx, Y))
    in_beam = (idx_float >= 0) & (idx_float < (POINTS_PER_PING - 1)) & (theta <= MAX_BEAM_ANGLE)
    
    # 空間窗 (漢寧窗平滑邊緣)
    weight_spatial = np.cos((np.pi / 2.0) * (theta[in_beam] / MAX_BEAM_ANGLE))**2
    
    idx_floor = idx_float[in_beam].astype(np.int32)
    sub_pix = idx_float[in_beam] - idx_floor
    
    # 線性內插正負 RF 數值
    interp_rf = (
        (1.0 - sub_pix) * compressed_rf[p, idx_floor] +
        sub_pix * compressed_rf[p, idx_floor + 1]
    )
    
    # 相干相加 (非目標位置因正負波相交自動抵消！)
    bp_coherent[in_beam] += interp_rf * weight_spatial

# 4. 【關鍵核心】：在 2D 影像上沿 Y 軸 (距離向) 做 Hilbert 包絡檢波
# 這一步會在完全保留橫向相干聚焦的同時，徹底抹除縱向 4.2mm 的百葉窗紋理！
print("執行二維空間包絡檢波...")
analytic_2d = hilbert(bp_coherent, axis=0)
smooth_image = np.abs(analytic_2d)

# 5. 正規化與動態範圍對比度增強
norm_img = smooth_image / (np.max(smooth_image) + 1e-9)

# 2.5 次方增強對比，消除邊緣弱光暈
focused_img = norm_img ** 2.5
db_img = 20 * np.log10(focused_img + 1e-6)

# 6. 出圖
plt.figure(figsize=(9, 8), dpi=120)
plt.imshow(
    db_img,
    aspect='equal',
    cmap='gray',          # 純灰階相片風格
    vmin=-14,             # 動態範圍截在 -14 dB
    vmax=0,
    extent=[x_grid[0]*1000, x_grid[-1]*1000, y_grid[-1]*1000, y_grid[0]*1000]
)
plt.colorbar(label="Reflectivity (dB)")
plt.title("Focused 2D SAS (No Blind Stripes, Calibrated Range)", fontsize=13)
plt.xlabel("Azimuth X (mm)", fontsize=11)
plt.ylabel("Range Y (mm)", fontsize=11)
plt.tight_layout()
plt.show()
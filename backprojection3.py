import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import correlate, hilbert

BIN_FILE = "raw_echo_stream.bin"
POINTS_PER_PING = 512
BYTES_PER_PING = POINTS_PER_PING * 2

FS = 100000.0         # 100 kHz sampling rate
C = 343.0             # speed of sound (m/s)
STEP_PITCH = 0.001    # motor per step 1 mm
FC = 40000.0          # 40 kHz as center frequency

# manually calibration parameter for the range distance (adjust detected distance 420mm to 300mm)
RANGE_OFFSET = 0.120  #unit: meter

# 1. read file and remove dc offset
with open(BIN_FILE, "rb") as f:
    raw_bytes = f.read()

num_pings = len(raw_bytes) // BYTES_PER_PING
sonar_raw = np.frombuffer(raw_bytes[:num_pings * BYTES_PER_PING], dtype=np.uint16)
sonar_raw = sonar_raw.reshape((num_pings, POINTS_PER_PING)).astype(np.float32)
sonar_ac = sonar_raw - np.mean(sonar_raw)

# 2. Matched Filtering
T_CHIRP = 0.0005
F_START, F_END = 38000.0, 42000.0
t_ref = np.arange(0, T_CHIRP, 1.0 / FS)
k_rate = (F_END - F_START) / T_CHIRP
ref_chirp = np.cos(2.0 * np.pi * (F_START * t_ref + 0.5 * k_rate * t_ref**2))
ref_chirp /= np.linalg.norm(ref_chirp)

compressed_rf = np.zeros_like(sonar_ac)
for i in range(num_pings):
    compressed_rf[i, :] = correlate(sonar_ac[i, :], ref_chirp, mode='same')

# remove first 130 data from blind zone
compressed_rf[:, :130] = 0.0

# 3. Calculate 2D Coherent Backprojection
print("Calculting...")
x_motor = np.arange(num_pings) * STEP_PITCH

# set space grid 
x_grid = np.linspace(-0.02, x_motor[-1] + 0.02, 320)
y_grid = np.linspace(0.20, 0.42, 320)
X, Y = np.meshgrid(x_grid, y_grid)

bp_coherent = np.zeros_like(X, dtype=np.float32)

# limit beam angle within 15 degree
MAX_BEAM_ANGLE = np.radians(15.0)

for p in range(num_pings):
    x_pos = x_motor[p]
    dx = X - x_pos
    
    # calculate two-way propagation delay
    dist_true = 2.0 * np.sqrt(dx**2 + Y**2)
    dist_calc = dist_true + 2.0 * RANGE_OFFSET
    idx_float = (dist_calc / C) * FS
    
    theta = np.abs(np.arctan2(dx, Y))
    in_beam = (idx_float >= 0) & (idx_float < (POINTS_PER_PING - 1)) & (theta <= MAX_BEAM_ANGLE)
    
    # hanning window
    weight_spatial = np.cos((np.pi / 2.0) * (theta[in_beam] / MAX_BEAM_ANGLE))**2
    
    idx_floor = idx_float[in_beam].astype(np.int32)
    sub_pix = idx_float[in_beam] - idx_floor
    
    # linear interpolation RF value
    interp_rf = (
        (1.0 - sub_pix) * compressed_rf[p, idx_floor] +
        sub_pix * compressed_rf[p, idx_floor + 1]
    )
    
    # Coherent addition (automatic adjustment occurs where positive and negative waves intersect, outside of the target location!)
    bp_coherent[in_beam] += interp_rf * weight_spatial

# Perform Hilbert envelope detection along the Y-axis (range direction) on the 2D image
print("Detecting 2D envelope...")
analytic_2d = hilbert(bp_coherent, axis=0)
smooth_image = np.abs(analytic_2d)

# 5. normalization
norm_img = smooth_image / (np.max(smooth_image) + 1e-9)

# 2.5x power contrast enhancement, eliminating faint halos along edges
focused_img = norm_img ** 2.5
db_img = 20 * np.log10(focused_img + 1e-6)

plt.figure(figsize=(9, 8), dpi=120)
plt.imshow(
    db_img,
    aspect='equal',
    cmap='gray',          
    vmin=-14,             
    vmax=0,
    extent=[x_grid[0]*1000, x_grid[-1]*1000, y_grid[-1]*1000, y_grid[0]*1000]
)
plt.colorbar(label="Reflectivity (dB)")
plt.title("Focused 2D SAS (No Blind Stripes, Calibrated Range)", fontsize=13)
plt.xlabel("Azimuth X (mm)", fontsize=11)
plt.ylabel("Range Y (mm)", fontsize=11)
plt.tight_layout()
plt.show()
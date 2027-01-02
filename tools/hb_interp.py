import scipy.signal
import numpy as np
import matplotlib.pyplot as plt

# フィルタ探索
def design_hb_interp_taps(fs_in, fp, Rp, As, L_max=1000):
  # 計算
  fs_out = 2 * fs_in
  f_nyq  = fs_out / 2

  # deltaの計算
  delta_s = 10 ** (-As / 20)
  delta_p = 10 ** (Rp / 20) - 1

  # 係数の探索
  # 仕様を満たす係数になるまでループ
  L = 3
  while True:
    # フィルタ計算
    taps_raw = scipy.signal.remez(L, [0, fp, f_nyq - fp, f_nyq], [1, 0], type='bandpass', fs=fs_out)

    # 実フィルタと同じ条件になるように補正
    taps_f32 = np.float32(taps_raw)
    for i in range(L // 2):
      if i % 2 == 1:
        taps_f32[i] = 0
      taps_f32[L - 1 - i] = taps_f32[i]
    taps_f32[L // 2] = 0.5

    # 補正した係数でフィルタ解析
    (w, h) = scipy.signal.freqz(taps_f32, worN=65536, fs=fs_out, include_nyquist=True)

    # ループ継続条件
    mag = np.abs(h)
    delta_p_calc = np.max(np.abs(mag[(w <= fp)] - 1.0))
    delta_s_calc = np.max(mag[w >= f_nyq - fp])
    if delta_p_calc <= delta_p and delta_s_calc <= delta_s :
      break

    # Lが大きくなりすぎたら中止
    if L > L_max:
      break
    L = L + 4

  # リプルと阻止域の減衰量計算
  rp_db =  20 * np.log10(delta_p_calc + 1.0)
  print(f"{rp_db:.6f} dB")
  stop_max_db = 20 * np.log10(delta_s_calc)
  print(f"{stop_max_db:.2f} dB")

  return fs_out, L, taps_f32

# フィルタ係数表示
def print_hb_coeff(L, taps_f32):
  # 係数表示
  print(f"FIR_LEN {L:d}")
  print("const float hb_coeff[] = {")

  # 文字列に
  items = []
  for x in taps_f32[0 : L // 2 : 2]:
    val = x * np.float32(2)
    items.append(f"{val: .8e}f")

  # 横に10個並べるため、文字列を結合
  for i in range(0, len(items), 10):
    line = ", ".join(items[i : i + 10])
    if i + 10 < len(items):
      tail = ","
    else:
      tail = ""
    print(f" {line}{tail}")

  print("};")


if __name__ == "__main__":
  # 仕様
  fs_in  = 44100    # Hz
  fp     = 20000    # Hz
  Rp     = 0.0001   # dB
  As    = 100       # dB

  # x2
  print("x2")
  (fs_x2, L, taps_f32_x2) = design_hb_interp_taps(fs_in, fp, Rp, As)
  print_hb_coeff(L, taps_f32_x2)
  print("")

  # x4
  print("x4")
  (fs_x4, L, taps_f32_x4) = design_hb_interp_taps(fs_x2, fs_in - fp, Rp, As)
  print_hb_coeff(L, taps_f32_x4)
  print("")

  # x8
  print("x8")
  (fs_x8, L, taps_f32_x8) = design_hb_interp_taps(fs_x4, fs_in - fp, Rp, As)
  print_hb_coeff(L, taps_f32_x8)
  print("")

  # グラフ全体で解析
  w_total = np.linspace(0, fs_x8 / 2, 65536)
  (w1, h1) = scipy.signal.freqz(taps_f32_x2, worN=w_total, fs=fs_x2)
  (w2, h2) = scipy.signal.freqz(taps_f32_x4, worN=w_total, fs=fs_x4)
  (w3, h3) = scipy.signal.freqz(taps_f32_x8, worN=w_total, fs=fs_x8)
  h = h1 * h2 * h3
  phase_rad = np.unwrap(np.angle(h))
  phase_deg = np.rad2deg(phase_rad)

  # グラフ描画用計算
  mag_db = np.abs(h)
  mag_db = np.maximum(mag_db, 1e-12)
  mag_db = 20 * np.log10(mag_db)

  # グラフ描画
  fig, (ax1, ax2, ax3) = plt.subplots(nrows=3, ncols=1, figsize=(8, 8))
  plt.style.use("tableau-colorblind10")

  # 全体の周波数特性
  ax1.set_xlim(0, fs_x8 / 2)
  ax1.set_ylim(-As - 50, 5)
  ax1.plot(w_total, mag_db, color="C0")
  ax1.set_ylabel("Magnitude [dB]")
  ax1.set_xlabel("Frequency [Hz]")
  ax1.minorticks_on()
  ax1.grid(True, which="major", linestyle="-", alpha=0.6)

  # ナイキスト周波数とAsに線
  ax1.axvline(fs_in / 2, color="C1", linestyle="--", linewidth=1.5)
  ax1.axvline(fs_x2 / 2, color="C1", linestyle="--", linewidth=1.5)
  ax1.axvline(fs_x4 / 2, color="C1", linestyle="--", linewidth=1.5)
  ax1.axvline(fs_x8 / 2, color="C1", linestyle="--", linewidth=1.5)
  ax1.axhline(-As, color="C2", linestyle="--", linewidth=1.5)

  # パスバンド拡大
  ax2.set_xlim(0, fp)
  ax2.plot(w_total[w_total <= fp], mag_db[w_total <= fp], color="C0")
  ax2.set_ylabel("Magnitude [dB]")
  ax2.set_xlabel("Frequency [Hz]")
  ax2.minorticks_on()
  ax2.grid(True, which="major", linestyle="-", alpha=0.6)

  # Rpに線
  ax2.axhline(-Rp, color="C2", linestyle="--", linewidth=1.5)
  ax2.axhline(Rp, color="C2", linestyle="--", linewidth=1.5)

  # パスバンドの位相
  ax3.set_xlim(0, fs_in / 2)
  ax3.plot(w_total[w_total <= fs_in / 2], phase_deg[w_total <= fs_in / 2], color="C0")
  ax3.set_ylabel("Phase [deg]")
  ax3.set_xlabel("Frequency [Hz]")
  ax3.minorticks_on()
  ax3.grid(True, which="major", linestyle="-", alpha=0.6)

  plt.tight_layout()
  plt.show()

"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR (không dùng camera)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import load_log, write_json
from starter import timing


def _wall_angle_per_scan(lidar: dict, min_points: int = 15) -> tuple[np.ndarray, np.ndarray]:
    """Tính góc hướng tường (rad) và timestamp thô trung bình của tường cho từng vòng quét."""
    P = lidar["points"]
    lab = lidar["label"]
    sid = lidar["scan_id"]
    stamps = lidar["scan_stamp"]

    t_list: list[float] = []
    ang_list: list[float] = []
    for s in range(len(stamps)):
        m = (sid == s) & (lab == 0)
        if np.sum(m) < min_points:
            continue
        pts = P[m]
        xy = pts[:, :2]
        centered = xy - xy.mean(axis=0)
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        direction = vt[0]
        # Góc đường thẳng tường trong {L} (chu kỳ pi)
        ang = float(np.arctan2(direction[1], direction[0]))
        t_raw = float(stamps[s] + np.mean(pts[:, 3]))
        t_list.append(t_raw)
        ang_list.append(ang)

    t_arr = np.asarray(t_list, dtype=float)
    # Unwrap theo chu kỳ pi vì hướng đường thẳng v và -v là như nhau
    ang_arr = 0.5 * np.unwrap(2.0 * np.asarray(ang_list, dtype=float))
    return t_arr, ang_arr


def estimate_tau_xcorr(log, grid_ms: np.ndarray | None = None,
                       t_window: tuple[float, float] = (15.5, 20.9)) -> dict:
    """Ước lượng tau bằng cross-correlation giữa yaw-rate của LiDAR (từ tường) và odometry."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.5)

    t_raw, wall_ang = _wall_angle_per_scan(log.lidar)
    # Tường đứng yên trong {W} nên góc quay của robot ngược dấu góc xoay của tường trong {L}
    psi_lidar = -wall_ang

    dt = np.diff(t_raw)
    t_mid = 0.5 * (t_raw[:-1] + t_raw[1:])
    omega_lidar = np.diff(psi_lidar) / dt

    # Lọc các cặp vòng quét liên tiếp nằm trong cửa sổ chứa đoạn quay S3 (và biên tăng/giảm tốc quay)
    m = (t_mid >= t_window[0]) & (t_mid <= t_window[1]) & (dt < 0.25)
    t0_s = t_raw[:-1][m]
    t1_s = t_raw[1:][m]
    dt_s = dt[m]
    t_mid_s = t_mid[m]
    w_lidar = omega_lidar[m]

    t_odom_min = float(log.odom["t"][0])
    t_odom_max = float(log.odom["t"][-1])

    corrs: list[float] = []
    rmses: list[float] = []
    for ms in grid_ms:
        tau = float(ms) / 1000.0
        q0 = t0_s - tau
        q1 = t1_s - tau
        valid = (q0 >= t_odom_min) & (q1 <= t_odom_max)
        if np.sum(valid) < 5:
            corrs.append(float("nan"))
            rmses.append(float("nan"))
            continue
        _, _, yaw0 = timing.interp_pose(q0[valid], log.odom)
        _, _, yaw1 = timing.interp_pose(q1[valid], log.odom)
        w_odom = (yaw1 - yaw0) / dt_s[valid]
        wl = w_lidar[valid]

        # Chuẩn hoá Pearson correlation
        a = wl - np.mean(wl)
        b = w_odom - np.mean(w_odom)
        denom = float(np.linalg.norm(a) * np.linalg.norm(b))
        corr = float(np.dot(a, b) / denom) if denom > 1e-12 else float("nan")
        rmse = float(np.sqrt(np.mean((wl - w_odom) ** 2)))
        corrs.append(corr)
        rmses.append(rmse)

    corrs_arr = np.asarray(corrs, dtype=float)
    rmses_arr = np.asarray(rmses, dtype=float)
    best_corr_idx = int(np.nanargmax(corrs_arr))
    best_rmse_idx = int(np.nanargmin(rmses_arr))

    tau_xcorr_ms = float(grid_ms[best_corr_idx])
    tau_rmse_ms = float(grid_ms[best_rmse_idx])

    # So sánh thêm trên đoạn đứng yên + chạy thẳng S0–S2 để minh hoạ không đo được khi không quay
    m_straight = (t_mid >= 0.5) & (t_mid <= 15.0) & (dt < 0.25)
    std_w_straight = float(np.std(omega_lidar[m_straight]))
    std_w_turn = float(np.std(w_lidar))

    # Lấy đường odom tại tau tối ưu để vẽ
    tau_best = tau_xcorr_ms / 1000.0
    _, _, yaw0_b = timing.interp_pose(t0_s - tau_best, log.odom)
    _, _, yaw1_b = timing.interp_pose(t1_s - tau_best, log.odom)
    w_odom_aligned = (yaw1_b - yaw0_b) / dt_s

    _, _, yaw0_0 = timing.interp_pose(t0_s, log.odom)
    _, _, yaw1_0 = timing.interp_pose(t1_s, log.odom)
    w_odom_zero = (yaw1_0 - yaw0_0) / dt_s

    return {
        "tau_xcorr_ms": tau_xcorr_ms,
        "peak_corr": float(corrs_arr[best_corr_idx]),
        "tau_rmse_ms": tau_rmse_ms,
        "min_omega_rmse_rad_s": float(rmses_arr[best_rmse_idx]),
        "n_intervals": int(t_mid_s.size),
        "window_s": [float(t_window[0]), float(t_window[1])],
        "omega_std_turn_rad_s": std_w_turn,
        "omega_std_straight_rad_s": std_w_straight,
        "_plot": {
            "grid_ms": grid_ms,
            "corrs": corrs_arr,
            "t_mid": t_mid_s,
            "w_lidar": w_lidar,
            "w_odom_zero": w_odom_zero,
            "w_odom_aligned": w_odom_aligned,
        },
    }


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    res = estimate_tau_xcorr(log)
    plot_data = res.pop("_plot")

    cp5_path = LAB / "results" / "cp5_time.json"
    if cp5_path.exists():
        cp5 = json.loads(cp5_path.read_text(encoding="utf-8"))
        tau_cp5_ms = float(cp5["tau_ms"])
        res["tau_cp5_estimate_tau_ms"] = tau_cp5_ms
        res["diff_vs_cp5_ms"] = float(res["tau_xcorr_ms"] - tau_cp5_ms)

    write_json(LAB / "results" / "stretch_ST2.json", res)

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    axes[0].plot(plot_data["grid_ms"], plot_data["corrs"], color="#1f77b4", lw=2)
    axes[0].axvline(res["tau_xcorr_ms"], color="#d62728", ls="--",
                    label=f"ST2 xcorr: {res['tau_xcorr_ms']:.1f} ms")
    if "tau_cp5_estimate_tau_ms" in res:
        axes[0].axvline(res["tau_cp5_estimate_tau_ms"], color="#2ca02c", ls=":",
                        label=f"CP5 estimate_tau: {res['tau_cp5_estimate_tau_ms']:.1f} ms")
    axes[0].set_xlabel("τ (ms)")
    axes[0].set_ylabel("Hệ số tương quan (Pearson r)")
    axes[0].set_title("ST2: Cross-correlation yaw-rate LiDAR ↔ Odom")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].plot(plot_data["t_mid"], np.degrees(plot_data["w_lidar"]), "o-", ms=3, label="LiDAR (từ tường)")
    axes[1].plot(plot_data["t_mid"], np.degrees(plot_data["w_odom_zero"]), "--", alpha=0.7, label="Odom (τ = 0 ms)")
    axes[1].plot(plot_data["t_mid"], np.degrees(plot_data["w_odom_aligned"]), "-", lw=2,
                 label=f"Odom (dịch τ = {res['tau_xcorr_ms']:.1f} ms)")
    axes[1].set_xlabel("Thời gian thô (s)")
    axes[1].set_ylabel("Tốc độ quay (°/s)")
    axes[1].set_title("Khớp yaw-rate quanh đoạn quay S3")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend()

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST2.png", dpi=150)
    plt.close(fig)

    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

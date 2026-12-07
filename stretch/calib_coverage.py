"""Stretch ST3: RMS tái chiếu so với sai số tiêu cự f khi bàn cờ phủ ít (giữa ảnh) hoặc phủ đều ảnh."""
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

from lib.io import write_json


def _rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Chuyển vector xoay Rodrigues (3,) thành ma trận xoay 3×3."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return np.eye(3)
    k = rvec / theta
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def _board_points(nx: int = 8, ny: int = 6, square_m: float = 0.05) -> np.ndarray:
    """Các góc bàn cờ 3D trong hệ bàn cờ (z = 0), đặt tâm tại (0, 0, 0)."""
    xs = (np.arange(nx) - 0.5 * (nx - 1)) * square_m
    ys = (np.arange(ny) - 0.5 * (ny - 1)) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])


def _project_views(params: np.ndarray, board_pts: np.ndarray, n_views: int,
                   cx: float, cy: float) -> np.ndarray:
    """Chiếu toàn bộ góc bàn cờ của n_views ảnh lên pixel. params = [f, rvec_0(3), tvec_0(3), ...]."""
    f = params[0]
    uvs = []
    for k in range(n_views):
        base = 1 + 6 * k
        R = _rodrigues(params[base:base + 3])
        t = params[base + 3:base + 6]
        P_c = board_pts @ R.T + t
        u = f * (P_c[:, 0] / P_c[:, 2]) + cx
        v = f * (P_c[:, 1] / P_c[:, 2]) + cy
        uvs.append(np.column_stack([u, v]))
    return np.vstack(uvs)


def _sample_poses(mode: str, n_views: int, board_pts: np.ndarray,
                  f_true: float, cx: float, cy: float,
                  width: int, height: int, rng: np.random.Generator) -> list[tuple[np.ndarray, np.ndarray]]:
    """Sinh các pose bàn cờ hợp lệ trong khung hình theo hai chế độ chụp."""
    poses: list[tuple[np.ndarray, np.ndarray]] = []
    while len(poses) < n_views:
        if mode == "center_only":
            # Bàn cờ nhỏ, nằm gần tâm ảnh và ít nghiêng -> phối cảnh yếu, f và Z khó tách
            z = float(rng.uniform(1.8, 2.2))
            tx = float(rng.uniform(-0.12, 0.12))
            ty = float(rng.uniform(-0.08, 0.08))
            rvec = rng.uniform([-0.10, -0.10, -0.15], [0.10, 0.10, 0.15])
        else:
            # Bàn cờ phủ đều từ tâm ra các góc ảnh với nhiều góc nghiêng và độ sâu khác nhau
            z = float(rng.uniform(0.65, 1.9))
            max_x = 0.72 * (width * 0.5) * z / f_true
            max_y = 0.72 * (height * 0.5) * z / f_true
            tx = float(rng.uniform(-max_x, max_x))
            ty = float(rng.uniform(-max_y, max_y))
            rvec = rng.uniform([-0.55, -0.55, -0.50], [0.55, 0.55, 0.50])

        R = _rodrigues(rvec)
        t = np.array([tx, ty, z])
        P_c = board_pts @ R.T + t
        if np.any(P_c[:, 2] <= 0.2):
            continue
        u = f_true * (P_c[:, 0] / P_c[:, 2]) + cx
        v = f_true * (P_c[:, 1] / P_c[:, 2]) + cy
        margin = 15.0
        if np.all((u >= margin) & (u <= width - margin) & (v >= margin) & (v <= height - margin)):
            poses.append((rvec, t))
    return poses


def _project_one_view(f: float, rvec: np.ndarray, tvec: np.ndarray,
                      board_pts: np.ndarray, cx: float, cy: float) -> np.ndarray:
    R = _rodrigues(rvec)
    P_c = board_pts @ R.T + tvec
    u = f * (P_c[:, 0] / P_c[:, 2]) + cx
    v = f * (P_c[:, 1] / P_c[:, 2]) + cy
    return np.column_stack([u, v]).ravel()


def _calibrate_lm(uv_obs: np.ndarray, init_params: np.ndarray,
                  board_pts: np.ndarray, n_views: int, cx: float, cy: float,
                  max_iters: int = 35) -> tuple[np.ndarray, float]:
    """Tối ưu bình phương tối thiểu phi tuyến (Levenberg-Marquardt) tìm f và pose từng ảnh."""
    p = init_params.copy()
    y_obs = uv_obs.ravel()
    m_per_view = 2 * board_pts.shape[0]
    eps = 1e-6
    lam = 1e-3

    r = _project_views(p, board_pts, n_views, cx, cy).ravel() - y_obs
    cost = float(np.dot(r, r))

    for _ in range(max_iters):
        J = np.zeros((r.size, p.size), dtype=float)
        # Cột 0: đạo hàm theo f (ảnh hưởng mọi view)
        p_f = p.copy()
        p_f[0] += eps
        r_f = _project_views(p_f, board_pts, n_views, cx, cy).ravel() - y_obs
        J[:, 0] = (r_f - r) / eps

        # Các cột pose của từng view k chỉ ảnh hưởng hàng của view k
        f_cur = float(p[0])
        for k in range(n_views):
            row0 = k * m_per_view
            row1 = row0 + m_per_view
            base = 1 + 6 * k
            y_k = y_obs[row0:row1]
            r_k = r[row0:row1]
            pose_k = p[base:base + 6]
            for d in range(6):
                pk = pose_k.copy()
                pk[d] += eps
                r_plus = _project_one_view(f_cur, pk[:3], pk[3:], board_pts, cx, cy) - y_k
                J[row0:row1, base + d] = (r_plus - r_k) / eps

        H = J.T @ J
        g = J.T @ r
        diag = np.maximum(np.diag(H), 1e-6)
        step = -np.linalg.solve(H + lam * np.diag(diag), g)
        p_new = p + step
        r_new = _project_views(p_new, board_pts, n_views, cx, cy).ravel() - y_obs
        cost_new = float(np.dot(r_new, r_new))
        if cost_new < cost:
            p, r, cost = p_new, r_new, cost_new
            lam = max(lam * 0.3, 1e-9)
            if np.linalg.norm(step) < 1e-5:
                break
        else:
            lam = min(lam * 5.0, 1e6)

    # RMS tái chiếu 2D: sqrt(mean(du^2 + dv^2))
    diff2 = r.reshape(-1, 2)
    rms_px = float(np.sqrt(np.mean(np.sum(diff2 ** 2, axis=1))))
    return p, rms_px


def run_experiment(n_trials: int = 12, n_views: int = 10, noise_px: float = 0.5,
                   f_true: float = 800.0, width: int = 1280, height: int = 720, seed: int = 21) -> dict:
    cx, cy = width / 2.0, height / 2.0
    board_pts = _board_points()
    rng = np.random.default_rng(seed)

    results: dict[str, dict] = {}
    sample_uvs: dict[str, np.ndarray] = {}

    for mode in ("center_only", "full_coverage"):
        f_hats: list[float] = []
        rms_list: list[float] = []
        coverages: list[float] = []

        for trial in range(n_trials):
            poses = _sample_poses(mode, n_views, board_pts, f_true, cx, cy, width, height, rng)
            true_params = np.concatenate([[f_true]] + [np.concatenate([r, t]) for r, t in poses])
            uv_clean = _project_views(true_params, board_pts, n_views, cx, cy)
            uv_noisy = uv_clean + rng.normal(0.0, noise_px, size=uv_clean.shape)

            # Tỉ lệ diện tích bao phủ khung hình (bounding box các góc phát hiện được)
            cov = float(((uv_clean[:, 0].max() - uv_clean[:, 0].min()) *
                         (uv_clean[:, 1].max() - uv_clean[:, 1].min())) / (width * height))
            coverages.append(cov)
            if trial == 0:
                sample_uvs[mode] = uv_clean

            # Khởi tạo lệch một chút so với giá trị thật
            init = true_params.copy()
            init[0] = f_true * 1.05
            init[1:] += rng.normal(0.0, 0.01, size=init.size - 1)

            p_est, rms_px = _calibrate_lm(uv_noisy, init, board_pts, n_views, cx, cy)
            f_hats.append(float(p_est[0]))
            rms_list.append(rms_px)

        f_arr = np.asarray(f_hats, dtype=float)
        f_err = np.abs(f_arr - f_true)
        rms_arr = np.asarray(rms_list, dtype=float)
        results[mode] = {
            "n_trials": n_trials,
            "n_views": n_views,
            "mean_area_coverage_pct": float(np.mean(coverages) * 100.0),
            "rms_reproj_mean_px": float(np.mean(rms_arr)),
            "rms_reproj_std_px": float(np.std(rms_arr)),
            "f_est_mean_px": float(np.mean(f_arr)),
            "f_est_std_px": float(np.std(f_arr)),
            "f_abs_err_mean_px": float(np.mean(f_err)),
            "f_abs_err_max_px": float(np.max(f_err)),
            "f_abs_err_pct": float(np.mean(f_err) / f_true * 100.0),
            "f_est_trials": [round(v, 2) for v in f_hats],
            "rms_trials": [round(v, 4) for v in rms_list],
        }

    return {
        "f_true_px": f_true,
        "image_size": [width, height],
        "noise_sigma_px": noise_px,
        "center_only": results["center_only"],
        "full_coverage": results["full_coverage"],
        "f_err_ratio_center_over_full": float(
            results["center_only"]["f_abs_err_mean_px"] /
            max(results["full_coverage"]["f_abs_err_mean_px"], 1e-9)
        ),
        "_sample_uvs": sample_uvs,
    }


def main() -> None:
    res = run_experiment()
    sample_uvs = res.pop("_sample_uvs")
    write_json(LAB / "results" / "stretch_ST3.json", res)

    w, h = res["image_size"]
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.0))

    for ax, mode, title, color in (
        (axes[0], "center_only", "Phủ giữa ảnh (center_only)", "#d62728"),
        (axes[1], "full_coverage", "Phủ đều cả ảnh (full_coverage)", "#2ca02c"),
    ):
        uv = sample_uvs[mode]
        ax.scatter(uv[:, 0], uv[:, 1], s=8, alpha=0.55, color=color)
        ax.set_xlim(0, w)
        ax.set_ylim(h, 0)
        ax.set_aspect("equal")
        ax.set_title(f"{title}\nRMS={res[mode]['rms_reproj_mean_px']:.3f} px | |Δf|={res[mode]['f_abs_err_mean_px']:.1f} px")
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")
        ax.grid(True, alpha=0.25)

    # Biểu đồ so sánh RMS và |Δf|
    modes = ["Giữa ảnh\n(center_only)", "Phủ đều\n(full_coverage)"]
    f_errs = [res["center_only"]["f_abs_err_mean_px"], res["full_coverage"]["f_abs_err_mean_px"]]
    rms_vals = [res["center_only"]["rms_reproj_mean_px"], res["full_coverage"]["rms_reproj_mean_px"]]
    x = np.arange(2)
    bars = axes[2].bar(x, f_errs, width=0.5, color=["#d62728", "#2ca02c"], alpha=0.85)
    axes[2].set_xticks(x, modes)
    axes[2].set_ylabel("Sai số tiêu cự trung bình |Δf| (px)")
    axes[2].set_title("RMS gần như nhau nhưng |Δf| chênh lớn")
    axes[2].grid(True, axis="y", alpha=0.3)
    for bar, err, rms in zip(bars, f_errs, rms_vals):
        axes[2].text(bar.get_x() + bar.get_width() / 2, err + 0.8,
                     f"|Δf|={err:.1f} px\n(RMS={rms:.2f} px)", ha="center", va="bottom", fontsize=9)

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST3.png", dpi=150)
    plt.close(fig)

    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

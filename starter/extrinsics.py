"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)

    centers = scan_centers(log.lidar, calib["pole_radius"])
    stamps = log.lidar["scan_stamp"][centers["scan_id"]]
    m_l = (stamps >= t0) & (stamps <= t1)
    l_pids = centers["pole_id"][m_l]
    l_pts = centers["c_L"][m_l]

    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    c_pids = cam["pole_id"][m_c]
    c_uv = np.column_stack([cam["u"][m_c], cam["v"][m_c]])

    common_pids = np.intersect1d(np.unique(l_pids), np.unique(c_pids))
    c_L = np.array([l_pts[l_pids == pid].mean(axis=0) for pid in common_pids], dtype=float)
    uv_cam = np.array([c_uv[c_pids == pid].mean(axis=0) for pid in common_pids], dtype=float)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)

    return {
        "pole_id": common_pids.astype(int),
        "Z": c_C[:, 2],
        "du": uv_lidar[:, 0] - uv_cam[:, 0],
        "dv": uv_lidar[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z_arr = np.asarray(Z, dtype=float).reshape(-1)
    du_arr = np.asarray(du, dtype=float).reshape(-1)
    if np.unique(Z_arr).size < 2:
        raise ValueError("classify_offset cần ít nhất 2 khoảng cách Z khác nhau")
    A = np.column_stack([np.ones_like(Z_arr), 1.0 / Z_arr])
    (a, b), *_ = np.linalg.lstsq(A, du_arr, rcond=None)
    a = float(a)
    b = float(b)
    f = float(f)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a,
        "b_px_m": b,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res = pole_residuals(log, calib, segment="S0")
    rms_before = float(np.sqrt(np.mean(res["du"] ** 2 + res["dv"] ** 2)))
    if init is None:
        init = classify_offset(res["Z"], res["du"], float(calib["K"][0, 0]))

    R_old = np.asarray(calib["T_B_L"][:3, :3], dtype=float)
    t_old = np.asarray(calib["T_B_L"][:3, 3], dtype=float)
    K = calib["K"]
    T_C_B = frames.inv_T(calib["T_B_C"])
    c_L = res["c_L"]
    uv_cam = res["uv_cam"]

    def _eval_grid(th_vals: np.ndarray, d_vals: np.ndarray) -> tuple[float, float, float]:
        best_rms = float("inf")
        best_th = float(th_vals[0])
        best_d = float(d_vals[0])
        for th in th_vals:
            R_new = frames.rot_z(np.radians(th)) @ R_old
            for d in d_vals:
                t_new = t_old + np.array([0.0, d, 0.0])
                T_C_L = frames.chain(T_C_B, frames.make_T(R_new, t_new))
                uv_hat, _ = camera.project(K, frames.transform(T_C_L, c_L))
                rms = camera.reprojection_rmse(uv_hat, uv_cam)
                if rms < best_rms:
                    best_rms = rms
                    best_th = float(th)
                    best_d = float(d)
        return best_th, best_d, best_rms

    n_grid = 31
    th_coarse = np.linspace(init["theta_deg"] - span_deg, init["theta_deg"] + span_deg, n_grid)
    d_coarse = np.linspace(init["d_m"] - span_m, init["d_m"] + span_m, n_grid)
    best_th, best_d, _ = _eval_grid(th_coarse, d_coarse)

    fine_span_deg = 0.1 * span_deg
    fine_span_m = 0.1 * span_m
    th_fine = np.linspace(best_th - fine_span_deg, best_th + fine_span_deg, n_grid)
    d_fine = np.linspace(best_d - fine_span_m, best_d + fine_span_m, n_grid)
    best_th, best_d, best_rms = _eval_grid(th_fine, d_fine)

    calib_new = dict(calib)
    calib_new["T_B_L"] = frames.make_T(
        frames.rot_z(np.radians(best_th)) @ R_old,
        t_old + np.array([0.0, best_d, 0.0]),
    )
    info = {
        "theta_deg": float(best_th),
        "d_m": float(best_d),
        "rms_before_px": float(rms_before),
        "rms_after_px": float(best_rms),
    }
    return calib_new, info

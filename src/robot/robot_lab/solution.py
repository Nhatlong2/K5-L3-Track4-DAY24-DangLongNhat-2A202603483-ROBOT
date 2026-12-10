"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    c, s = np.cos(x[2]), np.sin(x[2])
    transition = np.array([[1, 0, -ds * s], [0, 1, ds * c], [0, 0, 1]])
    noise_map = np.array([[c, 0], [s, 0], [0, 1]])
    noise = odom_cov(ds, dtheta) if cov is None else cov
    pose = np.asarray(x, float) + [ds * c, ds * s, dtheta]
    pose[2] = wrap(pose[2])
    covariance = transition @ P @ transition.T + noise_map @ noise @ noise_map.T
    return pose, (covariance + covariance.T) / 2
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    dx, dy = np.asarray(beacon, float) - x[:2]
    radius_squared = dx * dx + dy * dy
    if radius_squared == 0:
        raise ValueError("Bearing is undefined at the beacon position")
    radius = np.sqrt(radius_squared)
    predicted = np.array([radius, wrap(np.arctan2(dy, dx) - x[2])])
    innovation = z - predicted
    innovation[1] = wrap(innovation[1])
    jacobian = np.array([[-dx / radius, -dy / radius, 0],
                         [dy / radius_squared, -dx / radius_squared, -1]])
    cross = jacobian @ P
    S = cross @ jacobian.T + R
    gain = np.linalg.solve(S, cross).T
    pose = x + gain @ innovation
    pose[2] = wrap(pose[2])
    residual = np.eye(3) - gain @ jacobian
    covariance = residual @ P @ residual.T + gain @ R @ gain.T
    return pose, (covariance + covariance.T) / 2, innovation, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, float)
    return float(nu @ np.linalg.solve(S, nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    error = np.array(error, dtype=float, copy=True)
    error[2] = wrap(error[2])
    return nis_statistic(error, P)
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    if not use_gyro:
        return [{**step, "cov": np.array(step["cov"], copy=True)} for step in odom]
    t = np.asarray(gyro["t"], float)
    rates = np.asarray(gyro["rate"], float)
    variance = np.broadcast_to(gyro["variance"], rates.shape)
    if not len(t) or np.any(np.diff(t) <= 0):
        raise ValueError("Gyro requires strictly increasing sample times")
    fused = []
    for step in odom:
        end = step["t"]
        start = end - step["dt"]
        first = np.searchsorted(t, start, side="right")
        last = np.searchsorted(t, end, side="left")
        knots = np.concatenate(([start], t[first:last], [end]))
        intervals = np.diff(knots) / 2
        weights = np.r_[intervals, 0.0] + np.r_[0.0, intervals]
        if len(t) == 1:
            indices, coefficients = slice(0, 1), np.array([step["dt"]])
        else:
            right = np.clip(np.searchsorted(t, knots, side="right"), 1, len(t) - 1)
            left = right - 1
            fraction = np.clip((knots - t[left]) / (t[right] - t[left]), 0, 1)
            lo, hi = int(left[0]), int(right[-1])
            indices = slice(lo, hi + 1)
            # Sum a sample's contributions before squaring its integration weight.
            coefficients = np.bincount(np.r_[left - lo, right - lo],
                weights=np.r_[weights * (1 - fraction), weights * fraction], minlength=hi - lo + 1)
        angle = float(coefficients @ rates[indices])
        angle_variance = float(coefficients ** 2 @ variance[indices])
        covariance = np.diag([step["cov"][0, 0], angle_variance])
        fused.append({**step, "dtheta": angle, "cov": covariance})
    return fused
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    right = int(np.searchsorted(times, t, side="left"))
    if right == 0 or right == len(times):
        return np.array(poses[min(right, len(times) - 1)], copy=True)
    left = right - 1
    elapsed, remaining = t - times[left], times[right] - t
    if nearest:
        return np.array(poses[left if elapsed <= remaining else right], copy=True)
    fraction = elapsed / (times[right] - times[left])
    delta = np.asarray(poses[right], float) - poses[left]
    delta[2] = wrap(delta[2])
    pose = poses[left] + fraction * delta
    pose[2] = wrap(pose[2])
    return pose
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    from .experiments import localize

    candidates = np.linspace(0, .2, 21) if taus is None else np.asarray(taus, float)
    if not candidates.size or not np.all(np.isfinite(candidates)):
        raise ValueError("The offset grid must contain finite candidates")
    # Use the same beacons for every candidate, away from both time boundaries.
    odom = [step for step in data["odom"] if step["t"] <= 18.0]
    if not odom:
        raise ValueError("No odometry in the calibration interval")
    scans = [scan for scan in data["scans"]
             if candidates.max() <= scan["t"] <= min(18.0, odom[-1]["t"] + candidates.min())]
    calibration = {**data, "odom": fuse_gyro(odom, data["gyro"]), "scans": scans}

    def mean_nis(tau):
        nis = localize(calibration, mode="compensated", use_gyro=False, tau=tau)["nis"]
        return float(nis.mean()) if len(nis) else np.inf

    best = min(candidates, key=mean_nis)
    return float(best)
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    cost = np.asarray(cost, float)
    n, m = cost.shape
    valid = np.isfinite(cost) & (cost >= 0) & (cost <= gate)
    if not valid.any():
        return [], list(range(n)), list(range(m))
    # All real edges cost at most one. Losing a match costs more than any real sum.
    scale = max(1.0, float(cost[valid].max()))
    penalty = min(n, m) + 1.0
    blocked = (n + 1) * penalty
    augmented = np.full((n, m + n), blocked)
    np.divide(cost, scale, out=augmented[:, :m], where=valid)
    diagonal = np.arange(n)
    augmented[diagonal, m + diagonal] = penalty
    rows, cols = hungarian_numpy(augmented)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if j < m and valid[i, j]]
    used_rows = {i for i, _ in pairs}
    used_cols = {j for _, j in pairs}
    return pairs, [i for i in range(n) if i not in used_rows], [j for j in range(m) if j not in used_cols]
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    state = np.asarray(x4, float)
    return state[:2] + np.atleast_1d(times)[:, None] * state[2:]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    moving = [(t, x[2:]) for t, x in history if np.hypot(x[2], x[3]) > 1e-6]
    if len(moving) < 2:
        return 0.0
    times, velocities = zip(*moving)
    centered = np.asarray(times) - np.mean(times)
    vx, vy = np.asarray(velocities).T
    headings = np.unwrap(np.arctan2(vy, vx))
    variance = centered @ centered
    return float(centered @ (headings - headings.mean()) / variance) if variance else 0.0
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    state = np.asarray(x4, float)
    t = np.atleast_1d(times)
    half_angle = 0.5 * omega * t
    # Half angles avoid cancellation in (1 - cos(omega*t)) / omega near zero.
    arc = t * np.sinc(half_angle / np.pi)
    velocity = state[2:]
    perpendicular = np.array([-velocity[1], velocity[0]])
    return (state[:2] + (arc * np.cos(half_angle))[:, None] * velocity
            + (arc * np.sin(half_angle))[:, None] * perpendicular)
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    return np.repeat(np.asarray(x4, float)[None, :2], np.size(times), axis=0)
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    distance = np.linalg.norm(np.asarray(pred, float) - gt, axis=-1)
    endpoints = distance[..., -1]
    misses = endpoints > miss_threshold
    return {"ade": float(distance.mean()), "fde": float(endpoints.mean()),
            "miss": bool(misses) if distance.ndim == 1 else float(misses.mean())}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    samples = np.asarray(nu, float)
    if samples.ndim == 1:
        samples = samples[:, None]
    n = len(samples)
    centered = samples - samples.mean(axis=0) if n else samples.copy()
    energy = np.sum(centered ** 2, axis=0)
    correlation = []
    for lag in range(1, min(max_lag, n - 1) + 1):
        product = np.sum(centered[lag:] * centered[:-lag], axis=0)
        channel = np.divide(product, energy, out=np.zeros_like(energy), where=energy > 0)
        correlation.append(float(channel.mean()))
    bound = 1.96 / np.sqrt(max(n, 1))
    outside = sum(abs(value) > bound for value in correlation)
    fraction = outside / len(correlation) if correlation else 0.0
    return {"autocorrelation": correlation, "bound": bound, "outside": outside,
            "fraction_outside": fraction, "fail": outside >= 4}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    scores = np.asarray(scores, float)
    series = np.empty_like(scores)
    total = 0.0
    for i, score in enumerate(scores):
        total = max(0.0, total + score - nu)
        series[i] = total
    return {"g": series, "alarms": series > h}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    if method not in ("cusum", "nis", "window") or window < 1:
        raise ValueError("Unknown diagnosis method or invalid window")
    t = np.asarray(diag["t"], float)
    names = ("wheel_slip", "gyro_drift", "lidar_jump")
    keys = ("wheel_residual", "gyro_residual", "time_residual")
    events = []
    if len(t) > 1:
        def rolling(values, width):
            index = np.arange(1, len(t) + 1)
            left = np.maximum(0, index - width)
            total = np.r_[0., np.cumsum(values)]
            return (total[index] - total[left]) / (index - left)

        end = t[0] + min(10.0, (t[-1] - t[0]) / 3)
        baseline = t <= end
        residuals = np.column_stack([rolling(diag[key], max(1, window // 2)) for key in keys[:2]]
                                    + [diag[keys[2]]])
        center = np.median(residuals[baseline], axis=0)
        mad = np.median(np.abs(residuals[baseline] - center), axis=0)
        # Floors are in m/s, rad/s and s respectively. Avoid amplifying quiet channels.
        scale = np.maximum(1.4826 * mad, [.02, .004, .005])
        evidence = np.abs((residuals - center) / scale)
        if method == "cusum":
            evidence[baseline] = 0.0
            active = np.column_stack([cusum(channel, nu=2.0, h=h)["alarms"]
                                      for channel in evidence.T])
        else:
            nis_alarm = (rolling(diag["nis"], window) > 2 + 2 * h / np.sqrt(window)) & ~baseline
            noise_limit = np.quantile(evidence[baseline], .95, axis=0)
            active = np.zeros_like(evidence, dtype=bool)
            for i in np.flatnonzero(nis_alarm):
                block = evidence[max(0, i + 1 - window):i + 1]
                # Wheel and gyro are already smoothed. Keep pulses in the clock channel.
                strengths = np.r_[evidence[i, :2], block[:, 2].max()] - noise_limit
                if strengths.max() > 0:
                    active[i, np.argmax(strengths)] = True
        previous = np.vstack((np.zeros((1, len(names)), bool), active[:-1]))
        events = [{"fault": names[j], "onset": float(t[i])} for i, j in np.argwhere(active & ~previous)]
    result = events[0].copy() if events else {"fault": "none", "onset": None}
    if return_trace:
        result["events"] = events
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS

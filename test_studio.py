"""RS Studio 无硬件假总线自动化测试套件。

验证范围：
  1. 默认 6 轴拓扑（ID 1,4,5,6=RS00；ID 2,3=RS06）
  2. 手册量程编解码（RS00 vs RS06）与故障位映射
  3. 多圈角度 wrap_pos 折算，防止 MIT 截断狂转
  4. 预流帧时序 + 6 关节并发使能 + 瞬态分类（ok / sag / jerk / runaway）
  5. 切换关节保持不失能 + 单关节停止隔离
  6. 同号多电机探测（probe_dupes）+ 改 CAN ID + joints.json 按 UID 跟随型号
"""

from __future__ import annotations

import math
import pathlib
import queue
import struct
import tempfile
import threading
import time
import unittest

import can

from rs_driver import (
    BROADCAST_ADDR,
    COMM_DISABLE,
    COMM_ENABLE,
    COMM_FEEDBACK,
    COMM_INFO,
    COMM_MIT,
    COMM_READ_PARAM,
    COMM_SET_ID,
    COMM_WRITE_PARAM,
    DEFAULT_TOPOLOGY,
    MODELS,
    PARAM_LOC_REF,
    PARAM_MECHPOS,
    PARAM_RUN_MODE,
    PARAM_VBUS,
    AppSettingsStore,
    JointConfigStore,
    PoseStore,
    RecordedPose,
    RsBus,
    build_diagnostic_report,
    build_ext_id,
    classify_hold,
    compute_repeatability_stats,
    fault_text,
    float_to_u16_sym,
    u16_to_float_sym,
    wrap_pos,
)


class FakeMotor:
    def __init__(self, mid: int, model: str, uid: bytes, init_pos: float = 0.0, behavior: str = "ok") -> None:
        self.mid = mid
        self.model = model
        self.uid = uid
        self.pos = init_pos
        self.vel = 0.0
        self.torque = 0.0
        self.temp = 32.0
        self.vbus = 48.6
        self.run_mode = 0
        self.loc_ref = init_pos
        self.enabled = False
        self.fault_bits = 0
        self.behavior = behavior  # "ok" | "sag" | "jerk" | "runaway"
        self.enable_t = 0.0
        self.mit_before_enable = 0
        self.last_mit_target: float | None = None


class FakeCanBus:
    """线程安全的假 CAN 总线，模拟多颗 RobStride 电机。"""

    def __init__(self, motors: list[FakeMotor]) -> None:
        self.motors = motors
        self.rx_q: queue.Queue[can.Message] = queue.Queue()
        self.lock = threading.Lock()
        self.sent_log: list[tuple[int, bytes]] = []

    def _make_fb(self, m: FakeMotor, host_id: int) -> can.Message:
        spec = MODELS[m.model]
        mode = 2 if m.enabled else 0
        data2 = (mode << 14) | ((m.fault_bits & 0x3F) << 8) | (m.mid & 0xFF)
        aid = build_ext_id(COMM_FEEDBACK, data2, host_id)
        p_u16 = float_to_u16_sym(wrap_pos(m.pos), spec.pos_max)
        v_u16 = float_to_u16_sym(m.vel, spec.vel_max)
        t_u16 = float_to_u16_sym(m.torque, spec.tq_max)
        temp_u16 = int(round(m.temp * 10.0))
        data = struct.pack(">HHHH", p_u16, v_u16, t_u16, temp_u16)
        return can.Message(arbitration_id=aid, data=data, is_extended_id=True)

    def send(self, msg: can.Message) -> None:
        aid = msg.arbitration_id
        comm = (aid >> 24) & 0x1F
        data2 = (aid >> 8) & 0xFFFF
        target = aid & 0xFF
        host_id = data2 & 0xFF
        data = bytes(msg.data)
        with self.lock:
            self.sent_log.append((aid, data))
            matched = [m for m in self.motors if m.mid == target]
            for m in matched:
                if comm == COMM_INFO:
                    resp_aid = build_ext_id(COMM_INFO, m.mid, BROADCAST_ADDR)
                    self.rx_q.put(can.Message(arbitration_id=resp_aid, data=m.uid, is_extended_id=True))
                elif comm == COMM_ENABLE:
                    m.enabled = True
                    m.enable_t = time.perf_counter()
                    self.rx_q.put(self._make_fb(m, host_id))
                elif comm == COMM_DISABLE:
                    m.enabled = False
                    if data and data[0] == 1:
                        m.fault_bits = 0
                    self.rx_q.put(self._make_fb(m, host_id))
                elif comm == COMM_SET_ID:
                    new_id = (data2 >> 8) & 0xFF
                    m.mid = new_id
                    resp_aid = build_ext_id(COMM_INFO, m.mid, BROADCAST_ADDR)
                    self.rx_q.put(can.Message(arbitration_id=resp_aid, data=m.uid, is_extended_id=True))
                elif comm == COMM_READ_PARAM:
                    idx = struct.unpack("<H", data[:2])[0]
                    if idx == PARAM_VBUS:
                        val = struct.pack("<H2xf", idx, m.vbus)
                    elif idx == PARAM_MECHPOS:
                        val = struct.pack("<H2xf", idx, m.pos)
                    elif idx == PARAM_RUN_MODE:
                        val = struct.pack("<H2xB3x", idx, m.run_mode)
                    elif idx == PARAM_LOC_REF:
                        val = struct.pack("<H2xf", idx, m.loc_ref)
                    else:
                        val = struct.pack("<H2xf", idx, 0.0)
                    resp_aid = build_ext_id(COMM_READ_PARAM, m.mid, host_id)
                    self.rx_q.put(can.Message(arbitration_id=resp_aid, data=val, is_extended_id=True))
                elif comm == COMM_WRITE_PARAM:
                    idx = struct.unpack("<H", data[:2])[0]
                    if idx == PARAM_RUN_MODE:
                        m.run_mode = data[4]
                    elif idx == PARAM_LOC_REF:
                        m.loc_ref = struct.unpack("<f", data[4:8])[0]
                    self.rx_q.put(self._make_fb(m, host_id))
                elif comm == COMM_MIT:
                    spec = MODELS[m.model]
                    p_raw = struct.unpack(">H", data[:2])[0]
                    m.last_mit_target = u16_to_float_sym(p_raw, spec.pos_max)
                    if not m.enabled:
                        m.mit_before_enable += 1
                    else:
                        dt = time.perf_counter() - m.enable_t
                        if m.behavior == "sag":
                            # 模拟重力负载弹性下沉 0.25 rad 后稳定停住（保留前 30ms 在起点，防止慢速 CI 跳过初值采样）
                            dt_eff = max(0.0, dt - 0.03)
                            target_sag = 0.25 * min(1.0, dt_eff / 0.25)
                            m.pos = m.loc_ref - target_sag
                            m.vel = -1.0 if 0.0 < dt_eff < 0.25 else 0.0
                        elif m.behavior == "jerk":
                            # 模拟驱动残留旧目标高速甩出（15 rad/s）
                            dt_eff = max(0.0, dt - 0.02)
                            m.pos = m.loc_ref + 15.0 * min(dt_eff, 0.08)
                            m.vel = 15.0 if 0.0 < dt_eff < 0.08 else 0.0
                        elif m.behavior == "runaway":
                            # 模拟持续跑飞（2.0 rad/s 不停）
                            m.pos = m.loc_ref + 2.0 * dt
                            m.vel = 2.0
                    self.rx_q.put(self._make_fb(m, 0xAA))

    def recv(self, timeout: float = 0.0) -> can.Message | None:
        try:
            return self.rx_q.get(timeout=max(0.0, timeout))
        except queue.Empty:
            return None

    def shutdown(self) -> None:
        pass


class TestRsStudio(unittest.TestCase):
    def test_default_topology(self) -> None:
        self.assertEqual(DEFAULT_TOPOLOGY[1][1], "RS00")
        self.assertEqual(DEFAULT_TOPOLOGY[2][1], "RS06")
        self.assertEqual(DEFAULT_TOPOLOGY[3][1], "RS06")
        self.assertEqual(DEFAULT_TOPOLOGY[4][1], "RS00")
        self.assertEqual(DEFAULT_TOPOLOGY[5][1], "RS00")
        self.assertEqual(DEFAULT_TOPOLOGY[6][1], "RS00")
        self.assertEqual(len(DEFAULT_TOPOLOGY), 6)

    def test_model_ranges_and_fault_bits(self) -> None:
        self.assertEqual(MODELS["RS00"].vel_max, 33.0)
        self.assertEqual(MODELS["RS00"].tq_max, 14.0)
        self.assertEqual(MODELS["RS00"].kp_max, 500.0)
        self.assertEqual(MODELS["RS00"].kd_max, 5.0)
        self.assertEqual(MODELS["RS06"].vel_max, 50.0)
        self.assertEqual(MODELS["RS06"].tq_max, 36.0)
        self.assertEqual(MODELS["RS06"].kp_max, 5000.0)
        self.assertEqual(MODELS["RS06"].kd_max, 100.0)

        self.assertEqual(fault_text(0), "正常")
        self.assertEqual(fault_text(1 << 0), "欠压")
        self.assertEqual(fault_text(1 << 2), "过温")
        self.assertEqual(fault_text(1 << 4), "堵转过载")
        self.assertEqual(fault_text(1 << 5), "未标定")

    def test_wrap_pos_multiturn(self) -> None:
        # 15.673 rad 超出 +4π (12.566)，必须折算到 [-4π, 4π)
        w = wrap_pos(15.673)
        self.assertTrue(-4.0 * math.pi <= w < 4.0 * math.pi)
        self.assertAlmostEqual(w, 15.673 - 8.0 * math.pi, places=6)

    def test_classify_hold_cases(self) -> None:
        # ok
        s_ok = [(i * 0.01, 1.0 + 0.005 * math.sin(i)) for i in range(60)]
        self.assertEqual(classify_hold(s_ok, 1.0)[0], "ok")
        # sag: 下沉 0.278 rad 后停住
        s_sag = [(i * 0.01, 1.0 - 0.278 * min(1.0, (i * 0.01) / 0.25)) for i in range(80)]
        st, max_d, fin_d, vpk, vend, _ = classify_hold(s_sag, 1.0)
        self.assertEqual(st, "sag")
        self.assertGreater(max_d, 0.2)
        self.assertLess(vend, 0.1)
        # jerk: 瞬间甩出（峰值速度 > 6 rad/s）
        s_jerk = [(i * 0.01, 1.0 + 15.0 * min(i * 0.01, 0.04)) for i in range(60)]
        self.assertEqual(classify_hold(s_jerk, 1.0)[0], "jerk")
        # runaway: 持续以 1.5 rad/s 跑飞
        s_run = [(i * 0.01, 1.0 + 1.5 * (i * 0.01)) for i in range(60)]
        self.assertEqual(classify_hold(s_run, 1.0)[0], "runaway")

    def test_six_joints_concurrent_start_and_isolation(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cfg = pathlib.Path(td) / "joints.json"
            motors = [
                FakeMotor(1, "RS00", bytes.fromhex("0101010101010101"), init_pos=0.1, behavior="ok"),
                FakeMotor(2, "RS06", bytes.fromhex("0202020202020202"), init_pos=15.673, behavior="ok"),
                FakeMotor(3, "RS06", bytes.fromhex("0303030303030303"), init_pos=0.5, behavior="sag"),
                FakeMotor(4, "RS00", bytes.fromhex("0404040404040404"), init_pos=-0.3, behavior="ok"),
                FakeMotor(5, "RS00", bytes.fromhex("0505050505050505"), init_pos=0.0, behavior="jerk"),
                FakeMotor(6, "RS00", bytes.fromhex("0606060606060606"), init_pos=0.2, behavior="runaway"),
            ]
            fake = FakeCanBus(motors)
            bus = RsBus(config_path=cfg)
            bus.connect(bus_override=fake)
            try:
                found = bus.scan(id_list=[1, 2, 3, 4, 5, 6], timeout=0.02)
                self.assertEqual(found, [1, 2, 3, 4, 5, 6])

                reps = bus.start_joints_mit([1, 2, 3, 4, 5, 6], prestream_sec=0.08, watch_sec=0.55)

                # 验证每个关节使能前都收到了预流 MIT 帧
                for m in motors:
                    self.assertGreater(m.mit_before_enable, 0, f"ID {m.mid} 缺少使能前预流帧")

                self.assertEqual(reps[1].status, "ok")
                self.assertEqual(reps[2].status, "ok")
                self.assertEqual(reps[3].status, "sag")
                self.assertEqual(reps[4].status, "ok")
                self.assertEqual(reps[5].status, "jerk")
                self.assertEqual(reps[6].status, "runaway")

                # sag 不中止且基准对齐到稳定位置；jerk/runaway 必须失能
                self.assertTrue(bus.command(1).active)
                self.assertTrue(bus.command(2).active)
                self.assertTrue(bus.command(3).active)
                self.assertTrue(bus.command(4).active)
                self.assertFalse(bus.command(5).active)
                self.assertFalse(bus.command(6).active)

                # 多圈电机 ID 2 的 MIT 帧发送位置应已 wrap_pos
                self.assertAlmostEqual(motors[1].last_mit_target, wrap_pos(15.673), places=2)

                # 单轴停止隔离：停止 ID 2，其余运行关节（1, 3, 4）保持 active
                bus.command(1).off = 0.42
                bus.stop_joint(2)
                self.assertFalse(bus.command(2).active)
                self.assertTrue(bus.command(1).active)
                self.assertAlmostEqual(bus.command(1).off, 0.42)
                self.assertTrue(bus.command(3).active)
                self.assertTrue(bus.command(4).active)
            finally:
                bus.disconnect()

    def test_probe_dupes_and_set_id_persistence(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cfg = pathlib.Path(td) / "joints.json"
            # 两颗同号 127 电机
            m1 = FakeMotor(127, "RS06", bytes.fromhex("aaaaaaaaaaaaaaaa"))
            m2 = FakeMotor(127, "RS00", bytes.fromhex("bbbbbbbbbbbbbbbb"))
            fake_dup = FakeCanBus([m1, m2])
            bus = RsBus(config_path=cfg)
            bus.connect(bus_override=fake_dup)
            try:
                uids, replies = bus.probe_dupes(127, attempts=5, timeout=0.015)
                self.assertEqual(len(uids), 2)
                self.assertEqual(replies, 5)
            finally:
                bus.disconnect()

            # 单颗电机改号 127 -> 2，并验证型号按 UID 持久化跟随
            m_single = FakeMotor(127, "RS06", bytes.fromhex("638b380010133815"))
            fake_one = FakeCanBus([m_single])
            bus2 = RsBus(config_path=cfg)
            bus2.connect(bus_override=fake_one)
            try:
                bus2.ensure_joint(127, uid="638b380010133815")
                bus2.set_joint_model(127, "RS06")
                ok, uid = bus2.set_can_id(127, 2)
                self.assertTrue(ok)
                self.assertEqual(uid, "638b380010133815")
                self.assertEqual(m_single.mid, 2)
            finally:
                bus2.disconnect()

            store2 = JointConfigStore(cfg)
            self.assertEqual(store2.resolve_model(2, "638b380010133815"), "RS06")
            self.assertEqual(store2.resolve_model(9, "638b380010133815"), "RS06")

    def test_smooth_home_and_cancel(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cfg = pathlib.Path(td) / "joints.json"
            motors = [
                FakeMotor(1, "RS00", bytes.fromhex("0101010101010101"), init_pos=0.6, behavior="ok"),
                FakeMotor(2, "RS06", bytes.fromhex("0202020202020202"), init_pos=-1.0, behavior="ok"),
            ]
            fake = FakeCanBus(motors)
            bus = RsBus(config_path=cfg)
            bus.connect(bus_override=fake)
            try:
                bus.scan(id_list=[1, 2], timeout=0.02)
                bus.start_joints_mit([1, 2], prestream_sec=0.05, watch_sec=0.25)
                # 1) 正常全臂缓慢回零（max_vel=1.5 rad/s -> duration ≈ 1.25s）
                t0 = time.perf_counter()
                ok, msg = bus.smooth_home(max_vel=1.5)
                elapsed = time.perf_counter() - t0
                self.assertTrue(ok, msg)
                self.assertGreaterEqual(elapsed, 0.75)
                self.assertAlmostEqual(bus.command(1).target_pos, 0.0, places=4)
                self.assertAlmostEqual(bus.command(2).target_pos, 0.0, places=4)
                self.assertAlmostEqual(bus.command(1).off, 0.0, places=4)
                self.assertTrue(bus.command(1).active)
                self.assertTrue(bus.command(2).active)

                # 2) 中途取消回零：停在中间位置且不失能
                bus.command(1).off = 1.2
                res: list[tuple[bool, str]] = []
                th = threading.Thread(target=lambda: res.append(bus.smooth_home([1], max_vel=0.5)))
                th.start()
                time.sleep(0.15)
                bus.cancel_motion()
                th.join(timeout=2.0)
                self.assertEqual(len(res), 1)
                self.assertFalse(res[0][0])
                self.assertTrue(bus.command(1).active)
                self.assertGreater(bus.command(1).target_pos, 0.1)
            finally:
                bus.disconnect()

    def test_pose_store_and_repeatability_stats(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            pfile = pathlib.Path(td) / "poses.json"
            store = PoseStore(pfile)
            poses = [
                RecordedPose(name="抓取位", positions={1: 0.5, 2: -0.3}, dwell_sec=0.6, max_vel=0.4),
                RecordedPose(name="放置位", positions={1: -0.5, 2: 0.2}, dwell_sec=0.3, max_vel=0.5),
            ]
            store.save(poses)
            loaded = store.load()
            self.assertEqual(len(loaded), 2)
            self.assertEqual(loaded[0].name, "抓取位")
            self.assertAlmostEqual(loaded[0].positions[1], 0.5, places=5)
            self.assertAlmostEqual(loaded[1].max_vel, 0.5, places=5)

        # 重复定位精度统计验证
        targets = {1: 1.0, 2: -0.5}
        rounds = [
            {1: 1.002, 2: -0.500},
            {1: 0.998, 2: -0.504},
            {1: 1.000, 2: -0.496},
            {1: 1.004, 2: -0.500},
        ]
        stats = compute_repeatability_stats(targets, rounds)
        self.assertEqual(stats[1].count, 4)
        self.assertAlmostEqual(stats[1].mean, 1.001, places=6)
        self.assertAlmostEqual(stats[1].bias_err, 0.001, places=6)
        self.assertAlmostEqual(stats[1].span, 0.006, places=6)
        self.assertAlmostEqual(stats[1].half_span, 0.003, places=6)
        self.assertAlmostEqual(stats[1].three_sigma, 3.0 * stats[1].std, places=6)
        self.assertAlmostEqual(stats[2].span, 0.008, places=6)

    def test_settings_and_per_joint_mit_memory_and_i18n(self) -> None:
        from i18n import I18n, TRANSLATIONS

        # 1) 四种语言的翻译 key 完全对齐
        zh_keys = set(TRANSLATIONS["zh"].keys())
        for lang in ("en", "ja", "ko"):
            self.assertEqual(set(TRANSLATIONS[lang].keys()), zh_keys, f"{lang} 缺少或多余翻译 key")
            tr = I18n(lang)
            self.assertTrue(len(tr.t("app_title")) > 0)
            self.assertNotEqual(tr.fault_text(1 << 2), tr.fault_text(0))

        # 2) AppSettingsStore 持久化与恢复
        with tempfile.TemporaryDirectory() as td:
            sp = pathlib.Path(td) / "settings.json"
            s1 = AppSettingsStore(sp)
            s1.update({"language": "ja", "home_vel": "0.25", "rep_n": "15", "rep_point_b": {"1": 0.5, "2": 1.2}})
            s2 = AppSettingsStore(sp)
            self.assertEqual(s2.get("language"), "ja")
            self.assertEqual(s2.get("home_vel"), "0.25")
            self.assertEqual(s2.get("rep_n"), "15")
            self.assertAlmostEqual(s2.get("rep_point_b")["2"], 1.2)

            # 3) 每关节 MIT Kp/Kd/vel/torque 持久化与恢复
            jp = pathlib.Path(td) / "joints.json"
            bus1 = RsBus(config_path=jp)
            bus1.command(2).kp = 135.0
            bus1.command(2).kd = 7.5
            bus1.command(2).torque = 1.25
            bus1.save_joint_mit_params(2)

            bus2 = RsBus(config_path=jp)
            self.assertAlmostEqual(bus2.command(2).kp, 135.0)
            self.assertAlmostEqual(bus2.command(2).kd, 7.5)
            self.assertAlmostEqual(bus2.command(2).torque, 1.25)

    def test_gravity_model_matches_potential_gradient(self) -> None:
        from gravity_model import RebotRSGravityModel

        model = RebotRSGravityModel(payload_mass=0.35, payload_com_link6=(0.0, 0.0, 0.08))
        eps = 1e-6
        for q in ([0.0] * 6, [0.3, -1.2, -0.8, 0.5, -0.4, 1.1], [-0.5, -2.1, -1.5, -0.9, 0.8, -1.2]):
            g = model.compute_gravity(q)
            self.assertEqual(len(g), 6)
            for i in range(6):
                qp = list(q); qp[i] += eps
                qm = list(q); qm[i] -= eps
                dg = (model.potential_energy(qp) - model.potential_energy(qm)) / (2.0 * eps)
                self.assertAlmostEqual(g[i], dg, places=6)
        v_lin, v_ang = model.compute_ee_speeds([0.0] * 6, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertGreater(v_lin, 0.0)
        self.assertAlmostEqual(v_ang, 1.0, places=5)

    def test_diagnostic_report_generation(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bus = RsBus(config_path=pathlib.Path(td) / "joints.json")
            bus.state(2).online = True
            bus.state(2).fault_bits = (1 << 2)  # 过温
            bus.state(2).fault_detail = 0x00000008
            bus.state(2).vbus = 48.5

            txt = build_diagnostic_report(
                bus,
                user_note="测试J2报过温",
                interface="pcan",
                channel="PCAN_USBBUS1",
                bitrate="1000000",
                logs=["[12:00:00] test log line"],
                exceptions=["[12:00:01] RuntimeError: boom"],
                markdown=False,
            )
            self.assertIn("RS Studio Diagnostic & Error Report", txt)
            self.assertIn("测试J2报过温", txt)
            self.assertIn("0x00000008", txt)
            self.assertIn("RuntimeError: boom", txt)

            md = build_diagnostic_report(
                bus,
                user_note="md test",
                interface="socketcan",
                channel="can1",
                bitrate="1000000",
                logs=["log1"],
                exceptions=["exc1"],
                markdown=True,
            )
            self.assertIn("## RS Studio Error Report", md)
            self.assertIn("| ID | Name | Model |", md)
            self.assertIn("exc1", md)


if __name__ == "__main__":
    unittest.main(verbosity=2)

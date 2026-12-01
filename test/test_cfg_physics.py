import unittest
from pathlib import Path

from cfg_physics import analyze_cfg_physics
from range_profile_axis import SPEED_OF_LIGHT_MPS, range_profile_bin_size_m
from tools.offline_range_axis import diagnose_capture_range_axis


CFG = """% profileCfg 0 ignored

channelCfg 15 3 0 0 0
adcCfg 2 0
profileCfg 0 76 10 6 49 0 0 18 0 960 25000 1 2 168
chirpCfg 0 0 0 0 0 0 0 1
chirpCfg 1 1 0 0 0 0 0 2
frameCfg 0 1 32 0 960 10 1 0
guiMonitor -1 1 1 0 0 0 1
cfarFovCfg -1 0 0 100
cfarFovCfg -1 1 -1 1
"""
CONFIG_DIR = Path(__file__).resolve().parents[1] / "Config"


class CfgPhysicsTests(unittest.TestCase):
    def test_all_metrics_agree_with_theoretical_range_axis(self):
        result = analyze_cfg_physics(CFG)
        light = SPEED_OF_LIGHT_MPS
        axis = diagnose_capture_range_axis({"active_config": {"content": CFG}}, 512)
        bandwidth = 18 * 38.4
        wavelength = light / 76_441_000_000
        doppler = wavelength / (2 * 0.003776)
        expected = {
            "adc_time_us": 38.4,
            "adc_end_us": 44.4,
            "effective_bandwidth_mhz": bandwidth,
            "total_sweep_bandwidth_mhz": 882,
            "range_resolution_m": light / (2 * bandwidth * 1e6),
            "fft_bins": 1024,
            "profile_bins": 512,
            "bin_size_m": range_profile_bin_size_m(CFG, 512),
            "theoretical_max_range_m": axis["last_tlv2_bin_m"],
            "hpf1_khz": 235,
            "hpf2_khz": 1400,
            "hpf1_cutoff_range_m": 235 * light / (2 * 18 * 1e9),
            "hpf2_cutoff_range_m": 1400 * light / (2 * 18 * 1e9),
            "chirps_per_loop": 2,
            "total_chirps": 64,
            "chirp_period_us": 59,
            "active_frame_ms": 3.776,
            "duty_cycle_pct": 37.76,
            "center_freq_hz": 76_441_000_000,
            "wavelength_m": wavelength,
            "doppler_resolution_mps": doppler,
            "zero_doppler_half_width_mps": doppler / 2,
            "max_unambiguous_velocity_mps": wavelength / (4 * 2 * 59e-6),
            "estimated_uart_bytes_per_frame": 1760,
            "base_uart_pct": 35.84,
            "estimated_uart_pct": 56.32,
        }
        for name, value in expected.items():
            with self.subTest(metric=name):
                self.assertAlmostEqual(result[name], value, places=10)
        self.assertEqual(result["cfar_range_fov_m"], axis["cfar_range_fov_m"])
        self.assertEqual(result["blocking_issues"], [])

    def test_uart_flags_formats_and_custom_assumptions(self):
        cases = (
            ("0 0 0 0 0 0", 40, 40, 512),
            ("2 0 0 0 0 0", 40, 40 + 3 * 20 + 16, 512),
            ("1 0 0 0 0 0", 40, 40 + 3 * 20 + 16, 512),
            ("0 1 0 0 0 0", 40 + 8 + 512 * 2, 40 + 8 + 512 * 2, 512),
            ("0 0 0 0 0 1", 40 + 32, 40 + 32, 512),
            ("0 1 0 0 0 1", 40 + 8 + 1024 * 2 + 32, 40 + 8 + 1024 * 2 + 32, 1024),
        )
        for flags, base, full, bins in cases:
            with self.subTest(flags=flags):
                cfg = CFG.replace("1 1 0 0 0 1", flags)
                if bins == 1024:
                    cfg = cfg.replace("adcCfg 2 0", "adcCfg 2 1")
                result = analyze_cfg_physics(cfg, uart_baud=1_000_000, assumed_points=3)
                self.assertEqual(result["profile_bins"], bins)
                self.assertEqual(result["estimated_uart_bytes_per_frame"], ((full + 31) // 32) * 32)
                self.assertAlmostEqual(result["base_uart_pct"], ((base + 31) // 32) * 3.2)
                self.assertAlmostEqual(result["estimated_uart_pct"], ((full + 31) // 32) * 3.2)

    def test_each_guardrail_independently(self):
        cases = (
            ("0 1 32 0 960 10", "0 1 48 0 960 10", "duty_cycle"),
            ("0 1 32 0 960 10", "0 1 16 0 960 5", "uart_utilization"),
            ("76 10 6 49", "76 10 12 49", "adc_window"),
            ("0 1 32 0 960 10", "0 1 32 0 1024 10", "adc_samples_mismatch"),
            ("chirpCfg 1 1 0 0 0 0 0 2", "", "chirp_coverage"),
            ("chirpCfg 1 1 0 0 0 0 0 2", "chirpCfg 1 1 0 0 0 0 0 4", "chirp_tx_mask"),
        )
        for old, new, code in cases:
            with self.subTest(code=code):
                issues = analyze_cfg_physics(CFG.replace(old, new))["blocking_issues"]
                self.assertEqual([issue["code"] for issue in issues], [code])
                self.assertTrue(issues[0]["message"])

    def test_ranges_cover_multiple_chirps_and_ignore_inactive_tx_masks(self):
        content = CFG.replace(
            "chirpCfg 0 0 0 0 0 0 0 1\nchirpCfg 1 1 0 0 0 0 0 2",
            "chirpCfg 0 1 0 0 0 0 0 3\nchirpCfg 2 3 0 0 0 0 0 8",
        )
        self.assertEqual(analyze_cfg_physics(content)["blocking_issues"], [])

    def test_incomplete_and_nonnumeric_input_has_a_diagnostic(self):
        for cfg in ("", CFG.replace("25000", "NaN"), CFG.replace("10 1 0", "0 1 0")):
            with self.subTest(cfg=cfg):
                result = analyze_cfg_physics(cfg)
                self.assertEqual(result["blocking_issues"][0]["code"], "invalid_config")

    def test_presets_have_the_requested_waveforms_and_no_guardrail_conflicts(self):
        presets = (
            ("near_docking_40m", "77 15 6 52 0 0 50 1 1024 25000 0 0 158", 40, 20, 10.72, 14),
            ("mid_fine_100m", "76 10 6 49 0 0 18 1 1024 25000 1 1 168", 100, 20, 9.44, 15),
            ("far_avoidance_250m", "76 10 6 49 0 0 7.5 1 1024 25000 1 1 172", 250, 10, 18.88, 15),
        )
        for name, profile, distance, period_ms, duty, vmax in presets:
            with self.subTest(preset=name):
                raw = (CONFIG_DIR / f"preset_{name}.cfg").read_bytes()
                self.assertNotIn(b"\r", raw)
                cfg = raw.decode("utf-8")
                self.assertTrue(cfg.startswith("% 理论候选配置，待实机核验（不代表已通过实测验收）\n"))
                commands = cfg.splitlines()
                for command in (
                    "channelCfg 15 1 0 0 0",
                    "adcCfg 2 0",
                    f"profileCfg 0 {profile}",
                    "chirpCfg 0 0 0 0 0 0 0 1",
                    f"frameCfg 0 0 32 0 1024 {period_ms} 1 0",
                    "guiMonitor -1 1 1 0 0 0 1",
                    "antGeometryCfg 1 0 1 1 1 2 1 3 0 2 0 3 0 4 0 5 1 4 1 5 1 6 1 7 1 8 1 9 1 10 1 11 0.5 0.8",
                    "clutterRemoval -1 0",
                    f"cfarFovCfg -1 0 0 {distance}",
                    f"cfarFovCfg -1 1 -{vmax} {vmax}.00",
                    "sensorStart",
                ):
                    self.assertIn(command, commands)
                result = analyze_cfg_physics(cfg)
                self.assertEqual(result["blocking_issues"], [])
                self.assertEqual(result["profile_bins"], 512)
                self.assertAlmostEqual(result["duty_cycle_pct"], duty)
                self.assertAlmostEqual(result["estimated_uart_pct"], 28.16 if period_ms == 20 else 56.32)
                self.assertLessEqual(result["adc_end_us"], float(profile.split()[3]))

    def test_roll90_presets_have_expected_waveforms_fov_and_no_guardrail_conflicts(self):
        cases = (
            (
                "preset_roll90_1tx_clean_40m.cfg",
                "channelCfg 15 1 0 0 0",
                "profileCfg 0 77 15 6 52 0 0 50 1 1024 25000 0 0 158",
                ("chirpCfg 0 0 0 0 0 0 0 1",),
                "frameCfg 0 0 32 0 1024 20 1 0",
                "cfarFovCfg -1 1 -14 14.00",
                "aoaFovCfg -1 -12 12 -90 90",
                512,
                52.0,
                10.72,
                28.16,
            ),
            (
                "preset_roll90_4tx_tdm_40m.cfg",
                "channelCfg 15 15 0 0 0",
                "profileCfg 0 77 15 6 32 0 0 50 1 512 25000 0 0 158",
                (
                    "chirpCfg 0 0 0 0 0 0 0 1",
                    "chirpCfg 1 1 0 0 0 0 0 4",
                    "chirpCfg 2 2 0 0 0 0 0 8",
                    "chirpCfg 3 3 0 0 0 0 0 2",
                ),
                "frameCfg 0 3 16 0 512 25 1 0",
                "cfarFovCfg -1 1 -5.0 5.00",
                "aoaFovCfg -1 -12 12 -25 25",
                256,
                32.0,
                12.032,
                15.9744,
            ),
        )
        for (
            filename, channel_cmd, profile_cmd, chirp_cmds, frame_cmd,
            doppler_fov, aoa_fov, bins, ramp_end_us, duty, uart_pct,
        ) in cases:
            with self.subTest(filename=filename):
                raw = (CONFIG_DIR / filename).read_bytes()
                self.assertFalse(raw.startswith(b"\xef\xbb\xbf"))
                self.assertNotIn(b"\r", raw)
                cfg = raw.decode("utf-8")
                self.assertTrue(cfg.startswith("% 理论候选配置，待实机核验（不代表已通过实测验收）\n"))
                commands = cfg.splitlines()
                for command in (
                    channel_cmd,
                    profile_cmd,
                    *chirp_cmds,
                    frame_cmd,
                    "guiMonitor -1 1 1 0 0 0 1",
                    "cfarCfg -1 0 2 8 4 3 0 15 1",
                    "cfarCfg -1 1 0 4 2 3 1 12 1",
                    "multiObjBeamForming -1 0 0.5",
                    "cfarFovCfg -1 0 1.2 40",
                    doppler_fov,
                    aoa_fov,
                    "sensorStart",
                ):
                    self.assertIn(command, commands)
                result = analyze_cfg_physics(cfg)
                self.assertEqual(result["blocking_issues"], [])
                self.assertEqual(result["profile_bins"], bins)
                self.assertAlmostEqual(result["duty_cycle_pct"], duty)
                self.assertAlmostEqual(result["estimated_uart_pct"], uart_pct)
                self.assertLessEqual(result["adc_end_us"], ramp_end_us)

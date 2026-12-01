import base64
import json
import struct
import unittest
import zlib
from pathlib import Path

from cfg_physics import analyze_cfg_physics
from tools.fusion.calibration_session import load_session


try:
    from playwright.sync_api import sync_playwright
except ImportError:  # pragma: no cover - development environment may not bundle Playwright
    sync_playwright = None


CHROME_EXECUTABLE = Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe")
CAMERA_IMAGE = base64.b64decode(
    "R0lGODlhAQABAIAAAAAAAP///ywAAAAAAQABAAACAUwAOw=="
)


def camera_png(width, height):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = (b"\x00" + b"\x30\x60\x90" * width) * height
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


class RadarAppMarkupTests(unittest.TestCase):
    def test_intensity_ppi_offers_background_subtraction_with_raw_comparison(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        self.assertIn('id="ppiContrastMode"', app_html)
        self.assertIn('value="adaptive" selected', app_html)
        self.assertIn('value="raw"', app_html)

    def test_live_intensity_ppi_has_explicit_view_switch_and_caveat(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        self.assertIn('id="ppiViewSelect"', app_html)
        self.assertIn('value="intensity"', app_html)
        self.assertIn('未采样方位留白', app_html)
        self.assertIn('未经实测标定', app_html)

    def test_motor_frame_estimates_are_next_to_rpm_and_match_100_ms_cfg(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        panel = app_html.split('id="gimbalScanPanel"', 1)[1].split('<div class="main-visual">', 1)[0]
        self.assertLess(panel.index('id="motorRpmInput"'), panel.index('id="motorFramePeriodInput"'))
        self.assertLess(panel.index('id="motorFramePeriodInput"'), panel.index('id="motorFrameAngleDisplay"'))
        self.assertLess(panel.index('id="motorFrameAngleDisplay"'), panel.index('id="motorAngleDisplay"'))
        self.assertIn('id="motorRpmInput" value="30"', panel)
        self.assertIn('id="motorFramePeriodInput" value="0.1"', panel)
        self.assertIn('id="motorFrameAngleDisplay" value="18.00"', panel)

    def test_qd4310_panel_exposes_speed_and_stop_without_pwm_controls(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        self.assertIn('id="motorRpmInput"', app_html)
        self.assertIn('id="gimbalScanToggleBtn"', app_html)
        self.assertIn('id="motorApplyRpmBtn"', app_html)
        self.assertIn('id="motorDirectionSelect"', app_html)
        self.assertIn('id="motorAngleDisplay"', app_html)
        self.assertIn('电机单圈角度', app_html)
        self.assertNotIn('id="motorPwmDutyInput"', app_html)
        self.assertIn("mode: 'qd4310'", app_html)

    def test_live_registration_is_opt_in_and_visualises_only_measured_points(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        self.assertIn('id="liveRegistrationEnabled"', app_html)
        self.assertIn("live_registration_enabled", app_html)
        self.assertIn("liveRegistration.state === 'provisional'", app_html)
        self.assertIn("renderGimbalScanFrame(data)", app_html)

    def test_manual_calibration_workspace_declares_local_controls(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        for marker in (
            'id="calibrationFreezeBtn"',
            'id="calibrationSampleSet"',
            'id="calibrationSaveSampleBtn"',
            'id="calibrationExportBtn"',
            'id="mountDxInput"',
            'id="mountDyInput"',
            'id="mountDzInput"',
            'id="mountUncertaintyInput"',
            "freezeCalibrationSnapshot",
            "downloadCalibrationSession",
            "radar phase centre to camera optical centre",
            "直接使用 5 cm 角反射器",
        ):
            self.assertIn(marker, app_html)

    def test_camera_panel_declares_bounded_synchronised_frame_contract(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )

        for marker in (
            'id="cameraCanvas"',
            'id="cameraStatus"',
            'id="cameraFrameId"',
            'id="cameraSyncOffset"',
            'id="cameraDisplayMode"',
            'id="cameraOverlayCanvas"',
            "fetchCameraFrame",
            "drawCameraFrame",
            "cache: 'no-store'",
            "createImageBitmap(blob)",
            "frame.bitmap.close()",
            "AbortController",
            "updateCameraPanel(data.camera_sync)",
            "软件接收时钟同步，非硬件触发同步",
            "尚未空间标定",
        ):
            self.assertIn(marker, app_html)
        self.assertNotIn(".mjpeg", app_html.lower())

    def test_camera_overlay_controls_fail_closed_and_explain_projection_limits(self):
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )
        for marker in (
            'id="cameraOverlayEnabled"',
            'id="cameraOverlayLabels"',
            'id="cameraCalibrationStatus"',
            'id="cameraProjectionReason"',
            'id="cameraOverlayOpacity"',
            'id="cameraOverlayDebug"',
            "drawCameraProjection",
            "投影点是坐标配准结果，不代表目标已被分类或确认。",
        ):
            self.assertIn(marker, app_html)

    def test_control_sidebar_declares_independent_scroll_contract(self):
        """The operator controls must remain reachable on short displays."""
        app_html = (Path(__file__).resolve().parents[1] / "radar_app.html").read_text(
            encoding="utf-8"
        )

        self.assertIn(".hud-sidebar", app_html)
        self.assertIn("max-height: calc(100vh - 124px)", app_html)
        self.assertIn("overflow-y: auto", app_html)
        self.assertIn(".hud-sidebar::-webkit-scrollbar-thumb", app_html)
        self.assertIn(".hud-overlay.hud-sidebar", app_html)
        self.assertIn("pointer-events: auto", app_html)
        self.assertNotIn(".status-panel button:not(#connectBtn)", app_html)
        for selector in (
            'id="analysisContent"',
            'id="replayAnalysisSummary"',
            'id="replayTrendCanvas"',
            'id="replayFrameDetail"',
            'id="replayTargetList"',
            'id="replayPointDetail"',
            "requestReplayAnalysis",
            "replay_analysis",
            "clusterReplayPoints",
            "updateReplayClusterTracks",
            "describeReplayClusterShape",
            "nearestRangeM",
            "edge/shoreline",
            "near ${cluster.nearestRangeM.toFixed(2)} m",
            "REPLAY_STABLE_CLUSTER_MIN_HITS",
            ".analysis-target-row.candidate",
            "const stateClass = cluster.isStable ? '' : ' candidate'",
            "scrollIntoView({ block: 'nearest' })",
            "if (position <= previousPosition) resetReplayClusterTracks()",
            "handleReplayCanvasClick",
            'id="blindZoneInput"',
            "RADAR_BLIND_ZONE_STORAGE_KEY",
            "getBlindZoneM",
            "loadBlindZoneParam",
            "handleLiveCanvasClick",
            "renderLivePointDetail",
            "nearest raw",
            "nearest shown",
            'id="liveObjectToggleBtn"',
            "LIVE_OBJECT_ENABLED_STORAGE_KEY",
            "liveObjectEnabled",
            "实时物体显示已关闭",
            "drawReplayClusterOverlay(clusters, selectedClusterId, selectedPoint, labelPrefix = 'T')",
            "drawReplayClusterOverlay(clusters, liveSpatialAnalysis.selectedClusterId, null, 'L')",
            'id="nearestObstacleCard"',
            "DOCKING OBSTACLE VIEW",
            "NEAREST STABLE OBSTACLE",
            "采集质量 / 调试信息",
            "renderNearestObstacleCard",
            "nearestStable",
            "LIVE FRONT OBJECT",
            "LIVE_CLUSTER_RADIUS_M",
            "liveForwardClusters",
            "updateLiveClusterTracks",
            "renderLiveForwardObjectList",
            "drawLiveClusterOverlay",
            "collisionHint",
            "实时前方物体",
            "LIVE_CLUSTER_SMOOTHING",
            "LIVE_PANEL_UPDATE_INTERVAL_MS",
            "lastLivePanelRenderAt",
            "lastLiveDetailRenderAt",
            ".analysis-target-list",
            "height: clamp(168px, 22vh, 210px)",
            "align-content: start",
            ".analysis-point-detail",
            "height: clamp(112px, 16vh, 180px)",
            "overscroll-behavior: contain",
            'data-filter-tab="signal"',
            'data-filter-tab="near"',
            'data-filter-tab="line"',
            'id="filterPanelNear"',
            "switchFilterTab",
            'id="f_azimMin"',
            'id="f_azimMax"',
            'id="f_elevMin"',
            'id="f_elevMax"',
            "aoaFovCfg -1 ${azimMin} ${azimMax} ${elevMin} ${elevMax}",
            'id="localMapBadge"',
            "LOCAL MAP FRAMEWORK",
            "transformRadarPointToLocalMap",
            "currentLocalMapPose",
            "poseCompensated",
            "未接入位姿补偿",
            "updateLocalMapBadge",
            "局部地图: 开",
            "局部地图: 关",
        ):
            self.assertIn(selector, app_html)
        self.assertNotIn('id="f_fovAngle"', app_html)
        self.assertNotIn("return `aoaFovCfg -1 -${ang} ${ang} -${ang} ${ang}`", app_html)


@unittest.skipUnless(
    sync_playwright is not None and CHROME_EXECUTABLE.is_file(),
    "Playwright or the local Chrome executable is not installed",
)
class RadarAppTests(unittest.TestCase):
    def _new_browser(self, playwright):
        return playwright.chromium.launch(headless=True, executable_path=str(CHROME_EXECUTABLE))

    def _open_mock_config_page(self, browser, cfg):
        page = browser.new_page()
        page.add_init_script("""
            window.configMessages = [];
            window.configConfirms = [];
            window.confirm = message => { configConfirms.push(message); return true; };
            window.WebSocket = class {
                static OPEN = 1;
                constructor() {
                    this.readyState = WebSocket.OPEN;
                    window.mockRadarSocket = this;
                    setTimeout(() => this.onopen(), 0);
                }
                send(message) { configMessages.push(JSON.parse(message)); }
            };
            window.sendConfigResponse = response =>
                mockRadarSocket.onmessage({data: JSON.stringify(response)});
        """)
        page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
        page.locator("#connectBtn").click()
        page.locator("#statusIndicator.connected").wait_for()
        page.evaluate("""content => {
            sendConfigResponse({type: 'config_list', files: ['first.cfg', 'next.cfg']});
            document.getElementById('configSelect').value = 'first.cfg';
            sendConfigResponse({type: 'config_content', filename: 'first.cfg', content});
        }""", cfg)
        return page

    def test_cfg_file_actions_confirm_upload_and_remove_deleted_cache(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = self._open_mock_config_page(browser, "sensorStop\n")
            delete = page.locator("#deleteConfigBtn")
            upload = page.locator("#uploadConfigBtn")
            self.assertTrue(upload.is_disabled())
            page.evaluate("""() => {
                sendConfigResponse({type: 'config_list', files: ['first.cfg', 'next.cfg'],
                    active_filename: 'first.cfg', github_destination: 'owner/repo · radar-configs'});
                sendConfigResponse({type: 'config_content', filename: 'first.cfg', content: 'sensorStop\\n', revision: 'saved'});
                document.getElementById('configEditor').value = 'unsaved draft';
            }""")
            self.assertTrue(delete.is_disabled())
            upload.click()
            self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'upload_config')"), [
                {"type": "upload_config", "filename": "first.cfg", "revision": "saved"},
            ])
            self.assertTrue(upload.is_disabled())
            self.assertIn("owner/repo · radar-configs", page.evaluate("configConfirms.at(-1)"))
            url = "https://github.com/owner/repo/blob/radar-configs/Config/first.cfg"
            page.evaluate("""url => sendConfigResponse({type: 'upload_config_status', filename: 'first.cfg',
                success: true, outcome: 'created', url})""", url)
            self.assertEqual(page.locator("#cfgGithubLink").get_attribute("href"), url)

            page.evaluate("sendConfigResponse({type: 'system_health_status', active_config: {name: 'next.cfg'}})")
            page.evaluate("window.confirm = () => false")
            delete.click()
            self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'delete_config')"), [])
            page.evaluate("window.confirm = () => true")
            delete.click()
            self.assertEqual(page.evaluate("configMessages.at(-1)"),
                             {"type": "delete_config", "filename": "first.cfg", "revision": "saved"})
            page.evaluate("""() => {
                sendConfigResponse({type: 'delete_config_status', success: true, filename: 'first.cfg'});
                sendConfigResponse({type: 'config_list', files: ['next.cfg'], active_filename: 'next.cfg',
                    github_destination: 'owner/repo · radar-configs'});
            }""")
            self.assertEqual(page.locator("#configSelect").input_value(), "")
            self.assertEqual(page.locator("#configEditor").input_value(), "")
            self.assertEqual(page.locator("#configSelect option[value='first.cfg']").count(), 0)
            self.assertIsNone(page.evaluate("localStorage.getItem('radar_last_config_name')"))
            self.assertEqual(page.locator("#cfgFileStatus").inner_text(), "已删除 first.cfg")
            browser.close()

    def test_cfg_form_updates_adc_sample_count_tx_chirps_and_physics(self):
        cfg = (Path(__file__).resolve().parents[1] / "Config" / "profile-2944.cfg").read_text(encoding="utf-8")
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = self._open_mock_config_page(browser, cfg)
            summary = page.locator("#cfgPhysicsSummary")
            self.assertIn("3072.00 MHz", summary.inner_text(timeout=2000))
            self.assertIn("128 格", summary.inner_text())
            page.locator("#f_samples").fill("128")
            self.assertIn("1536.00 MHz", summary.inner_text())
            self.assertIn("64 格", summary.inner_text())
            editor = page.locator("#configEditor")

            def command(name):
                return [line.split()[1:] for line in editor.input_value().splitlines()
                        if line.startswith(f"{name} ")]

            self.assertEqual(command("profileCfg")[0][9], "128")
            self.assertEqual(command("frameCfg")[0][4], "128")
            for count, mask, tx_bits in (("3", "7", ["1", "2", "4"]), ("1", "1", ["1"])):
                with self.subTest(tx_count=count):
                    page.locator("#f_tx").select_option(count)
                    self.assertEqual(command("channelCfg")[0][1], mask)
                    self.assertEqual(command("frameCfg")[0][:2], ["0", str(int(count) - 1)])
                    self.assertEqual(page.locator("#f_fEnd").input_value(), str(int(count) - 1))
                    self.assertEqual([row[-1] for row in command("chirpCfg")], tx_bits)
            browser.close()

    def test_cfg_browser_physics_agrees_with_python_for_each_preset(self):
        root = Path(__file__).resolve().parents[1]
        metric_map = {
            "bandwidth": "effective_bandwidth_mhz",
            "profileBins": "profile_bins",
            "binSize": "bin_size_m",
            "resolution": "range_resolution_m",
            "maxRange": "theoretical_max_range_m",
            "hpf1Range": "hpf1_cutoff_range_m",
            "hpf2Range": "hpf2_cutoff_range_m",
            "duty": "duty_cycle_pct",
            "zeroDoppler": "zero_doppler_half_width_mps",
            "uart": "estimated_uart_pct",
            "baseUart": "base_uart_pct",
        }
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((root / "radar_app.html").as_uri())
            for name in ("near_docking_40m", "mid_fine_100m", "far_avoidance_250m"):
                with self.subTest(preset=name):
                    content = (root / "Config" / f"preset_{name}.cfg").read_text(encoding="utf-8")
                    expected = analyze_cfg_physics(content)
                    actual = page.evaluate("content => analyzeCfgPhysics(content)", content)
                    self.assertEqual(actual["issues"], [])
                    for js, py in metric_map.items():
                        self.assertAlmostEqual(actual["metrics"][js], expected[py], places=10, msg=py)
            browser.close()

    def test_cfg_apply_guardrail_blocks_duty_and_uart_until_explicit_override(self):
        cfg = (Path(__file__).resolve().parents[1] / "Config" / "profile-2944.cfg").read_text(encoding="utf-8")
        uart_cfg = cfg.replace("256 5000", "1024 25000").replace("128 0 256 50", "16 0 1024 5")
        cases = ((cfg.replace("256 50 1 0", "256 20 1 0"), "占空比"),
                 (uart_cfg, "UART"))
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            for invalid, reason in cases:
                with self.subTest(reason=reason):
                    page = self._open_mock_config_page(browser, cfg)
                    page.locator("#tabRaw").click()
                    editor = page.locator("#configEditor")
                    editor.fill(invalid)
                    self.assertIn(reason, page.locator("#cfgGuardrailIssues").inner_text(timeout=2000))
                    apply = page.locator("#applyConfigBtn")
                    override = page.locator("#cfgGuardrailOverride")
                    self.assertFalse(override.is_checked())
                    self.assertTrue(apply.is_disabled())
                    apply.dispatch_event("click")
                    self.assertEqual(page.evaluate("configConfirms"), [])
                    self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'apply_config')"), [])

                    override.check()
                    apply.click()
                    self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'apply_config')"), [
                        {"type": "apply_config", "filename": "first.cfg", "content": invalid},
                    ])
                    self.assertEqual(len(page.evaluate("configConfirms")), 1)

                    page.locator("#configSelect").select_option("next.cfg")
                    self.assertFalse(override.is_checked())
                    self.assertTrue(apply.is_disabled())
                    page.evaluate("""content => sendConfigResponse({
                        type: 'config_content', filename: 'first.cfg', content,
                    })""", invalid)
                    self.assertEqual(editor.input_value(), "")
                    self.assertTrue(apply.is_disabled())
                    page.evaluate("""content => sendConfigResponse({
                        type: 'config_content', filename: 'next.cfg', content,
                    })""", cfg)
                    self.assertFalse(apply.is_disabled())
                    apply.click()
                    self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'apply_config').at(-1)"),
                                     {"type": "apply_config", "filename": "next.cfg", "content": cfg})
                    page.close()
            browser.close()

    def test_cfg_tab_switch_and_form_sample_edit_preserve_manual_beamforming(self):
        cfg = (Path(__file__).resolve().parents[1] / "Config" / "profile-2944.cfg").read_text(encoding="utf-8")
        manual = cfg.replace("channelCfg 15 1", "channelCfg 15 13").replace(
            "chirpCfg 0 0 0 0 0 0 0 1", "txPhaseShiftCfg 0 0 36 8 0\nchirpCfg 0 0 0 0 0 0 0 13",
        )
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = self._open_mock_config_page(browser, cfg)
            page.locator("#tabRaw").click()
            editor = page.locator("#configEditor")
            editor.fill(manual)
            page.locator("#tabForm").click()
            page.locator("#tabRaw").click()
            self.assertEqual(editor.input_value(), manual)
            page.locator("#tabForm").click()
            page.locator("#f_samples").fill("128")
            self.assertIn("channelCfg 15 13 0 0 0", editor.input_value())
            self.assertIn("txPhaseShiftCfg 0 0 36 8 0\nchirpCfg 0 0 0 0 0 0 0 13", editor.input_value())
            page.locator("#applyConfigBtn").click()
            self.assertEqual(page.evaluate("configMessages.filter(m => m.type === 'apply_config')"), [{
                "type": "apply_config", "filename": "first.cfg", "content": editor.input_value(),
            }])
            browser.close()

    def test_apply_status_shows_radar_error_reason_and_default_fallback(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.add_init_script("""
                window.applyAlerts = [];
                window.alert = message => window.applyAlerts.push(message);
                window.WebSocket = class {
                    constructor() { window.mockRadarSocket = this; }
                };
            """)
            page.goto(page_url)
            page.locator("#connectBtn").click()
            alerts = page.evaluate("""() => {
                for (const result of [
                    {success: false, message: 'channelCfg: Error - bad configuration'},
                    {success: false},
                    {success: true},
                ]) {
                    window.mockRadarSocket.onmessage({
                        data: JSON.stringify({type: 'apply_status', ...result}),
                    });
                }
                return window.applyAlerts;
            }""")
            self.assertEqual(alerts, [
                "配置下发失败：channelCfg: Error - bad configuration",
                "应用失败，请检查雷达串口状态。",
                "雷达配置已成功下发并应用！",
            ])
            browser.close()

    def test_radar_endpoint_history_is_selectable_after_switching_and_refreshing(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        first, second, third = "172.20.10.10:8765", "192.168.43.36:8765", "192.168.1.42:9000"
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.add_init_script("""
                window.connectionAttempts = [];
                class FakeWebSocket {
                    static OPEN = 1;
                    constructor(url) {
                        window.connectionAttempts.push(url);
                        this.readyState = 0;
                        setTimeout(() => { this.readyState = 1; this.onopen(); }, 0);
                    }
                    send() {}
                    close() { this.readyState = 3; this.onclose(); }
                }
                window.WebSocket = FakeWebSocket;
            """)
            page.goto(page_url)
            page.evaluate("""([ip]) => {
                localStorage.setItem('radar_last_ip', ip);
                localStorage.setItem('radar_ip_history', JSON.stringify([ip]));
            }""", [first])
            page.reload()

            address = page.locator("#wsInput")
            connect = page.locator("#connectBtn")
            menu = page.get_by_role("combobox", name="雷达历史地址")

            def addresses():
                return menu.locator('option[value]:not([value=""])').evaluate_all(
                    "options => options.map(option => option.value)"
                )

            def connect_and_disconnect():
                connect.click()
                page.locator("#statusIndicator.connected").wait_for()
                connect.click()
                page.locator("#statusIndicator.connected").wait_for(state="detached")

            self.assertEqual(address.input_value(), first)
            self.assertEqual(menu.count(), 1)
            self.assertEqual(addresses(), [first])
            address.fill(second.split(":")[0])
            connect_and_disconnect()
            self.assertEqual(address.input_value(), second)
            self.assertEqual(addresses(), [second, first])
            address.fill(third)
            connect_and_disconnect()
            self.assertEqual(addresses(), [third, second, first])

            menu.select_option(first)
            self.assertEqual(address.input_value(), first)
            self.assertEqual(page.evaluate("window.connectionAttempts"), [f"ws://{second}", f"ws://{third}"])
            connect_and_disconnect()
            self.assertEqual(addresses(), [first, third, second])

            page.reload()
            self.assertEqual(address.input_value(), first)
            self.assertEqual(addresses(), [first, third, second])
            menu.select_option(second)
            self.assertEqual(address.input_value(), second)
            self.assertEqual(page.evaluate("window.connectionAttempts"), [])
            browser.close()

    def test_ppi_rotation_buttons_step_repeat_stop_and_persist(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            cw = page.get_by_role('button', name='顺时针 1°', exact=True)
            ccw = page.get_by_role('button', name='逆时针 1°', exact=True)
            degrees = page.get_by_label('画面旋转角度', exact=True)
            self.assertEqual(cw.count(), 1, 'PPI 要有独立的顺时针微调按钮')
            self.assertEqual(ccw.count(), 1)
            page.clock.install()
            page.evaluate("""() => {
                window.sentRotationMessages = [];
                ws = {readyState: WebSocket.OPEN, send: message => sentRotationMessages.push(message)};
            }""")
            cw.click()
            self.assertEqual(float(degrees.input_value()), 1)
            page.get_by_role('button', name='逆时针 10°', exact=True).click()
            self.assertEqual(float(degrees.input_value()), -9)
            page.get_by_role('button', name='顺时针 10°', exact=True).click()
            self.assertEqual(float(degrees.input_value()), 1)

            cw.hover()
            page.mouse.down()
            self.assertEqual(float(degrees.input_value()), 2)
            page.clock.run_for(600)
            held = float(degrees.input_value())
            self.assertGreater(held, 2)
            page.mouse.up()
            page.clock.run_for(500)
            self.assertEqual(float(degrees.input_value()), held)

            ccw.hover()
            page.mouse.down()
            page.clock.run_for(500)
            stopped = float(degrees.input_value())
            self.assertLess(stopped, held - 1)
            page.evaluate("window.dispatchEvent(new Event('blur'))")
            page.clock.run_for(500)
            page.mouse.up()
            self.assertEqual(float(degrees.input_value()), stopped)
            self.assertEqual(page.evaluate('sentRotationMessages'), [])

            degrees.fill('179.5')
            degrees.press('Enter')
            cw.click()
            self.assertEqual(float(degrees.input_value()), -179.5)
            page.reload()
            self.assertEqual(float(degrees.input_value()), -179.5)
            page.get_by_role('button', name='画面旋转归零').click()
            page.reload()
            self.assertEqual(float(degrees.input_value()), 0)
            browser.close()

    def test_ppi_rotation_redraws_cached_point_and_tlv2_on_same_side(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiDisplayRangeSelect', '15')
            page.evaluate("""() => {
                const profile = [90, 120, 180, 500, 140];
                window.rotationFrame = {frame_num:1, points:[], range_profile:profile,
                    range_profile_bin_size_m:1, gimbal_scan:{enabled:true, mode:'qd4310',
                      live_registration:{state:'provisional'}, points:[{x:0,y:3,z:0,v:0}],
                      intensity_ppi:{generation:'rotation',oldest_seq:1,latest_seq:1,spokes:[
                        {seq:1,yaw_deg:0,range_profile:profile,range_profile_bin_size_m:1}]}}};
                renderRadarFrame(rotationFrame);
            }""")
            point_on_right = """() => {
                const cx = canvas.width / 2, cy = canvas.height / 2;
                const r = canvas.width * 0.46 * 3 / 15;
                const pixel = (x, y) => ctx.getImageData(Math.round(x), Math.round(y), 1, 1).data[1];
                return pixel(cx + r, cy) > 100 && pixel(cx, cy - r) < 100;
            }"""
            degrees = page.get_by_label('画面旋转角度', exact=True)
            self.assertEqual(degrees.count(), 1)
            degrees.fill('90')
            degrees.press('Enter')
            self.assertTrue(page.evaluate(point_on_right), '当前点云不等新帧，应从正上转到右侧')
            page.select_option('#ppiViewSelect', 'intensity')
            self.assertTrue(page.evaluate("""() => {
                const cx = canvas.width / 2, cy = canvas.height / 2;
                const r = canvas.width * 0.46 + 5;
                const rgb = (x,y) => ctx.getImageData(Math.round(x), Math.round(y), 1, 1).data;
                return rgb(cx + r, cy)[2] > 125 && intensityPpiState.spokes[0].yaw_deg === 0;
            }"""))
            self.assertEqual(page.evaluate('rotationFrame.gimbal_scan.points[0].y'), 3)
            browser.close()

    def test_ppi_rotation_touch_hold_stops_on_cancel(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(has_touch=True)
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.clock.install()
            ccw = page.get_by_role('button', name='逆时针 1°', exact=True)
            degrees = page.get_by_label('画面旋转角度', exact=True)
            ccw.tap()
            self.assertEqual(float(degrees.input_value()), -1)
            box = ccw.bounding_box()
            cdp = page.context.new_cdp_session(page)
            cdp.send('Input.dispatchTouchEvent', {'type': 'touchStart', 'touchPoints': [
                {'x': box['x'] + box['width'] / 2, 'y': box['y'] + box['height'] / 2}]})
            page.clock.run_for(600)
            angle = float(degrees.input_value())
            self.assertLess(angle, -2)
            cdp.send('Input.dispatchTouchEvent', {'type': 'touchCancel', 'touchPoints': []})
            page.clock.run_for(500)
            self.assertEqual(float(degrees.input_value()), angle)
            browser.close()

    def test_registered_ppi_orientation_matches_point_cloud_at_all_four_bearings(self):
        from scan_registration import Registration, register_points

        angles = [0, 90, 180, 270]
        points = [register_points([{'x': 0, 'y': 3, 'z': 0, 'v': 0, 'snr': 25}],
                                  Registration('registered', yaw))[0] for yaw in angles]
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            result = page.evaluate("""([angles, points]) => {
                const selector = document.getElementById('ppiViewSelect');
                const radius = Math.min(canvas.width, canvas.height) * 0.46 + 5;
                const cx = canvas.width / 2, cy = canvas.height / 2;
                const profile = [90, 120, 180, 500, 140];
                const labels = [];
                const fillText = ctx.fillText;
                ctx.fillText = function(text, ...args) {
                    labels.push(text);
                    return fillText.call(this, text, ...args);
                };
                const hasTick = (dx, dy) => ctx.getImageData(
                    Math.round(cx + dx * radius), Math.round(cy + dy * radius), 1, 1).data[2] > 100;
                const matches = angles.map((yaw, i) => {
                    const frame = {frame_num: i + 1, points: [], range_profile: profile,
                        range_profile_bin_size_m: 1, gimbal_scan: {enabled: true, mode: 'qd4310',
                            live_registration: {state: 'provisional'}, points: [points[i]],
                            intensity_ppi: {generation: 'orientation-' + i, oldest_seq: 1, latest_seq: 1,
                                spokes: [{seq: 1, yaw_deg: yaw, range_profile: profile, range_profile_bin_size_m: 1}]}}};
                    selector.value = 'points';
                    labels.length = 0;
                    renderRadarFrame(frame);
                    const pointLabel = labels.join(' ');
                    const position = mapToCanvas360(points[i].x, points[i].y);
                    const direction = Math.hypot(position.px - cx, position.py - cy);
                    const dx = (position.px - cx) / direction, dy = (position.py - cy) / direction;
                    selector.value = 'intensity';
                    labels.length = 0;
                    intensityPpiState.lastRenderAt = -Infinity; // Isolate orientation from the 100 ms paint throttle.
                    renderRadarFrame(frame);
                    return {sameSide: hasTick(dx, dy), oppositeSide: hasTick(-dx, -dy),
                        pointLabel, intensityLabel: labels.join(' '), sourceYaw: intensityPpiState.spokes[0].yaw_deg};
                });
                labels.length = 0;
                renderRadarFrame({frame_num: 5, points: [], range_profile: profile,
                    gimbal_scan: {enabled: true, mode: 'qd4310', live_registration: {state: 'provisional'},
                        intensity_ppi: {generation: 'orientation-empty', oldest_seq: 1, latest_seq: 0, spokes: []}}});
                const missing = labels.join(' ');
                selector.value = 'points';
                labels.length = 0;
                renderRadarFrame({frame_num: 6, points: []});
                return {matches, missing, raw: labels.join(' ')};
            }""", [angles, points])
            self.assertEqual([row['sameSide'] for row in result['matches']], [True] * 4)
            self.assertFalse(any(row['oppositeSide'] for row in result['matches']))
            self.assertEqual([row['sourceYaw'] for row in result['matches']], angles)
            for row in result['matches']:
                self.assertIn('上=设定前向', row['pointLabel'])
                self.assertIn('上=设定前向', row['intensityLabel'])
            self.assertIn('无可靠配准方位', result['missing'])
            self.assertIn('雷达自身坐标', result['raw'])
            self.assertNotIn('设定前向', result['raw'])
            browser.close()

    def test_ppi_display_range_zooms_point_cloud_without_replaying_frame_or_changing_cfg(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            selector = page.locator('#ppiDisplayRangeSelect')
            self.assertEqual(selector.count(), 1, 'PPI needs a display-only range selector')
            self.assertEqual(selector.locator('option').evaluate_all('nodes => nodes.map(n => n.value)'),
                             ['auto', '15', '30', '50', '100', '200'])
            page.evaluate("""() => {
                const cfg = 'cfarFovCfg -1 0 0 200';
                document.getElementById('configEditor').value = cfg;
                parseCfgToForm(cfg);
                window.rangeSwitchRequests = [];
                ws = {readyState: WebSocket.OPEN, send: value => rangeSwitchRequests.push(value)};
                renderRadarFrame({frame_num: 12, range_profile: [],
                    points: [{x: 3, y: 7, z: 0, v: 0.7, snr: 25},
                             {x: 12, y: 12, z: 0, v: 0.7, snr: 25}]});
                occupancyGrid[23] = 6;
                window.savedTrails = pointTrails;
                window.savedPoints = JSON.stringify(latestCalibrationRadarFrame.points);
                window.oldPointPixel = mapToCanvas360(3, 7);
            }""")
            selector.select_option('15')
            result = page.evaluate("""() => {
                const pixel = (x, y) => {
                    const pos = mapToCanvas360(x, y);
                    return [...ctx.getImageData(Math.round(pos.px), Math.round(pos.py), 1, 1).data];
                };
                return {zoom: mapToCanvas360(3, 7).px - oldPointPixel.px,
                    near: pixel(3, 7), outside: pixel(12, 12), cfgRange: radarRangeY,
                    cfgInput: document.getElementById('f_fovRange').value,
                    submittedCfg: getConfigContentForSubmit(),
                    mapCell: occupancyGrid[23], sameTrails: pointTrails === savedTrails,
                    sameSourcePoints: JSON.stringify(latestCalibrationRadarFrame.points) === savedPoints,
                    requests: rangeSwitchRequests};
            }""")
            self.assertGreater(result['zoom'], 60)
            self.assertGreater(max(result['near'][:3]), 100, result)
            self.assertLess(max(result['outside'][:3]), 30, result)
            self.assertEqual(result['cfgRange'], 200)
            self.assertEqual(result['cfgInput'], '200')
            self.assertEqual(result['submittedCfg'], 'cfarFovCfg -1 0 0 200')
            self.assertEqual(result['mapCell'], 6)
            self.assertTrue(result['sameTrails'])
            self.assertTrue(result['sameSourcePoints'])
            self.assertEqual(result['requests'], [])
            selector.select_option('auto')
            self.assertAlmostEqual(page.evaluate('mapToCanvas360(3, 7).px - oldPointPixel.px'), 0)
            browser.close()

    def test_ppi_display_range_zooms_metric_tlv2_but_keeps_uncalibrated_bins(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            selector = page.locator('#ppiDisplayRangeSelect')
            self.assertEqual(selector.count(), 1, 'PPI needs a display-only range selector')
            page.select_option('#ppiViewSelect', 'intensity')
            page.evaluate("""() => {
                parseCfgToForm('cfarFovCfg -1 0 0 200');
                ctx.fillText = new Proxy(ctx.fillText, {apply(fn, receiver, args) {
                    if (/^(?:[0-9.]+m|[0-9]+ bin)$/.test(args[0])) window.axisLabel = args[0];
                    return Reflect.apply(fn, receiver, args);
                }});
                window.testIntensityFrame = (generation, binSize) => {
                    const profile = Array(81).fill(100);
                    profile[12] = 900;
                    Object.freeze(profile);
                    renderRadarFrame({frame_num: 24, points: [], range_profile: profile,
                        range_profile_bin_size_m: binSize, gimbal_scan: {enabled: true,
                        intensity_ppi: {generation, oldest_seq: 1, latest_seq: 1, spokes: [
                            {seq: 1, yaw_deg: 90, range_profile: profile, range_profile_bin_size_m: binSize}
                        ]}}});
                };
                testIntensityFrame('metric-range', 1);
                window.savedSpokes = intensityPpiState.spokes;
                window.savedRangeProfile = rangeProfileCanvas.toDataURL();
            }""")
            self.assertEqual(page.evaluate('window.axisLabel'), '200.0m')
            selector.select_option('15')
            self.assertEqual(page.evaluate('window.axisLabel'), '15.0m')
            self.assertTrue(page.evaluate('intensityPpiState.spokes === savedSpokes'))
            self.assertTrue(page.evaluate('rangeProfileCanvas.toDataURL() === savedRangeProfile'))
            self.assertEqual(page.evaluate('lastRangeProfile.length'), 81)
            page.evaluate("testIntensityFrame('uncalibrated-range', null)")
            self.assertEqual(page.evaluate('window.axisLabel'), '80 bin')
            page.evaluate('window.savedUncalibratedProfile = rangeProfileCanvas.toDataURL()')
            selector.select_option('30')
            self.assertEqual(page.evaluate('window.axisLabel'), '80 bin')
            self.assertTrue(page.evaluate('rangeProfileCanvas.toDataURL() === savedUncalibratedProfile'))
            browser.close()

    def test_intensity_ppi_accepts_compact_and_legacy_profiles_and_rejects_invalid_bins(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            result = page.evaluate("""() => {
                const encode = profile => btoa(profile.map(v => String.fromCharCode(v & 255, v >> 8)).join(''));
                const add = (seq, fields) => ingestIntensityPpi({generation:'compact-test', oldest_seq:1,
                    spokes:[{seq, yaw_deg:seq, range_profile_bin_size_m:0.1, ...fields}]});
                add(1, {profile_u16le:encode([0, 256, 65535])});
                add(2, {range_profile:[65535, 0, 256]});
                const accepted = intensityPpiState.spokes.map(({seq, range_profile}) =>
                    [seq, range_profile instanceof Uint16Array, Array.from(range_profile)]);
                const invalid = ['%%%%', 'AAAA' + String.fromCharCode(10) + 'AA==', 'AAAAAA', 'AAAAA===',
                    btoa('abc'), encode([1]), encode(Array(2049).fill(1)), 123];
                const compactRejected = invalid.map((profile_u16le, i) => !add(i + 3, {profile_u16le}));
                const invalidArrays = [[1, 65536], [1, -1], [1, 1.5], [1, true], [1, '2'],
                    [1], Array(2049).fill(1)];
                const legacyRejected = invalidArrays.map((range_profile, i) => !add(i + 20, {range_profile}));
                const max = encode(Array(2048).fill(65535));
                return {accepted, compactRejected, legacyRejected,
                    decodedMax:decodeProfileU16Le(max).length, badPadding:decodeProfileU16Le('AB=='),
                    count:intensityPpiState.spokes.length};
            }""")
            self.assertEqual(result["accepted"], [[1, True, [0, 256, 65535]], [2, False, [65535, 0, 256]]])
            self.assertTrue(all(result["compactRejected"]), result)
            self.assertTrue(all(result["legacyRejected"]), result)
            self.assertIsNone(result["badPadding"])
            self.assertEqual((result["decodedMax"], result["count"]), (2048, 2))
            browser.close()

    def test_ppi_polar_lut_retains_gap_blind_zone_and_reuses_geometry_at_full_load(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            result = page.evaluate("""() => {
                canvas.width = 1024;
                canvas.height = 512;
                const profile = new Uint16Array(512).fill(100);
                profile.fill(50000, 78, 84);
                profile.fill(50000, 240, 256);
                const spokes = Array.from({length:1024}, (_, i) =>
                    ({yaw_deg:i * 300 / 1023, range_profile:profile}));
                const options = {threshold:0, brightness:1, adaptive:false};
                const sample = (bearing, bin, layer = null) => {
                    const angle = bearing * Math.PI / 180;
                    const r = Math.min(canvas.width, canvas.height) * 0.46 * bin / 511;
                    const x = Math.floor(canvas.width / 2 + r * Math.sin(angle));
                    const y = Math.floor(canvas.height / 2 - r * Math.cos(angle));
                    const target = layer?.layerCtx ?? ctx;
                    return Array.from(target.getImageData(x - (layer?.boxX ?? 0), y - (layer?.boxY ?? 0), 1, 1).data);
                };
                const stats = window.intensityPpiRendererStats;
                const paint = (blind = 12) => paintIntensityPpi(spokes, 1, 511, blind, options);
                const before = stats?.lutBuilds;
                drawGrid360(511, 'm', '', true, PPI_FORWARD_REFERENCE);
                const gridGap = sample(30, 245);
                paint();
                const first = {builds:stats?.lutBuilds, echo:sample(359, 245), gap:sample(30, 245),
                    innerEcho:sample(359, 80), insideBlind:sample(50, 9),
                    transparentGap:sample(30, 245, getIntensityPpiPolarLut(canvas.width, canvas.height))};
                const timings = [];
                const builds = [];
                for (let i = 0; i < 3; i++) {
                    paint();
                    timings.push(stats?.lastRenderMs);
                    builds.push(stats?.lutBuilds);
                }
                ppiRotationDeg = 90;
                paint();
                const rotated = {builds:stats?.lutBuilds, echo:sample(89, 245), gap:sample(120, 245)};
                canvas.width += 2;
                paint();
                const resized = stats?.lutBuilds;
                ppiRotationDeg = 0;
                paint(100);
                const maskedEcho = sample(359, 80);
                return {before, first, rotated, resized, maskedEcho, gridGap, timings, builds, renderer:stats?.renderer,
                    readOnly:stats && Object.isFrozen(stats)};
            }""")
            self.assertEqual(result.get("renderer"), "polar_lut_imagedata", result)
            self.assertTrue(result["readOnly"])
            self.assertEqual(result["first"]["builds"], result["before"] + 1)
            self.assertEqual(result["builds"], [result["first"]["builds"]] * 3)
            self.assertEqual(result["rotated"]["builds"], result["first"]["builds"])
            self.assertEqual(result["resized"], result["rotated"]["builds"] + 1)
            self.assertGreater(result["first"]["echo"][1], 200)
            self.assertEqual(result["first"]["gap"], result["gridGap"])
            self.assertEqual(result["first"]["transparentGap"], [0, 0, 0, 0])
            self.assertGreater(result["rotated"]["echo"][1], 200)
            self.assertLess(result["rotated"]["gap"][1], 90)
            self.assertEqual(result["first"]["insideBlind"], [8, 12, 20, 255])
            self.assertGreater(result["first"]["innerEcho"][1], 200)
            self.assertLess(result["maskedEcho"][1], 90)
            self.assertTrue(all(0 < ms < 500 for ms in result["timings"]), result)
            browser.close()

    def test_ppi_wide_range_preserves_peaks_in_both_bins_without_changing_range_profile(self):
        from range_profile_axis import range_profile_bin_size_m

        bin_size = range_profile_bin_size_m(
            'profileCfg 0 77 186 7 57.14 0 0 4 1 656 13349 0 0 158', 512)
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            result = page.evaluate("""(binSize) => {
                document.getElementById('ppiViewSelect').value = 'intensity';
                document.getElementById('ppiContrastMode').value = 'raw';
                document.getElementById('ppiDisplayRangeSelect').value = '200';
                document.getElementById('blindZoneInput').value = '0.50';
                document.getElementById('ppiDisplayThresholdInput').value = '0';
                document.getElementById('ppiDisplayBrightnessInput').value = '100';
                const {firstBin, step} = intensityPpiBinWindow(512, binSize, 200, 0.5);
                const r = Math.min(canvas.width, canvas.height) * 0.46;
                const cx = canvas.width / 2, cy = canvas.height / 2;
                const sample = (bin, angle = 0) => {
                    const theta = angle * Math.PI / 180;
                    const px = r * bin * binSize / 200;
                    return ctx.getImageData(Math.round(cx + Math.sin(theta) * px),
                        Math.round(cy - Math.cos(theta) * px), 1, 1).data[1];
                };
                const run = (peakBin, adaptive) => {
                    const spokes = Array.from({length: adaptive ? 9 : 1}, (_, i) => {
                        const profile = Array(512).fill(100);
                        // A stronger but shared peak in the other bin must not erase the nearby residual.
                        if (adaptive) profile[320] = 6000;
                        if (i === 0) profile[peakBin] = 5000;
                        Object.freeze(profile);
                        return {seq:i + 1, yaw_deg:-i * 2, range_profile:profile, range_profile_bin_size_m:binSize};
                    });
                    document.getElementById('ppiContrastMode').value = adaptive ? 'adaptive' : 'raw';
                    const raw = spokes[0].range_profile;
                    renderRadarFrame({frame_num:peakBin, points:[], range_profile:raw,
                        range_profile_bin_size_m:binSize, gimbal_scan:{enabled:true, mode:'qd4310',
                            intensity_ppi:{generation:`${peakBin}-${adaptive}`, oldest_seq:1,
                                latest_seq:spokes.length, spokes}}});
                    const chart = rangeProfileCanvas.toDataURL();
                    redrawPpiDisplay();
                    return {echo:sample(peakBin), other:sample(peakBin, 8), unobserved:sample(peakBin, 180),
                        rawUnchanged:lastRangeProfile === raw && raw[peakBin] === 5000 &&
                            rangeProfileCanvas.toDataURL() === chart};
                };
                return {firstBin, step, kept:run(320,false), skipped:run(321,false), adaptive:run(321,true)};
            }""", bin_size)
            self.assertEqual((result["firstBin"], result["step"]), (2, 2))
            for case in ("kept", "skipped", "adaptive"):
                with self.subTest(case=case):
                    self.assertGreater(result[case]["echo"], 120, result)
                    self.assertLess(result[case]["unobserved"], 90, result)
                    self.assertTrue(result[case]["rawUnchanged"], result)
            self.assertLess(result["adaptive"]["other"], 90, result)
            browser.close()

    def test_ppi_historical_wide_range_preserves_a_single_bin_echo(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            page.select_option('#ppiDisplayRangeSelect', '200')
            page.select_option('#ppiContrastMode', 'raw')
            result = page.evaluate("""() => {
                document.getElementById('ppiDisplayThresholdInput').value = '0';
                document.getElementById('ppiDisplayBrightnessInput').value = '100';
                const binSize = 0.48851678733422854;
                const profile = Array(512).fill(100);
                profile[320] = 5000; // Historical view starts at bin 1, so this bin was skipped.
                const encoded = btoa(profile.map(x => String.fromCharCode(x & 255, x >> 8)).join(''));
                const frame = {record_index:4, frame_num:100, tlv_types:[2],
                    historical_intensity:{selected_status:'registered', selected_profile_u16le:encoded,
                        bin_size_m:binSize, spokes:[{yaw_deg:0, frame_num:100, record_index:4, profile_u16le:encoded}]}};
                renderHistoricalIntensityPpi(frame);
                const x = canvas.width / 2;
                const y = canvas.height / 2 - Math.min(canvas.width, canvas.height) * 0.46 * binSize * 320 / 200;
                return {echo:ctx.getImageData(x, Math.round(y), 1, 1).data[1],
                    raw:lastRangeProfile[320], frame:historicalGapView.frame.frame_num};
            }""")
            self.assertGreater(result["echo"], 120, result)
            self.assertEqual((result["raw"], result["frame"]), (5000, 100))
            browser.close()

    def test_live_intensity_ppi_updates_current_radar_frame_label(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            labels = page.evaluate("""() => {
                const frame = number => ({frame_num:number, points:[], range_profile:[],
                    gimbal_scan:{enabled:true,mode:'qd4310',points:[],
                        live_registration:{state:'provisional'},intensity_ppi:{
                            generation:'frame-label-test',oldest_seq:1,latest_seq:0,spokes:[]}}});
                renderRadarFrame(frame(71));
                const first = document.getElementById('frameDisplay').textContent;
                renderRadarFrame(frame(72));
                return [first, document.getElementById('frameDisplay').textContent];
            }""")
            self.assertIn('#71', labels[0])
            self.assertIn('#72', labels[1])
            browser.close()

    def test_ppi_labels_experimental_clock_as_not_rf_time(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            text = page.evaluate("""() => {
                renderIntensityPpiFrame({gimbal_scan:{live_registration:{
                    time_basis:'frame_counter_x_cfg_period_estimate_only',
                    experimental_frame_period_ms:10,
                    coverage:{phase:'collecting',valid_spokes:0,unique_azimuths:0}}}}, true);
                return document.getElementById('ppiCoverageStatus').textContent;
            }""")
            self.assertIn('试验时标：帧号 × CFG 周期 10 ms（非 RF 时间）', text)
            browser.close()

    def test_ppi_retains_latest_map_reset_evidence_after_recovery(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            text = page.evaluate("""() => {
                renderIntensityPpiFrame({gimbal_scan:{live_registration:{
                    discontinuity_reason:null, map_reset_count:2,
                    last_map_reset:{reason:'frame_clock_reset',trigger_frame_num:42,host_monotonic_s:5},
                    coverage:{phase:'rolling',valid_spokes:200,unique_azimuths:200}}}}, true);
                return document.getElementById('ppiCoverageStatus').textContent;
            }""")
            self.assertIn('整图重置 2 次', text)
            self.assertIn('frame_clock_reset', text)
            self.assertIn('触发帧 #42', text)
            browser.close()

    def test_ppi_gap_text_names_boundary_and_evidence_frames(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            text = page.evaluate("""() => {
                renderIntensityPpiFrame({gimbal_scan:{live_registration:{
                    coverage:{phase:'rolling',valid_spokes:58,unique_azimuths:58,
                        max_gap_deg:18,capacity_limited:false},
                    latest_complete_turn:{valid_tlv2_spokes:58,max_gap_deg:18,
                        max_gap_start_deg:51,max_gap_end_deg:69,
                        first_frame_num:1,last_frame_num:60,
                        max_gap_start_frame_num:9,max_gap_end_frame_num:12,
                        max_gap_evidence:{raw_missing_frame_numbers:[10],
                            tlv2_missing_frame_numbers:[11],
                            registration_rejected_frames:[],classification:'undetermined'},
                        raw_frame_missing:1,tlv2_missing:1,registration_rejected:{}},
                    rejected_frames:{}}}},true);
                return document.getElementById('ppiCoverageStatus').textContent;
            }""")
            self.assertIn('309.00°→291.00°', text)
            self.assertIn('端点帧 9→12', text)
            self.assertIn('原始缺帧 10', text)
            self.assertIn('TLV2缺失 11', text)
            self.assertIn('未判定', text)
            browser.close()

    def test_ppi_coverage_labels_and_dark_observation_ticks(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            self.assertFalse(page.locator('#ppiCoverageStatus').is_visible())
            page.select_option('#ppiViewSelect', 'intensity')
            self.assertTrue(page.locator('#ppiCoverageStatus').is_visible())
            result = page.evaluate("""() => {
                const profile = Array(80).fill(100);
                intensityPpiState.spokes = [10, 12].map((yaw_deg,seq)=>
                    ({yaw_deg,seq,axisM:0.1,range_profile:profile}));
                renderIntensityPpiFrame({range_profile:profile, gimbal_scan:{
                    live_registration:{coverage:{phase:'collecting', valid_spokes:2,
                        unique_azimuths:2, max_gap_deg:358, capacity_limited:true},
                        rejected_frames:{sample_gap:3,non_monotonic_sample:1}}}},true);
                const text = document.getElementById('ppiCoverageStatus').textContent;
                const title = document.getElementById('ppiCoverageStatus').title;
                const radius = Math.min(canvas.width,canvas.height)*0.46;
                const pixel = a => {
                    const t=(a-90)*Math.PI/180, r=radius+5;
                    const p=ctx.getImageData(Math.round(canvas.width/2+r*Math.cos(t)),
                        Math.round(canvas.height/2+r*Math.sin(t)),1,1).data;
                    return p[2];
                };
                const observed=pixel(350), missing=pixel(10);
                renderIntensityPpiFrame({},true);
                return {text,title,observed,missing,
                    unavailable:document.getElementById('ppiCoverageStatus').textContent};
            }""")
            self.assertIn('首圈采集中', result['text'])
            self.assertIn('358.00°', result['text'])
            self.assertIn('累计拒绝事件 4', result['text'])
            self.assertIn('容量截断', result['text'])
            self.assertIn('sample_gap:3', result['title'])
            self.assertGreater(result['observed'], result['missing'] + 70)
            self.assertIn('诊断未提供', result['unavailable'])
            browser.close()

    def test_ppi_labels_latest_complete_turn_separately_from_rolling_window(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            text = page.evaluate("""() => {
                renderIntensityPpiFrame({gimbal_scan:{live_registration:{
                    coverage:{phase:'rolling',valid_spokes:120,unique_azimuths:120,
                        max_gap_deg:11,capacity_limited:false},
                    latest_complete_turn:{valid_tlv2_spokes:150,max_gap_deg:8.05,
                        max_gap_start_deg:353.82,max_gap_end_deg:1.87,
                        raw_frame_missing:0,tlv2_missing:2,
                        registration_rejected:{angular_span:3}},
                    rejected_frames:{angular_span:17}}}},true);
                return document.getElementById('ppiCoverageStatus').textContent;
            }""")
            self.assertIn('最近完整圈', text)
            self.assertIn('150', text)
            self.assertIn('8.05° (6.18°→358.13°)', text)
            self.assertIn('原始缺帧 0', text)
            self.assertIn('TLV2缺失 2', text)
            self.assertIn('配准拒绝 3', text)
            self.assertIn('滚动窗口', text)
            self.assertIn('累计拒绝事件 17', text)
            browser.close()

    def test_ppi_sector_bounds_preserve_missing_angles_and_wrap(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            result = page.evaluate("""() => {
                const cells = angles => buildIntensityPpiCells(angles.map((yaw_deg, seq) =>
                    ({yaw_deg, seq, range_profile: [seq]})));
                const width = c => c.end_deg - c.start_deg;
                return {
                    rings: [200, 400].map(n => cells(Array.from({length:n}, (_,i)=>i*360/n))
                        .reduce((sum,c)=>sum+width(c),0)),
                    gap: cells([0,1.8,3.6,14.4,16.2]).map(c=>[c.start_deg,c.end_deg]),
                    wrap: cells([358.2,0,1.8]).map(c=>[c.start_deg,c.end_deg]),
                    reverse: cells([16.2,14.4,3.6,1.8,0]).map(c=>[c.start_deg,c.end_deg]),
                    sparse: cells([0,18,36]).map(width),
                    single: cells([90]).map(width),
                    duplicate: cells([0,0,1.8]).map(c=>c.spoke.seq),
                    empty: cells([]),
                };
            }""")
            for width in result["rings"]:
                self.assertAlmostEqual(width, 360)
            self.assertAlmostEqual(result["gap"][2][1], 4.5)
            self.assertAlmostEqual(result["gap"][3][0], 13.5)
            for forward, reverse in zip(result["gap"], result["reverse"]):
                for a, b in zip(forward, reverse):
                    self.assertAlmostEqual(a, b)
            self.assertAlmostEqual(result["wrap"][0][0], -0.9)
            self.assertAlmostEqual(result["wrap"][-1][1], 359.1)
            self.assertTrue(all(0 < w <= 6 for w in result["sparse"]))
            self.assertTrue(0 < result["single"][0] <= 1)
            self.assertEqual(result["duplicate"], [1, 2])
            self.assertEqual(result["empty"], [])
            browser.close()

    def test_ppi_sector_pixels_widen_outward_without_painting_big_gap(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width":1440,"height":900})
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            result = page.evaluate("""() => {
                document.getElementById('f_fovRange').value = '8';
                document.getElementById('blindZoneInput').value = '0';
                document.getElementById('ppiContrastMode').value = 'raw';
                document.getElementById('ppiDisplayThresholdInput').value = '0';
                document.getElementById('ppiDisplayBrightnessInput').value = '100';
                // Equal bright bins from 1 to 7 m, surrounded by dark background bins.
                const profile = Array.from({length:161},(_,i)=>i>=20&&i<=140?900:100);
                intensityPpiState.spokes = [0,6,12,30,36].map((yaw_deg,seq)=>
                    ({seq,yaw_deg,axisM:0.05,range_profile:profile}));
                renderIntensityPpiFrame({range_profile:profile,range_profile_bin_size_m:0.05},true);
                const cx=canvas.width/2, cy=canvas.height/2;
                const radius=Math.min(canvas.width,canvas.height)*0.46;
                const pixel=(r,a)=>{
                    const t=a*Math.PI/180;
                    const p=ctx.getImageData(Math.round(cx+r*Math.sin(t)),
                        Math.round(cy-r*Math.cos(t)),1,1).data;
                    return p[1]-p[0];
                };
                const width=r=>{
                    let n=0;
                    for(let x=0;x<=30;x++){
                        const p=ctx.getImageData(Math.round(cx+x),Math.round(cy-r),1,1).data;
                        if(p[1]-p[0]>80)n++; else break;
                    }
                    return n;
                };
                return {inner:width(radius*0.25),outer:width(radius*0.75),
                    cell:pixel(radius*0.7,-1.5),gap:pixel(radius*0.7,-21)};
            }""")
            self.assertGreater(result["outer"], result["inner"] * 1.7, result)
            self.assertGreater(result["cell"], 80, result)
            self.assertLess(result["gap"], 60, result)
            browser.close()

    def test_intensity_ppi_keeps_latest_1024_measured_spokes(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            observed = page.evaluate("""() => {
                const spokes = Array.from({length: 1025}, (_, index) => ({
                    seq: index + 1, yaw_deg: index * 0.25,
                    range_profile: [100, 200, 300], range_profile_bin_size_m: 0.05,
                }));
                let start = 0;
                return [400, 600, 1024, 1025].map(end => {
                    ingestIntensityPpi({generation: 'capacity-test', oldest_seq: 1, spokes: spokes.slice(start, end)});
                    start = end;
                    return intensityPpiState.spokes.map(spoke => spoke.seq);
                });
            }""")
            browser.close()
        for count, sequences in zip((400, 600, 1024, 1025), observed, strict=True):
            with self.subTest(spokes=count):
                self.assertEqual(sequences, list(range(max(1, count - 1023), count + 1)))

    def test_adaptive_ppi_contrast_separates_local_echo_from_range_pedestal(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const spokes = Array.from({length: 32}, (_, angle) => ({
                    range_profile: Array.from({length: 32}, (_, bin) =>
                        500 + bin * 20 + (angle % 3) * 2),
                }));
                spokes[5].range_profile[10] += 300;
                const enhanced = buildIntensityPpiContrastModel(spokes, 1, 31, 1, true);
                const raw = buildIntensityPpiContrastModel(spokes, 1, 31, 1, false);
                return {
                    target: ppiIntensityNormalized(spokes[5].range_profile[10], 10, enhanced),
                    background: ppiIntensityNormalized(spokes[6].range_profile[10], 10, enhanced),
                    rawBackground: ppiIntensityNormalized(spokes[6].range_profile[10], 10, raw),
                    original: spokes[5].range_profile[10],
                };
            }""")
            self.assertGreater(result["target"], 0.8, result)
            self.assertLess(result["background"], 0.1, result)
            self.assertGreater(result["rawBackground"], result["background"] + 0.15, result)
            self.assertEqual(result["original"], 1004)
            browser.close()

    def test_ppi_issue1_live_intensity_respects_metre_blind_zone(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                document.getElementById('ppiViewSelect').value = 'intensity';
                document.getElementById('f_fovRange').value = '3.5';
                document.getElementById('blindZoneInput').value = '0.5';
                const profile = Array(100).fill(100);
                for (let i = 2; i <= 7; i++) profile[i] = 900;
                for (let i = 52; i <= 61; i++) profile[i] = 900;
                const frame = (spokes) => ({frame_num: 1, points: [],
                    range_profile: profile, range_profile_bin_size_m: 0.05,
                    gimbal_scan: {enabled: true, mode: 'qd4310', points: [],
                        live_registration: {state: 'provisional'}, intensity_ppi: {
                            generation: 'test', oldest_seq: 1, latest_seq: 1, spokes}}});
                // A registered yaw of +90° appears to the left of forward.
                const green = (offset) => {
                    const data = ctx.getImageData(canvas.width / 2 - offset - 2,
                        canvas.height / 2 - 2, 5, 5).data;
                    let sum = 0;
                    for (let i = 1; i < data.length; i += 4) sum += data[i];
                    return sum;
                };
                renderRadarFrame(frame([]));
                const nearBefore = green(20), farBefore = green(289);
                renderRadarFrame(frame([{seq: 1, yaw_deg: 90,
                    range_profile: profile, range_profile_bin_size_m: 0.05}]));
                return {nearGain: green(20) - nearBefore,
                    farGain: green(289) - farBefore};
            }""")
            self.assertLess(abs(result["nearGain"]), 50, result)
            self.assertGreater(result["farGain"], 50, result)
            browser.close()

    def test_ppi_issue2_display_threshold_and_brightness_are_adjustable(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const threshold = document.getElementById('ppiDisplayThresholdInput');
                const brightness = document.getElementById('ppiDisplayBrightnessInput');
                if (!threshold || !brightness) return {missingControls: true};
                document.getElementById('ppiViewSelect').value = 'intensity';
                document.getElementById('f_fovRange').value = '3.5';
                const profile = Array(100).fill(100);
                for (let i = 52; i <= 61; i++) profile[i] = 900;
                const frame = {frame_num: 1, points: [], range_profile: profile,
                    range_profile_bin_size_m: 0.05, gimbal_scan: {enabled: true,
                        mode: 'qd4310', points: [], live_registration: {state: 'provisional'},
                        intensity_ppi: {generation: 'test', oldest_seq: 1, latest_seq: 1,
                            spokes: [{seq: 1, yaw_deg: 90, range_profile: profile,
                                range_profile_bin_size_m: 0.05}]}}};
                const green = () => {
                    const data = ctx.getImageData(canvas.width / 2 - 289 - 2,
                        canvas.height / 2 - 2, 5, 5).data;
                    let sum = 0;
                    for (let i = 1; i < data.length; i += 4) sum += data[i];
                    return sum;
                };
                threshold.value = '0'; brightness.value = '100';
                renderRadarFrame(frame);
                const bright = green();
                threshold.value = '90'; brightness.value = '25';
                renderIntensityPpiFrame(frame, true);
                return {missingControls: false, bright, dimmed: green(),
                    rawUnchanged: profile[55] === 900};
            }""")
            self.assertFalse(result["missingControls"], result)
            self.assertTrue(result["rawUnchanged"], result)
            self.assertLess(result["dimmed"], result["bright"] - 100, result)
            browser.close()

    def test_ppi_issue3_controls_do_not_cover_radar_canvas(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const toolbar = document.querySelector('.ppi-view-toolbar').getBoundingClientRect();
                const radar = document.getElementById('radarCanvas').getBoundingClientRect();
                return {toolbarBottom: toolbar.bottom, canvasTop: radar.top,
                    overlaps: toolbar.left < radar.right && toolbar.right > radar.left &&
                        toolbar.top < radar.bottom && toolbar.bottom > radar.top};
            }""")
            self.assertFalse(result["overlaps"], result)
            browser.close()

    def test_polar_dsp_matches_python_with_wrapped_and_missing_azimuths(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            counts = [0, 512, 3247, 5120, 7743]
            angles = [0, .1, .2, 40, 40.1, 359.8, 359.9]
            grid = [[40 + (row * 13 + bin * 3) % 7 for bin in range(18)] for row in range(len(angles))]
            grid[0][8] = 72
            grid[0][0] = 1000
            mask = [[(row + bin) % 8 != 1 for bin in range(18)] for row in range(len(angles))]
            config = dict(guardRange=1, trainRange=2, guardAzimuth=0, trainAzimuth=2,
                          minValidRefs=9, thresholdDb=9.5)
            result = page.evaluate("""({counts, angles, grid, mask, config}) => {
                if (typeof computePolarOsCfar !== 'function') return {missing: true};
                const db = counts.map(count => q9CountsToRelativeDb(count, {
                    qBits: 8, numVirtualAntennas: 2, offsetDb: -1.25}));
                const results = [true, false].map(wrapAzimuth => {
                    const cfar = computePolarOsCfar(grid, {...config, wrapAzimuth},
                        {azimuthDeg:angles, maxAzimuthGapDeg:0.1, validMask:mask});
                    return JSON.parse(JSON.stringify(cfar, (_, value) =>
                        ArrayBuffer.isView(value) ? Array.from(value) : value));
                });
                return {db, dbPerCount:TI_Q9_DB_PER_COUNT, results,
                    window:db.map(value => applyFixedDbWindow(value))};
            }""", dict(counts=counts, angles=angles, grid=grid, mask=mask, config=config))
            browser.close()
        self.assertFalse(result.get('missing'), 'The page needs the P2.2 polar DSP functions')
        import numpy as np
        from polar_intensity_dsp import (TI_Q9_DB_PER_COUNT, OsCfarConfig, apply_fixed_db_window,
                                         polar_os_cfar_2d, q9_counts_to_relative_db)

        db = q9_counts_to_relative_db(counts, q_bits=8, num_virtual_antennas=2, offset_db=-1.25)
        self.assertAlmostEqual(result['dbPerCount'], TI_Q9_DB_PER_COUNT)
        self.assertTrue(np.allclose(result['db'], db, rtol=0, atol=1e-10), result['db'])
        self.assertTrue(np.allclose(result['window'], apply_fixed_db_window(db), rtol=0, atol=1e-10), result['window'])
        for wrap, js in zip((True, False), result['results'], strict=True):
            py = polar_os_cfar_2d(grid, OsCfarConfig(guard_range=1, train_range=2, guard_azimuth=0,
                                      train_azimuth=2, min_valid_refs=9, threshold_db=9.5, wrap_azimuth=wrap),
                                  azimuth_deg=angles, max_azimuth_gap_deg=.1, valid_mask=mask)
            for name, expected in [('noiseFloorDb', py.noise_floor_db), ('thresholdDbMap', py.threshold_db_map),
                                   ('marginDb', py.margin_db), ('detections', py.detections), ('refCount', py.ref_count)]:
                actual = np.asarray(js[name], dtype=float)
                self.assertEqual(actual.shape, expected.shape, name)
                self.assertTrue(np.allclose(actual, expected, rtol=0, atol=1e-10, equal_nan=True), name)

    def test_fixed_db_ppi_and_cfar_preserve_live_samples_and_gaps(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={'width': 1440, 'height': 900})
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            result = page.evaluate("""() => {
                const row = document.querySelector('.ppi-dsp-row');
                if (!row) return {missing: true};
                const control = id => document.getElementById(id);
                const set = (id, value, event = 'change') => {
                    control(id).value = value;
                    control(id).dispatchEvent(new Event(event));
                };
                const hiddenInPoints = getComputedStyle(row).display === 'none';
                set('ppiViewSelect', 'intensity');
                set('ppiContrastMode', 'fixed_db');
                set('ppiDisplayRangeSelect', '15');
                set('ppiDisplayThresholdInput', 0, 'input');
                set('blindZoneInput', 2);
                const sample = (yaw, bin) => {
                    const lut = getIntensityPpiPolarLut(canvas.width, canvas.height);
                    const angle = yawToPpiBearing(yaw) * Math.PI / 180;
                    const r = Math.min(canvas.width, canvas.height) * 0.46 * bin / 60;
                    const x = Math.floor(canvas.width / 2 + r * Math.sin(angle)) - lut.boxX;
                    const y = Math.floor(canvas.height / 2 - r * Math.cos(angle)) - lut.boxY;
                    return Array.from(lut.layerCtx.getImageData(x, y, 1, 1).data);
                };
                const run = remotePeak => {
                    const yaw = [...Array.from({length:21}, (_, i) => i * 2),
                        ...Array.from({length:11}, (_, i) => 100 + i * 2)];
                    const spokes = yaw.map((yaw_deg, i) => {
                        const raw = Array(96).fill(3400);
                        raw[4] = 64000;
                        if (yaw_deg === 20) raw[24] = 4600;
                        if (yaw_deg === 30) raw[34] = 5500;
                        if (yaw_deg === 110) raw[24] = remotePeak;
                        return {yaw_deg, seq:i + 1, range_profile:Object.freeze(raw), range_profile_bin_size_m:.25};
                    });
                    const raw = spokes[10].range_profile;
                    renderRadarFrame({frame_num:remotePeak, points:[], range_profile:raw,
                        range_profile_bin_size_m:.25, gimbal_scan:{enabled:true, mode:'qd4310',
                            intensity_ppi:{generation:String(remotePeak), oldest_seq:1, latest_seq:spokes.length, spokes}}});
                    return raw;
                };
                run(3400);
                const weakBefore = sample(20, 24);
                const raw = run(64000);
                const weakAfter = sample(20, 24);
                const initialStatus = control('intensityPpiStatus').textContent;
                const toolbar = row.closest('.ppi-view-toolbar').getBoundingClientRect();
                const controlsAboveCanvas = toolbar.bottom <= canvas.getBoundingClientRect().top;
                const chart = rangeProfileCanvas.toDataURL();
                const toggle = control('ppiCfarOverlayToggle');
                const offByDefault = !toggle.checked;
                toggle.click();
                const overlayStatus = control('intensityPpiStatus').textContent;
                const yellow = sample(20, 24), red = sample(30, 34);
                const gap = sample(65, 24), blind = sample(20, 4);
                set('ppiCfarThresholdDbInput', 24, 'input');
                const filtered = sample(20, 24);
                toggle.click();
                set('ppiDbFloorInput', 60, 'input');
                const floor = sample(20, 24);
                set('ppiDbFloorInput', 35, 'input');
                set('ppiDbSpanInput', 80);
                const wider = sample(20, 24);
                return {hiddenInPoints, visibleInIntensity:getComputedStyle(row).display === 'flex',
                    offByDefault, controlsAboveCanvas, initialStatus, overlayStatus, weakBefore, weakAfter, yellow, red,
                    gap, blind, filtered, floor, wider, unchanged: lastRangeProfile === raw &&
                        intensityPpiState.spokes[10].range_profile === raw && raw[24] === 4600 &&
                        rangeProfileCanvas.toDataURL() === chart};
            }""")
            browser.close()
        self.assertFalse(result.get('missing'), 'The page needs the P2.2 controls')
        for field in ('hiddenInPoints', 'visibleInIntensity', 'offByDefault', 'controlsAboveCanvas', 'unchanged'):
            self.assertTrue(result[field], result)
        self.assertIn('35–75', result['initialStatus'])
        self.assertIn('非标定', result['initialStatus'])
        self.assertIn('检出 3', result['overlayStatus'])
        self.assertGreater(result['weakBefore'][3], 15, result)
        self.assertEqual(result['weakBefore'], result['weakAfter'], result)
        self.assertGreater(result['yellow'][0], result['yellow'][1], result)
        self.assertGreater(result['yellow'][1], 150, result)
        self.assertGreater(result['red'][0], 3 * result['red'][1], result)
        self.assertEqual(result['gap'], [0, 0, 0, 0], result)
        self.assertEqual(result['blind'], [0, 0, 0, 0], result)
        self.assertEqual(result['filtered'], result['weakAfter'], result)
        self.assertEqual(result['floor'][3], 0, result)
        self.assertLess(result['wider'][3], result['weakAfter'][3], result)

    def test_polar_dsp_controls_redraw_historical_overlay_without_replacing_profile(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            result = page.evaluate("""() => {
                const toggle = document.getElementById('ppiCfarOverlayToggle');
                if (!toggle) return {missing: true};
                const encode = values => btoa(values.map(value => String.fromCharCode(value & 255, value >> 8)).join(''));
                const baseline = Array(64).fill(3400);
                const target = baseline.slice();
                target[25] = 5500;
                const background = encode(baseline), echo = encode(target);
                const spokes = Array.from({length:21}, (_, i) => ({yaw_deg:i * 2,
                    frame_num:100 + i, profile_u16le:i === 10 ? echo : background}));
                const frame = {record_index:4, frame_num:110, tlv_types:[2], historical_intensity:{
                    selected_profile_u16le:echo, selected_status:'registered', bin_size_m:.2, spokes}};
                replayState.active = true;
                replayState.displayedFrame = frame;
                renderHistoricalIntensityPpi(frame);
                const original = lastRangeProfile, chart = rangeProfileCanvas.toDataURL();
                toggle.click();
                const status = document.getElementById('intensityPpiStatus').textContent;
                return {status, unchanged:original === lastRangeProfile && original[25] === 5500 &&
                    rangeProfileCanvas.toDataURL() === chart && frame.historical_intensity.spokes[10].profile_u16le === echo};
            }""")
            browser.close()
        self.assertFalse(result.get('missing'), 'Historical playback needs the P2.2 controls')
        self.assertIn('历史 TLV2', result['status'])
        self.assertIn('检出 1', result['status'])
        self.assertTrue(result['unchanged'], result)

    def test_polar_intensity_tracker_matches_python_clusters_and_lifecycle(self):
        import numpy as np
        from polar_intensity_dsp import OsCfarResult

        angles = [0, 2, 4, 90, 92, 358]
        edges = [True, True, False, True, False, True]
        frames = []
        for t in range(9):
            margin = np.full((len(angles), 40), -10.0)
            if t < 4:
                margin[5, 20 + t] = 10
                margin[0, 20 + t] = 15
                margin[3, 30 - t] = 12
            frames.append(dict(noiseFloorDb=np.full_like(margin, 35).tolist(),
                thresholdDbMap=np.full_like(margin, 45).tolist(),
                marginDb=margin.tolist(), detections=(margin > 0).tolist()))
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            actual = page.evaluate("""({angles, edges, frames}) => {
                const tracker = new window.PolarIntensityTracker();
                return frames.map((frame, i) => {
                    const clusters = window.extractPolarIntensityClusters(frame, angles,
                        {binSizeM: .5, azimuthEdgeMask: edges});
                    return {clusters, tracks: tracker.update(clusters, i), all: tracker.tracks};
                });
            }""", dict(angles=angles, edges=edges, frames=frames))
            browser.close()

        from polar_target_tracker import PolarTargetTracker, extract_polar_clusters
        tracker = PolarTargetTracker()
        for t, (frame, result) in enumerate(zip(frames, actual)):
            margin = np.array(frame['marginDb'])
            cfar = OsCfarResult(np.array(frame['noiseFloorDb']), np.array(frame['thresholdDbMap']),
                                margin, margin > 0, np.zeros_like(margin))
            clusters = extract_polar_clusters(cfar, angles, bin_size_m=.5, azimuth_edge_mask=edges)
            if t < 4:
                self.assertEqual([item.cell_count for item in clusters], [2, 1])
            tracks = tracker.update(clusters, t)
            for key, expected in [('clusters', clusters), ('tracks', tracks), ('all', tracker.tracks)]:
                self.assertEqual(len(result[key]), len(expected), (key, t))
                for js, py in zip(result[key], expected):
                    self.assertEqual(js.keys(), py.to_dict().keys())
                    for field, value in py.to_dict().items():
                        if field == 'trail':
                            self.assertTrue(np.allclose(js[field], value, rtol=0, atol=1e-9), (t, field))
                        elif isinstance(value, float):
                            self.assertAlmostEqual(js[field], value, places=9, msg=(t, field))
                        else:
                            self.assertEqual(js[field], list(value) if isinstance(value, tuple) else value)

    def test_live_intensity_tracking_draws_and_steps_only_on_new_observations(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={'width': 1440, 'height': 900})
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            result = page.evaluate("""() => {
                const control = id => document.getElementById(id);
                const toggle = control('ppiTrackOverlayToggle');
                if (!toggle) return {missing: true};
                const hidden = getComputedStyle(toggle.closest('.ppi-dsp-row')).display === 'none';
                const disabled = !toggle.checked;
                const set = (id, value, event = 'change') => {
                    control(id).value = value;
                    control(id).dispatchEvent(new Event(event));
                };
                set('ppiViewSelect', 'intensity');
                set('ppiDisplayRangeSelect', '15');
                toggle.click();
                const calls = [];
                for (const name of ['arc', 'stroke', 'lineTo', 'fillText']) {
                    const orig = ctx[name].bind(ctx);
                    ctx[name] = (...args) => {
                        calls.push([name, ...args, ctx.strokeStyle]);
                        return orig(...args);
                    };
                }
                const stamp = (generation, offset, includeTarget) => {
                    const spokes = Array.from({length:21}, (_, i) => {
                        const raw = Array(64).fill(3400);
                        if (i === 10 && includeTarget) raw[28] = 5500;
                        return {seq:offset + i + 1, yaw_deg:i * 2, host_monotonic_s:offset / 21 + i / 100,
                            range_profile:Object.freeze(raw), range_profile_bin_size_m:.25};
                    });
                    const raw = spokes[10].range_profile;
                    const frame = {frame_num:offset, points:[], range_profile:raw, range_profile_bin_size_m:.25,
                        gimbal_scan:{enabled:true, mode:'qd4310', intensity_ppi:{generation,
                            oldest_seq:offset + 1, latest_seq:offset + 21, spokes}}};
                    renderRadarFrame(frame);
                    return {frame, raw};
                };
                const state = window.intensityPpiTrackState;
                stamp('one', 0, true);
                // Two new lines far from the target leave its old bright row in the PPI.
                for (const seq of [22, 23]) {
                    renderRadarFrame({frame_num:seq, gimbal_scan:{intensity_ppi:{generation:'one',
                        oldest_seq:1, latest_seq:seq, spokes:[{seq, yaw_deg:80 + seq * 2,
                            host_monotonic_s:.3 + seq / 100, range_profile:Array(64).fill(3400),
                            range_profile_bin_size_m:.25}]}}});
                }
                const afterUnobserved = state.tracker.tracks.map(track => [track.hits, track.missed]);
                stamp('one', 23, true);
                const tentative = state.currentTracks.length;
                const {frame, raw} = stamp('one', 44, true);
                const label = () => calls.findLast(call => call[0] === 'fillText' &&
                    /^#1 .*7[.]0m.*SCR/.test(call[1]));
                const firstLabel = label();
                const drawCalls = calls.slice(calls.findLastIndex(call => call[0] === 'fillText' &&
                    call[1].startsWith('TLV2')));
                const before = JSON.stringify(state.currentTracks);
                const chart = rangeProfileCanvas.toDataURL();
                calls.length = 0;
                setPpiRotation(90);
                const rotated = label();
                set('ppiDisplayRangeSelect', '30');
                const zoomed = label();
                set('ppiDisplayThresholdInput', 19, 'input');
                set('ppiDisplayBrightnessInput', 80, 'input');
                set('ppiContrastMode', 'fixed_db');
                set('ppiDbFloorInput', 45, 'input');
                set('ppiCfarThresholdDbInput', 29, 'input');
                const status = control('intensityPpiStatus').textContent;
                const unchanged = lastRangeProfile === raw && raw[28] === 5500 &&
                    intensityPpiState.spokes[10].range_profile === raw &&
                    rangeProfileCanvas.toDataURL() === chart;
                renderRadarFrame(frame);
                const stable = before === JSON.stringify(state.currentTracks);
                stamp('two', 65, false);
                return {hidden, disabled, tentative, before:JSON.parse(before), status, stable, unchanged,
                    firstLabel, rotated, zoomed, cx:canvas.width / 2, afterUnobserved,
                    boxArcs:drawCalls.filter(call => call[0] === 'arc' && call.at(-1) === '#65ddff').length,
                    trailLines:drawCalls.filter(call => call[0] === 'lineTo' && call.at(-1).startsWith('rgba(101, 221, 255')).length,
                    reset:state.currentTracks.length, resetStatus:control('intensityPpiStatus').textContent};
            }""")
            browser.close()
        self.assertFalse(result.get('missing'), 'P2.3 tracking toggle is missing')
        for field in ('hidden', 'disabled', 'stable', 'unchanged'):
            self.assertTrue(result[field], result)
        self.assertEqual(result['afterUnobserved'], [[1, 0]])
        self.assertEqual(result['tentative'], 0)
        self.assertEqual(len(result['before']), 1)
        self.assertEqual(result['before'][0]['hits'], 3)
        self.assertEqual(len(result['before'][0]['trail']), 3)
        self.assertIn('强度跟踪 1 目标', result['status'])
        self.assertEqual(result['boxArcs'], 2)
        self.assertEqual(result['trailLines'], 2)
        self.assertLess(result['firstLabel'][2], result['cx'])
        self.assertGreater(result['rotated'][2], result['zoomed'][2])
        self.assertGreater(result['zoomed'][2], result['cx'])
        self.assertEqual(result['reset'], 0)
        self.assertIn('强度跟踪 0 目标', result['resetStatus'])

    def test_historical_intensity_tracking_uses_causal_bin_data_and_resets_on_seek(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / 'radar_app.html').as_uri())
            page.select_option('#ppiViewSelect', 'intensity')
            page.locator('#ppiTrackOverlayToggle').check()
            result = page.evaluate("""() => {
                const binProfile = (peak = false) => {
                    const bins = Array(64).fill(3400);
                    if (peak) bins[28] = 5500;
                    return btoa(bins.map(value => String.fromCharCode(value & 255, value >> 8)).join(''));
                };
                const background = binProfile(), echo = binProfile(true);
                const draw = (record_index, mode) => {
                    document.getElementById('historicalPpiWindow').value = mode;
                    const spokes = Array.from({length:21}, (_, i) => ({
                        yaw_deg:i * 2, record_index:record_index - 20 + i, frame_num:record_index + i,
                        profile_u16le:i === 10 ? echo : background}));
                    if (mode === 'fixed_zero') {
                        // A strong target in the future half of the archived fixed turn.
                        for (let i = 0; i < 21; i++) spokes.push({yaw_deg:100 + i * 2,
                            record_index:record_index + 1 + i, frame_num:record_index + 21 + i,
                            profile_u16le:i === 10 ? echo : background});
                    }
                    const frame = {record_index, frame_num:record_index, host_monotonic_s:record_index * .1,
                        historical_intensity:{spokes, selected_status:'registered', selected_profile_u16le:echo,
                            window:{mode, start_record_index:record_index - 20, end_record_index:record_index}}};
                    replayState.displayedFrame = frame;
                    renderHistoricalIntensityPpi(frame);
                };
                replayState.active = true;
                replayState.captureId = 'fixture';
                const labels = [];
                const fill = ctx.fillText.bind(ctx);
                ctx.fillText = (text, ...args) => { labels.push(text); fill(text, ...args); };
                const state = window.intensityPpiTrackState;
                for (const index of [20, 41, 62]) draw(index, 'rolling');
                const confirmed = state.currentTracks;
                const labelsBeforeSeek = labels.filter(text => text.startsWith('#1'));
                const profile = lastRangeProfile;
                redrawPpiDisplay();
                const cached = confirmed === state.currentTracks && profile === lastRangeProfile;
                draw(20, 'rolling');
                const rewind = state.currentTracks.length;
                for (const index of [20, 41, 62]) draw(index, 'fixed_zero');
                const fixed = state.currentTracks;
                replayState.captureId = 'other';
                draw(62, 'fixed_zero');
                return {confirmed, labelsBeforeSeek, cached, rewind, fixed, newCapture:state.currentTracks.length};
            }""")
            browser.close()
        self.assertTrue(result['cached'], result)
        self.assertEqual(result['rewind'], 0)
        self.assertEqual(result['newCapture'], 0)
        self.assertEqual(len(result['fixed']), 1)
        self.assertEqual(len(result['confirmed']), 1)
        track = result['confirmed'][0]
        self.assertEqual(track['units'], 'bin')
        self.assertEqual(track['hits'], 3)
        self.assertIsNone(track['range_m'])
        self.assertIsNone(track['area_m2'])
        self.assertTrue(any('28.0 bin' in label for label in result['labelsBeforeSeek']))

    def test_live_intensity_ppi_keeps_measured_spokes_and_clears_on_reset(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                document.getElementById('ppiViewSelect').value = 'intensity';
                const spoke = (seq, yaw) => ({seq, frame_num: seq,
                    yaw_deg: yaw, range_profile: [100, 100, 900, 100],
                    range_profile_bin_size_m: 0.05, rf_time_calibrated: false});
                const frame = (number, batch) => ({frame_num: number, points: [],
                    range_profile: [100, 100, 900, 100], range_profile_bin_size_m: 0.05,
                    gimbal_scan: {enabled: true, mode: 'qd4310', status: 'running',
                        points: [], live_registration: {state: 'provisional'},
                        intensity_ppi: batch}});
                renderRadarFrame(frame(1, {generation: 'a', oldest_seq: 1,
                    latest_seq: 1, spokes: [spoke(1, 15)]}));
                renderRadarFrame(frame(2, {generation: 'a', oldest_seq: 1,
                    latest_seq: 2, spokes: [spoke(2, 90)]}));
                const observed = intensityPpiState.spokes.map(item => item.yaw_deg);
                const label = document.getElementById('intensityPpiStatus').textContent;
                renderRadarFrame(frame(3, {generation: 'b', oldest_seq: 1,
                    latest_seq: 0, spokes: []}));
                return {observed, label, afterReset: intensityPpiState.spokes.length};
            }""")
            self.assertEqual(result["observed"], [15, 90])
            self.assertIn("2", result["label"])
            self.assertEqual(result["afterReset"], 0)
            browser.close()

    def test_live_intensity_ppi_draws_observed_ray_without_painting_opposite_side(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                document.getElementById('ppiViewSelect').value = 'intensity';
                document.getElementById('f_fovRange').value = '3.5';
                const profile = Array(100).fill(100);
                for (let i = 52; i <= 61; i++) profile[i] = 900;
                const frame = (number, spokes) => ({frame_num: number, points: [],
                    range_profile: profile, range_profile_bin_size_m: 0.05,
                    gimbal_scan: {enabled: true, mode: 'qd4310', status: 'running', points: [],
                        live_registration: {state: 'provisional'}, intensity_ppi: {
                            generation: 'measured', oldest_seq: 1, latest_seq: number, spokes}}});
                const green = (x, y) => {
                    const data = ctx.getImageData(x - 2, y - 2, 5, 5).data;
                    let sum = 0;
                    for (let i = 1; i < data.length; i += 4) sum += data[i];
                    return sum;
                };
                renderRadarFrame(frame(1, []));
                const beforeRight = green(689, 400);
                const beforeLeft = green(111, 400);
                renderRadarFrame(frame(2, [{seq: 1, yaw_deg: 90,
                    range_profile: profile, range_profile_bin_size_m: 0.05}]));
                const rightGain = green(689, 400) - beforeRight;
                const leftGain = green(111, 400) - beforeLeft;
                const reset = frame(3, []);
                reset.gimbal_scan.intensity_ppi.generation = 'new-sweep';
                renderRadarFrame(reset);
                return {rightGain, leftGain,
                    resetDifference: green(111, 400) - beforeLeft};
            }""")
            self.assertGreater(result["leftGain"], 50, result)
            self.assertGreater(result["leftGain"], abs(result["rightGain"]) + 50, result)
            self.assertLess(abs(result["resetDifference"]), 10, result)
            browser.close()

    def test_range_profile_axis_uses_cfg_bin_size_not_ppi_display_range(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            labels = page.evaluate("""() => {
                const labels = [];
                const original = rangeProfileCtx.fillText;
                rangeProfileCtx.fillText = function(text, ...args) { labels.push(String(text)); };
                try {
                    document.getElementById('f_fovRange').value = '3.5';
                    const profile = Array(512).fill(1);
                    profile[73] = 100;
                    renderRadarFrame({frame_num: 1, points: [], range_profile: profile,
                        range_profile_bin_size_m: 0.027915245, camera_sync: null});
                    return labels;
                } finally { rangeProfileCtx.fillText = original; }
            }""")
            self.assertIn("Peak 2.04 m", labels)
            self.assertIn("14.3 m", labels)
            self.assertNotIn("3.5 m", labels)
            browser.close()

    def test_range_profile_without_active_cfg_shows_bins_not_false_metres(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            labels = page.evaluate("""() => {
                const labels = [];
                const original = rangeProfileCtx.fillText;
                rangeProfileCtx.fillText = function(text, ...args) { labels.push(String(text)); };
                try {
                    document.getElementById('f_fovRange').value = '3.5';
                    const profile = Array(512).fill(1);
                    profile[73] = 100;
                    renderRadarFrame({frame_num: 1, points: [], range_profile: profile,
                        camera_sync: null});
                    return labels;
                } finally { rangeProfileCtx.fillText = original; }
            }""")
            self.assertIn("Peak bin 73", labels)
            self.assertIn("Range bin (uncalibrated)", labels)
            self.assertNotIn("3.5 m", labels)
            browser.close()

    def test_snr_display_gate_is_off_by_default_and_counts_raw_vs_shown(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            frame = {
                "frame_num": 1,
                "points": [
                    {"x": 0.1, "y": 2.2, "z": 0, "v": 0, "snr": -1.1, "noise": 78.4},
                    {"x": 0.2, "y": 2.3, "z": 0, "v": 0, "snr": 12.0, "noise": 78.4},
                ],
                "range_profile": [],
                "gimbal_scan": {"enabled": False, "status": "idle", "points": []},
            }
            page.evaluate("frame => renderRadarFrame(frame)", frame)
            self.assertEqual(page.locator("#minSnrSelect").input_value(), "off")
            self.assertIn("2/2", page.locator("#pointsDisplay").inner_text())
            self.assertIn("原始/显示", page.locator("#pointsDisplay").get_attribute("title"))
            page.locator("#minSnrSelect").select_option("10")
            page.evaluate("frame => renderRadarFrame(frame)", frame)
            self.assertIn("2/1", page.locator("#pointsDisplay").inner_text())
            page.locator("#minSnrSelect").select_option("custom")
            page.locator("#minSnrCustomInput").fill("-2")
            page.evaluate("frame => renderRadarFrame(frame)", frame)
            self.assertIn("2/2", page.locator("#pointsDisplay").inner_text())
            page.locator("#minSnrSelect").select_option("off")
            page.evaluate("frame => renderRadarFrame(frame)", frame)
            self.assertIn("2/2", page.locator("#pointsDisplay").inner_text())
            page.evaluate("localStorage.setItem('radar_noise_filter_enabled', 'true')")
            page.reload(wait_until="networkidle")
            self.assertEqual(page.locator("#noiseFilterToggleBtn").inner_text(), "Noise过滤: 关")
            browser.close()

    def test_point_count_changes_do_not_reflow_sidebar(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            card = page.locator("#pointsDisplay").locator("xpath=..")
            follower = page.locator("#targetsDisplay").locator("xpath=..")
            heights = []
            follower_tops = []
            for value in (
                "10/10 (静:10/10/动:0+候:0)",
                "1000/1000 (静:1000/1000/动:1000+候:1000)",
                "0/0 (实测角度·临时)",
            ):
                page.locator("#pointsDisplay").evaluate("(el, text) => el.textContent = text", value)
                heights.append(card.bounding_box()["height"])
                follower_tops.append(follower.bounding_box()["y"])
            self.assertEqual(len(set(heights)), 1)
            self.assertEqual(len(set(follower_tops)), 1)
            browser.close()

    def test_radar_frames_do_not_overwrite_motor_status_text(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            status = {
                "type": "gimbal_scan_status",
                "enabled": True,
                "status": "running",
                "port_configured": True,
                "direction": "cw",
                "rpm": 30,
                "motor_speed_rpm": 29.9,
                "encoder_direction_detected": -1,
                "encoder_direction_verified": True,
                "live_registration": {
                    "state": "provisional",
                    "registered_frames": 70,
                    "pending_frames": 0,
                },
            }
            page.evaluate("status => handleConfigResponse(status)", status)
            display = page.locator("#gimbalScanStatusDisplay")
            stable_text = display.inner_text()
            self.assertIn("反馈 29.9 rpm", stable_text)

            frame = {
                "frame_num": 71,
                "points": [],
                "range_profile": [],
                "gimbal_scan": {
                    "enabled": True,
                    "status": "running",
                    "direction": "cw",
                    "rpm": 30,
                    "points": [],
                    "live_registration": {
                        "state": "provisional",
                        "registered_frames": 70,
                        "pending_frames": 0,
                    },
                },
            }
            page.evaluate("frame => renderRadarFrame(frame)", frame)
            self.assertEqual(display.inner_text(), stable_text)
            browser.close()

    def test_point_count_keeps_full_telemetry_in_hover_title(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            value = "1000/1000 (静:1000/1000/动:1000+候:1000)"
            page.evaluate("value => setPointsDisplay(value)", value)
            self.assertEqual(page.locator("#pointsDisplay").get_attribute("title"), value)
            browser.close()

    def test_ppi_grid_and_mapping_remain_full_circle_when_motor_is_stopped(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2048, "height": 1100})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const arcs = [];
                const originalArc = ctx.arc.bind(ctx);
                ctx.arc = (...args) => { arcs.push(args); return originalArc(...args); };
                const origin = mapToCanvas(0, 0);
                const behind = mapToCanvas(0, -1);
                document.getElementById('motorRpmInput').value = '30';
                updateMotorFrameAngleDisplay();
                renderRadarFrame({frame_num: 1, points: [{x: 0, y: 1, z: 0, v: 0}],
                    gimbal_scan: {enabled: false, mode: 'qd4310', status: 'idle'}});
                ctx.arc = originalArc;
                return {
                    origin, behind,
                    width: canvas.width, height: canvas.height,
                    fullRings: arcs.filter(a => a[2] > 100 && Math.abs(a[4] - a[3] - 2 * Math.PI) < 0.001).length,
                    frameAngle: document.getElementById('motorFrameAngleDisplay').value,
                    aspect: canvas.getBoundingClientRect().width / canvas.getBoundingClientRect().height
                };
            }""")
            browser.close()
        self.assertAlmostEqual(result["origin"]["px"], result["width"] / 2)
        self.assertAlmostEqual(result["origin"]["py"], result["height"] / 2)
        self.assertGreater(result["behind"]["py"], result["origin"]["py"])
        self.assertGreaterEqual(result["fullRings"], 4)
        self.assertEqual(result["frameAngle"], "18.00")
        self.assertAlmostEqual(result["aspect"], 1, delta=0.02)

    def test_full_circle_grid_does_not_invent_rear_returns_without_registration(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            shown = page.evaluate("""() => {
                let shown = [];
                drawPoints = (_ctx, points) => { shown = points.map(pt => pt.y); };
                renderRadarFrame({frame_num: 2, points: [
                    {x: 0, y: 1, z: 0, v: 0}, {x: 0, y: -1, z: 0, v: 0}],
                    gimbal_scan: {enabled: false, mode: 'qd4310', status: 'idle'}});
                return shown;
            }""")
            browser.close()
        self.assertEqual(shown, [1])

    def test_qd4310_rpm_input_allows_120_up_to_130(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const input = document.getElementById('motorRpmInput');
                const alerts = [];
                window.alert = message => alerts.push(message);
                input.value = '120';
                const at120 = validMotorRpm();
                input.value = '130';
                const at130 = validMotorRpm();
                input.value = '130.1';
                const above130 = validMotorRpm();
                return {at120, at130, above130, max: input.max, alerts};
            }""")
            browser.close()
        self.assertEqual(result["at120"], 120)
        self.assertEqual(result["at130"], 130)
        self.assertIsNone(result["above130"])
        self.assertEqual(result["max"], "130")
        self.assertIn("130 rpm", result["alerts"][-1])

    def test_qd4310_panel_sends_validated_start_update_and_stop(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            commands = page.evaluate("""() => {
                const commands = [];
                ws = {readyState: WebSocket.OPEN, send: raw => commands.push(JSON.parse(raw))};
                document.getElementById('motorRpmInput').value = '10';
                document.getElementById('gimbalScanToggleBtn').click();
                gimbalScanEnabled = true;
                updateGimbalScanButton();
                document.getElementById('motorRpmInput').value = '5.5';
                document.getElementById('motorApplyRpmBtn').click();
                document.getElementById('gimbalScanToggleBtn').click();
                renderRadarFrame({frame_num: 12, points: [{x: 1, y: 2, z: 0, v: 0}],
                    gimbal_scan: {enabled: true, mode: 'qd4310', rpm: 5.5,
                        status: 'running', port_configured: true}});
                handleConfigResponse({type: 'gimbal_scan_status', enabled: true,
                    mode: 'qd4310', rpm: 5.5, status: 'running', port_configured: true});
                return commands;
            }""")
            self.assertNotIn("360合成", page.locator("#pointsDisplay").inner_text())
            self.assertIn("5.5 rpm", page.locator("#gimbalScanStatusDisplay").inner_text())
            browser.close()
        self.assertEqual([item["action"] for item in commands], ["start", "set_speed", "stop"])
        self.assertEqual(commands[0]["params"]["mode"], "qd4310")
        self.assertEqual(commands[0]["params"]["rpm"], 10)
        self.assertEqual(commands[1]["params"]["rpm"], 5.5)

    def test_qd4310_direction_and_encoder_angle_are_not_inferred_from_rpm(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const commands = [];
                ws = {readyState: WebSocket.OPEN, send: raw => commands.push(JSON.parse(raw))};
                document.getElementById('motorDirectionSelect').value = 'cw';
                document.getElementById('gimbalScanToggleBtn').click();
                handleConfigResponse({type: 'gimbal_scan_status', enabled: true,
                    status: 'running', mode: 'qd4310', direction: 'cw', rpm: 2,
                    port_configured: true, motor_angle_deg: 49.446,
                    motor_angle_age_ms: 120, motor_speed_rpm: -1.9});
                const fresh = document.getElementById('motorAngleDisplay').textContent;
                const locked = document.getElementById('motorDirectionSelect').disabled;
                handleConfigResponse({type: 'gimbal_scan_status', enabled: true,
                    status: 'running', mode: 'qd4310', direction: 'cw', rpm: 2,
                    port_configured: true, motor_angle_deg: null});
                const stale = document.getElementById('motorAngleDisplay').textContent;
                return {commands, fresh, stale, locked};
            }""")
            browser.close()
        self.assertEqual(result["commands"][0]["params"]["direction"], "cw")
        self.assertTrue(result["locked"])
        self.assertIn("49.45", result["fresh"])
        self.assertNotIn("49.45", result["stale"])

    def test_motor_direction_updates_encoder_trend_default(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            self.assertEqual(page.locator("#motorDirectionSelect").input_value(), "ccw")
            self.assertEqual(page.locator("#registrationDirectionInput").input_value(), "1")
            page.locator("#motorDirectionSelect").select_option("cw")
            self.assertEqual(page.locator("#registrationDirectionInput").input_value(), "-1")
            page.locator("#motorDirectionSelect").select_option("ccw")
            self.assertEqual(page.locator("#registrationDirectionInput").input_value(), "1")
            browser.close()

    def test_qd4310_live_registration_requires_opt_in_and_can_show_rear_point(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const commands = [];
                ws = {readyState: WebSocket.OPEN, send: raw => commands.push(JSON.parse(raw))};
                const enabled = document.getElementById('liveRegistrationEnabled');
                const defaultChecked = enabled.checked;
                enabled.checked = true;
                document.getElementById('registrationDirectionInput').value = '-1';
                document.getElementById('registrationZeroInput').value = '12.5';
                document.getElementById('registrationRollInput').value = '90';
                document.getElementById('gimbalScanToggleBtn').click();
                let drawn = [];
                let scanDrawCalls = 0;
                drawGimbalScanPoints = points => { drawn = points; scanDrawCalls++; };
                renderRadarFrame({frame_num: 20, points: [{x: 0, y: 1, z: 0, v: 0}],
                    gimbal_scan: {enabled: true, mode: 'qd4310', rpm: 1,
                        status: 'running', port_configured: true,
                        live_registration: {state: 'provisional', registered_frames: 2},
                        points: [{x: 0, y: -1, z: 0, v: 0}]}});
                const provisionalLabel = document.getElementById('pointsDisplay').innerText;
                const provisionalStatus = document.getElementById('liveRegistrationStatusDisplay').innerText;
                const provisionalDrawCalls = scanDrawCalls;
                renderRadarFrame({frame_num: 21, points: [{x: 0, y: 1, z: 0, v: 0}],
                    gimbal_scan: {enabled: true, mode: 'qd4310', rpm: 1,
                        status: 'running', port_configured: true,
                        live_registration: {state: 'stale', registered_frames: 2},
                        points: [{x: 0, y: -1, z: 0, v: 0}]}});
                return {defaultChecked, command: commands[0], drawn, provisionalDrawCalls,
                    provisionalLabel, provisionalStatus,
                    staleDrawCalls: scanDrawCalls,
                    label: document.getElementById('pointsDisplay').innerText,
                    liveStatus: document.getElementById('liveRegistrationStatusDisplay').innerText};
            }""")
            browser.close()
        self.assertFalse(result["defaultChecked"])
        self.assertTrue(result["command"]["params"]["live_registration_enabled"])
        self.assertEqual(result["command"]["params"]["registration_direction"], -1)
        self.assertEqual(result["command"]["params"]["registration_zero_deg"], 12.5)
        self.assertEqual(result["command"]["params"]["registration_mounting_roll_deg"], 90)
        self.assertEqual(result["drawn"][0]["y"], -1)
        self.assertIn("实测角度", result["provisionalLabel"])
        self.assertIn("2 帧", result["provisionalStatus"])
        self.assertEqual(result["provisionalDrawCalls"], 1)
        self.assertEqual(result["staleDrawCalls"], 1)
        self.assertNotIn("实测角度", result["label"])
        self.assertIn("等待有效编码器角度", result["liveStatus"])

    def test_calibration_freeze_keeps_raw_point_and_native_camera_pixel(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.route(
                "http://synthetic-camera/**",
                lambda route: route.fulfill(
                    status=200,
                    body=camera_png(1280, 720),
                    headers={
                        "content-type": "image/png",
                        "access-control-allow-origin": "*",
                        "access-control-expose-headers": "X-Camera-Frame-Id",
                        "X-Camera-Frame-Id": "7",
                    },
                ),
            )
            page.goto(page_url, wait_until="networkidle")
            self.assertFalse(page.evaluate("freezeCalibrationSnapshot()"))
            page.evaluate(
                """renderRadarFrame({
                    frame_num: 88,
                    points: [{x: 1, y: 2, z: 0.3, v: 0}],
                    camera_sync: {status: 'matched', frame_id: 7,
                        frame_url: 'http://synthetic-camera/camera/frame/7.jpg', time_offset_ms: 12}
                })"""
            )
            page.wait_for_function("displayedCameraFrameId === 7")
            rotation = page.get_by_label('画面旋转角度', exact=True)
            rotation.fill('90')
            rotation.press('Enter')
            self.assertTrue(page.evaluate("freezeCalibrationSnapshot()"))
            self.assertTrue(rotation.is_disabled())
            self.assertTrue(page.get_by_role('button', name='顺时针 1°', exact=True).is_disabled())
            self.assertTrue(page.evaluate('calibrationSnapshot.pointPixels[0].py > canvas.height / 2'))
            page.evaluate("liveSpatialAnalysis.rawPoints[0].z = 99")
            picked = page.evaluate(
                """() => {
                    const {px, py} = calibrationSnapshot.pointPixels[0];
                    radarRangeX = 100;
                    radarRangeY = 100;
                    const rect = canvas.getBoundingClientRect();
                    handleLiveCanvasClick({clientX: rect.left + px * rect.width / canvas.width,
                        clientY: rect.top + py * rect.height / canvas.height});
                    const imageRect = cameraCanvas.getBoundingClientRect();
                    selectCalibrationImagePixel({clientX: imageRect.left + imageRect.width / 2,
                        clientY: imageRect.top + imageRect.height / 2});
                    return {radar: calibrationRadarSelection, image: calibrationImageSelection};
                }"""
            )
            self.assertEqual(picked["radar"]["rawIndex"], 0)
            self.assertEqual(picked["image"], {"u": 640, "v": 360})
            page.evaluate("saveCalibrationSample()")
            page.evaluate("window.frozenPpiDataUrl = canvas.toDataURL()")
            page.evaluate("renderRadarFrame({frame_num: 89, points: [], camera_sync: null})")
            self.assertTrue(page.evaluate("canvas.toDataURL() === window.frozenPpiDataUrl"))
            self.assertEqual(page.evaluate("calibrationSnapshot.radarFrameNum"), 88)
            saved = page.evaluate("calibrationSession.samples[0]")
            self.assertEqual(saved["radar"]["frame_num"], 88)
            self.assertEqual(saved["radar"]["point_index"], 0)
            self.assertEqual([saved["radar"][axis] for axis in ("x", "y", "z")], [1, 2, 0.3])
            self.assertEqual(saved["camera"], {"frame_id": 7, "u": 640, "v": 360})
            self.assertEqual(saved["set"], "fit")
            self.assertEqual(saved["sync_offset_ms"], 12)
            self.assertEqual(page.evaluate("displayedCameraFrameId"), 7)
            page.evaluate('releaseCalibrationSnapshot()')
            self.assertTrue(rotation.is_enabled())
            self.assertEqual(float(rotation.input_value()), 90)
            browser.close()

    def test_calibration_ppi_hides_ghost_canvas_and_lists_only_frozen_raw_points(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const ppiPixels = document.createElement('canvas');
                ppiPixels.width = canvas.width; ppiPixels.height = canvas.height;
                const old = ppiPixels.getContext('2d');
                old.fillStyle = '#ff0000'; old.fillRect(44, 44, 12, 12);
                calibrationSnapshot = {
                    radarFrameNum: 88, cameraFrameId: 7, cameraImageSize: [1280, 720],
                    syncOffsetMs: 12, timestamp: '2026-09-23T00:00:00Z', ppiPixels,
                    rawPoints: [
                        {x: -1.18, y: 0.72, z: -0.20, v: 0.12, snr: 12.0, noise: 5.0},
                        {x: 0.25, y: 2.80, z: 0.10, v: 0.00, snr: 25.0, noise: 7.0}
                    ]
                };
                calibrationSnapshot.pointPixels = calibrationSnapshot.rawPoints.map(
                    point => mapToCanvas(point.x, point.y));
                drawCalibrationPpi();
                renderCalibrationPointCandidates();
                const buttons = [...document.querySelectorAll('#calibrationPointCandidates button')];
                const rect = canvas.getBoundingClientRect();
                handleLiveCanvasClick({clientX: rect.left + 12 * rect.width / canvas.width,
                    clientY: rect.top + 12 * rect.height / canvas.height});
                const noHitStatus = document.getElementById('calibrationStatus').textContent;
                buttons[0].click();
                return {
                    ghostPixel: [...ctx.getImageData(50, 50, 1, 1).data],
                    labels: buttons.map(button => button.textContent),
                    selected: calibrationRadarSelection.rawIndex,
                    noHitStatus,
                    assistance: document.getElementById('calibrationCandidateAssist').textContent
                };
            }""")
            self.assertNotEqual(result["ghostPixel"][:3], [255, 0, 0])
            self.assertEqual(len(result["labels"]), 2)
            self.assertIn("#1", result["labels"][0])
            self.assertIn("SNR 25.0", result["labels"][0])
            self.assertIn("高SNR候选", result["labels"][0])
            self.assertIn("#0", result["labels"][1])
            self.assertEqual(result["selected"], 1)
            self.assertIn("余辉和历史轨迹不可选", result["noHitStatus"])
            self.assertIn("按 SNR 从高到低", result["assistance"])
            browser.close()

    def test_ppi_uses_loaded_aoa_limits_and_keeps_high_azimuth_points_visible(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                document.getElementById('f_fovRange').value = '3.5';
                document.getElementById('f_azimMin').value = '-90';
                document.getElementById('f_azimMax').value = '90';
                updateRadarDisplayRange();
                const origin = mapToCanvas(0, 0);
                const oneMetreRight = mapToCanvas(1, 0);
                const oneMetreForward = mapToCanvas(0, 1);
                return {
                    screenshotPoint: mapToCanvas(2.52, 1.60),
                    eightyFiveDegreePoint: mapToCanvas(3.45, 0.30),
                    width: canvas.width,
                    height: canvas.height,
                    xPixelsPerMetre: oneMetreRight.px - origin.px,
                    yPixelsPerMetre: origin.py - oneMetreForward.py,
                };
            }""")
            for point_name in ("screenshotPoint", "eightyFiveDegreePoint"):
                self.assertGreaterEqual(result[point_name]["px"], 14)
                self.assertLessEqual(result[point_name]["px"], result["width"] - 14)
                self.assertGreaterEqual(result[point_name]["py"], 14)
                self.assertLessEqual(result[point_name]["py"], result["height"] - 14)
            self.assertAlmostEqual(
                result["xPixelsPerMetre"], result["yPixelsPerMetre"], places=6
            )
            browser.close()

    def test_ppi_refreshes_azimuth_limits_from_loaded_aoa_config(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                parseCfgToForm('cfarFovCfg -1 0 0 8.0\\naoaFovCfg -1 -70 80 -30 30');
                return {
                    azimMinInput: document.getElementById('f_azimMin').value,
                    azimMaxInput: document.getElementById('f_azimMax').value,
                    azimMin: radarAzimuthMinDeg,
                    azimMax: radarAzimuthMaxDeg,
                };
            }""")
            self.assertEqual(result, {
                "azimMinInput": "-70", "azimMaxInput": "80",
                "azimMin": -70, "azimMax": 80,
            })
            browser.close()

    def test_calibration_candidate_assistance_is_explicit_when_side_info_is_missing(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            assistance = page.evaluate("""() => {
                calibrationSnapshot = {
                    rawPoints: [{x: 0, y: 2, z: 0, v: 0}],
                    pointPixels: [mapToCanvas(0, 2)]
                };
                renderCalibrationPointCandidates();
                return document.getElementById('calibrationCandidateAssist').textContent;
            }""")
            self.assertIn("未提供 SNR/Noise Side Info", assistance)
            self.assertIn("不能自动确认", assistance)
            browser.close()

    def test_calibration_uses_native_640_by_480_pixels_through_scaled_display_and_export(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900}, accept_downloads=True)
            page.route("http://synthetic-camera/**", lambda route: route.fulfill(
                status=200, body=camera_png(640, 480), headers={
                    "content-type": "image/png", "access-control-allow-origin": "*",
                    "access-control-expose-headers": "X-Camera-Frame-Id", "X-Camera-Frame-Id": "7"}))
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("""renderRadarFrame({frame_num: 88, points: [{x: 1, y: 2, z: 0.3}],
                camera_sync: {status: 'matched', frame_id: 7,
                    frame_url: 'http://synthetic-camera/camera/frame/7.jpg', time_offset_ms: 12}})""")
            page.wait_for_function("displayedCameraFrameId === 7")
            display = page.evaluate("""() => {
                document.getElementById('cameraOverlayEnabled').checked = true;
                drawCameraProjection({status: 'valid', points: [{u: 320, v: 240}]});
                const rect = cameraCanvas.getBoundingClientRect();
                return {image: [cameraCanvas.width, cameraCanvas.height],
                    overlay: [cameraOverlayCanvas.width, cameraOverlayCanvas.height],
                    displayRatio: rect.width / rect.height,
                    projectedAlpha: cameraOverlayCtx.getImageData(320, 240, 1, 1).data[3]};
            }""")
            self.assertEqual(display["image"], [640, 480])
            self.assertEqual(display["overlay"], [640, 480])
            self.assertAlmostEqual(display["displayRatio"], 4 / 3, places=2)
            self.assertGreater(display["projectedAlpha"], 0)
            self.assertTrue(page.evaluate("freezeCalibrationSnapshot()"))
            picked = page.evaluate("""() => {
                selectCalibrationRadarPoint(calibrationSnapshot.rawPoints[0], 0);
                const rect = cameraCanvas.getBoundingClientRect();
                selectCalibrationImagePixel({clientX: rect.left + rect.width / 4,
                    clientY: rect.top + rect.height / 2});
                return {snapshotSize: calibrationSnapshot.cameraImageSize,
                    pixel: calibrationImageSelection};
            }""")
            self.assertEqual(picked, {"snapshotSize": [640, 480], "pixel": {"u": 160, "v": 240}})
            self.assertTrue(page.evaluate("saveCalibrationSample()"))
            with page.expect_download() as download_info:
                self.assertTrue(page.evaluate("downloadCalibrationSession()"))
            exported = json.loads(Path(download_info.value.path()).read_text(encoding="utf-8"))
            self.assertEqual(exported["camera_image_size"], [640, 480])
            self.assertEqual(exported["samples"][0]["camera"], {"frame_id": 7, "u": 160, "v": 240})
            browser.close()

    def test_calibration_raw_point_details_are_visible_and_exported_without_invented_values(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(accept_downloads=True)
            page.goto(page_url, wait_until="networkidle")
            details = page.evaluate("""() => {
                const ppiPixels = document.createElement('canvas');
                ppiPixels.width = canvas.width; ppiPixels.height = canvas.height;
                calibrationSnapshot = {radarFrameNum: 88, cameraFrameId: 7,
                    cameraImageSize: [1280, 720], syncOffsetMs: 12,
                    timestamp: '2026-09-23T00:00:00Z', ppiPixels,
                    rawPoints: [{x: 3, y: 4, z: 12, v: 0, snr: 18.5, noise: 7.2}],
                    pointPixels: [{px: 400, py: 300}]};
                selectCalibrationRadarPoint(calibrationSnapshot.rawPoints[0], 0);
                return document.getElementById('calibrationStatus').textContent;
            }""")
            for marker in ("x=3", "y=4", "z=12", "13", "v=0", "SNR 18.5", "Noise 7.2"):
                self.assertIn(marker, details)
            self.assertIn("x=3", page.locator("#calibrationPointSelection").inner_text())
            page.evaluate("""() => {
                const rect = cameraCanvas.getBoundingClientRect();
                selectCalibrationImagePixel({clientX: rect.left + rect.width / 2,
                    clientY: rect.top + rect.height / 2});
            }""")
            self.assertIn("x=3", page.locator("#calibrationStatus").inner_text())
            self.assertTrue(page.evaluate("saveCalibrationSample()"))
            table = page.locator("#calibrationSampleList").inner_text()
            for marker in ("3", "4", "12", "13", "18.5", "7.2"):
                self.assertIn(marker, table)
            page.evaluate("""() => {
                calibrationSnapshot.radarFrameNum = 89;
                calibrationSnapshot.cameraFrameId = 8;
                calibrationSnapshot.rawPoints = [{x: 1, y: 2, z: 0}];
                selectCalibrationRadarPoint(calibrationSnapshot.rawPoints[0], 0);
                calibrationImageSelection = {u: 641, v: 360};
            }""")
            self.assertTrue(page.evaluate("saveCalibrationSample()"))
            page.evaluate("""() => {
                const template = calibrationSession.samples[0];
                for (let index = 2; index < 7; index++) {
                    calibrationSession.samples.push({
                        ...template, id: `audit-fixture-${index}`,
                        set: index === 6 ? 'validation' : 'fit',
                        radar: {...template.radar, frame_num: 88 + index,
                            point_index: index, raw_index: index, x: 10 + index},
                        camera: {...template.camera, frame_id: 7 + index, u: 100 + index}
                    });
                }
            }""")
            with page.expect_download() as download_info:
                self.assertTrue(page.evaluate("downloadCalibrationSession()"))
            exported = json.loads(Path(download_info.value.path()).read_text(encoding="utf-8"))
            self.assertEqual(len(load_session(Path(download_info.value.path())).samples), 7)
            radar = exported["samples"][0]["radar"]
            self.assertEqual(radar, {"frame_num": 88, "point_index": 0, "raw_index": 0,
                                     "x": 3, "y": 4, "z": 12, "range_m": 13,
                                     "velocity_mps": 0, "snr": 18.5, "noise": 7.2})
            missing = exported["samples"][1]["radar"]
            self.assertEqual(missing["frame_num"], 89)
            self.assertEqual(missing["point_index"], 0)
            self.assertIsNone(missing["velocity_mps"])
            self.assertIsNone(missing["snr"])
            self.assertIsNone(missing["noise"])
            browser.close()

    def test_calibration_session_rejects_mixed_native_image_sizes(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            result = page.evaluate("""() => {
                const ppiPixels = document.createElement('canvas');
                ppiPixels.width = canvas.width; ppiPixels.height = canvas.height;
                calibrationSnapshot = {radarFrameNum: 88, cameraFrameId: 7,
                    cameraImageSize: [640, 480], syncOffsetMs: 12,
                    timestamp: '2026-09-23T00:00:00Z', ppiPixels,
                    rawPoints: [{x: 1, y: 2, z: 3}], pointPixels: [{px: 400, py: 300}]};
                selectCalibrationRadarPoint(calibrationSnapshot.rawPoints[0], 0);
                calibrationImageSelection = {u: 160, v: 240};
                const first = saveCalibrationSample();
                calibrationSnapshot.radarFrameNum = 89;
                calibrationSnapshot.cameraFrameId = 8;
                calibrationSnapshot.cameraImageSize = [1280, 720];
                selectCalibrationRadarPoint(calibrationSnapshot.rawPoints[0], 0);
                calibrationImageSelection = {u: 320, v: 360};
                const second = saveCalibrationSample();
                return {first, second, size: calibrationSession.camera_image_size,
                    count: calibrationSession.samples.length,
                    status: document.getElementById('calibrationStatus').textContent};
            }""")
            self.assertTrue(result["first"])
            self.assertFalse(result["second"])
            self.assertEqual(result["size"], [640, 480])
            self.assertEqual(result["count"], 1)
            self.assertIn("分辨率", result["status"])
            browser.close()

    def test_calibration_rejects_duplicate_pairs_and_requires_new_validation_frame(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            outcomes = page.evaluate(
                """() => {
                    const ppiPixels = document.createElement('canvas');
                    ppiPixels.width = canvas.width;
                    ppiPixels.height = canvas.height;
                    calibrationSnapshot = {
                        radarFrameNum: 88, cameraFrameId: 7, syncOffsetMs: 12,
                        timestamp: '2026-09-23T00:00:00Z', ppiPixels,
                        rawPoints: [{x: 1, y: 2, z: 0.3}], pointPixels: [{px: 400, py: 300}]
                    };
                    const sampleSet = document.getElementById('calibrationSampleSet');
                    const choose = (u = 640, v = 360) => {
                        calibrationRadarSelection = {point: {x: 1, y: 2, z: 0.3}, rawIndex: 0};
                        calibrationImageSelection = {u, v};
                    };
                    choose();
                    const first = saveCalibrationSample();
                    choose();
                    const sameSet = saveCalibrationSample();
                    const sameSetStatus = document.getElementById('calibrationStatus').textContent;
                    sampleSet.value = 'validation';
                    choose();
                    const crossSet = saveCalibrationSample();
                    const crossSetStatus = document.getElementById('calibrationStatus').textContent;
                    choose(641, 360);
                    const sameFrame = saveCalibrationSample();
                    calibrationSnapshot.radarFrameNum = 89;
                    calibrationSnapshot.cameraFrameId = 8;
                    choose();
                    const newFrame = saveCalibrationSample();
                    return {first, sameSet, sameSetStatus, crossSet, crossSetStatus,
                        sameFrame, newFrame, sets: calibrationSession.samples.map(sample => sample.set)};
                }"""
            )
            self.assertTrue(outcomes["first"])
            self.assertFalse(outcomes["sameSet"])
            self.assertIn("重复", outcomes["sameSetStatus"])
            self.assertFalse(outcomes["crossSet"])
            self.assertIn("独立", outcomes["crossSetStatus"])
            self.assertFalse(outcomes["sameFrame"])
            self.assertTrue(outcomes["newFrame"])
            self.assertEqual(outcomes["sets"], ["fit", "validation"])
            browser.close()

    def test_calibration_export_mount_requires_complete_finite_measurement(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("""() => {
                calibrationSession.samples = Array.from({length: 7}, (_, index) => ({
                    id: `fixture-${index}`, set: index === 6 ? 'validation' : 'fit',
                    radar: {frame_num: 88 + index, point_index: index, x: 1 + index, y: 2, z: 0.3},
                    camera: {frame_id: 7 + index, u: 640 + index, v: 360},
                    sync_offset_ms: 12, timestamp: '2026-09-23T00:00:00Z', note: ''
                }));
            }""")
            page.evaluate("""() => {
                document.getElementById('mountDxInput').value = '0';
                document.getElementById('mountDyInput').value = '0';
                document.getElementById('mountDzInput').value = '-0.1';
            }""")
            self.assertFalse(page.evaluate("downloadCalibrationSession()"))
            page.evaluate("document.getElementById('mountUncertaintyInput').value = '0.02'")
            mount = page.evaluate("buildCalibrationMountMeasurement()")
            self.assertEqual(mount, {"dx_m": 0, "dy_m": 0, "dz_m": -0.1,
                                     "uncertainty_m": 0.02,
                                     "reference": "radar phase centre to camera optical centre"})
            with page.expect_download() as download_info:
                self.assertTrue(page.evaluate("downloadCalibrationSession()"))
            exported = json.loads(Path(download_info.value.path()).read_text(encoding="utf-8"))
            self.assertEqual(exported["mount_measurement"], mount)
            session = load_session(Path(download_info.value.path()))
            self.assertEqual(session.mount_measurement, (0.0, 0.0, -0.1))
            self.assertEqual(session.mount_uncertainty_m, 0.02)
            page.evaluate("document.getElementById('mountUncertaintyInput').value = '-0.02'")
            self.assertFalse(page.evaluate("downloadCalibrationSession()"))
            browser.close()

    def test_recording_start_sends_idle_registration_calibration_without_starting_motor(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.add_init_script("""
                window.sentCommands = [];
                class FakeWebSocket {
                    static OPEN = 1;
                    constructor() { this.readyState = 1; setTimeout(() => this.onopen && this.onopen(), 0); }
                    send(payload) { window.sentCommands.push(JSON.parse(payload)); }
                    close() { this.readyState = 3; if (this.onclose) this.onclose(); }
                }
                window.WebSocket = FakeWebSocket;
            """)
            page.goto(page_url, wait_until="networkidle")
            page.locator("#wsInput").fill("127.0.0.1:8765")
            page.locator("#connectBtn").click()
            page.wait_for_function("window.sentCommands.some(item => item.type === 'list_configs')")
            page.locator("#liveRegistrationEnabled").check()
            page.locator("#registrationRollInput").fill("90")
            page.locator("#recordPointcloudBtn").click()
            commands = page.evaluate("window.sentCommands")
            recording = [item for item in commands if item.get("type") == "pointcloud_record" and item.get("action") == "start"]
            self.assertEqual(len(recording), 1)
            self.assertEqual(recording[0]["registration"]["mounting_roll_deg"], 90)
            self.assertTrue(recording[0]["registration"]["enabled"])
            self.assertFalse(any(item.get("type") == "gimbal_scan" and item.get("action") == "start" for item in commands))
            browser.close()

    def test_pointcloud_stop_fetches_actual_capture_review_and_opens_replay(self):
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = self._open_mock_config_page(browser, "")
            page.evaluate("""() => {
                window.recordAlerts = [];
                window.alert = message => recordAlerts.push(message);
                Object.defineProperty(navigator, 'clipboard', {
                    value: { writeText: async text => { window.copiedQuickCheck = text; } },
                });
            }""")
            self.assertEqual(page.locator("#quickCheckTruth").count(), 0)
            self.assertEqual(page.locator("#quickCheckHalfWidth").count(), 0)

            button = page.locator("#recordPointcloudBtn")
            open_btn = page.locator("#openRecordedCaptureBtn")
            copy_btn = page.locator("#copyQuickCheckBtn")
            button.click()
            start_cmd = page.evaluate("configMessages.find(m => m.type === 'pointcloud_record' && m.action === 'start')")
            self.assertNotIn("quick_check", start_cmd)

            live_status = {
                "type": "pointcloud_record_status", "recording": True,
                "capture_id": "capture_fixture", "path": "captures/capture_fixture",
                "frames": 6, "rows": 12, "dropped_frames": 0, "writer_error": None,
            }
            page.evaluate("sendConfigResponse", live_status)
            self.assertTrue(copy_btn.is_disabled())
            self.assertTrue(open_btn.is_disabled())
            report = page.locator("#quickCheckReport")
            self.assertIn("录制中", report.inner_text())
            self.assertIn("capture_fixture", report.inner_text())

            button.click()
            stop_status = {
                "type": "pointcloud_record_status", "recording": False,
                "capture_id": "capture_fixture", "path": "captures/capture_fixture",
                "frames": 6, "rows": 12, "dropped_frames": 1, "writer_error": "disk full",
            }
            page.evaluate("sendConfigResponse", stop_status)
            self.assertEqual(page.evaluate("recordAlerts"), [])
            self.assertEqual(
                page.evaluate("configMessages.filter(m => m.type === 'replay').slice(-2).map(m => [m.action, m.capture_id || null])"),
                [["list", None], ["analysis", "capture_fixture"]],
            )

            analysis = {
                "capture_id": "capture_fixture",
                "summary": {
                    "frame_count": 6,
                    "empty_frame_count": 1,
                    "point_count": 12,
                    "duration_s": 1.0,
                    "frames_per_second": 5.0,
                    "points_per_frame": {"median": 2.0, "mean": 2.0, "p95": 3.0, "min": 0.0, "max": 3.0},
                    "frame_interval_ms": {"median": 200.0, "p95": 210.0},
                    "range_m": {"min": 4.7, "median": 4.9, "max": 24.4, "mean": 8.0},
                    "snr_db": {"mean": 14.2, "median": 14.0, "max": 18.5},
                    "noise_db": {"mean": 5.1},
                    "dropped_frames": 1,
                    "dropped_queues": {"frames": 1, "motor_samples": 0, "registration_events": 0,
                                       "turn_diagnostics": 0, "map_resets": 0},
                    "frame_continuity": {"raw_missing_frames": 2, "frame_gap_count": 1, "frame_resets": 0},
                    "writer_error": "disk full",
                    "recording_status": "failed",
                    "active_config": {"name": "4TX_4RX_400m_v1.cfg", "sha256": "abc", "cfg_sha256_verified": True},
                    "tlv2_profile": {
                        "raw_available": True, "valid_frames": 6, "tlv2_missing_frames": 0,
                        "malformed_packets": 0, "bin_count": 256, "bin_size_m": 1.6265, "max_range_m": 414.75,
                        "noise_floor_q9": 3200.0, "noise_floor_db": 37.6,
                        "peak_bin": {"median": 3.0}, "peak_range_m": {"median": 4.88, "min": 4.88, "max": 24.4},
                        "peak_q9": {"median": 5400.0, "max": 5600.0}, "peak_relative_db": {"median": 25.9},
                        "dominant_peak": {"bin": 3, "range_m": 4.88, "frame_count": 5, "frame_ratio": 5 / 6},
                        "top_local_peaks": [
                            {"bin": 3, "range_m": 4.88, "frame_count": 5, "frame_ratio": 5 / 6,
                             "mean_q9": 5400.0, "max_q9": 5600, "mean_relative_db": 25.9},
                            {"bin": 15, "range_m": 24.4, "frame_count": 2, "frame_ratio": 2 / 6,
                             "mean_q9": 4450.0, "max_q9": 4600, "mean_relative_db": 14.7},
                        ],
                    },
                    "point_range_buckets": [
                        {"range_start_m": 4.0, "range_end_m": 5.0, "point_count": 9, "frame_count": 5,
                         "mean_range_m": 4.85, "mean_snr_db": 15.2, "mean_speed_abs_mps": 0.1},
                        {"range_start_m": 24.0, "range_end_m": 25.0, "point_count": 3, "frame_count": 2,
                         "mean_range_m": 24.4, "mean_snr_db": 11.4, "mean_speed_abs_mps": 0.2},
                    ],
                    "registration": {"enabled": True, "motor_sample_count": 20, "event_count": 6,
                                     "registered_count": 6, "rejected_count": 0,
                                     "yaw_min_deg": 32.0, "yaw_max_deg": 87.0, "yaw_span_deg": 55.0,
                                     "complete_turn_count": 0},
                },
                "trend": [],
            }
            page.evaluate("sendConfigResponse", {
                "type": "replay_capture_list",
                "captures": [{"id": "capture_fixture", "frames": 6, "recording_status": "failed",
                              "dropped_frames": 1, "writer_error": "disk full"}],
            })
            page.evaluate("sendConfigResponse", {
                "type": "replay_analysis", "capture_id": "capture_fixture", "analysis": analysis,
            })
            page.evaluate("() => updateRecordingHealth({enabled: false, path: '', frames: 6})")

            text = report.inner_text()
            for expected in ("capture_fixture", "录制队列丢帧 1", "归档帧号断档 2", "写盘异常 · disk full",
                             "4.88", "24.40", "4.0–5.0 m"):
                self.assertIn(expected, text)
            self.assertFalse(copy_btn.is_disabled())
            self.assertFalse(open_btn.is_disabled())

            copy_btn.click()
            self.assertEqual(page.evaluate("window.copiedQuickCheck"), text)

            open_btn.click()
            self.assertEqual(page.locator("#panelHeading").inner_text(), "点云分析工作台")
            self.assertTrue(page.locator("details.analysis-quality-details").evaluate("el => el.open"))
            self.assertEqual(page.locator("#replayCaptureSelect").input_value(), "capture_fixture")
            self.assertIn("24.40", page.locator("#replayQuickCheckReport").text_content())
            self.assertIn("4.0–5.0 m", page.locator("#replayPeakBreakdown").inner_text())
            page.locator("#copyReplayReportBtn").click()
            self.assertIn("capture_fixture", page.evaluate("window.copiedQuickCheck"))
            browser.close()

    def test_historical_ppi_click_inspects_cell_and_syncs_range_profile_with_background_overlay(self):
        import math
        page_errors = []
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1600, "height": 960})
            page.on("pageerror", lambda err: page_errors.append(str(err)))
            page.goto(page_url, wait_until="networkidle")

            self.assertEqual(page.locator("#rangeProfileRangeMode").input_value(), "full")
            self.assertFalse(page.locator("#rangeProfileOverlayBg").is_checked())
            self.assertTrue(page.locator("#rangeProfileResetInspectBtn").is_hidden())

            page.select_option("#ppiViewSelect", "intensity")
            page.select_option("#ppiDisplayRangeSelect", "30")
            page.evaluate("""() => {
                const encode = arr => btoa(arr.map(v => String.fromCharCode(v & 255, v >> 8)).join(''));
                const spokes = [];
                for (let i = 0; i < 16; i++) {
                    const bins = Array(256).fill(3200);
                    bins[0] = 3800;
                    bins[3] = 5300;
                    if (i === 7) bins[15] = 4600;
                    spokes.push({
                        yaw_deg: (360 - i * 2) % 360,
                        frame_num: 100 + i,
                        record_index: i,
                        profile_u16le: encode(bins),
                    });
                }
                const frame = {
                    record_index: 15,
                    frame_num: 115,
                    points: [],
                    tlv_types: [2],
                    historical_intensity: {
                        selected_status: 'registered',
                        selected_profile_u16le: spokes[15].profile_u16le,
                        bin_size_m: 1.6265,
                        window: {mode: 'rolling', complete: false, start_record_index: 0, end_record_index: 15},
                        spokes,
                        internal_gaps: [],
                    },
                };
                replayState.active = true;
                replayState.captureId = 'capture_test_click';
                replayState.frames = spokes.map(s => ({record_index: s.record_index, frame_num: s.frame_num}));
                replayState.displayedFrame = frame;
                renderHistoricalIntensityPpi(frame);
            }""")
            before_chart = page.evaluate("rangeProfileCanvas.toDataURL()")

            canvas = page.locator("#radarCanvas")
            canvas.scroll_into_view_if_needed()
            box = canvas.bounding_box()
            # 15 * 1.6265 = 24.3975 m on a 30 m display range -> fraction = 24.3975 / 30.0
            frac = (15 * 1.6265) / 30.0
            radius = min(box["width"], box["height"]) * 0.46 * frac
            angle_rad = math.radians(14.0)
            page.mouse.click(
                box["x"] + box["width"] / 2 + radius * math.sin(angle_rad),
                box["y"] + box["height"] / 2 - radius * math.cos(angle_rad),
            )

            evidence = page.locator("#ppiGapEvidence").inner_text(timeout=1500)
            for expected in ("已采样", "14.00°", "#107", "bin 15", "4600", "3200", "+1400"):
                self.assertIn(expected, evidence)
            readout = page.locator("#rangeProfileReadout").inner_text()
            self.assertIn("#107", readout)
            self.assertIn("24.4", readout)
            self.assertNotEqual(page.evaluate("rangeProfileCanvas.toDataURL()"), before_chart)
            self.assertTrue(page.locator("#rangeProfileResetInspectBtn").is_visible())
            self.assertEqual(page.evaluate("replayState.displayedFrame.frame_num"), 115)

            page.locator("#rangeProfileResetInspectBtn").click()
            self.assertTrue(page.locator("#rangeProfileResetInspectBtn").is_hidden())
            self.assertNotIn("#107", page.locator("#rangeProfileReadout").inner_text())

            page.select_option("#rangeProfileRangeMode", "30")
            page.locator("#rangeProfileOverlayBg").check()
            self.assertNotEqual(page.evaluate("rangeProfileCanvas.toDataURL()"), before_chart)
            browser.close()
        self.assertEqual(page_errors, [])

    def test_live_intensity_blank_explains_stale_encoder_when_tlv2_is_present(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto(page_url)
            report = page.locator("#intensityPpiStatus")
            page.evaluate("""() => renderIntensityPpiFrame({
                range_profile: [7, 8, 9], range_profile_bin_size_m: 0.5,
                gimbal_scan: {enabled: false, live_registration: {state: 'stale'}},
            }, true)""")
            self.assertIn("已收到 TLV2", report.text_content())
            self.assertIn("编码器采样已过期", report.text_content())
            self.assertIn("0 条实测方位线", report.text_content())
            browser.close()

    def test_offline_replay_controls_render_without_javascript_errors(self):
        page_errors = []
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.on("pageerror", lambda error: page_errors.append(str(error)))
            page.goto(page_url, wait_until="networkidle")
            for selector in (
                "#replayPanel",
                "#refreshReplayBtn",
                "#replayCaptureSelect",
                "#replayPreviousBtn",
                "#replayPlayBtn",
                "#replayNextBtn",
                "#replayStatusDisplay",
            ):
                self.assertEqual(page.locator(selector).count(), 1, selector)
            self.assertTrue(page.locator("#replayPlayBtn").is_disabled())
            browser.close()
        self.assertEqual(page_errors, [])

    def test_historical_intensity_replay_step_seek_and_switch(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("""() => {
                window.sent = [];
                ws = {readyState: WebSocket.OPEN, send: msg => sent.push(JSON.parse(msg))};
                handleConfigResponse({type: 'replay_capture_list', captures: [{id:'capture_history', frames:3}]});
            }""")
            page.locator("#ppiViewSelect").select_option("intensity")
            page.locator("#replayCaptureSelect").select_option("capture_history")
            page.evaluate("""() => {
                handleConfigResponse({type:'replay_frame_list', capture_id:'capture_history', offset:0,
                    has_more:false, frames:[{record_index:0},{record_index:1},{record_index:2}]});
                window.respond = (index, requestId = sent.at(-1).request_id) => handleConfigResponse({
                    type:'replay_frame', capture_id:'capture_history', request_id:requestId,
                    frame:{record_index:index, frame_num: 100 + index, points:[], tlv_types:[2],
                      historical_intensity:{selected_status:'registered', selected_profile_u16le:'AAALAP8AAgA=',
                        bin_size_m:null, time_basis:'host_packet_parse_monotonic', max_internal_gap_deg:12,
                        window:{mode:sent.at(-1).intensity_window || 'rolling', complete:true,
                            start_record_index:0, end_record_index:2},
                        gap_frames:[100,102], spokes:[
                          {yaw_deg:358, frame_num:100, profile_u16le:'AAALAP8AAgA='},
                          ...(index === 2 ? [{yaw_deg:10, frame_num:102, profile_u16le:'AAALAP8AAgA='}] : [])
                        ]}}
                });
                respond(0);
            }""")
            self.assertTrue(page.evaluate("sent.find(x => x.action === 'frame').include_intensity"))
            page.locator("#replayPlayBtn").click()
            page.wait_for_function("sent.at(-1).record_index === 1")
            page.evaluate("respond(1)")
            page.wait_for_function("sent.at(-1).record_index === 2")
            page.evaluate("respond(2)")
            self.assertIn("回放 #102", page.locator("#frameDisplay").text_content())
            self.assertIn("12.00°", page.locator("#ppiCoverageStatus").text_content())
            self.assertIn("100→102", page.locator("#ppiCoverageStatus").text_content())
            self.assertIn("最多绘制 1024 条索引记录", page.locator("#ppiCoverageStatus").get_attribute("title"))
            self.assertIn("距离格", page.locator("#intensityPpiStatus").text_content())
            pixels = page.evaluate("canvas.toDataURL()")
            page.locator("#replaySeekInput").fill("1")
            page.locator("#replaySeekInput").press("Enter")
            page.evaluate("respond(0)")
            page.locator("#replaySeekInput").fill("3")
            page.locator("#replaySeekInput").press("Enter")
            page.evaluate("respond(2)")
            self.assertEqual(page.evaluate("canvas.toDataURL()"), pixels)
            page.evaluate("respond(0, sent.at(-1).request_id - 1)")
            page.evaluate("renderRadarFrame({frame_num: 999, range_profile: [1, 2, 3]})")
            self.assertEqual(page.evaluate("canvas.toDataURL()"), pixels)
            page.locator("#ppiDisplayBrightnessInput").fill("90")
            self.assertIn("历史", page.locator("#intensityPpiStatus").text_content())
            page.locator("#ppiViewSelect").select_option("points")
            self.assertIn("输入/显示", page.locator("#pointsDisplay").text_content())
            page.locator("#ppiViewSelect").select_option("intensity")
            self.assertIn("2 条", page.locator("#intensityPpiStatus").text_content())
            page.locator("#historicalPpiWindow").select_option("fixed_zero")
            self.assertEqual(page.evaluate("sent.at(-1).intensity_window"), "fixed_zero")
            self.assertEqual(page.evaluate("sent.at(-1).record_index"), 2)
            page.evaluate("respond(2)")
            self.assertIn("固定零位圈 · 完整圈", page.locator("#ppiCoverageStatus").text_content())
            page.locator("#replayLiveBtn").click()
            self.assertTrue(page.locator("#historicalGapPanel").is_hidden())
            browser.close()
        self.assertEqual(errors, [])

    def test_historical_gap_click_separates_dark_spoke_cross_zero_gap_and_unscanned_sector(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            page.select_option("#ppiViewSelect", "intensity")
            page.evaluate("""() => {
                const profile = 'AAAAAAAAAAA=';  // Recorded azimuth, no visible echo.
                replayState.active = true;
                replayState.displayedFrame = {frame_num:108, record_index:8, points:[], tlv_types:[2],
                    historical_intensity:{selected_status:'registered', selected_profile_u16le:profile,
                      bin_size_m:null, max_internal_gap_deg:12, gap_frames:[100,106],
                      window:{mode:'rolling',complete:false,start_record_index:0,end_record_index:8},
                      spokes:[{yaw_deg:358,frame_num:100,record_index:0,profile_u16le:profile},
                              {yaw_deg:10,frame_num:106,record_index:6,profile_u16le:profile},
                              {yaw_deg:12,frame_num:107,record_index:7,profile_u16le:profile},
                              {yaw_deg:14,frame_num:108,record_index:8,profile_u16le:profile}],
                      internal_gaps:[{start_deg:358,end_deg:10,direction:1,width_deg:12,
                        start_frame_num:100,end_frame_num:106,start_record_index:0,end_record_index:6,
                        evidence:{interval_observed:true,raw_missing_count:1,raw_missing_frame_numbers:[102],
                            records:[{record_index:3,frame_num:103,status:'registration_rejected',reason:'unbracketed'}]}}]}};
                renderHistoricalIntensityPpi(replayState.displayedFrame);
            }""")

            def click_bearing(degrees):
                import math
                canvas = page.locator("#radarCanvas")
                canvas.scroll_into_view_if_needed()
                box = canvas.bounding_box()
                radius = min(box["width"], box["height"]) * 0.32
                page.mouse.click(box["x"] + box["width"]/2 + radius * math.sin(math.radians(degrees)),
                                 box["y"] + box["height"]/2 - radius * math.cos(math.radians(degrees)))

            evidence = page.locator("#ppiGapEvidence")
            click_bearing(2)
            self.assertIn("已采样", evidence.inner_text(timeout=1500))
            self.assertIn("#100", evidence.inner_text())
            self.assertIn("2.00°", evidence.inner_text())
            click_bearing(358)
            details = evidence.inner_text()
            for expected in ("2.00°", "350.00°", "#100", "#106", "#102", "#103", "索引 3", "unbracketed"):
                self.assertIn(expected, details)
            self.assertEqual(page.evaluate("historicalGapView.data.internal_gaps[0].start_deg"), 358)
            click_bearing(180)
            self.assertIn("未采样", evidence.inner_text())
            self.assertNotIn("#102", evidence.inner_text())
            page.evaluate("""() => {
                replayState.displayedFrame.historical_intensity.window.complete = true;
                renderHistoricalIntensityPpi(replayState.displayedFrame);
            }""")
            click_bearing(180)
            self.assertIn("未判定", evidence.inner_text())
            page.get_by_role('button', name='顺时针 10°', exact=True).click(timeout=1500)
            click_bearing(12)
            self.assertIn("#100", evidence.inner_text())
            self.assertIn("12.00°", evidence.inner_text())
            click_bearing(8)
            for expected in ("12.00°", "0.00°", "12.00°", "#100", "#106", "#102", "#103"):
                self.assertIn(expected, evidence.inner_text())
            self.assertEqual(page.evaluate('replayState.displayedFrame.frame_num'), 108)
            self.assertEqual(page.evaluate('historicalGapView.data.internal_gaps[0].start_deg'), 358)
            page.select_option("#ppiViewSelect", "points")
            self.assertTrue(evidence.is_hidden())
            browser.close()

    def test_matched_radar_frame_fetches_and_displays_mock_camera_image(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.route(
                "http://synthetic-camera/**",
                lambda route: route.fulfill(
                    status=200,
                    body=CAMERA_IMAGE,
                    headers={
                        "content-type": "image/gif",
                        "access-control-allow-origin": "*",
                        "access-control-expose-headers": "X-Camera-Frame-Id, X-Capture-Monotonic-Ns, X-Capture-Wall-Time-Ns",
                        "X-Camera-Frame-Id": "7",
                        "X-Capture-Monotonic-Ns": "2000000000",
                        "X-Capture-Wall-Time-Ns": "1700000000000000000",
                    },
                ),
            )
            page.goto(page_url, wait_until="networkidle")
            self.assertEqual(page.locator("#cameraDisplayMode").input_value(), "matched")
            page.evaluate(
                """renderRadarFrame({
                    frame_num: 1,
                    points: [],
                    camera_sync: {
                        status: 'matched',
                        frame_id: 7,
                        frame_url: 'http://synthetic-camera/camera/frame/7.jpg',
                        time_offset_ms: 20
                    },
                    camera_projection: { status: 'unavailable', reason: 'calibration_not_loaded' }
                })"""
            )
            page.wait_for_function(
                "document.getElementById('cameraFrameId').innerText.startsWith('#7')",
                timeout=5_000,
            )
            self.assertEqual(page.locator("#cameraStatus").inner_text(), "matched")
            self.assertEqual(page.locator("#cameraSyncOffset").inner_text(), "20.0 ms")
            self.assertTrue(page.locator("#cameraFrameId").inner_text().startswith("#7 / "))
            browser.close()

    def test_mismatched_camera_http_frame_is_not_presented_as_the_radar_match(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.route(
                "http://synthetic-camera/**",
                lambda route: route.fulfill(
                    status=200,
                    body=CAMERA_IMAGE,
                    headers={
                        "content-type": "image/gif",
                        "access-control-allow-origin": "*",
                        "access-control-expose-headers": "X-Camera-Frame-Id, X-Capture-Monotonic-Ns, X-Capture-Wall-Time-Ns",
                        "X-Camera-Frame-Id": "6",
                        "X-Capture-Monotonic-Ns": "2000000000",
                        "X-Capture-Wall-Time-Ns": "1700000000000000000",
                    },
                ),
            )
            page.goto(page_url, wait_until="networkidle")
            page.evaluate(
                """renderRadarFrame({
                    frame_num: 3,
                    points: [],
                    camera_sync: {
                        status: 'matched',
                        frame_id: 7,
                        frame_url: 'http://synthetic-camera/camera/frame/7.jpg',
                        time_offset_ms: 10
                    }
                })"""
            )
            page.wait_for_function("document.getElementById('cameraStatus').innerText === 'error'")
            self.assertFalse(page.locator("#cameraFrameId").inner_text().startswith("#6 / "))
            self.assertFalse(page.evaluate("freezeCalibrationSnapshot()"))
            browser.close()

    def test_camera_http_error_is_shown_without_a_page_exception(self):
        page_errors = []
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.on("pageerror", lambda error: page_errors.append(str(error)))
            page.route("http://synthetic-camera/**", lambda route: route.fulfill(status=404, body="missing"))
            page.goto(page_url, wait_until="networkidle")
            page.evaluate(
                """renderRadarFrame({
                    frame_num: 2,
                    points: [],
                    camera_sync: {
                        status: 'matched',
                        frame_id: 8,
                        frame_url: 'http://synthetic-camera/camera/frame/8.jpg',
                        time_offset_ms: -20
                    }
                })"""
            )
            page.wait_for_function("document.getElementById('cameraStatus').innerText === 'error'")
            self.assertEqual(page.locator("#cameraStatus").inner_text(), "error")
            browser.close()
        self.assertEqual(page_errors, [])

    def test_radar_frame_with_null_camera_sync_completes_ppi_frame_handling(self):
        """Radar-only frames must not let an absent camera halt the PPI renderer."""
        page_errors = []
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.on("pageerror", lambda error: page_errors.append(str(error)))
            page.goto(page_url, wait_until="networkidle")
            page.evaluate(
                """renderRadarFrame({
                    frame_num: 42,
                    points: [{x: 1.0, y: 2.0, z: 0.0, v: 0.0}],
                    camera_sync: null,
                    camera_projection: null
                })"""
            )
            self.assertIn("42", page.locator("#frameDisplay").inner_text())
            self.assertIn("/1", page.locator("#pointsDisplay").inner_text())
            self.assertEqual(page.locator("#cameraStatus").inner_text(), "disabled")
            browser.close()
        self.assertEqual(page_errors, [])

    def test_ppi_displays_noise_qualified_static_point_when_line_filter_is_enabled(self):
        """The PPI must remain an operator view of raw accepted radar detections."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            page.evaluate(
                """lineFilterEnabled = true; renderRadarFrame({
                    frame_num: 43,
                    points: [{x: 1.0, y: 2.0, z: 0.0, v: 0.12}],
                    camera_sync: null,
                    camera_projection: null
                })"""
            )
            self.assertTrue(page.locator("#pointsDisplay").inner_text().startswith("1/1"))
            browser.close()

    def test_raw_points_are_drawn_after_live_cluster_overlays(self):
        """Live object labels must not obscure the PPI's raw radar detections."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1440, "height": 900})
            page.goto(page_url, wait_until="networkidle")
            order = page.evaluate(
                """() => {
                    const calls = [];
                    drawPoints = () => calls.push('points');
                    drawLiveClusterOverlay = () => calls.push('clusters');
                    lineFilterEnabled = false;
                    liveObjectEnabled = true;
                    renderRadarFrame({
                        frame_num: 44,
                        points: [
                            {x: 1.00, y: 2.00, z: 0.0, v: 0.12},
                            {x: 1.05, y: 2.03, z: 0.0, v: 0.12},
                            {x: 1.10, y: 2.06, z: 0.0, v: 0.12}
                        ],
                        camera_sync: null,
                        camera_projection: null
                    });
                    return calls;
                }"""
            )
            self.assertLess(order.index("clusters"), order.index("points"))
            browser.close()

    def test_collapsed_configuration_gives_radar_and_camera_similar_large_widths(self):
        """When configuration is collapsed, the two live views should use the freed workspace."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2048, "height": 1100})
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("document.getElementById('configPanel').classList.add('collapsed')")
            sizes = page.evaluate(
                """() => ({
                    radar: document.getElementById('radarCanvas').getBoundingClientRect().width,
                    radarPanel: document.querySelector('.main-visual').getBoundingClientRect().width,
                    camera: document.querySelector('.camera-panel').getBoundingClientRect().width
                })"""
            )
            self.assertGreaterEqual(sizes["radar"], 700)
            self.assertGreaterEqual(sizes["camera"], 700)
            # The square PPI is height-limited; its panel, not its canvas, shares
            # the same column width as the camera panel.
            self.assertLessEqual(abs(sizes["radarPanel"] - sizes["camera"]), 36)
            browser.close()

    def test_sidebar_can_collapse_to_expand_live_radar_and_camera_views(self):
        """The operator can reclaim the control column for the two live displays."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2048, "height": 1100})
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("document.getElementById('configPanel').classList.add('collapsed')")
            before = page.locator(".main-visual").bounding_box()["width"]
            page.locator("#sidebarToggleBtn").click()
            after = page.locator(".main-visual").bounding_box()["width"]
            self.assertFalse(page.locator(".hud-sidebar").is_visible())
            self.assertGreater(after, before)
            self.assertEqual(page.locator("#sidebarToggleBtn").get_attribute("aria-label"), "展开控制栏")
            browser.close()

    def test_sidebar_toggle_is_compact_and_outside_controls_at_desktop_and_mobile_widths(self):
        """The minimize control must not cover replay buttons or other sidebar content."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            for width in (2048, 680):
                page = browser.new_page(viewport={"width": width, "height": 900})
                page.goto(page_url, wait_until="networkidle")
                toggle = page.locator("#sidebarToggleBtn")
                sidebar = page.locator(".hud-sidebar")
                toggle_box = toggle.bounding_box()
                sidebar_box = sidebar.bounding_box()
                self.assertLessEqual(toggle_box["width"], 30)
                self.assertLessEqual(toggle_box["height"], 30)
                self.assertLessEqual(toggle_box["x"] + toggle_box["width"], sidebar_box["x"])
                self.assertEqual(toggle.get_attribute("aria-label"), "收起控制栏")
                toggle.click()
                self.assertEqual(toggle.get_attribute("aria-label"), "展开控制栏")
                self.assertTrue(page.locator(".main-visual").is_visible())
                page.close()
            browser.close()

    def test_primary_views_expand_when_the_other_view_is_collapsed(self):
        """Either presentation view fills the shared display area on its own."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2048, "height": 1100})
            page.goto(page_url, wait_until="domcontentloaded")
            page.evaluate("document.getElementById('configPanel').classList.add('collapsed')")
            radar = page.locator(".main-visual")
            camera = page.locator(".camera-panel")
            radar_button = page.locator("#radarViewToggleBtn")
            camera_button = page.locator("#cameraViewToggleBtn")
            radar_width = radar.bounding_box()["width"]
            camera_width = camera.bounding_box()["width"]
            radar_canvas_width = page.locator("#radarCanvas").bounding_box()["width"]
            camera_stage_width = page.locator(".camera-stage").bounding_box()["width"]
            self.assertLess(abs(radar_width - camera_width), 40)

            camera_button.click()
            self.assertFalse(camera.is_visible())
            self.assertGreater(radar.bounding_box()["width"], radar_width * 1.7)
            canvas_box = page.locator("#radarCanvas").bounding_box()
            badge_box = page.locator("#localMapBadge").bounding_box()
            toolbar_box = page.locator(".ppi-view-toolbar").bounding_box()
            profile_box = page.locator(".profile-panel").bounding_box()
            self.assertGreater(canvas_box["width"], radar_canvas_width * 1.2)
            for box in (badge_box, toolbar_box, profile_box):
                self.assertGreater(box["x"], canvas_box["x"] + canvas_box["width"])
            self.assertLess(badge_box["y"], toolbar_box["y"])
            self.assertLess(toolbar_box["y"], profile_box["y"])
            self.assertEqual(camera_button.get_attribute("aria-label"), "展开相机视图")
            self.assertTrue(radar_button.is_disabled())
            camera_button.click()
            self.assertTrue(camera.is_visible())

            radar_button.click()
            self.assertFalse(radar.is_visible())
            self.assertGreater(camera.bounding_box()["width"], camera_width * 1.7)
            self.assertGreater(
                page.locator(".camera-stage").bounding_box()["width"],
                camera_stage_width * 1.1,
            )
            self.assertEqual(radar_button.get_attribute("aria-label"), "展开雷达视图")
            self.assertTrue(camera_button.is_disabled())
            page.locator("#sidebarToggleBtn").click()
            self.assertTrue(camera.is_visible())
            radar_button.click()
            self.assertTrue(radar.is_visible())
            browser.close()

    def test_primary_view_toggles_remain_available_on_narrow_layout(self):
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 680, "height": 900})
            page.goto(page_url, wait_until="domcontentloaded")
            page.locator("#cameraViewToggleBtn").click()
            self.assertTrue(page.locator(".main-visual").is_visible())
            self.assertFalse(page.locator(".camera-panel").is_visible())
            page.locator("#cameraViewToggleBtn").click()
            self.assertTrue(page.locator(".camera-panel").is_visible())
            browser.close()

    def test_solo_radar_uses_page_height_when_config_panel_is_hidden(self):
        """A hidden configuration panel must not reserve width and shrink the solo PPI."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2492, "height": 1263})
            page.goto(page_url, wait_until="domcontentloaded")
            self.assertFalse(page.locator("#configPanel").is_visible())
            page.locator("#cameraViewToggleBtn").click()
            canvas_box = page.locator("#radarCanvas").bounding_box()
            layout_box = page.locator(".radar-layout").bounding_box()
            self.assertGreater(canvas_box["height"], 950)
            self.assertGreater(layout_box["x"] + layout_box["width"], 2400)
            self.assertGreater(canvas_box["y"] + canvas_box["height"], 1160)
            self.assertLessEqual(canvas_box["y"] + canvas_box["height"], 1263)
            page.evaluate("document.getElementById('configPanel').style.display = 'block'")
            self.assertLessEqual(
                page.locator("#radarCanvas").bounding_box()["x"]
                + page.locator("#radarCanvas").bounding_box()["width"],
                page.locator("#configPanel").bounding_box()["x"],
            )
            browser.close()

    def test_manual_calibration_shortcut_opens_hidden_analysis_workspace(self):
        """Calibration must remain discoverable when the configuration panel is collapsed."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1920, "height": 1080})
            page.goto(page_url)
            page.evaluate("document.getElementById('configPanel').classList.add('collapsed')")

            page.click("#calibrationShortcutBtn")

            self.assertFalse(page.locator("#configPanel").evaluate("node => node.classList.contains('collapsed')"))
            self.assertEqual(page.locator("#panelHeading").inner_text(), "点云分析工作台")
            self.assertTrue(page.locator("#analysisContent").is_visible())
            self.assertTrue(page.locator("#calibrationWorkspace").evaluate("node => node.open"))
            browser.close()

    def test_live_panels_keep_their_bottom_edges_aligned_with_the_workspace(self):
        """The Range Profile and camera panel should visually finish at the workspace bottom."""
        page_url = (Path(__file__).resolve().parents[1] / "radar_app.html").as_uri()
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 2048, "height": 1100})
            page.goto(page_url, wait_until="networkidle")
            page.evaluate("document.getElementById('configPanel').classList.add('collapsed')")
            for mode in ('points', 'intensity'):
                if mode == 'intensity':
                    page.select_option('#ppiViewSelect', 'intensity')
                positions = page.evaluate(
                    """() => {
                        const bottom = selector => document.querySelector(selector).getBoundingClientRect().bottom;
                        return {
                            workspace: bottom('.radar-layout'),
                            profile: bottom('.profile-panel'),
                            camera: bottom('.camera-panel')
                        };
                    }"""
                )
                self.assertLessEqual(abs(positions["workspace"] - positions["profile"]), 2, mode)
                self.assertLessEqual(abs(positions["workspace"] - positions["camera"]), 2, mode)
            browser.close()

    def test_config_panel_and_apply_button_stay_inside_viewport_at_100pct_zoom(self):
        """At 100% zoom on laptop viewports, the config panel must scroll cleanly to the apply button."""
        cfg = (Path(__file__).resolve().parents[1] / "Config" / "preset_near_docking_40m.cfg").read_text(encoding="utf-8")
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            for width, height in ((1280, 720), (1440, 900)):
                with self.subTest(viewport=(width, height)):
                    page = browser.new_page(viewport={"width": width, "height": height})
                    page.add_init_script("""
                        window.configMessages = [];
                        window.confirm = () => true;
                        window.WebSocket = class {
                            static OPEN = 1;
                            constructor() {
                                this.readyState = WebSocket.OPEN;
                                window.mockRadarSocket = this;
                                setTimeout(() => this.onopen(), 0);
                            }
                            send(message) { configMessages.push(JSON.parse(message)); }
                        };
                        window.sendConfigResponse = response =>
                            mockRadarSocket.onmessage({data: JSON.stringify(response)});
                    """)
                    page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
                    page.locator("#connectBtn").click()
                    page.locator("#statusIndicator.connected").wait_for()
                    page.evaluate("""content => {
                        sendConfigResponse({type: 'config_list', files: ['preset_near_docking_40m.cfg'],
                            active_filename: 'preset_near_docking_40m.cfg'});
                        document.getElementById('configSelect').value = 'preset_near_docking_40m.cfg';
                        sendConfigResponse({type: 'config_content', filename: 'preset_near_docking_40m.cfg', content});
                    }""", cfg)

                    panel_box = page.locator("#configPanel").bounding_box()
                    self.assertLessEqual(panel_box["y"] + panel_box["height"], height + 1)

                    apply_btn = page.locator("#applyConfigBtn")
                    apply_initial = apply_btn.bounding_box()
                    self.assertGreaterEqual(apply_initial["y"], 0)
                    self.assertLessEqual(apply_initial["y"] + apply_initial["height"], height + 1)

                    page.evaluate("() => { const p = document.getElementById('configPanel'); p.scrollTop = p.scrollHeight; }")
                    physics_box = page.locator("#cfgPhysicsSummary").bounding_box()
                    apply_scrolled = apply_btn.bounding_box()
                    self.assertLessEqual(apply_scrolled["y"] + apply_scrolled["height"], height + 1)
                    self.assertLessEqual(physics_box["y"] + physics_box["height"], apply_scrolled["y"] + 2)
                    apply_btn.click()
                    self.assertTrue(any(m.get("type") == "apply_config" for m in page.evaluate("window.configMessages")))
                    page.close()
            browser.close()

    def test_js_stc_and_rl_sharpen_match_python_polar_dsp(self):
        import math
        import numpy as np
        import polar_intensity_dsp as dsp

        angles = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0]
        ranges = [1.5, 5.0, 20.0, 45.0, 120.0]
        grid = [
            [
                40.0 + 18.0 * math.exp(-((row - 5) ** 2) / (2.0 * 1.4 ** 2)) + 0.5 * col
                for col in range(len(ranges))
            ]
            for row in range(len(angles))
        ]
        grid[9] = [None] * len(ranges)
        grid[10] = [None] * len(ranges)
        kernel = [math.exp(-(k * k) / (2.0 * 1.5 ** 2)) for k in range(-3, 4)]

        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page()
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri())
            result = page.evaluate("""({grid, ranges, kernel}) => {
                if (typeof applyStcCompensationDb !== 'function' ||
                    typeof richardsonLucyAzimuthSharpen !== 'function' ||
                    typeof buildGaussianAzimuthPsf !== 'function') {
                    return {missing: true};
                }
                const sanitized = grid.map(row => row.map(v => v === null ? NaN : v));
                const stc = applyStcCompensationDb(sanitized, ranges, {
                    slopeDbPerDecade: 18, refRangeM: 20, maxAdjustDb: 24,
                });
                const rlWrapped = richardsonLucyAzimuthSharpen(sanitized, kernel, {
                    iterations: 5, maxGainDb: 12, wrapAzimuth: true,
                });
                const rlOpen = richardsonLucyAzimuthSharpen(sanitized, kernel, {
                    iterations: 5, maxGainDb: 12, wrapAzimuth: false,
                });
                const gaussian = Array.from(buildGaussianAzimuthPsf(8, 1));
                const enc = rows => rows.map(r => Array.from(r, v => Number.isFinite(v) ? v : null));
                return {stc: enc(stc), rlWrapped: enc(rlWrapped), rlOpen: enc(rlOpen), gaussian};
            }""", dict(grid=grid, ranges=ranges, kernel=kernel))
            browser.close()

        self.assertFalse(result.get("missing"), "Expected STC and Richardson-Lucy DSP functions on page")
        py_grid = np.array([[np.nan if v is None else v for v in row] for row in grid], dtype=np.float64)
        py_stc = dsp.apply_stc_compensation_db(py_grid, ranges, slope_db_per_decade=18.0, ref_range_m=20.0, max_adjust_db=24.0)
        py_rl_wrap = dsp.richardson_lucy_azimuth_sharpen(py_grid, kernel, iterations=5, max_gain_db=12.0, wrap_azimuth=True)["sharpened_db"]
        py_rl_open = dsp.richardson_lucy_azimuth_sharpen(py_grid, kernel, iterations=5, max_gain_db=12.0, wrap_azimuth=False)["sharpened_db"]

        for actual_rows, expected in ((result["stc"], py_stc),
                                      (result["rlWrapped"], py_rl_wrap),
                                      (result["rlOpen"], py_rl_open)):
            actual = np.array([[np.nan if v is None else v for v in row] for row in actual_rows], dtype=np.float64)
            self.assertTrue(np.allclose(actual, expected, rtol=0, atol=1e-9, equal_nan=True))
        self.assertAlmostEqual(sum(result["gaussian"]), 1.0, places=9)
        self.assertEqual(len(result["gaussian"]) % 2, 1)

    def test_marine_imaging_preset_applies_fixed_db_stc_palette_ema_and_sharpen_without_mutating_raw(self):
        import math
        page_errors = []
        with sync_playwright() as playwright:
            browser = self._new_browser(playwright)
            page = browser.new_page(viewport={"width": 1600, "height": 960})
            page.on("pageerror", lambda err: page_errors.append(str(err)))
            page.goto((Path(__file__).resolve().parents[1] / "radar_app.html").as_uri(), wait_until="networkidle")

            self.assertEqual(page.locator("#ppiContrastMode").input_value(), "adaptive")
            self.assertEqual(page.locator("#ppiColorPalette").input_value(), "green")
            self.assertEqual(page.locator("#ppiStcSlopeInput").input_value(), "0")
            self.assertEqual(page.locator("#ppiTemporalAlphaSelect").input_value(), "1")
            self.assertEqual(page.locator("#ppiAzimuthSharpenSelect").input_value(), "off")

            page.select_option("#ppiViewSelect", "intensity")
            page.select_option("#ppiDisplayRangeSelect", "30")
            page.evaluate("""() => {
                const binSize = 0.5;
                const spokes = [];
                for (let i = 0; i < 40; i++) {
                    const bins = Array(80).fill(3200);
                    bins[0] = 3900;
                    bins[3] = 5600; // strong uniform near-field clutter ring
                    // Wide beam target at 15 m (bin 30) centred at yaw = 10 deg (i = 5)
                    const gain = Math.round(2400 * Math.exp(-((i - 5) ** 2) / (2 * 3.0 ** 2)));
                    bins[30] += gain;
                    spokes.push({seq: i + 1, yaw_deg: i * 2, range_profile: Object.freeze(bins), range_profile_bin_size_m: binSize});
                }
                window.testSavedSpokes = spokes;
                renderRadarFrame({
                    frame_num: 40,
                    points: [],
                    range_profile: spokes[5].range_profile,
                    range_profile_bin_size_m: binSize,
                    gimbal_scan: {
                        enabled: true, mode: 'qd4310', live_registration: {state: 'provisional'},
                        intensity_ppi: {generation: 'marine-test', oldest_seq: 1, latest_seq: 40, spokes},
                    },
                });
            }""")
            before_profile_canvas = page.evaluate("rangeProfileCanvas.toDataURL()")

            page.locator("#ppiMarinePresetBtn").click()
            self.assertEqual(page.locator("#ppiContrastMode").input_value(), "fixed_db")
            self.assertEqual(page.locator("#ppiColorPalette").input_value(), "marine")
            self.assertGreater(float(page.locator("#ppiStcSlopeInput").input_value()), 0.0)
            self.assertLess(float(page.locator("#ppiTemporalAlphaSelect").input_value()), 1.0)
            self.assertNotEqual(page.locator("#ppiAzimuthSharpenSelect").input_value(), "off")

            status_text = page.locator("#intensityPpiStatus").inner_text()
            for marker in ("航海热力", "STC", "平滑", "方位锐化"):
                self.assertIn(marker, status_text)

            metrics = page.evaluate("""() => {
                const lut = getIntensityPpiPolarLut(canvas.width, canvas.height);
                const sampleRgba = (yaw, bin) => {
                    const angle = yawToPpiBearing(yaw) * Math.PI / 180;
                    const r = Math.min(canvas.width, canvas.height) * 0.46 * (bin * 0.5) / 30.0;
                    const x = Math.floor(canvas.width / 2 + r * Math.sin(angle)) - lut.boxX;
                    const y = Math.floor(canvas.height / 2 - r * Math.cos(angle)) - lut.boxY;
                    return Array.from(lut.layerCtx.getImageData(x, y, 1, 1).data);
                };
                return {
                    centerPeak: sampleRgba(10, 30),
                    shoulder: sampleRgba(18, 30),
                    unobservedGap: sampleRgba(200, 30),
                    rawUnchanged: lastRangeProfile === testSavedSpokes[5].range_profile && testSavedSpokes[5].range_profile[30] === 5600,
                };
            }""")
            self.assertGreater(metrics["centerPeak"][0], 180, metrics)
            self.assertGreater(metrics["centerPeak"][3], 0, metrics)
            self.assertEqual(metrics["unobservedGap"], [0, 0, 0, 0], metrics)
            self.assertTrue(metrics["rawUnchanged"])
            self.assertEqual(page.evaluate("rangeProfileCanvas.toDataURL()"), before_profile_canvas)

            # Toggle back restores diagnostic defaults
            page.locator("#ppiMarinePresetBtn").click()
            self.assertEqual(page.locator("#ppiContrastMode").input_value(), "adaptive")
            self.assertEqual(page.locator("#ppiColorPalette").input_value(), "green")
            self.assertEqual(page.locator("#ppiStcSlopeInput").input_value(), "0")
            self.assertEqual(page.locator("#ppiTemporalAlphaSelect").input_value(), "1")
            self.assertEqual(page.locator("#ppiAzimuthSharpenSelect").input_value(), "off")
            browser.close()
        self.assertEqual(page_errors, [])


if __name__ == "__main__":
    unittest.main()

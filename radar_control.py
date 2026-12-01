"""Testable control-plane operations for the radar WebSocket server."""

from __future__ import annotations

import hashlib
import os
import tempfile
from pathlib import Path
from typing import Any, Callable

from radar_config_github import GitHubConfigUploader, GitHubUploadError
from radar_runtime import ConfigPathError, config_snapshot, resolve_config_path


ConfigSender = Callable[[str, str], bool | tuple[bool, str]]
_CONFIG_ERRORS = (ConfigPathError, OSError, UnicodeError, TypeError)
_UPLOAD_ERRORS = _CONFIG_ERRORS + (GitHubUploadError,)


class RadarConfigManager:
    """Keep browser-originated profile operations inside one safe directory."""

    def __init__(self, config_root: str | Path, github: GitHubConfigUploader | None = None):
        self._config_root = Path(config_root)
        self._github = github

    @property
    def github_destination(self) -> str | None:
        return self._github.destination if self._github else None

    def list_configs(self) -> dict[str, Any]:
        try:
            self._config_root.mkdir(parents=True, exist_ok=True)
            files = sorted(path.name for path in self._config_root.glob("*.cfg") if path.is_file())
            return {"success": True, "files": files}
        except OSError as exc:
            return {"success": False, "files": [], "message": str(exc)}

    def read(self, filename: Any) -> dict[str, Any]:
        try:
            path = resolve_config_path(self._config_root, filename, must_exist=True)
            content = path.read_bytes()
            return {
                "success": True, "filename": path.name,
                "content": content.decode("utf-8").replace("\r\n", "\n").replace("\r", "\n"),
                "revision": hashlib.sha256(content).hexdigest(),
            }
        except _CONFIG_ERRORS as exc:
            return {"success": False, "message": str(exc)}

    def delete(self, filename: Any, revision: Any, active_filename: str | None) -> dict[str, Any]:
        try:
            path, _ = self._read_current(filename, revision)
            if active_filename and os.path.normcase(path.name) == os.path.normcase(active_filename):
                raise ConfigPathError("不能删除正在运行的配置，请先切换运行配置")
            path.unlink()
            return {"success": True, "filename": path.name}
        except _CONFIG_ERRORS as exc:
            return {"success": False, "message": str(exc)}

    def upload(self, filename: Any, revision: Any) -> dict[str, Any]:
        try:
            if not self._github or not self._github.destination:
                raise GitHubUploadError("服务端尚未配置 GitHub 上传")
            path, content = self._read_current(filename, revision)
            result = self._github.upload(path.name, content)
            return {"success": True, "filename": path.name, **result}
        except _UPLOAD_ERRORS as exc:
            return {"success": False, "message": str(exc)}

    def _read_current(self, filename: Any, revision: Any) -> tuple[Path, bytes]:
        path = resolve_config_path(self._config_root, filename, must_exist=True)
        if (self._config_root / filename).is_symlink():
            raise ConfigPathError("请选择原始配置文件")
        content = path.read_bytes()
        if revision != hashlib.sha256(content).hexdigest():
            raise ConfigPathError("配置已变更，请重新选择文件后再操作")
        return path, content

    def save(self, filename: Any, content: Any) -> dict[str, Any]:
        try:
            if not isinstance(content, str):
                raise ConfigPathError("configuration content must be a string")
            path = self._write_text(filename, content)
            return {"success": True, "filename": path.name}
        except _CONFIG_ERRORS as exc:
            return {"success": False, "message": str(exc)}

    def apply(
        self,
        filename: Any,
        content: Any,
        cfg_port: str,
        send_config: ConfigSender,
    ) -> dict[str, Any]:
        """Persist optional content then apply the exact runtime configuration port."""

        try:
            if content is not None:
                if not isinstance(content, str):
                    raise ConfigPathError("configuration content must be a string")
                if not content.strip():
                    raise ConfigPathError("configuration content must not be blank")
                path = self._write_text(filename, content)
            path = resolve_config_path(self._config_root, filename, must_exist=True)
            try:
                status = send_config(cfg_port, str(path))
                success, message = status if isinstance(status, tuple) else (bool(status), "")
            except Exception as exc:
                return {"success": False, "filename": path.name, "message": f"radar apply failed: {exc}"}
            result: dict[str, Any] = {"success": success, "filename": path.name}
            if success:
                result["active_config"] = config_snapshot(path)
            elif message:
                result["message"] = message
            return result
        except _CONFIG_ERRORS as exc:
            return {"success": False, "message": str(exc)}

    def _write_text(self, filename: Any, content: str) -> Path:
        """Atomically replace one profile so a failed save keeps the last known cfg."""

        path = resolve_config_path(self._config_root, filename)
        temporary_path = None
        try:
            with tempfile.NamedTemporaryFile(
                "w", encoding="utf-8", dir=path.parent, prefix=f".{path.name}.", suffix=".tmp", delete=False
            ) as temporary_file:
                temporary_path = Path(temporary_file.name)
                temporary_file.write(content)
                temporary_file.flush()
                os.fsync(temporary_file.fileno())
            os.replace(temporary_path, path)
            return path
        except Exception:
            if temporary_path is not None:
                try:
                    temporary_path.unlink()
                except OSError:
                    pass
            raise

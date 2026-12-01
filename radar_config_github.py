"""Publish one saved radar profile through the GitHub Contents API."""

import base64
import hashlib
import json
import re
from http.client import HTTPException, HTTPSConnection
from urllib.parse import quote, urlencode


class GitHubUploadError(ValueError):
    pass


class GitHubConfigUploader:
    def __init__(self, repository: str, branch: str, token: str):
        self._repository = repository.strip()
        self._branch = branch.strip()
        self._token = token.strip()

    @property
    def destination(self) -> str | None:
        if (self._token and self._branch
                and re.fullmatch(r"[A-Za-z0-9-]+/(?!\.{1,2}$)[A-Za-z0-9_.-]+", self._repository)):
            return f"{self._repository} · {self._branch}"
        return None

    def upload(self, filename: str, content: bytes) -> dict[str, str]:
        if not self.destination:
            raise GitHubUploadError("服务端尚未配置 GitHub 上传")

        path = f"Config/{quote(filename, safe='')}"
        endpoint = f"/repos/{self._repository}/contents/{path}"
        url = f"https://github.com/{self._repository}/blob/{quote(self._branch, safe='')}/{path}"
        status, existing = self._request("GET", f"{endpoint}?{urlencode({'ref': self._branch})}")
        payload = {
            "message": f"Save radar configuration {filename}",
            "content": base64.b64encode(content).decode("ascii"),
            "branch": self._branch,
        }
        if status == 200:
            sha = existing.get("sha", "")
            if existing.get("type") != "file" or not re.fullmatch(r"[0-9a-f]{40}", str(sha)):
                raise GitHubUploadError("GitHub 目标路径无法识别为普通文件")
            blob = f"blob {len(content)}\0".encode("ascii") + content
            if sha == hashlib.sha1(blob, usedforsecurity=False).hexdigest():
                return {"outcome": "unchanged", "url": url}
            payload["sha"] = sha
        elif status != 404:
            raise self._http_error(status)

        status, _ = self._request("PUT", endpoint, payload)
        if status not in (200, 201):
            raise self._http_error(status)
        return {"outcome": "created" if status == 201 else "updated", "url": url}

    def _request(self, method: str, path: str, payload: dict | None = None) -> tuple[int, dict]:
        headers = {
            "Authorization": f"Bearer {self._token}",
            "Accept": "application/vnd.github+json",
            "Content-Type": "application/json",
            "User-Agent": "AWR2944-Radar-Config",
        }
        connection = HTTPSConnection("api.github.com", timeout=8)
        try:
            body = json.dumps(payload).encode("utf-8") if payload is not None else None
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            if method == "GET" and response.status == 200:
                document = json.loads(response.read())
                if not isinstance(document, dict):
                    raise GitHubUploadError("GitHub 目标路径无法识别为普通文件")
                return response.status, document
            return response.status, {}
        except GitHubUploadError:
            raise
        except (HTTPException, OSError, ValueError) as exc:
            raise GitHubUploadError("GitHub 连接或响应异常，可重试确认远端版本") from exc
        finally:
            connection.close()

    @staticmethod
    def _http_error(status: int) -> GitHubUploadError:
        if status in (401, 403, 404):
            return GitHubUploadError(f"GitHub 拒绝访问（{status}），请检查仓库、分支和令牌写权限")
        if status in (409, 422):
            return GitHubUploadError(f"GitHub 拒绝写入（{status}），请检查分支规则或并发更新后重试")
        return GitHubUploadError(f"GitHub 请求失败（HTTP {status}）")
